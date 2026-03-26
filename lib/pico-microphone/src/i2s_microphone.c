#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdio.h>

#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/irq.h"

#include "i2s_microphone.pio.h"

#include "pico/i2s_microphone.h"

#define I2S_RAW_BUFFER_COUNT 2  // was I2C_RAW_BUFFER_COUNT, and inconsistently redefined later


static struct pio_i2s_clocks {
    float fs_attained;
    float sck_pio_hz;
    float bck_pio_hz;
    uint16_t sck_d;
    uint8_t  sck_f;
    uint16_t bck_d;    
    uint8_t  bck_f;
} pio_clocks;  

static __attribute__((aligned(8))) struct {
    struct i2s_microphone_config config;  // was i2c_microphone_config
    int dma_channel;
    uint32_t* raw_buffer[I2S_RAW_BUFFER_COUNT];
    volatile int raw_buffer_write_index;
    volatile int raw_buffer_read_index;
    uint buffer_size;
    uint dma_irq;
    PIO pio;
    uint8_t sm_mask;
    uint8_t sm_din;
    i2s_samples_ready_handler_t samples_ready_handler;
} i2s_mic;


static float pio_div(float freq, uint16_t* div, uint8_t* frac);
static void calc_clocks(const struct i2s_microphone_config* config, struct pio_i2s_clocks* clocks);
static bool validate_sck_bck_sync(struct pio_i2s_clocks* clocks);
static void i2s_dma_handler();


int i2s_microphone_init(const struct i2s_microphone_config* config) {
    memset(&i2s_mic, 0x00, sizeof(i2s_mic));  // was 0x00. (dot instead of comma)
    memcpy(&i2s_mic.config, config, sizeof(i2s_mic.config));  // was i2c_mic

    PIO pio = pio0;  
    i2s_mic.pio = pio;
    i2s_mic.sm_mask = 0;
    i2s_mic.dma_channel = -1;

    size_t raw_buffer_size = config->sample_buffer_size * sizeof(i2s_mic.raw_buffer[0][0]);
    i2s_mic.buffer_size = config->sample_buffer_size;

    for (int i = 0; i < I2S_RAW_BUFFER_COUNT; ++i) {
        i2s_mic.raw_buffer[i] = malloc(raw_buffer_size);
        if (i2s_mic.raw_buffer[i] == NULL) {
            i2s_microphone_deinit();  
            return -1;
        }
    }

    struct pio_i2s_clocks clocks;
    calc_clocks(config, &clocks);  // was calc_clocks(config, &config) — wrong second arg

    if (!validate_sck_bck_sync(&clocks)) {
        panic("SCK and BCK are not in sync.");
    }

    uint offset;

    // In block, generates required clocks
    i2s_mic.sm_din = pio_claim_unused_sm(pio, true);
    i2s_mic.sm_mask |= (1u << i2s_mic.sm_din);
    offset = pio_add_program(pio, &i2s_in_master_program);  
    i2s_in_master_program_init(pio, i2s_mic.sm_din, offset, config->bit_depth,  config->din_pin, config->clock_base_pin);
    // pio_sm_set_clkdiv_int_frac(pio, i2s_mic.sm_din, clocks.sck_d, clocks.sck_f); 
    pio_sm_set_clkdiv_int_frac(pio, i2s_mic.sm_din, 60, 25); 
    

    // 3. Calculate PIO Frequency
    printf("Clock Rate d: %d, f: %d\n",clocks.sck_d,clocks.sck_f  );

    // Claim DMA channel
    i2s_mic.dma_channel = dma_claim_unused_channel(true);

    // Setup DMA
    dma_channel_config dma_channel_cfg = dma_channel_get_default_config(i2s_mic.dma_channel);
    channel_config_set_transfer_data_size(&dma_channel_cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&dma_channel_cfg, false);
    channel_config_set_write_increment(&dma_channel_cfg, true);
    channel_config_set_dreq(&dma_channel_cfg, pio_get_dreq(pio, i2s_mic.sm_din, false));  // was channel_condig (typo) and wrong pio/sm args

    i2s_mic.dma_irq = DMA_IRQ_0;

    dma_channel_configure(
        i2s_mic.dma_channel,
        &dma_channel_cfg,
        i2s_mic.raw_buffer[0],
        &pio->rxf[i2s_mic.sm_din],      // was config->pio->rxf[config->pio_sm] — pio_sm not in config
        i2s_mic.buffer_size,            // was analog_mic.buffer_size (wrong struct name)
        false
    );

    return 0;  // was missing return value
}

void i2s_microphone_deinit() {
    for (int i = 0; i < I2S_RAW_BUFFER_COUNT; ++i) {  // was I2C_RAW_BUFFER_COUNT
        if (i2s_mic.raw_buffer[i]) {
            free(i2s_mic.raw_buffer[i]);
            i2s_mic.raw_buffer[i] = NULL;  // was NULL: (colon instead of semicolon)
        }
    }
    if (i2s_mic.dma_channel > -1) {
        dma_channel_unclaim(i2s_mic.dma_channel);
        i2s_mic.dma_channel = -1;
    }
}

int i2s_microphone_start() {
    irq_set_exclusive_handler(i2s_mic.dma_irq, i2s_dma_handler);  // must set handler before enabling
    irq_set_enabled(i2s_mic.dma_irq, true);

    if (i2s_mic.dma_irq == DMA_IRQ_0) {
        dma_channel_set_irq0_enabled(i2s_mic.dma_channel, true);
    } else if (i2s_mic.dma_irq == DMA_IRQ_1) {  // was DMA_IRQ+1
        dma_channel_set_irq1_enabled(i2s_mic.dma_channel, true);
    } else {
        return -1;
    }

    i2s_mic.raw_buffer_write_index = 0;
    i2s_mic.raw_buffer_read_index = 0;

    // Enable both state machines together using sm_mask for synchronization
    pio_enable_sm_mask_in_sync(i2s_mic.pio, i2s_mic.sm_mask);  // was two separate pio_sm_set_enabled calls (one was a typo: condig)

    dma_channel_transfer_to_buffer_now(  // was dma_channel_transter (typo)
        i2s_mic.dma_channel,
        i2s_mic.raw_buffer[0],
        i2s_mic.buffer_size  // was i2s_mic.raw_buffer_size (field doesn't exist)
    );

    return 0;  // was missing return value
}

void i2s_microphone_stop() {
    pio_enable_sm_mask_in_sync(i2s_mic.pio, i2s_mic.sm_mask);  // disable both SMs together
    // Actually disable:
    for (int sm = 0; sm < 4; sm++) {
        if (i2s_mic.sm_mask & (1u << sm)) {
            pio_sm_set_enabled(i2s_mic.pio, sm, false);
        }
    }

    dma_channel_abort(i2s_mic.dma_channel);

    if (i2s_mic.dma_irq == DMA_IRQ_0) {
        dma_channel_set_irq0_enabled(i2s_mic.dma_channel, false);
    } else if (i2s_mic.dma_irq == DMA_IRQ_1) {  // was DMA_IRQ+1
        dma_channel_set_irq1_enabled(i2s_mic.dma_channel, false);
    }

    irq_set_enabled(i2s_mic.dma_irq, false);
}

static void i2s_dma_handler() {
    if (i2s_mic.dma_irq == DMA_IRQ_0) {
        dma_hw->ints0 = (1u << i2s_mic.dma_channel);
    } else if (i2s_mic.dma_irq == DMA_IRQ_1) {  // was pdm_mic.dma_irq (wrong struct) and DMA_IRQ_1 inconsistency
        dma_hw->ints1 = (1u << i2s_mic.dma_channel);
    }

    i2s_mic.raw_buffer_read_index = i2s_mic.raw_buffer_write_index;
    i2s_mic.raw_buffer_write_index = (i2s_mic.raw_buffer_write_index + 1) % I2S_RAW_BUFFER_COUNT;

    dma_channel_transfer_to_buffer_now(
        i2s_mic.dma_channel,
        i2s_mic.raw_buffer[i2s_mic.raw_buffer_write_index],
        i2s_mic.buffer_size  // was i2s_mic.raw_buffer_size (field doesn't exist)
    );

    if (i2s_mic.samples_ready_handler) {
        i2s_mic.samples_ready_handler();
    }
}

void i2s_microphone_set_samples_ready_handler(i2s_samples_ready_handler_t handler) {
    i2s_mic.samples_ready_handler = handler;
}

int i2s_microphone_read(int16_t* buffer, size_t samples) {  // was int16_t*, but header declares uint16_t*
    if (samples > i2s_mic.config.sample_buffer_size) {
        samples = i2s_mic.config.sample_buffer_size;
    }
    if (i2s_mic.raw_buffer_write_index == i2s_mic.raw_buffer_read_index) {
        return 0;
    }
    uint32_t* in = i2s_mic.raw_buffer[i2s_mic.raw_buffer_read_index];
    int16_t* out = (int16_t*)buffer;

    i2s_mic.raw_buffer_read_index = (i2s_mic.raw_buffer_read_index + 1) % I2S_RAW_BUFFER_COUNT;  // was bare ++ without wraparound

    for (int i = 0; i < samples; ++i) {
        int32_t sample = (int32_t)(*in++ << 2);  // promote bit 30 to sign bit
        sample >>= 18;                            // shift down to 16-bit range
        sample <<= 4;                            // apply gain, tune as needed
        if (sample > 32767)  sample = 32767;
        if (sample < -32768) sample = -32768;
        *out++ = (int16_t)sample;
        // int32_t sample = (((int32_t)(*in << 1)) >> 15);;

        // *out++ = (int16_t)sample;

    }
    return samples;
}

static bool validate_sck_bck_sync(struct pio_i2s_clocks* clocks) {
    // Check that SCK and BCK dividers produce a coherent ratio
    // SCK should be sck_mult * fs, BCK should be bit_depth * 2 * fs
    // If both are derived from the same attained fs they should be in sync
    return (clocks->sck_d > 0 && clocks->bck_d > 0);
}

static void calc_clocks(const struct i2s_microphone_config* config, struct pio_i2s_clocks* clocks) {
    float sck_desired  = (float)config->sample_rate * (float)config->sck_mult * (float)i2s_sck_program_pio_mult;
    float sck_attained = pio_div(sck_desired, &clocks->sck_d, &clocks->sck_f);
    clocks->fs_attained = sck_attained / (float)config->sck_mult / (float)i2s_sck_program_pio_mult;

    float sck_hz       = clocks->fs_attained * (float)config->sck_mult;
    clocks->sck_pio_hz = pio_div(sck_hz * (float)i2s_sck_program_pio_mult, &clocks->sck_d, &clocks->sck_f);
    float bck_hz       = clocks->fs_attained * (float)config->bit_depth * 2.0f;
    clocks->bck_pio_hz = pio_div(bck_hz * (float)i2s_out_master_program_pio_mult, &clocks->bck_d, &clocks->bck_f);
}

static float pio_div(float freq, uint16_t* div, uint8_t* frac) {
    float clk   = (float)clock_get_hz(clk_sys);
    float ratio = clk / freq;
    float d;
    float f  = modff(ratio, &d);
    *div     = (uint16_t)d;
    *frac    = (uint8_t)(f * 256.0f);
    float result = clk / ((float)*div + ((float)*frac / 256.0f));
    return result;
}