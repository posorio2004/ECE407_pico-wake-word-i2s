#ifndef _PICO_ANALOG_MICROPHONE_H_
#define _PICO_ANALOG_MICROPHONE_H_

#include "pico/types.h"


typedef void (*i2s_samples_ready_handler_t)(void);



struct i2s_microphone_config {
    uint sample_buffer_size;
    uint sample_rate;
    //Old Stuff
    uint32_t sck_mult;

    uint8_t  bit_depth;
    uint8_t  din_pin;
    uint8_t  clock_base_pin; //N = BCLK, N+1 = LRCLK 
};


int i2s_microphone_init(const struct i2s_microphone_config * config);
void i2s_microphone_deinit();

int i2s_microphone_start();
void i2s_microphone_stop();

void i2s_microphone_set_samples_ready_handler(i2s_samples_ready_handler_t handler);

int i2s_microphone_read(int16_t * buffer, size_t samples);


#endif