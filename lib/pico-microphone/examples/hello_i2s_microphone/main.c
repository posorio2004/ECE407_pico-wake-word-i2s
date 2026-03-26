/*
 * Copyright (c) 2021 Arm Limited and Contributors. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 * 
 * 
 * This examples captures data from an analog microphone using a sample
 * rate of 8 kHz and prints the sample values over the USB serial
 * connection.
 */

#include <stdio.h>

#include "pico/stdlib.h"
#include "pico/i2s_microphone.h"
#include "tusb.h"

// configuration
const struct analog_microphone_config config = {
    .sck_pin = 10
    .din_pin = 7
    .clock_pin_base = 8
    .sck_mult = 256
    .pio_sm = 0,
    .sample_rate = 24000,
    .bit_depth = 32, 
    .sample_buffer_size = I2S_BUFFER_SIZE,

};

// variables
int16_t sample_buffer[256];
volatile int samples_read = 0;

void on_i2s_samples_ready()
{
    // callback from library when all the samples in the library
    // internal sample buffer are ready for reading 
    samples_read = i2s_microphone_read(sample_buffer, 256);
}

int main( void )
{
    // initialize stdio and wait for USB CDC connect
    stdio_init_all();
    while (!tud_cdc_connected()) {
        tight_loop_contents();
    }

    printf("hello i2s microphone\n");

    // initialize the analog microphone
    if (i2s_microphone_init(&config) < 0) {
        printf("i2s microphone initialization failed!\n");
        while (1) { tight_loop_contents(); }
    }

    // set callback that is called when all the samples in the library
    // internal sample buffer are ready for reading
    i2s_microphone_set_samples_ready_handler(on_i2s_samples_ready);
    
    // start capturing data from the analog microphone
    if (i2s_microphone_start() < 0) {
        printf("I2 microphone start failed!\n");
        while (1) { tight_loop_contents();  }
    }

    while (1) {
        // store and clear the samples read from the callback
        int sample_count = samples_read;
        samples_read = 0;
        
        // loop through any new collected samples
        for (int i = 0; i < sample_count; i++) {
            printf("%d\n", sample_buffer[i]);
        }
    }

    return 0;
}
