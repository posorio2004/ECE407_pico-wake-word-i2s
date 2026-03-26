#include "audio_provider.h"
#include "micro_features/micro_model_settings.h"

#include <stdio.h>

extern "C" {
#include "pico/i2s_microphone.h"
}

#include "pico/stdlib.h"


#define I2S_BUFFER_SIZE 256

namespace {

bool g_is_audio_initialized = false;
// An internal buffer able to fit 16x our sample size
constexpr int kAudioCaptureBufferSize = I2S_BUFFER_SIZE * 16;
int16_t g_audio_capture_buffer[kAudioCaptureBufferSize];
// A buffer that holds our output
int16_t g_audio_output_buffer[kMaxAudioSampleSize];
// Mark as volatile so we can check in a while loop to see if
// any samples have arrived yet.
volatile int32_t g_latest_audio_timestamp = 0;

// struct i2s_microphone_config {
//     uint sample_buffer_size;
//     uint sample_rate;
//     uint8_t sm_sck;
//     uint8_t sm_mask;
//     uint8_t sm_din;


//     //Old Stuff
//     uint32_t sck_mult;


//     uint8_t  bit_depth;
//     uint8_t  sck_pin;
//     uint8_t  din_pin;
//     uint8_t  clock_pin_base;
// };

const struct i2s_microphone_config config = {
    .sample_buffer_size = I2S_BUFFER_SIZE,
    .sample_rate = 16000,
    .sck_mult = 256,
    .bit_depth = 32, 
    .din_pin = 7,
    .clock_base_pin = 8,  //N = BCLK, N+1 = LRCLK 
};
} // namespace

void CaptureSamples() {
  // This is how many samples are read in
  const int number_of_samples = I2S_BUFFER_SIZE;
  // Calculate what timestamp the last audio sample represents
  const int32_t time_in_ms =
      g_latest_audio_timestamp +
      (number_of_samples / (kAudioSampleFrequency / 1000));
  // Determine the index, in the history of all samples, of the last sample
  const int32_t start_sample_offset =
      g_latest_audio_timestamp * (kAudioSampleFrequency / 1000);
  // Determine the index of this sample in our ring buffer
  const int capture_index = start_sample_offset % kAudioCaptureBufferSize;
  // Read the data to the correct place in our buffer
  // PDM.read(g_audio_capture_buffer + capture_index, DEFAULT_PDM_BUFFER_SIZE);
  i2s_microphone_read(g_audio_capture_buffer + capture_index, I2S_BUFFER_SIZE);
  g_latest_audio_timestamp = time_in_ms;

  int16_t min = 32767, max = -32768;
  for (int i = 0; i < I2S_BUFFER_SIZE; i++) {
      int16_t s = g_audio_capture_buffer[(capture_index + i) % kAudioCaptureBufferSize];
      if (s < min) min = s;
      if (s > max) max = s;
  }
}

TfLiteStatus InitAudioRecording(tflite::ErrorReporter* error_reporter) {
  // initialize the analog microphone
  if (i2s_microphone_init(&config) < 0) {
    TF_LITE_REPORT_ERROR(error_reporter,
      "i2s microphone initialization failed!");
    while (1) { tight_loop_contents(); }
  }

  // set callback that is called when all the samples in the library
  // internal sample buffer are ready for reading
  i2s_microphone_set_samples_ready_handler(CaptureSamples);

  // start capturing data from the analog microphone
  if (i2s_microphone_start() < 0) {
    TF_LITE_REPORT_ERROR(error_reporter, "I2S microphone start failed");
    while (1) { tight_loop_contents();  }
  }

  // Block until we have our first audio sample
  while (!g_latest_audio_timestamp) {
  }

  return kTfLiteOk;
}

TfLiteStatus GetAudioSamples(tflite::ErrorReporter* error_reporter,
                             int start_ms, int duration_ms,
                             int* audio_samples_size, int16_t** audio_samples) {
  // Set everything up to start receiving audio
  if (!g_is_audio_initialized) {
    TfLiteStatus init_status = InitAudioRecording(error_reporter);
    if (init_status != kTfLiteOk) {
      return init_status;
    }
    g_is_audio_initialized = true;
  }
  // This next part should only be called when the main thread notices that the
  // latest audio sample data timestamp has changed, so that there's new data
  // in the capture ring buffer. The ring buffer will eventually wrap around and
  // overwrite the data, but the assumption is that the main thread is checking
  // often enough and the buffer is large enough that this call will be made
  // before that happens.

  // Determine the index, in the history of all samples, of the first
  // sample we want
  const int start_offset = start_ms * (kAudioSampleFrequency / 1000);
  // Determine how many samples we want in total
  const int duration_sample_count =
      duration_ms * (kAudioSampleFrequency / 1000);
  for (int i = 0; i < duration_sample_count; ++i) {
    // For each sample, transform its index in the history of all samples into
    // its index in g_audio_capture_buffer
    const int capture_index = (start_offset + i) % kAudioCaptureBufferSize;
    // Write the sample to the output buffer
    g_audio_output_buffer[i] = g_audio_capture_buffer[capture_index];
  }

  // Set pointers to provide access to the audio
  *audio_samples_size = kMaxAudioSampleSize;
  *audio_samples = g_audio_output_buffer;

  return kTfLiteOk;
}

int32_t LatestAudioTimestamp() { return g_latest_audio_timestamp; }
