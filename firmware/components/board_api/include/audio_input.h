#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

/* Board microphone, opened for each recording session. */
#define AUDIO_INPUT_SAMPLE_RATE 16000

esp_err_t audio_input_open(void);
/* Blocks until `count` mono PCM16 samples have been read. */
esp_err_t audio_input_read(int16_t *samples, size_t count);
void audio_input_close(void);

/* Plays `count` short click tones on the board speaker while the audio input
 * session is open (recording feedback). Returns ESP_ERR_NOT_SUPPORTED when
 * the board has no speaker wired to the codec DAC. */
esp_err_t audio_output_play_clicks(uint8_t count);
