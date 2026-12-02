#include "offline_recorder.h"

#include <inttypes.h>
#include <stdatomic.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "opus.h"

#include "audio_input.h"
#include "recording_store.h"

static const char *TAG = "offline_recorder";

#define AUDIO_SAMPLE_RATE AUDIO_INPUT_SAMPLE_RATE
#define AUDIO_CHANNELS 1
#define AUDIO_FRAME_MS 60
#define AUDIO_FRAME_SAMPLES ((AUDIO_SAMPLE_RATE * AUDIO_FRAME_MS) / 1000)
#define OPUS_BITRATE 20000
#define OPUS_MAX_PACKET_SIZE 220
#ifndef CONFIG_VOICE_STICK_OPUS_COMPLEXITY
#define CONFIG_VOICE_STICK_OPUS_COMPLEXITY 1
#endif
#define OPUS_COMPLEXITY CONFIG_VOICE_STICK_OPUS_COMPLEXITY

#define TASK_STACK 32768
#define TASK_PRIORITY 5
/* Encode on the second core when there is one; BLE runs on core 0. */
#define TASK_CORE (portNUM_PROCESSORS - 1)
#define TASK_EXIT_WAIT_MS 1500
#define READ_ERROR_DELAY_MS 20

static atomic_bool s_running;
static TaskHandle_t s_task;
static OpusEncoder *s_encoder;
static int64_t s_start_us;

static bool init_opus(void)
{
    int error = OPUS_OK;
    s_encoder = opus_encoder_create(AUDIO_SAMPLE_RATE, AUDIO_CHANNELS,
                                    OPUS_APPLICATION_VOIP, &error);
    if (s_encoder == NULL || error != OPUS_OK) {
        ESP_LOGE(TAG, "create opus encoder error=%d", error);
        return false;
    }
    opus_encoder_ctl(s_encoder, OPUS_SET_VBR(0));
    opus_encoder_ctl(s_encoder, OPUS_SET_BITRATE(OPUS_BITRATE));
    opus_encoder_ctl(s_encoder, OPUS_SET_DTX(0));
    opus_encoder_ctl(s_encoder, OPUS_SET_COMPLEXITY(OPUS_COMPLEXITY));
    opus_encoder_ctl(s_encoder, OPUS_SET_SIGNAL(OPUS_SIGNAL_VOICE));
    return true;
}

static void deinit_opus(void)
{
    if (s_encoder) {
        opus_encoder_destroy(s_encoder);
        s_encoder = NULL;
    }
}

static void recorder_task(void *arg)
{
    (void)arg;
    int16_t mono[AUDIO_FRAME_SAMPLES];
    uint8_t opus_buf[OPUS_MAX_PACKET_SIZE];
    uint32_t appended = 0;
    uint32_t dropped = 0;

    while (atomic_load(&s_running)) {
        esp_err_t err = audio_input_read(mono, AUDIO_FRAME_SAMPLES);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "audio read failed: %s", esp_err_to_name(err));
            vTaskDelay(pdMS_TO_TICKS(READ_ERROR_DELAY_MS));
            continue;
        }
        if (!atomic_load(&s_running)) {
            break;
        }
        const opus_int32 encoded = opus_encode(s_encoder, mono, AUDIO_FRAME_SAMPLES,
                                               opus_buf, sizeof(opus_buf));
        if (encoded < 0) {
            ESP_LOGE(TAG, "opus encode failed: %d", (int)encoded);
            continue;
        }
        if (recording_store_clip_append(opus_buf, (size_t)encoded) == ESP_OK) {
            appended++;
        } else {
            dropped++;
            if (dropped == 1 || (dropped % 20) == 0) {
                ESP_LOGW(TAG, "clip append failed, dropped=%" PRIu32, dropped);
            }
        }
    }

    ESP_LOGI(TAG, "capture task exit: appended=%" PRIu32 " dropped=%" PRIu32,
             appended, dropped);
    s_task = NULL;
    vTaskDelete(NULL);
}

esp_err_t offline_recorder_start(void)
{
    if (atomic_load(&s_running)) {
        return ESP_OK;
    }
    if (s_task != NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = audio_input_open();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "audio input open failed: %s", esp_err_to_name(err));
        return err;
    }
    if (!init_opus()) {
        audio_input_close();
        return ESP_FAIL;
    }
    err = recording_store_clip_begin();
    if (err != ESP_OK) {
        deinit_opus();
        audio_input_close();
        return err;
    }
    s_start_us = esp_timer_get_time();
    atomic_store(&s_running, true);
    const BaseType_t ok = xTaskCreatePinnedToCore(recorder_task, "offline_rec",
                                                  TASK_STACK, NULL, TASK_PRIORITY,
                                                  &s_task, TASK_CORE);
    if (ok != pdPASS) {
        atomic_store(&s_running, false);
        s_task = NULL;
        recording_store_clip_discard();
        deinit_opus();
        audio_input_close();
        return ESP_ERR_NO_MEM;
    }
    /* Start feedback: one click. Note the tone bleeds into the first ~0.5 s
     * of the recording through the microphone (accepted by design). */
    (void)audio_output_play_clicks(1);
    ESP_LOGI(TAG, "offline recording started");
    return ESP_OK;
}

bool offline_recorder_stop(uint32_t *duration_ms, uint32_t *clip_id)
{
    if (duration_ms) {
        *duration_ms = 0;
    }
    if (clip_id) {
        *clip_id = 0;
    }
    if (!atomic_load(&s_running)) {
        return false;
    }
    atomic_store(&s_running, false);
    int waited = 0;
    while (s_task != NULL && waited < TASK_EXIT_WAIT_MS) {
        vTaskDelay(pdMS_TO_TICKS(10));
        waited += 10;
    }
    if (s_task != NULL) {
        ESP_LOGW(TAG, "capture task did not exit in time");
    }
    const uint32_t duration = (uint32_t)((esp_timer_get_time() - s_start_us) / 1000);
    uint32_t stored_id = 0;
    const bool stored = recording_store_clip_end(duration, &stored_id);
    /* End feedback: two clicks, played while the codec is still open. */
    (void)audio_output_play_clicks(2);
    audio_input_close();
    deinit_opus();
    if (duration_ms) {
        *duration_ms = duration;
    }
    if (clip_id) {
        *clip_id = stored_id;
    }
    ESP_LOGI(TAG, "offline recording stopped: duration=%" PRIu32 " stored=%d",
             duration, stored);
    return true;
}

bool offline_recorder_is_running(void)
{
    return atomic_load(&s_running);
}
