#include "audio_input.h"

#include "driver/i2s_std.h"
#include "esp_check.h"
#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"
#include "esp_log.h"

#include "es8311_input_board.h"

static const char *TAG = "audio_input";

/* Click feedback tone played on the board speaker (when wired). */
#define CLICK_TONE_HZ 1000
#define CLICK_DURATION_MS 500
#define CLICK_CHUNK_SAMPLES 320
#define CLICK_GAP_MS 150
#define CLICK_AMPLITUDE 1600
#define CLICK_FADE_SAMPLES (AUDIO_INPUT_SAMPLE_RATE / 100)

static i2s_chan_handle_t s_rx_handle;
static i2s_chan_handle_t s_tx_handle;
static esp_codec_dev_handle_t s_codec;
static esp_codec_dev_handle_t s_codec_out;
static const audio_codec_ctrl_if_t *s_ctrl_if;
static const audio_codec_data_if_t *s_data_if;
static const audio_codec_gpio_if_t *s_gpio_if;
static const audio_codec_if_t *s_codec_if;
static bool s_has_speaker;

static esp_err_t init_i2s(const es8311_input_board_t *config)
{
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(config->i2s_port, I2S_ROLE_MASTER);
    chan_cfg.auto_clear = true;
    ESP_RETURN_ON_ERROR(i2s_new_channel(&chan_cfg,
                                        s_has_speaker ? &s_tx_handle : NULL,
                                        &s_rx_handle),
                        TAG, "create i2s channel");

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_INPUT_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                        I2S_SLOT_MODE_MONO),
        .gpio_cfg = config->pins,
    };
    std_cfg.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;

    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(s_rx_handle, &std_cfg),
                        TAG, "init i2s rx");
    ESP_RETURN_ON_ERROR(i2s_channel_enable(s_rx_handle), TAG, "enable i2s rx");
    if (s_tx_handle) {
        ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(s_tx_handle, &std_cfg),
                            TAG, "init i2s tx");
        ESP_RETURN_ON_ERROR(i2s_channel_enable(s_tx_handle), TAG, "enable i2s tx");
    }
    return ESP_OK;
}

static esp_err_t open_codec_dev(esp_codec_dev_handle_t dev)
{
    esp_codec_dev_sample_info_t sample_cfg = {
        .bits_per_sample = I2S_DATA_BIT_WIDTH_16BIT,
        .channel = 1,
        .channel_mask = I2S_STD_SLOT_LEFT,
        .sample_rate = AUDIO_INPUT_SAMPLE_RATE,
        .mclk_multiple = 0,
    };
    return esp_codec_dev_open(dev, &sample_cfg) == ESP_CODEC_DEV_OK ? ESP_OK : ESP_FAIL;
}

static esp_err_t init_codec(const es8311_input_board_t *config)
{
    ESP_RETURN_ON_FALSE(config->bus != NULL, ESP_ERR_INVALID_STATE, TAG, "i2c bus unavailable");

    audio_codec_i2c_cfg_t i2c_cfg = {
        .port = config->i2c_port,
        .addr = ES8311_CODEC_DEFAULT_ADDR,
        .bus_handle = config->bus,
    };
    s_ctrl_if = audio_codec_new_i2c_ctrl(&i2c_cfg);
    ESP_RETURN_ON_FALSE(s_ctrl_if != NULL, ESP_ERR_NO_MEM, TAG, "create codec i2c ctrl");

    audio_codec_i2s_cfg_t i2s_cfg = {
        .port = config->i2s_port,
        .rx_handle = s_rx_handle,
        .tx_handle = s_tx_handle,
    };
    s_data_if = audio_codec_new_i2s_data(&i2s_cfg);
    ESP_RETURN_ON_FALSE(s_data_if != NULL, ESP_ERR_NO_MEM, TAG, "create codec i2s data");

    s_gpio_if = audio_codec_new_gpio();
    ESP_RETURN_ON_FALSE(s_gpio_if != NULL, ESP_ERR_NO_MEM, TAG, "create codec gpio");

    es8311_codec_cfg_t es8311_cfg = {
        .ctrl_if = s_ctrl_if,
        .gpio_if = s_gpio_if,
        .codec_mode = s_has_speaker ? ESP_CODEC_DEV_WORK_MODE_BOTH
                                    : ESP_CODEC_DEV_WORK_MODE_ADC,
        .pa_pin = -1,
        .pa_reverted = false,
        .master_mode = false,
        .use_mclk = true,
        .digital_mic = false,
        .invert_mclk = false,
        .invert_sclk = false,
        .hw_gain = {
            .pa_voltage = 5.0,
            .codec_dac_voltage = 3.3,
        },
    };
    s_codec_if = es8311_codec_new(&es8311_cfg);
    ESP_RETURN_ON_FALSE(s_codec_if != NULL, ESP_ERR_NO_MEM, TAG, "create es8311");

    esp_codec_dev_cfg_t dev_cfg = {
        .dev_type = ESP_CODEC_DEV_TYPE_IN,
        .codec_if = s_codec_if,
        .data_if = s_data_if,
    };
    s_codec = esp_codec_dev_new(&dev_cfg);
    ESP_RETURN_ON_FALSE(s_codec != NULL, ESP_ERR_NO_MEM, TAG, "create codec dev");
    ESP_RETURN_ON_ERROR(open_codec_dev(s_codec), TAG, "open codec");
    ESP_RETURN_ON_FALSE(esp_codec_dev_set_in_gain(s_codec, config->gain_db) == ESP_CODEC_DEV_OK,
                        ESP_FAIL, TAG, "set mic gain");

    if (s_has_speaker) {
        esp_codec_dev_cfg_t out_dev_cfg = {
            .dev_type = ESP_CODEC_DEV_TYPE_OUT,
            .codec_if = s_codec_if,
            .data_if = s_data_if,
        };
        s_codec_out = esp_codec_dev_new(&out_dev_cfg);
        ESP_RETURN_ON_FALSE(s_codec_out != NULL, ESP_ERR_NO_MEM, TAG, "create codec out dev");
        ESP_RETURN_ON_ERROR(open_codec_dev(s_codec_out), TAG, "open codec out");
        ESP_RETURN_ON_FALSE(esp_codec_dev_set_out_vol(s_codec_out, 70) == ESP_CODEC_DEV_OK,
                            ESP_FAIL, TAG, "set speaker volume");
    }
    return ESP_OK;
}

static void deinit_codec(void)
{
    if (s_codec_out) {
        esp_codec_dev_close(s_codec_out);
        esp_codec_dev_delete(s_codec_out);
        s_codec_out = NULL;
    }
    if (s_codec) {
        esp_codec_dev_close(s_codec);
        esp_codec_dev_delete(s_codec);
        s_codec = NULL;
    }
    if (s_codec_if) {
        audio_codec_delete_codec_if(s_codec_if);
        s_codec_if = NULL;
    }
    if (s_data_if) {
        audio_codec_delete_data_if(s_data_if);
        s_data_if = NULL;
    }
    if (s_gpio_if) {
        audio_codec_delete_gpio_if(s_gpio_if);
        s_gpio_if = NULL;
    }
    if (s_ctrl_if) {
        audio_codec_delete_ctrl_if(s_ctrl_if);
        s_ctrl_if = NULL;
    }
}

static void deinit_i2s(void)
{
    if (s_tx_handle) {
        i2s_chan_info_t info;
        if (i2s_channel_get_info(s_tx_handle, &info) == ESP_OK && info.is_enabled) {
            i2s_channel_disable(s_tx_handle);
        }
        i2s_del_channel(s_tx_handle);
        s_tx_handle = NULL;
    }
    if (s_rx_handle) {
        i2s_chan_info_t info;
        if (i2s_channel_get_info(s_rx_handle, &info) == ESP_OK && info.is_enabled) {
            i2s_channel_disable(s_rx_handle);
        }
        i2s_del_channel(s_rx_handle);
        s_rx_handle = NULL;
    }
}

esp_err_t audio_input_open(void)
{
    const es8311_input_board_t config = board_es8311_input_config();
    s_has_speaker = config.has_speaker && config.pins.dout >= 0;
    esp_err_t err = init_i2s(&config);
    if (err == ESP_OK) {
        err = init_codec(&config);
    }
    if (err != ESP_OK) {
        deinit_codec();
        deinit_i2s();
        ESP_LOGE(TAG, "open microphone: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t audio_input_read(int16_t *samples, size_t count)
{
    return esp_codec_dev_read(s_codec, samples, count * sizeof(samples[0])) == ESP_CODEC_DEV_OK
               ? ESP_OK : ESP_FAIL;
}

void audio_input_close(void)
{
    deinit_codec();
    deinit_i2s();
}

/* Writes up to CLICK_CHUNK_SAMPLES of the click tone starting at sample
 * `start` into `chunk`; returns the number of samples written. */
static size_t fill_click_chunk(int16_t *chunk, size_t start, size_t total_samples)
{
    const size_t half_period = AUDIO_INPUT_SAMPLE_RATE / (2 * CLICK_TONE_HZ);
    size_t written = 0;
    while (written < CLICK_CHUNK_SAMPLES && start + written < total_samples) {
        const size_t idx = start + written;
        int32_t sample = ((idx / half_period) & 1) ? CLICK_AMPLITUDE : -CLICK_AMPLITUDE;
        int32_t envelope = 256;
        if (idx < CLICK_FADE_SAMPLES) {
            envelope = (int32_t)(idx * 256 / CLICK_FADE_SAMPLES);
        } else if (idx + CLICK_FADE_SAMPLES > total_samples) {
            envelope = (int32_t)((total_samples - idx) * 256 / CLICK_FADE_SAMPLES);
        }
        chunk[written++] = (int16_t)((sample * envelope) / 256);
    }
    return written;
}

static esp_err_t write_silence(size_t samples)
{
    int16_t chunk[CLICK_CHUNK_SAMPLES] = {0};
    while (samples > 0) {
        const size_t len = samples < CLICK_CHUNK_SAMPLES ? samples : CLICK_CHUNK_SAMPLES;
        if (esp_codec_dev_write(s_codec_out, chunk, (int)(len * sizeof(chunk[0]))) != 0) {
            return ESP_FAIL;
        }
        samples -= len;
    }
    return ESP_OK;
}

esp_err_t audio_output_play_clicks(uint8_t count)
{
    if (count == 0) {
        return ESP_OK;
    }
    if (s_codec_out == NULL) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    const size_t total_samples =
        (size_t)AUDIO_INPUT_SAMPLE_RATE * CLICK_DURATION_MS / 1000;
    for (uint8_t i = 0; i < count; ++i) {
        size_t start = 0;
        while (start < total_samples) {
            int16_t chunk[CLICK_CHUNK_SAMPLES];
            const size_t len = fill_click_chunk(chunk, start, total_samples);
            if (esp_codec_dev_write(s_codec_out, chunk, (int)(len * sizeof(chunk[0]))) != 0) {
                ESP_LOGW(TAG, "click write failed");
                return ESP_FAIL;
            }
            start += len;
        }
        if (i + 1 < count &&
            write_silence((size_t)AUDIO_INPUT_SAMPLE_RATE * CLICK_GAP_MS / 1000) != ESP_OK) {
            ESP_LOGW(TAG, "click gap write failed");
            return ESP_FAIL;
        }
    }
    return ESP_OK;
}
