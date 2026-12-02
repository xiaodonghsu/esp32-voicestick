#include "power_policy.h"

#include <string.h>

#include "esp_log.h"
#include "nvs.h"
#include "sdkconfig.h"

#define NVS_NAMESPACE "voice_power"
#define KEY_DIM_S "dim_s"
#define KEY_SLEEP_S "sleep_s"
#define KEY_DISC_S "disc_s"
#define KEY_BR_A "br_a"
#define KEY_BR_D "br_d"
#define KEY_FLUSH_S "flush_s"

#define DEFAULT_DIM_AFTER_S 30
#define DEFAULT_ACTIVE_BRIGHTNESS 128
#define DEFAULT_DIM_BRIGHTNESS 32

static const char *TAG = "power_policy";

void power_policy_get_defaults(power_policy_t *out)
{
    out->dim_after_s = DEFAULT_DIM_AFTER_S;
    out->sleep_after_s = CONFIG_VOICE_STICK_DEEP_SLEEP_TIMEOUT_S;
    out->disconnected_sleep_after_s = CONFIG_VOICE_STICK_DISCONNECTED_SLEEP_TIMEOUT_S;
    out->active_brightness = DEFAULT_ACTIVE_BRIGHTNESS;
    out->dim_brightness = DEFAULT_DIM_BRIGHTNESS;
    out->recording_flush_after_s = DEFAULT_DIM_AFTER_S;
}

bool power_policy_is_valid(const power_policy_t *policy)
{
    return policy != NULL &&
           policy->dim_after_s <= POWER_POLICY_DIM_AFTER_MAX_S &&
           policy->sleep_after_s >= POWER_POLICY_SLEEP_AFTER_MIN_S &&
           policy->sleep_after_s <= POWER_POLICY_SLEEP_AFTER_MAX_S &&
           policy->disconnected_sleep_after_s >= POWER_POLICY_DISCONNECTED_SLEEP_AFTER_MIN_S &&
           policy->disconnected_sleep_after_s <= POWER_POLICY_DISCONNECTED_SLEEP_AFTER_MAX_S &&
           policy->active_brightness >= POWER_POLICY_ACTIVE_BRIGHTNESS_MIN &&
           policy->active_brightness <= POWER_POLICY_ACTIVE_BRIGHTNESS_MAX &&
           policy->dim_brightness <= POWER_POLICY_DIM_BRIGHTNESS_MAX &&
           policy->recording_flush_after_s <= POWER_POLICY_RECORDING_FLUSH_AFTER_MAX_S;
}

void power_policy_load(power_policy_t *out)
{
    power_policy_get_defaults(out);
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return;
    }
    uint32_t value = 0;
    if (nvs_get_u32(handle, KEY_DIM_S, &value) == ESP_OK) {
        out->dim_after_s = value;
    }
    if (nvs_get_u32(handle, KEY_SLEEP_S, &value) == ESP_OK) {
        out->sleep_after_s = value;
    }
    if (nvs_get_u32(handle, KEY_DISC_S, &value) == ESP_OK) {
        out->disconnected_sleep_after_s = value;
    }
    if (nvs_get_u32(handle, KEY_BR_A, &value) == ESP_OK) {
        out->active_brightness = value;
    }
    if (nvs_get_u32(handle, KEY_BR_D, &value) == ESP_OK) {
        out->dim_brightness = value;
    }
    if (nvs_get_u32(handle, KEY_FLUSH_S, &value) == ESP_OK) {
        out->recording_flush_after_s = value;
    }
    nvs_close(handle);
    if (!power_policy_is_valid(out)) {
        ESP_LOGW(TAG, "stored power policy invalid, using defaults");
        power_policy_get_defaults(out);
    }
}

static bool store_u32_if_changed(nvs_handle_t handle, const char *key, uint32_t value)
{
    uint32_t existing = 0;
    if (nvs_get_u32(handle, key, &existing) == ESP_OK && existing == value) {
        return true;
    }
    return nvs_set_u32(handle, key, value) == ESP_OK;
}

bool power_policy_store(const power_policy_t *policy)
{
    if (!power_policy_is_valid(policy)) {
        return false;
    }
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs open failed: %s", esp_err_to_name(err));
        return false;
    }
    bool ok = store_u32_if_changed(handle, KEY_DIM_S, policy->dim_after_s);
    ok = store_u32_if_changed(handle, KEY_SLEEP_S, policy->sleep_after_s) && ok;
    ok = store_u32_if_changed(handle, KEY_DISC_S, policy->disconnected_sleep_after_s) && ok;
    ok = store_u32_if_changed(handle, KEY_BR_A, policy->active_brightness) && ok;
    ok = store_u32_if_changed(handle, KEY_BR_D, policy->dim_brightness) && ok;
    ok = store_u32_if_changed(handle, KEY_FLUSH_S, policy->recording_flush_after_s) && ok;
    err = nvs_commit(handle);
    nvs_close(handle);
    if (err != ESP_OK || !ok) {
        ESP_LOGE(TAG, "nvs commit failed: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}
