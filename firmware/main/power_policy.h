#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Inclusive limits for every runtime-configurable power policy field. */
#define POWER_POLICY_DIM_AFTER_MIN_S 0
#define POWER_POLICY_DIM_AFTER_MAX_S 600
#define POWER_POLICY_SLEEP_AFTER_MIN_S 30
#define POWER_POLICY_SLEEP_AFTER_MAX_S 86400
#define POWER_POLICY_DISCONNECTED_SLEEP_AFTER_MIN_S 30
#define POWER_POLICY_DISCONNECTED_SLEEP_AFTER_MAX_S 86400
#define POWER_POLICY_ACTIVE_BRIGHTNESS_MIN 1
#define POWER_POLICY_ACTIVE_BRIGHTNESS_MAX 255
#define POWER_POLICY_DIM_BRIGHTNESS_MIN 0
#define POWER_POLICY_DIM_BRIGHTNESS_MAX 255
#define POWER_POLICY_RECORDING_FLUSH_AFTER_MIN_S 0
#define POWER_POLICY_RECORDING_FLUSH_AFTER_MAX_S 600

typedef struct {
    uint32_t dim_after_s;               /* seconds idle before dimming; 0 = never dim */
    uint32_t sleep_after_s;             /* seconds idle on battery before deep sleep */
    uint32_t disconnected_sleep_after_s; /* same while no host is connected */
    uint32_t active_brightness;         /* backlight duty while active, 1..255 */
    uint32_t dim_brightness;            /* backlight duty while dimmed; 0 = screen off */
    uint32_t recording_flush_after_s;   /* seconds idle after offline recording before
                                         * pending clips are flushed to flash; 0 = flush
                                         * immediately when recording ends */
} power_policy_t;

/* Compile-time defaults (Kconfig values where they exist). */
void power_policy_get_defaults(power_policy_t *out);

/* Fills *out from the "voice_power" NVS namespace, falling back to defaults
 * when the namespace or individual keys are missing or invalid. */
void power_policy_load(power_policy_t *out);

/* True when every field is inside its inclusive limits. */
bool power_policy_is_valid(const power_policy_t *policy);

/* Validates, persists changed keys to NVS and commits. Returns false when
 * the policy is invalid or the flash write fails. */
bool power_policy_store(const power_policy_t *policy);

#ifdef __cplusplus
}
#endif
