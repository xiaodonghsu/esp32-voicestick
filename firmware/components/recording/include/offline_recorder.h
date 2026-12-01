#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

/* Starts an offline capture session (mic + Opus -> recording store). */
esp_err_t offline_recorder_start(void);

/* Stops a running session. Returns false when no session was active.
 * On return, *duration_ms holds the session length and *clip_id the stored
 * clip id (0 when the clip was discarded). */
bool offline_recorder_stop(uint32_t *duration_ms, uint32_t *clip_id);

bool offline_recorder_is_running(void);
