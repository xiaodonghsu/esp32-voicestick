#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#define RECORDING_CLIP_HEADER_SIZE 32
#define RECORDING_CLIP_SAMPLE_RATE 16000
#define RECORDING_CLIP_CHANNELS 1
#define RECORDING_CLIP_FRAME_MS 60

/*
 * Serialized clip layout (identical in PSRAM and in flash files):
 *   recording_clip_header_t followed by `packet_count` packets, each
 *   stored as { uint16_t little-endian length; uint8_t opus[length]; }.
 */
typedef struct __attribute__((packed)) {
    char magic[4];        /* "VSR1" */
    uint16_t version;     /* 1 */
    uint16_t header_size; /* 32 */
    uint32_t clip_id;     /* monotonically increasing, persisted in NVS */
    uint32_t flags;       /* 0 */
    uint32_t duration_ms;
    uint32_t packet_count;
    uint32_t data_bytes;  /* opus payload bytes, without length prefixes */
    uint16_t sample_rate; /* 16000 */
    uint8_t channels;     /* 1 */
    uint8_t frame_ms;     /* 60 */
} recording_clip_header_t;

typedef struct {
    uint32_t clip_id;
    uint32_t size;        /* total serialized bytes including header */
    uint32_t duration_ms;
    bool in_psram;        /* false: backed by a flash file */
} recording_meta_t;

/* Allocates the PSRAM arena and loads the persistent clip id counter. */
esp_err_t recording_store_init(void);

/* Unified view over PSRAM and flash clips (oldest first). */
size_t recording_store_count(void);
bool recording_store_get(size_t index, recording_meta_t *meta);
bool recording_store_find(uint32_t clip_id, recording_meta_t *meta);
/* Returns bytes read (0 at end of clip) or -1 on error. */
int32_t recording_store_read(uint32_t clip_id, uint32_t offset, uint8_t *buf, uint32_t len);
bool recording_store_delete(uint32_t clip_id);

/* Recording session for a single clip (only one at a time). */
esp_err_t recording_store_clip_begin(void);
esp_err_t recording_store_clip_append(const uint8_t *opus_packet, size_t len);
/* Finalizes the session; discards clips shorter than the configured minimum.
 * Returns true when the clip was kept, writing its id to *clip_id. */
bool recording_store_clip_end(uint32_t duration_ms, uint32_t *clip_id);
/* Aborts the session and discards any captured data. */
void recording_store_clip_discard(void);

/* Persists all PSRAM clips to the "storage" flash partition (FATFS).
 * Returns the number of bytes written. */
size_t recording_store_flush_to_flash(void);

/* Number of clips still residing in PSRAM (not yet persisted to flash). */
size_t recording_store_pending_count(void);
