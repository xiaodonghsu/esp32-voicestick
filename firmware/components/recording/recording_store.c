#include "recording_store.h"

#include <dirent.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs.h"
#include "wear_levelling.h"

static const char *TAG = "recording_store";

#define ARENA_BYTES ((size_t)CONFIG_VOICE_STICK_RECORDING_PSRAM_BYTES)
#define FLASH_MOUNT_POINT "/vsdata"
#define FLASH_PARTITION_LABEL "storage"
#define NVS_NAMESPACE "vs_rec"
#define NVS_KEY_NEXT_ID "next_id"
#define CLIP_MAGIC "VSR1"

typedef struct clip_entry {
    struct clip_entry *next;
    uint32_t clip_id;
    uint32_t duration_ms;
    uint32_t packet_count;
    uint32_t data_bytes;
    uint32_t total_size; /* header + body, serialized size */
    bool in_psram;
    size_t arena_offset;
} clip_entry_t;

static SemaphoreHandle_t s_lock;
static bool s_initialized;
static uint8_t *s_arena;
static size_t s_arena_size;
static size_t s_arena_tail;
static clip_entry_t *s_clips_head;
static clip_entry_t *s_clips_tail;
static clip_entry_t *s_session_entry;
static uint32_t s_next_clip_id = 1;

static bool s_flash_mounted;
static wl_handle_t s_wl_handle = WL_INVALID_HANDLE;

/* One-entry read cache to avoid an fopen per uploaded chunk. */
static uint32_t s_read_cache_id;
static FILE *s_read_cache_file;

_Static_assert(sizeof(recording_clip_header_t) == RECORDING_CLIP_HEADER_SIZE,
               "clip header must be 32 bytes");

static void take_lock(void)
{
    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
    }
}

static void give_lock(void)
{
    if (s_lock) {
        xSemaphoreGive(s_lock);
    }
}

static void insert_tail(clip_entry_t *entry)
{
    entry->next = NULL;
    if (s_clips_tail) {
        s_clips_tail->next = entry;
    } else {
        s_clips_head = entry;
    }
    s_clips_tail = entry;
}

static void remove_entry(clip_entry_t *entry)
{
    clip_entry_t **pp = &s_clips_head;
    while (*pp != NULL && *pp != entry) {
        pp = &(*pp)->next;
    }
    if (*pp == NULL) {
        return;
    }
    *pp = entry->next;
    if (s_clips_tail == entry) {
        s_clips_tail = NULL;
        for (clip_entry_t *e = s_clips_head; e != NULL; e = e->next) {
            s_clips_tail = e;
        }
    }
    entry->next = NULL;
    free(entry);
}

static clip_entry_t *find_entry(uint32_t clip_id)
{
    for (clip_entry_t *e = s_clips_head; e != NULL; e = e->next) {
        if (e->clip_id == clip_id) {
            return e;
        }
    }
    return NULL;
}

/* Moves all PSRAM clips to the arena head, reclaiming space of removed,
 * flushed, or flash-backed entries. */
static void compact_arena(void)
{
    size_t new_tail = 0;
    for (clip_entry_t *e = s_clips_head; e != NULL; e = e->next) {
        if (!e->in_psram) {
            continue;
        }
        if (e->arena_offset != new_tail) {
            memmove(s_arena + new_tail, s_arena + e->arena_offset, e->total_size);
            e->arena_offset = new_tail;
        }
        new_tail += e->total_size;
    }
    s_arena_tail = new_tail;
}

static bool ensure_arena_space(size_t needed)
{
    if (s_arena_tail + needed <= s_arena_size) {
        return true;
    }
    compact_arena();
    while (s_arena_tail + needed > s_arena_size) {
        /* Evict the oldest PSRAM clip; never the clip being recorded. */
        clip_entry_t **pp = &s_clips_head;
        while (*pp != NULL && (!(*pp)->in_psram || *pp == s_session_entry)) {
            pp = &(*pp)->next;
        }
        if (*pp == NULL) {
            return false;
        }
        clip_entry_t *victim = *pp;
        *pp = victim->next;
        if (s_clips_tail == victim) {
            s_clips_tail = NULL;
            for (clip_entry_t *e = s_clips_head; e != NULL; e = e->next) {
                s_clips_tail = e;
            }
        }
        ESP_LOGW(TAG, "clip %" PRIu32 " evicted (psram buffer full)",
                 victim->clip_id);
        free(victim);
        compact_arena();
    }
    return true;
}

static void close_read_cache(void)
{
    if (s_read_cache_file) {
        fclose(s_read_cache_file);
        s_read_cache_file = NULL;
    }
    s_read_cache_id = 0;
}

static void clip_path(uint32_t clip_id, char *buf, size_t buflen)
{
    snprintf(buf, buflen, "%s/%08" PRIu32 ".bin", FLASH_MOUNT_POINT, clip_id);
}

static bool clip_header_valid(const recording_clip_header_t *hdr)
{
    return memcmp(hdr->magic, CLIP_MAGIC, sizeof(hdr->magic)) == 0 &&
           hdr->version == 1 &&
           hdr->header_size == RECORDING_CLIP_HEADER_SIZE;
}

static bool parse_clip_filename(const char *name, uint32_t *clip_id)
{
    const size_t len = strlen(name);
    if (len != 12 || strcmp(name + 8, ".bin") != 0) {
        return false;
    }
    uint32_t value = 0;
    for (int i = 0; i < 8; ++i) {
        if (name[i] < '0' || name[i] > '9') {
            return false;
        }
        value = value * 10u + (uint32_t)(name[i] - '0');
    }
    if (value == 0) {
        return false;
    }
    *clip_id = value;
    return true;
}

/* Flash ids are always older (smaller) than ids recorded this boot, so
 * scanned entries are inserted in id order ahead of any PSRAM entries. */
static void insert_flash_entry(uint32_t clip_id, uint32_t duration_ms,
                               uint32_t packet_count, uint32_t total_size)
{
    if (find_entry(clip_id) != NULL) {
        return;
    }
    clip_entry_t *entry = calloc(1, sizeof(*entry));
    if (!entry) {
        ESP_LOGE(TAG, "clip entry alloc failed");
        return;
    }
    entry->clip_id = clip_id;
    entry->duration_ms = duration_ms;
    entry->packet_count = packet_count;
    entry->total_size = total_size;
    entry->in_psram = false;
    entry->arena_offset = 0;

    clip_entry_t **pp = &s_clips_head;
    while (*pp != NULL && !(*pp)->in_psram && (*pp)->clip_id < entry->clip_id) {
        pp = &(*pp)->next;
    }
    entry->next = *pp;
    *pp = entry;
    if (s_clips_tail == NULL || entry->next == NULL) {
        for (clip_entry_t *e = entry; e != NULL; e = e->next) {
            s_clips_tail = e;
        }
    }
}

static void scan_flash_clips(void)
{
    DIR *dir = opendir(FLASH_MOUNT_POINT);
    if (!dir) {
        ESP_LOGW(TAG, "open %s failed", FLASH_MOUNT_POINT);
        return;
    }
    struct dirent *ent;
    while ((ent = readdir(dir)) != NULL) {
        uint32_t clip_id = 0;
        if (!parse_clip_filename(ent->d_name, &clip_id)) {
            continue;
        }
        char path[40];
        clip_path(clip_id, path, sizeof(path));
        FILE *f = fopen(path, "rb");
        if (!f) {
            continue;
        }
        recording_clip_header_t hdr;
        if (fread(&hdr, sizeof(hdr), 1, f) == 1 && clip_header_valid(&hdr)) {
            struct stat st;
            if (fstat(fileno(f), &st) == 0 &&
                (uint32_t)st.st_size >= RECORDING_CLIP_HEADER_SIZE) {
                insert_flash_entry(clip_id, hdr.duration_ms, hdr.packet_count,
                                   (uint32_t)st.st_size);
            }
        } else {
            ESP_LOGW(TAG, "skip invalid clip file %s", path);
        }
        fclose(f);
    }
    closedir(dir);
}

static esp_err_t ensure_flash_mounted(void)
{
    if (s_flash_mounted) {
        return ESP_OK;
    }
    const esp_vfs_fat_mount_config_t mount_config = {
        .format_if_mount_failed = true,
        .max_files = 4,
        .allocation_unit_size = 0,
    };
    esp_err_t err = esp_vfs_fat_spiflash_mount_rw_wl(FLASH_MOUNT_POINT,
                                                     FLASH_PARTITION_LABEL,
                                                     &mount_config, &s_wl_handle);
    if (err == ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "storage partition already mounted");
    } else if (err != ESP_OK) {
        ESP_LOGE(TAG, "mount storage failed: %s", esp_err_to_name(err));
        return err;
    }
    s_flash_mounted = true;
    scan_flash_clips();
    return ESP_OK;
}

static uint32_t take_next_clip_id(void)
{
    const uint32_t id = s_next_clip_id++;
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle) == ESP_OK) {
        (void)nvs_set_u32(handle, NVS_KEY_NEXT_ID, s_next_clip_id);
        (void)nvs_commit(handle);
        nvs_close(handle);
    } else {
        ESP_LOGW(TAG, "nvs open failed; clip id not persisted");
    }
    return id;
}

static esp_err_t load_next_clip_id(void)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    uint32_t next = 1;
    err = nvs_get_u32(handle, NVS_KEY_NEXT_ID, &next);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        next = 1;
        err = ESP_OK;
    }
    if (err == ESP_OK) {
        s_next_clip_id = next > 0 ? next : 1;
    }
    nvs_close(handle);
    return err;
}

esp_err_t recording_store_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }
    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) {
        return ESP_ERR_NO_MEM;
    }
    esp_err_t err = load_next_clip_id();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "load clip id failed: %s", esp_err_to_name(err));
        vSemaphoreDelete(s_lock);
        s_lock = NULL;
        return err;
    }
    s_arena = heap_caps_malloc(ARENA_BYTES, MALLOC_CAP_SPIRAM);
    if (!s_arena) {
        ESP_LOGE(TAG, "psram arena alloc failed (%u bytes)", (unsigned)ARENA_BYTES);
        vSemaphoreDelete(s_lock);
        s_lock = NULL;
        return ESP_ERR_NO_MEM;
    }
    s_arena_size = ARENA_BYTES;
    s_arena_tail = 0;
    s_initialized = true;
    ESP_LOGI(TAG, "recording store ready (%u byte psram arena)", (unsigned)ARENA_BYTES);
    return ESP_OK;
}

size_t recording_store_count(void)
{
    if (!s_initialized) {
        return 0;
    }
    take_lock();
    (void)ensure_flash_mounted();
    size_t count = 0;
    for (clip_entry_t *e = s_clips_head; e != NULL; e = e->next) {
        if (e->clip_id != 0) {
            count++;
        }
    }
    give_lock();
    return count;
}

size_t recording_store_pending_count(void)
{
    if (!s_initialized) {
        return 0;
    }
    take_lock();
    size_t count = 0;
    for (clip_entry_t *e = s_clips_head; e != NULL; e = e->next) {
        if (e->in_psram && e->clip_id != 0) {
            count++;
        }
    }
    give_lock();
    return count;
}

static bool get_meta_locked(const clip_entry_t *entry, recording_meta_t *meta)
{
    if (!entry) {
        return false;
    }
    meta->clip_id = entry->clip_id;
    meta->size = entry->total_size;
    meta->duration_ms = entry->duration_ms;
    meta->in_psram = entry->in_psram;
    return true;
}

bool recording_store_get(size_t index, recording_meta_t *meta)
{
    if (!s_initialized || !meta) {
        return false;
    }
    take_lock();
    size_t i = 0;
    bool found = false;
    for (clip_entry_t *e = s_clips_head; e != NULL; e = e->next) {
        if (e->clip_id == 0) {
            continue;
        }
        if (i == index) {
            found = get_meta_locked(e, meta);
            break;
        }
        i++;
    }
    give_lock();
    return found;
}

bool recording_store_find(uint32_t clip_id, recording_meta_t *meta)
{
    if (!s_initialized || !meta) {
        return false;
    }
    take_lock();
    const bool found = get_meta_locked(find_entry(clip_id), meta);
    give_lock();
    return found;
}

int32_t recording_store_read(uint32_t clip_id, uint32_t offset, uint8_t *buf, uint32_t len)
{
    if (!s_initialized || !buf || len == 0) {
        return -1;
    }
    take_lock();
    clip_entry_t *entry = find_entry(clip_id);
    if (!entry) {
        give_lock();
        return -1;
    }
    if (offset >= entry->total_size) {
        give_lock();
        return 0;
    }
    uint32_t n = entry->total_size - offset;
    if (n > len) {
        n = len;
    }
    if (entry->in_psram) {
        memcpy(buf, s_arena + entry->arena_offset + offset, n);
    } else {
        if (ensure_flash_mounted() != ESP_OK) {
            give_lock();
            return -1;
        }
        if (s_read_cache_id != clip_id || !s_read_cache_file) {
            close_read_cache();
            char path[40];
            clip_path(clip_id, path, sizeof(path));
            s_read_cache_file = fopen(path, "rb");
            if (!s_read_cache_file) {
                ESP_LOGW(TAG, "open clip %" PRIu32 " failed", clip_id);
                give_lock();
                return -1;
            }
            s_read_cache_id = clip_id;
        }
        if (fseek(s_read_cache_file, (long)offset, SEEK_SET) != 0 ||
            fread(buf, 1, n, s_read_cache_file) != n) {
            ESP_LOGW(TAG, "read clip %" PRIu32 " at %" PRIu32 " failed", clip_id, offset);
            close_read_cache();
            give_lock();
            return -1;
        }
    }
    give_lock();
    return (int32_t)n;
}

bool recording_store_delete(uint32_t clip_id)
{
    if (!s_initialized) {
        return false;
    }
    take_lock();
    clip_entry_t *entry = find_entry(clip_id);
    if (!entry) {
        give_lock();
        return false;
    }
    const bool was_psram = entry->in_psram;
    if (entry == s_session_entry) {
        s_session_entry = NULL;
    }
    if (s_read_cache_id == clip_id) {
        close_read_cache();
    }
    remove_entry(entry);
    if (was_psram) {
        compact_arena();
    } else if (ensure_flash_mounted() == ESP_OK) {
        char path[40];
        clip_path(clip_id, path, sizeof(path));
        if (remove(path) != 0) {
            ESP_LOGW(TAG, "remove clip file %s failed", path);
        }
    }
    give_lock();
    return true;
}

esp_err_t recording_store_clip_begin(void)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    take_lock();
    if (s_session_entry != NULL) {
        give_lock();
        return ESP_ERR_INVALID_STATE;
    }
    if (!ensure_arena_space(RECORDING_CLIP_HEADER_SIZE)) {
        give_lock();
        return ESP_ERR_NO_MEM;
    }
    clip_entry_t *entry = calloc(1, sizeof(*entry));
    if (!entry) {
        give_lock();
        return ESP_ERR_NO_MEM;
    }
    entry->in_psram = true;
    entry->arena_offset = s_arena_tail;
    entry->total_size = RECORDING_CLIP_HEADER_SIZE;
    memset(s_arena + s_arena_tail, 0, RECORDING_CLIP_HEADER_SIZE);
    s_arena_tail += RECORDING_CLIP_HEADER_SIZE;
    insert_tail(entry);
    s_session_entry = entry;
    give_lock();
    return ESP_OK;
}

esp_err_t recording_store_clip_append(const uint8_t *opus_packet, size_t len)
{
    if (!opus_packet || len == 0 || len > UINT16_MAX) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    take_lock();
    clip_entry_t *entry = s_session_entry;
    if (!entry) {
        give_lock();
        return ESP_ERR_INVALID_STATE;
    }
    const size_t needed = 2 + len;
    if (!ensure_arena_space(needed)) {
        give_lock();
        return ESP_ERR_NO_MEM;
    }
    const uint16_t len_le = (uint16_t)len;
    memcpy(s_arena + s_arena_tail, &len_le, sizeof(len_le));
    memcpy(s_arena + s_arena_tail + sizeof(len_le), opus_packet, len);
    s_arena_tail += needed;
    entry->packet_count++;
    entry->data_bytes += (uint32_t)len;
    entry->total_size += (uint32_t)needed;
    give_lock();
    return ESP_OK;
}

bool recording_store_clip_end(uint32_t duration_ms, uint32_t *clip_id)
{
    if (clip_id) {
        *clip_id = 0;
    }
    if (!s_initialized) {
        return false;
    }
    take_lock();
    clip_entry_t *entry = s_session_entry;
    s_session_entry = NULL;
    if (!entry) {
        give_lock();
        return false;
    }
    bool stored = false;
    const uint32_t packet_count = entry->packet_count;
    if (packet_count > 0 &&
        duration_ms >= (uint32_t)CONFIG_VOICE_STICK_RECORDING_MIN_CLIP_MS) {
        entry->clip_id = take_next_clip_id();
        entry->duration_ms = duration_ms;
        recording_clip_header_t hdr;
        memcpy(hdr.magic, CLIP_MAGIC, sizeof(hdr.magic));
        hdr.version = 1;
        hdr.header_size = RECORDING_CLIP_HEADER_SIZE;
        hdr.clip_id = entry->clip_id;
        hdr.flags = 0;
        hdr.duration_ms = duration_ms;
        hdr.packet_count = entry->packet_count;
        hdr.data_bytes = entry->data_bytes;
        hdr.sample_rate = RECORDING_CLIP_SAMPLE_RATE;
        hdr.channels = RECORDING_CLIP_CHANNELS;
        hdr.frame_ms = RECORDING_CLIP_FRAME_MS;
        memcpy(s_arena + entry->arena_offset, &hdr, sizeof(hdr));
        stored = true;
        if (clip_id) {
            *clip_id = entry->clip_id;
        }
        ESP_LOGI(TAG, "clip %" PRIu32 " stored: %u packets, %u ms",
                 entry->clip_id, (unsigned)entry->packet_count, (unsigned)duration_ms);
    } else {
        remove_entry(entry);
        compact_arena();
        ESP_LOGI(TAG, "clip discarded (%u packets, %u ms)",
                 (unsigned)packet_count, (unsigned)duration_ms);
    }
    give_lock();
    return stored;
}

void recording_store_clip_discard(void)
{
    if (!s_initialized) {
        return;
    }
    take_lock();
    clip_entry_t *entry = s_session_entry;
    s_session_entry = NULL;
    if (entry) {
        remove_entry(entry);
        compact_arena();
    }
    give_lock();
}

size_t recording_store_flush_to_flash(void)
{
    if (!s_initialized) {
        return 0;
    }
    take_lock();
    if (ensure_flash_mounted() != ESP_OK) {
        give_lock();
        return 0;
    }
    size_t written = 0;
    size_t clips = 0;
    for (clip_entry_t *e = s_clips_head; e != NULL; e = e->next) {
        if (!e->in_psram || e->clip_id == 0) {
            continue;
        }
        char path[40];
        clip_path(e->clip_id, path, sizeof(path));
        FILE *f = fopen(path, "wb");
        if (!f) {
            ESP_LOGW(TAG, "create %s failed", path);
            continue;
        }
        const size_t n = fwrite(s_arena + e->arena_offset, 1, e->total_size, f);
        bool ok = false;
        if (n == e->total_size) {
            ok = fclose(f) == 0;
        } else {
            fclose(f);
        }
        if (ok) {
            e->in_psram = false;
            written += n;
            clips++;
        } else {
            ESP_LOGW(TAG, "write %s failed", path);
            remove(path);
        }
    }
    compact_arena();
    give_lock();
    ESP_LOGI(TAG, "flushed %u clip(s), %u bytes to flash",
             (unsigned)clips, (unsigned)written);
    return written;
}
