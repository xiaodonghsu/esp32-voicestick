#pragma once

#include <chrono>
#include <cstdint>
#include <string>

namespace voicestick {

struct NoteEntry {
    std::chrono::system_clock::time_point start_time{};
    std::uint32_t duration_ms = 0;
    std::string speaker;    // ASR speaker > config speaker_name > device name
    std::string text;
    std::string device_id;  // "XXXX" or "VS-XXXX"; may be empty
    std::string audio_path; // relative to the notes directory, may be empty
    bool offline = false;   // synced offline clip (timestamps are sync time)
};

// Appends meeting-note style entries to per-day Markdown files
// (<directory>/yyyy-MM-dd.md).
class NotesWriter {
public:
    explicit NotesWriter(std::string directory);

    bool AppendNote(const NoteEntry& entry, std::string* error = nullptr);

    static std::string FormatDuration(std::uint32_t duration_ms);
    static std::string FormatDeviceId(std::string device_id);

private:
    std::string directory_;
};

} // namespace voicestick
