#include "notes_writer.h"

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <ctime>

namespace voicestick {

namespace {

std::tm LocalTime(std::time_t t) {
    std::tm tm_value{};
    localtime_s(&tm_value, &t);
    return tm_value;
}

} // namespace

NotesWriter::NotesWriter(std::string directory)
    : directory_(std::move(directory)) {}

std::string NotesWriter::FormatDuration(std::uint32_t duration_ms) {
    const auto total_seconds = (duration_ms + 500) / 1000;
    char buf[16]{};
    std::snprintf(buf, sizeof(buf), "%02u:%02u",
                  static_cast<unsigned>(total_seconds / 60),
                  static_cast<unsigned>(total_seconds % 60));
    return buf;
}

std::string NotesWriter::FormatDeviceId(std::string device_id) {
    if (device_id.empty() || device_id.starts_with("VS-")) return device_id;
    return "VS-" + device_id;
}

bool NotesWriter::AppendNote(const NoteEntry& entry, std::string* error) {
    namespace fs = std::filesystem;
    try {
        fs::create_directories(directory_);
        const std::time_t start = std::chrono::system_clock::to_time_t(entry.start_time);
        const auto tm_value = LocalTime(start);
        char date_buf[16]{};
        char time_buf[16]{};
        std::strftime(date_buf, sizeof(date_buf), "%Y-%m-%d", &tm_value);
        std::strftime(time_buf, sizeof(time_buf), "%H:%M:%S", &tm_value);

        const fs::path file = fs::path(directory_) / (std::string(date_buf) + ".md");
        const bool exists = fs::exists(file);
        std::ofstream out(file, std::ios::app | std::ios::binary);
        if (!out) {
            if (error) *error = "cannot open " + file.string();
            return false;
        }
        if (!exists) {
            out << "# " << date_buf << " 语音笔记\n";
        } else {
            out << "\n";
        }
        out << "\n## " << time_buf << " " << entry.speaker;
        const auto device = FormatDeviceId(entry.device_id);
        if (!device.empty()) out << "（" << device << "）";
        out << "\n";
        out << "- 时长: " << FormatDuration(entry.duration_ms) << "\n";
        if (!entry.audio_path.empty()) out << "- 音频: " << entry.audio_path << "\n";
        if (entry.offline) out << "- 来源: 离线录音（同步时间）\n";
        out << "- 文本: " << entry.text << "\n";
        out.flush();
        if (!out.good()) {
            if (error) *error = "failed writing " + file.string();
            return false;
        }
        return true;
    } catch (const std::exception& e) {
        if (error) *error = e.what();
        return false;
    }
}

} // namespace voicestick
