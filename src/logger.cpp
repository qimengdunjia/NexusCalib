/**
 * @file logger.cpp
 * @brief NexusCalib 线程安全结构化日志实现。
 */

#include "logger.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdlib>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <mutex>

namespace logging {
namespace {

std::atomic<int> g_min_severity(static_cast<int>(Level::Info));
std::atomic<bool> g_color_enabled(true);
std::atomic<bool> g_timestamp_enabled(true);
std::mutex g_log_mutex;

int severity(Level level) {
    switch (level) {
        case Level::Debug: return 0;
        case Level::Info: return 1;
        case Level::Success: return 1;
        case Level::Warn: return 2;
        case Level::Error: return 3;
    }
    return 1;
}

std::string toLower(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
}

std::string trim(const std::string& value) {
    const size_t first = value.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return "";
    const size_t last = value.find_last_not_of(" \t\r\n");
    return value.substr(first, last - first + 1);
}

bool parseBool(const char* text, bool fallback) {
    if (!text) return fallback;
    const std::string v = toLower(trim(text));
    if (v == "1" || v == "true" || v == "on" || v == "yes") return true;
    if (v == "0" || v == "false" || v == "off" || v == "no") return false;
    return fallback;
}

const char* levelName(Level level) {
    switch (level) {
        case Level::Debug: return "DEBUG";
        case Level::Info: return "INFO";
        case Level::Warn: return "WARN";
        case Level::Error: return "ERROR";
        case Level::Success: return "SUCCESS";
    }
    return "INFO";
}

const char* levelColor(Level level) {
    switch (level) {
        case Level::Debug: return "\033[36m";
        case Level::Info: return "\033[37m";
        case Level::Warn: return "\033[33m";
        case Level::Error: return "\033[31m";
        case Level::Success: return "\033[32m";
    }
    return "\033[37m";
}

std::string timestampNow() {
    using namespace std::chrono;
    const auto now = system_clock::now();
    const auto ms = duration_cast<milliseconds>(now.time_since_epoch()) % 1000;

    std::time_t tt = system_clock::to_time_t(now);
    std::tm local_tm{};
#if defined(_WIN32)
    localtime_s(&local_tm, &tt);
#else
    localtime_r(&tt, &local_tm);
#endif

    std::ostringstream oss;
    oss << std::put_time(&local_tm, "%Y-%m-%d %H:%M:%S")
        << "." << std::setfill('0') << std::setw(3) << ms.count();
    return oss.str();
}

std::string moduleNameFromFile(const char* file) {
    std::string path = file ? file : "";
    const size_t slash = path.find_last_of("/\\");
    if (slash != std::string::npos) path = path.substr(slash + 1);
    const size_t dot = path.find_last_of('.');
    if (dot != std::string::npos) path = path.substr(0, dot);
    if (path.empty()) return "app";
    return path;
}

}  // namespace

void Logger::initializeFromEnv() {
    const char* env_level = std::getenv("NEXUS_LOG_LEVEL");
    if (env_level) {
        setMinLevel(parseLevel(env_level, Level::Info));
    } else {
        setMinLevel(Level::Info);
    }
    setColorEnabled(parseBool(std::getenv("NEXUS_LOG_COLOR"), true));
    setTimestampEnabled(parseBool(std::getenv("NEXUS_LOG_TIMESTAMP"), true));
}

void Logger::setMinLevel(Level level) {
    g_min_severity.store(severity(level), std::memory_order_relaxed);
}

Level Logger::minLevel() {
    const int min_sev = g_min_severity.load(std::memory_order_relaxed);
    if (min_sev <= severity(Level::Debug)) return Level::Debug;
    if (min_sev <= severity(Level::Info)) return Level::Info;
    if (min_sev <= severity(Level::Warn)) return Level::Warn;
    return Level::Error;
}

bool Logger::shouldLog(Level level) {
    return severity(level) >= g_min_severity.load(std::memory_order_relaxed);
}

void Logger::setColorEnabled(bool enabled) {
    g_color_enabled.store(enabled, std::memory_order_relaxed);
}

bool Logger::colorEnabled() {
    return g_color_enabled.load(std::memory_order_relaxed);
}

void Logger::setTimestampEnabled(bool enabled) {
    g_timestamp_enabled.store(enabled, std::memory_order_relaxed);
}

bool Logger::timestampEnabled() {
    return g_timestamp_enabled.load(std::memory_order_relaxed);
}

Level Logger::parseLevel(const std::string& text, Level fallback) {
    const std::string level = toLower(trim(text));
    if (level == "debug") return Level::Debug;
    if (level == "info") return Level::Info;
    if (level == "warn" || level == "warning") return Level::Warn;
    if (level == "error") return Level::Error;
    if (level == "success") return Level::Success;
    return fallback;
}

void Logger::log(Level level, const char* file, const std::string& message) {
    if (!shouldLog(level)) return;

    std::lock_guard<std::mutex> lock(g_log_mutex);
    std::ostream& out = (level == Level::Error) ? std::cerr : std::cout;

    if (colorEnabled()) out << levelColor(level);
    if (timestampEnabled()) out << "[" << timestampNow() << "]";
    out << "[" << levelName(level) << "]";
    out << "[" << moduleNameFromFile(file) << "] " << message;
    if (colorEnabled()) out << "\033[0m";
    out << std::endl;
}

LogLine::LogLine(Level level, const char* file)
    : level_(level), file_(file), enabled_(Logger::shouldLog(level)) {}

LogLine::~LogLine() {
    if (!enabled_) return;
    Logger::log(level_, file_, stream_.str());
}

}  // namespace logging
