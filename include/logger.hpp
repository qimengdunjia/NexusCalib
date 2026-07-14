/**
 * @file logger.hpp
 * @brief NexusCalib 线程安全结构化日志接口。
 * @details 支持日志级别、颜色和时间戳环境变量，并提供流式日志语法。
 */

#ifndef LOGGER_HPP
#define LOGGER_HPP

#include <sstream>
#include <string>

namespace logging {

/** @brief 日志级别。 */
enum class Level {
    Debug = 0,
    Info = 1,
    Warn = 2,
    Error = 3,
    Success = 4
};

/**
 * @brief 全局日志配置与输出器。
 * @details 所有静态接口均可在多线程标定流程中安全调用。
 */
class Logger {
public:
    /** @brief 从 NEXUS_LOG_* 环境变量初始化日志配置。 */
    static void initializeFromEnv();
    /** @brief 设置最低输出级别。 */
    static void setMinLevel(Level level);
    /** @brief 返回当前最低输出级别。 */
    static Level minLevel();
    /** @brief 判断指定级别是否需要输出。 */
    static bool shouldLog(Level level);

    /** @brief 设置是否启用 ANSI 彩色输出。 */
    static void setColorEnabled(bool enabled);
    /** @brief 返回是否启用 ANSI 彩色输出。 */
    static bool colorEnabled();

    /** @brief 设置是否输出本地时间戳。 */
    static void setTimestampEnabled(bool enabled);
    /** @brief 返回是否输出本地时间戳。 */
    static bool timestampEnabled();

    /** @brief 将文本解析为日志级别，失败时返回 fallback。 */
    static Level parseLevel(const std::string& text, Level fallback = Level::Info);
    /** @brief 输出单条结构化日志。 */
    static void log(Level level, const char* file, const std::string& message);
};

/** @brief 析构时提交的流式日志行。 */
class LogLine {
public:
    /** @brief 创建指定级别和源码文件的日志行。 */
    LogLine(Level level, const char* file);
    /** @brief 提交已累积的日志文本。 */
    ~LogLine();

    template <typename T>
    LogLine& operator<<(const T& value) {
        if (enabled_) stream_ << value;
        return *this;
    }

    LogLine& operator<<(std::ostream& (*manip)(std::ostream&)) {
        if (enabled_) manip(stream_);
        return *this;
    }

    LogLine& operator<<(std::ios& (*manip)(std::ios&)) {
        if (enabled_) manip(stream_);
        return *this;
    }

    LogLine& operator<<(std::ios_base& (*manip)(std::ios_base&)) {
        if (enabled_) manip(stream_);
        return *this;
    }

private:
    Level level_;
    const char* file_;
    bool enabled_ = false;
    std::ostringstream stream_;
};

}  // namespace logging

#define LOG_DEBUG() ::logging::LogLine(::logging::Level::Debug, __FILE__)
#define LOG_INFO() ::logging::LogLine(::logging::Level::Info, __FILE__)
#define LOG_WARN() ::logging::LogLine(::logging::Level::Warn, __FILE__)
#define LOG_ERROR() ::logging::LogLine(::logging::Level::Error, __FILE__)
#define LOG_SUCCESS() ::logging::LogLine(::logging::Level::Success, __FILE__)

#endif  // LOGGER_HPP
