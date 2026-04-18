// logger.hpp — lightweight leveled logger (stderr-based, thread-safe via mutex).
#pragma once

#include <mutex>
#include <ostream>
#include <sstream>
#include <string>

namespace fcs {

enum class LogLevel : int { Debug = 0, Info = 1, Warn = 2, Error = 3, Silent = 4 };

class Logger {
public:
    static Logger& instance();

    void set_level(LogLevel lvl);
    LogLevel level() const;

    // Redirect output stream (default std::cerr). Useful for tests.
    void set_stream(std::ostream* s);

    void log(LogLevel lvl, const std::string& msg);

private:
    Logger();
    Logger(const Logger&) = delete;
    Logger& operator=(const Logger&) = delete;

    std::mutex mu_;
    LogLevel level_;
    std::ostream* out_;
};

// Stream-style helpers. Messages below current level are dropped silently.
#define FCS_LOG(LVL)                                                                               \
    if (::fcs::Logger::instance().level() <= (LVL))                                                \
    ::fcs::detail::LogLine(LVL).stream()

namespace detail {

class LogLine {
public:
    explicit LogLine(LogLevel lvl) : level_(lvl) {}
    ~LogLine() { Logger::instance().log(level_, oss_.str()); }
    std::ostringstream& stream() { return oss_; }

private:
    LogLevel level_;
    std::ostringstream oss_;
};

} // namespace detail

} // namespace fcs
