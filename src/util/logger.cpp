#include "fcs/util/logger.hpp"

#include <iostream>

namespace fcs {

Logger& Logger::instance() {
    static Logger inst;
    return inst;
}

Logger::Logger() : level_(LogLevel::Info), out_(&std::cerr) {}

void Logger::set_level(LogLevel lvl) {
    std::lock_guard<std::mutex> lk(mu_);
    level_ = lvl;
}

LogLevel Logger::level() const { return level_; }

void Logger::set_stream(std::ostream* s) {
    std::lock_guard<std::mutex> lk(mu_);
    out_ = (s != nullptr) ? s : &std::cerr;
}

void Logger::log(LogLevel lvl, const std::string& msg) {
    if (lvl < level_ || out_ == nullptr) return;
    const char* tag = "";
    switch (lvl) {
        case LogLevel::Debug: tag = "[DEBUG]"; break;
        case LogLevel::Info:  tag = "[INFO ]"; break;
        case LogLevel::Warn:  tag = "[WARN ]"; break;
        case LogLevel::Error: tag = "[ERROR]"; break;
        case LogLevel::Silent: return;
    }
    std::lock_guard<std::mutex> lk(mu_);
    (*out_) << tag << " " << msg << '\n';
}

} // namespace fcs
