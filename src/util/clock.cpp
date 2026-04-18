#include "fcs/util/clock.hpp"

namespace fcs {

SteadyClock::SteadyClock() : start_(std::chrono::steady_clock::now()) {}

double SteadyClock::now_s() const {
    const auto d = std::chrono::steady_clock::now() - start_;
    return std::chrono::duration<double>(d).count();
}

std::int64_t SteadyClock::now_ns() const {
    const auto d = std::chrono::steady_clock::now() - start_;
    return std::chrono::duration_cast<std::chrono::nanoseconds>(d).count();
}

} // namespace fcs
