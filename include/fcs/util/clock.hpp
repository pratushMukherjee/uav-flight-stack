// clock.hpp — deterministic FakeClock + SteadyClock interface for tests and runtime.
#pragma once

#include <chrono>
#include <cstdint>

namespace fcs {

class IClock {
public:
    virtual ~IClock() = default;
    // Monotonic seconds since some epoch.
    virtual double now_s() const = 0;
    // Monotonic nanoseconds (useful for MAVLink timestamps).
    virtual std::int64_t now_ns() const = 0;
};

// Real monotonic clock (std::chrono::steady_clock).
class SteadyClock final : public IClock {
public:
    SteadyClock();
    double now_s() const override;
    std::int64_t now_ns() const override;

private:
    std::chrono::steady_clock::time_point start_;
};

// Deterministic fake clock for unit tests / SITL.
class FakeClock final : public IClock {
public:
    explicit FakeClock(double t0_s = 0.0) : t_s_(t0_s) {}
    double now_s() const override { return t_s_; }
    std::int64_t now_ns() const override {
        return static_cast<std::int64_t>(t_s_ * 1.0e9);
    }
    void advance(double dt_s) { t_s_ += dt_s; }
    void set(double t_s) { t_s_ = t_s; }

private:
    double t_s_;
};

} // namespace fcs
