// rng.hpp — deterministic RNG for sensor sim + tests.
#pragma once

#include "fcs/util/vec3.hpp"

#include <cstdint>
#include <random>

namespace fcs {

class Rng {
public:
    explicit Rng(std::uint64_t seed = 0xC0FFEEULL) : engine_(seed) {}

    // Uniform real in [a, b].
    double uniform(double a, double b);

    // Zero-mean Gaussian with standard deviation sigma.
    double normal(double sigma);

    // Gaussian vector with per-axis sigmas.
    Vec3 normal3(double sigma_x, double sigma_y, double sigma_z);

    // Gaussian vector with isotropic sigma.
    Vec3 normal3_iso(double sigma);

    // Reseed for reproducibility.
    void seed(std::uint64_t s);

    std::mt19937_64& engine() { return engine_; }

private:
    std::mt19937_64 engine_;
};

} // namespace fcs
