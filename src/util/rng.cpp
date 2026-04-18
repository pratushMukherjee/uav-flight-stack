#include "fcs/util/rng.hpp"

namespace fcs {

double Rng::uniform(double a, double b) {
    std::uniform_real_distribution<double> d(a, b);
    return d(engine_);
}

double Rng::normal(double sigma) {
    std::normal_distribution<double> d(0.0, sigma);
    return d(engine_);
}

Vec3 Rng::normal3(double sx, double sy, double sz) {
    return Vec3{normal(sx), normal(sy), normal(sz)};
}

Vec3 Rng::normal3_iso(double s) {
    return Vec3{normal(s), normal(s), normal(s)};
}

void Rng::seed(std::uint64_t s) { engine_.seed(s); }

} // namespace fcs
