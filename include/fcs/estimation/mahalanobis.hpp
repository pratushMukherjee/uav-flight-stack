// mahalanobis.hpp — small inline helpers for innovation gating.
// Chi-squared 99.73% (approx. 3-sigma) thresholds for small DoF, precomputed.
#pragma once

namespace fcs {

struct ChiSq3Sigma {
    // Lookup: dof -> threshold (chi-squared tail, ~0.9973).
    // Values precomputed from inverse chi-squared CDF at p = 0.9973.
    static constexpr double value(int dof) {
        switch (dof) {
            case 1:  return 9.000;    // 3^2
            case 2:  return 11.83;
            case 3:  return 14.16;
            case 6:  return 20.06;
            default: return 20.06;
        }
    }
};

} // namespace fcs
