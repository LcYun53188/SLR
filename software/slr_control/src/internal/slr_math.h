#ifndef SLR_INTERNAL_MATH_H
#define SLR_INTERNAL_MATH_H

#include <cmath>

inline constexpr double SLR_PI     = 3.14159265358979323846;
inline constexpr double SLR_TWO_PI = 6.28318530717958647692;

static inline int slr_is_finite(double x) {
    return std::isfinite(x) ? 1 : 0;
}

static inline double slr_clamp(double x, double lo, double hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static inline double slr_quintic_smooth(double u) {
    double t = slr_clamp(u, 0.0, 1.0);
    return t * t * t * (10.0 + t * (-15.0 + 6.0 * t));
}

static inline double slr_quintic_smooth_rate(double u) {
    if (u <= 0.0 || u >= 1.0) return 0.0;
    double om = 1.0 - u;
    return 30.0 * u * u * om * om;
}

static inline void slr_compute_body_r3_row(
    const double quat[4],
    double* out_r31,
    double* out_r32,
    double* out_r33
) {
    double qw = quat[0];
    double qx = quat[1];
    double qy = quat[2];
    double qz = quat[3];
    double qn = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    if (qn > 1e-9) {
        double inv_qn = 1.0 / qn;
        qw *= inv_qn;
        qx *= inv_qn;
        qy *= inv_qn;
        qz *= inv_qn;
    }
    /* World +Z expressed in body frame = 3rd row of R_body_to_world */
    *out_r31 = 2.0 * (qx * qz - qw * qy);
    *out_r32 = 2.0 * (qy * qz + qw * qx);
    *out_r33 = 1.0 - 2.0 * (qx * qx + qy * qy);
}

#endif /* SLR_INTERNAL_MATH_H */
