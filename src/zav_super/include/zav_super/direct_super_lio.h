#pragma once

#include <stdint.h>
#ifdef __cplusplus
#include <cmath>
#define ZAV_LIO_ISFINITE(x) std::isfinite(x)
#define ZAV_LIO_SQRT(x) std::sqrt(x)
#else
#include <math.h>
#define ZAV_LIO_ISFINITE(x) isfinite(x)
#define ZAV_LIO_SQRT(x) sqrt(x)
#endif

typedef struct {
    double position[3];
    double orientation[4];  // wxyz
    double velocity[3];     // world frame
    double angular_velocity[3];
} ZavLioOdom;

typedef struct {
    double body_from_imu[4];  // unit quaternion, wxyz
    double imu_position_body[3];
} ZavLioMount;

static inline int zav_lio_finite3(const double v[3]) {
    return ZAV_LIO_ISFINITE(v[0]) && ZAV_LIO_ISFINITE(v[1]) && ZAV_LIO_ISFINITE(v[2]);
}

static inline double zav_lio_quat_norm_sq(const double q[4]) {
    return q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
}

static inline int zav_lio_valid_quat(double square) {
    return square >= .25 && square <= 2.25;
}

static inline void zav_lio_unit_quat(const double q[4], double square, double unit[4]) {
    const double norm = ZAV_LIO_SQRT(square);
    const double scale = q[0] < 0. ? -1. / norm : 1. / norm;
    for (int i = 0; i < 4; ++i) unit[i] = q[i] * scale;
}

static inline int zav_lio_mount_init(const double rotation[4], const double position[3], ZavLioMount* mount) {
    const double squared = zav_lio_quat_norm_sq(rotation);
    if (!zav_lio_valid_quat(squared) || !zav_lio_finite3(position)) return 0;
    zav_lio_unit_quat(rotation, squared, mount->body_from_imu);
    for (int i = 0; i < 3; ++i) mount->imu_position_body[i] = position[i];
    return 1;
}

static inline int zav_lio_valid_odom(const ZavLioOdom* raw) {
    return zav_lio_finite3(raw->position) && zav_lio_finite3(raw->velocity) &&
           zav_lio_finite3(raw->angular_velocity) &&
           zav_lio_valid_quat(zav_lio_quat_norm_sq(raw->orientation));
}

static inline void zav_lio_cross(const double a[3], const double b[3], double result[3]) {
    result[0] = a[1]*b[2] - a[2]*b[1];
    result[1] = a[2]*b[0] - a[0]*b[2];
    result[2] = a[0]*b[1] - a[1]*b[0];
}

static inline void zav_lio_rotate(const double q[4], const double v[3], double result[3]) {
    double cross[3], twice[3], correction[3];
    zav_lio_cross(q+1, v, cross);
    for (int i = 0; i < 3; ++i) twice[i] = 2. * cross[i];
    zav_lio_cross(q+1, twice, correction);
    for (int i = 0; i < 3; ++i) result[i] = v[i] + q[0]*twice[i] + correction[i];
}

static inline int zav_lio_body_state(const ZavLioOdom* raw, const ZavLioMount* mount, ZavLioOdom* body) {
    if (!zav_lio_valid_odom(raw)) return 0;
    double q[4];
    zav_lio_unit_quat(raw->orientation, zav_lio_quat_norm_sq(raw->orientation), q);
    const double w=q[0], x=q[1], y=q[2], z=q[3];
    const double a=mount->body_from_imu[0], b=-mount->body_from_imu[1],
                 c=-mount->body_from_imu[2], d=-mount->body_from_imu[3];
    const double q_wb[4] = {
        w*a-x*b-y*c-z*d, w*b+x*a+y*d-z*c,
        w*c-x*d+y*a+z*b, w*d+x*c-y*b+z*a
    };
    zav_lio_unit_quat(q_wb, zav_lio_quat_norm_sq(q_wb), body->orientation);
    zav_lio_rotate(mount->body_from_imu, raw->angular_velocity, body->angular_velocity);

    // Raw Super-LIO velocity is already in world coordinates. Apply the
    // lever-arm correction about the body origin before handing it to OMMPC.
    double lever[3], velocity_body[3], velocity_world[3];
    zav_lio_rotate(body->orientation, mount->imu_position_body, lever);
    zav_lio_cross(body->angular_velocity, mount->imu_position_body, velocity_body);
    zav_lio_rotate(body->orientation, velocity_body, velocity_world);
    for (int i = 0; i < 3; ++i) {
        body->position[i] = raw->position[i] - lever[i];
        body->velocity[i] = raw->velocity[i] - velocity_world[i];
    }
    return zav_lio_valid_odom(body);
}

// Correction timestamps use the sensor clock; receipt age uses monotonic time.
static inline int zav_lio_correction_fresh(int64_t correction_rx, int64_t now) {
    return correction_rx > 0 && now >= correction_rx && now - correction_rx <= INT64_C(250000000);
}

static inline int zav_lio_sample_ready(int64_t sample, int64_t correction,
                                       int64_t correction_rx, int64_t now) {
    return correction > 0 && sample >= correction && sample - correction <= INT64_C(250000000) &&
           zav_lio_correction_fresh(correction_rx, now);
}

#undef ZAV_LIO_ISFINITE
#undef ZAV_LIO_SQRT
