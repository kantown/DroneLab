#include <math.h>

#include "flight_core/estimator.h"

#define STANDARD_GRAVITY_M_S2 9.80665f
#define PI_F 3.14159265f

static bool finite3(const Vec3 *v) {
    return isfinite(v->x) && isfinite(v->y) && isfinite(v->z);
}

static float clampf(float x, float limit) {
    if (x > limit) return limit;
    if (x < -limit) return -limit;
    return x;
}

/* A NaN or negative limit holds the bias estimate at zero rather than letting it run free. */
static float bias_limit(const EstimatorParams *params) {
    return params->bias_limit_rad_s > 0.0f ? params->bias_limit_rad_s : 0.0f;
}

static Vec3 cross(Vec3 a, Vec3 b) {
    Vec3 c = {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
    return c;
}

static Quat conjugate(Quat q) {
    Quat c = {q.w, -q.x, -q.y, -q.z};
    return c;
}

static Quat multiply(Quat a, Quat b) {
    Quat q = {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    };
    return q;
}

/* v rotated by the unit q, q (0, v) q*: body to world for the attitude. */
static Vec3 rotate(Quat q, Vec3 v) {
    Vec3 u = {q.x, q.y, q.z};
    Vec3 t = cross(u, v);
    t = (Vec3){2.0f * t.x, 2.0f * t.y, 2.0f * t.z};
    Vec3 c = cross(u, t);
    Vec3 r = {v.x + q.w * t.x + c.x, v.y + q.w * t.y + c.y, v.z + q.w * t.z + c.z};
    return r;
}

/* Turned about world down, which leaves the tilt as it was. */
static Quat turn(Quat q, float angle_rad) {
    Quat twist = {cosf(0.5f * angle_rad), 0.0f, 0.0f, sinf(0.5f * angle_rad)};
    return multiply(twist, q);
}

/* How far q must turn about world down for the field, less the hard iron, to point its horizontal
   part at magnetic north. False for a field that is not finite or too weak, or a declination that is
   not finite. */
static bool heading_error(const Quat *q, const EstimatorParams *params, const Vec3 *mag_ut, float *error_rad) {
    Vec3 field = {mag_ut->x - params->mag_offset_ut.x, mag_ut->y - params->mag_offset_ut.y,
                  mag_ut->z - params->mag_offset_ut.z};
    Vec3 world = rotate(*q, field);
    float horizontal = sqrtf(world.x * world.x + world.y * world.y);
    /* A field that is not finite rotates to a NaN horizontal part, as the rotation takes infinities
       off each other or multiplies one by 0, and fails here. A zero field has no bearing whatever
       the minimum, and a NaN minimum passes none. */
    if (!(horizontal > 0.0f) || !(horizontal >= params->mag_min_horizontal_ut)) return false;
    float error = remainderf(params->declination_rad - atan2f(world.y, world.x), 2.0f * PI_F);
    if (!isfinite(error)) return false;
    *error_rad = error;
    return true;
}

/* An all-zero read is the usual I2C failure of an MPU6050, and on the fixed pivot anything far from
   1 g is a fault. Squared, so a vector too small to normalise or too large to square in float fails
   here too. */
static bool usable_accel(const Vec3 *a) {
    const float lo = 0.5f * STANDARD_GRAVITY_M_S2;
    const float hi = 2.0f * STANDARD_GRAVITY_M_S2;
    float n2 = a->x * a->x + a->y * a->y + a->z * a->z;
    return n2 >= lo * lo && n2 <= hi * hi;
}

/* The direction of gravity in the body: the accelerometer reads specific force, -g when at rest. */
static Vec3 measured_down(const Vec3 *a) {
    float inv = 1.0f / sqrtf(a->x * a->x + a->y * a->y + a->z * a->z);
    Vec3 down = {-a->x * inv, -a->y * inv, -a->z * inv};
    return down;
}

/* World down (NED +z) seen in the body: the third row of the body-to-world rotation matrix. */
static Vec3 estimated_down(const Quat *q) {
    Vec3 down = {
        2.0f * (q->x * q->z - q->w * q->y),
        2.0f * (q->y * q->z + q->w * q->x),
        q->w * q->w - q->x * q->x - q->y * q->y + q->z * q->z,
    };
    return down;
}

/* Shortest rotation taking the body's down onto world down, so the attitude has no yaw. Needs only
   sqrtf, unlike building it from Euler angles. */
static Quat attitude_from_down(Vec3 down) {
    float w = 1.0f + down.z;
    /* Upside down the shortest rotation is any half turn about a horizontal axis; take x. */
    if (w < 1e-6f) {
        Quat flipped = {0.0f, 1.0f, 0.0f, 0.0f};
        return flipped;
    }
    float inv = 1.0f / sqrtf(w * w + down.y * down.y + down.x * down.x);
    Quat q = {w * inv, down.y * inv, -down.x * inv, 0.0f};
    return q;
}

/* A timeout that is not positive and finite turns the magnetometer off: the heading is M3's. */
static bool magnetometer_on(const EstimatorParams *params) {
    return params->mag_timeout_s > 0.0f && isfinite(params->mag_timeout_s);
}

static void start_window(EstimatorState *state) {
    state->window_count = 0;
    state->accel_sum_m_s2 = (Vec3){0.0f, 0.0f, 0.0f};
    state->gyro_sum_rad_s = (Vec3){0.0f, 0.0f, 0.0f};
    state->accel_min_m_s2 = (Vec3){0.0f, 0.0f, 0.0f};
    state->accel_max_m_s2 = (Vec3){0.0f, 0.0f, 0.0f};
    state->gyro_min_rad_s = (Vec3){0.0f, 0.0f, 0.0f};
    state->gyro_max_rad_s = (Vec3){0.0f, 0.0f, 0.0f};
    state->mag_count = 0;
    state->mag_sum_ut = (Vec3){0.0f, 0.0f, 0.0f};
    state->mag_latest_ut = (Vec3){0.0f, 0.0f, 0.0f};
}

static void widen(Vec3 *min, Vec3 *max, const Vec3 *v, bool first) {
    if (first) {
        *min = *v;
        *max = *v;
        return;
    }
    min->x = fminf(min->x, v->x);
    min->y = fminf(min->y, v->y);
    min->z = fminf(min->z, v->z);
    max->x = fmaxf(max->x, v->x);
    max->y = fmaxf(max->y, v->y);
    max->z = fmaxf(max->z, v->z);
}

/* False for a NaN or negative limit, so neither ever counts as still. */
static bool within(const Vec3 *min, const Vec3 *max, float limit) {
    return max->x - min->x <= limit && max->y - min->y <= limit && max->z - min->z <= limit;
}

void estimator_reset(EstimatorState *state) {
    state->attitude = (Quat){1.0f, 0.0f, 0.0f, 0.0f};
    state->gyro_bias_rad_s = (Vec3){0.0f, 0.0f, 0.0f};
    state->aligned = false;
    state->has_heading = false;
    state->mag_age_s = 0.0f;
    state->heading_error_rad = 0.0f;
    state->unaligned_s = 0.0f;
    start_window(state);
}

static EstimatorStatus align(EstimatorState *state, const EstimatorParams *params, const EstimatorInput *input,
                             float dt) {
    const Vec3 *gyro_rad_s = &input->gyro_rad_s;
    const Vec3 *accel_m_s2 = &input->accel_m_s2;
    state->unaligned_s += dt;
    /* Aged through the window too, so the timeout runs from the last field rather than alignment. */
    state->mag_age_s += dt;
    if (input->mag_fresh && finite3(&input->mag_ut)) {
        state->mag_age_s = 0.0f;
        state->mag_count++;
        state->mag_sum_ut.x += input->mag_ut.x;
        state->mag_sum_ut.y += input->mag_ut.y;
        state->mag_sum_ut.z += input->mag_ut.z;
        state->mag_latest_ut = input->mag_ut;
    }
    if (!usable_accel(accel_m_s2)) return ESTIMATOR_UNALIGNED;

    bool first = state->window_count == 0;
    widen(&state->accel_min_m_s2, &state->accel_max_m_s2, accel_m_s2, first);
    widen(&state->gyro_min_rad_s, &state->gyro_max_rad_s, gyro_rad_s, first);
    state->accel_sum_m_s2.x += accel_m_s2->x;
    state->accel_sum_m_s2.y += accel_m_s2->y;
    state->accel_sum_m_s2.z += accel_m_s2->z;
    state->gyro_sum_rad_s.x += gyro_rad_s->x;
    state->gyro_sum_rad_s.y += gyro_rad_s->y;
    state->gyro_sum_rad_s.z += gyro_rad_s->z;
    state->window_count++;

    /* Counted before the comparison, so a window of 0 aligns on its first sample like a window of 1. */
    if (state->window_count < params->align_samples) return ESTIMATOR_UNALIGNED;

    bool still = within(&state->accel_min_m_s2, &state->accel_max_m_s2, params->align_accel_spread_m_s2) &&
                 within(&state->gyro_min_rad_s, &state->gyro_max_rad_s, params->align_gyro_spread_rad_s);
    /* A NaN timeout counts as already passed rather than never. */
    bool timed_out = !(state->unaligned_s < params->align_timeout_s);

    /* A still window aligns to its mean, which keeps sample noise out of the initial attitude, unless
       tolerances loose enough to pass vectors that nearly cancel leave the mean unusable. Past the
       timeout any other window aligns to its latest sample: the mean lags a turning vehicle by half a
       window, which the integral term would learn as gyro bias, and is too short to use at all once
       the window turns past about 220 degrees. */
    float n = (float)state->window_count;
    Vec3 mean = {state->accel_sum_m_s2.x / n, state->accel_sum_m_s2.y / n, state->accel_sum_m_s2.z / n};
    Vec3 tilt;
    Vec3 field;
    if (still && usable_accel(&mean)) {
        tilt = mean;
        /* With no field in the window this is 0 / 0, which sets no heading as it is not finite. */
        float fields = (float)state->mag_count;
        field = (Vec3){state->mag_sum_ut.x / fields, state->mag_sum_ut.y / fields, state->mag_sum_ut.z / fields};
        Vec3 gyro = {state->gyro_sum_rad_s.x / n, state->gyro_sum_rad_s.y / n, state->gyro_sum_rad_s.z / n};
        /* A sum that overflowed seeds nothing rather than a bias of NaN. */
        if (finite3(&gyro)) {
            float limit = bias_limit(params);
            state->gyro_bias_rad_s = (Vec3){clampf(gyro.x, limit), clampf(gyro.y, limit),
                                            clampf(gyro.z, limit)};
        }
    } else if (timed_out) {
        tilt = *accel_m_s2;
        field = state->mag_latest_ut;
    } else {
        start_window(state);
        return ESTIMATOR_UNALIGNED;
    }
    /* The field is compensated for the tilt it was read at; without one the heading stays north. */
    Quat attitude = attitude_from_down(measured_down(&tilt));
    float error;
    state->has_heading = magnetometer_on(params) && state->mag_age_s < params->mag_timeout_s &&
                         heading_error(&attitude, params, &field, &error);
    if (state->has_heading) attitude = turn(attitude, error);
    state->attitude = attitude;
    state->aligned = true;
    return ESTIMATOR_OK;
}

EstimatorStatus estimator_update(EstimatorState *state, const EstimatorParams *params,
                                 const EstimatorInput *input, float dt) {
    const Vec3 *gyro_rad_s = &input->gyro_rad_s;
    const Vec3 *accel_m_s2 = &input->accel_m_s2;
    if (!finite3(gyro_rad_s) || !finite3(accel_m_s2) || !(dt > 0.0f) || !isfinite(dt)) {
        return ESTIMATOR_REJECTED;
    }
    if (!state->aligned) return align(state, params, input, dt);

    const Quat *q = &state->attitude;
    Vec3 down = estimated_down(q);
    Vec3 bias = state->gyro_bias_rad_s;
    Vec3 correction = {0.0f, 0.0f, 0.0f};
    float limit = bias_limit(params);

    /* Less the kinematic acceleration, the accelerometer sees gravity alone rather than through the
       drag lag that bounds kp, so the compensated correction has its own gain. Rotating that
       acceleration into the body takes the heading. */
    bool compensated = params->compensated_kp > 0.0f && state->has_heading && input->has_acceleration &&
                       finite3(&input->acceleration_m_s2);
    Vec3 sensed = *accel_m_s2;
    float kp = params->kp;
    if (compensated) {
        Vec3 a = rotate(conjugate(*q), input->acceleration_m_s2);
        sensed = (Vec3){sensed.x - a.x, sensed.y - a.y, sensed.z - a.z};
        kp = params->compensated_kp;
    }
    if (usable_accel(accel_m_s2) && usable_accel(&sensed)) {
        /* Rotating at kp * (measured x estimated) turns the estimated down towards the measured one. */
        Vec3 error = cross(measured_down(&sensed), down);
        bias.x = clampf(bias.x - params->ki * error.x * dt, limit);
        bias.y = clampf(bias.y - params->ki * error.y * dt, limit);
        bias.z = clampf(bias.z - params->ki * error.z * dt, limit);
        correction.x = kp * error.x;
        correction.y = kp * error.y;
        correction.z = kp * error.z;
    }

    bool has_heading = state->has_heading;
    float heading_error_rad = state->heading_error_rad;
    float mag_age_s = state->mag_age_s + dt;
    float turn_rad = 0.0f;
    float measured;
    if (!magnetometer_on(params)) {
        has_heading = false;
    } else if (input->mag_fresh && heading_error(q, params, &input->mag_ut, &measured)) {
        mag_age_s = 0.0f;
        if (has_heading) {
            heading_error_rad = measured;
        } else {
            /* The first field, or the first after the timeout, sets the heading outright. */
            turn_rad = measured;
            heading_error_rad = 0.0f;
            has_heading = true;
        }
    } else if (mag_age_s >= params->mag_timeout_s) {
        has_heading = false;
    }
    if (has_heading) {
        /* About world down, which is down in the body: a disturbed field turns the heading and never
           the tilt, and the integral term sees the z gyro bias even while level. */
        bias.x = clampf(bias.x - params->ki * heading_error_rad * down.x * dt, limit);
        bias.y = clampf(bias.y - params->ki * heading_error_rad * down.y * dt, limit);
        bias.z = clampf(bias.z - params->ki * heading_error_rad * down.z * dt, limit);
        /* A NaN or negative gain corrects nothing, and one too large for the step corrects it all. */
        float k = params->mag_kp > 0.0f ? params->mag_kp * dt : 0.0f;
        float step = k < 1.0f ? k * heading_error_rad : heading_error_rad;
        turn_rad += step;
        heading_error_rad -= step;
    }

    Vec3 w = {gyro_rad_s->x - bias.x + correction.x, gyro_rad_s->y - bias.y + correction.y,
              gyro_rad_s->z - bias.z + correction.z};
    /* q' = q + q * (0, w) * dt / 2, renormalised: first order, which at a 2 ms step errs by about
       (|w| dt)^3 / 12 rad per step. */
    float h = 0.5f * dt;
    Quat next = {
        q->w + h * (-q->x * w.x - q->y * w.y - q->z * w.z),
        q->x + h * (q->w * w.x + q->y * w.z - q->z * w.y),
        q->y + h * (q->w * w.y - q->x * w.z + q->z * w.x),
        q->z + h * (q->w * w.z + q->x * w.y - q->y * w.x),
    };
    float n2 = next.w * next.w + next.x * next.x + next.y * next.y + next.z * next.z;
    /* For a unit q, n2 = 1 + (h |w|)^2, so only an overflowing step fails here; normalising by its
       infinity would leave a zero quaternion that is finite but meaningless. */
    if (!isfinite(n2)) return ESTIMATOR_REJECTED;
    float inv = 1.0f / sqrtf(n2);
    next.w *= inv;
    next.x *= inv;
    next.y *= inv;
    next.z *= inv;
    if (has_heading) next = turn(next, turn_rad);

    state->attitude = next;
    state->gyro_bias_rad_s = bias;
    state->has_heading = has_heading;
    state->heading_error_rad = heading_error_rad;
    state->mag_age_s = mag_age_s;
    return ESTIMATOR_OK;
}
