#include <math.h>

#include "flight_core/position.h"

#define STANDARD_GRAVITY_M_S2 9.80665f
#define PI_F 3.14159265f
/* ICAO standard atmosphere (Doc 7488), troposphere, as the simulated barometer has it. */
#define ISA_SEA_LEVEL_PA 101325.0f
#define ISA_SEA_LEVEL_K 288.15f
#define ISA_LAPSE_K_M 0.0065f
/* R L / (g M), the pressure ratio's exponent in the altitude. */
#define ISA_EXPONENT (8.31432f * ISA_LAPSE_K_M / (STANDARD_GRAVITY_M_S2 * 0.0289644f))

static bool finite3(const Vec3 *v) {
    return isfinite(v->x) && isfinite(v->y) && isfinite(v->z);
}

static Vec3 cross(Vec3 a, Vec3 b) {
    Vec3 c = {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
    return c;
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

static bool side_on(float tau_s, float timeout_s) {
    return tau_s > 0.0f && isfinite(tau_s) && timeout_s > 0.0f && isfinite(timeout_s);
}

static bool good_pressure(float pressure_pa) {
    return pressure_pa > 0.0f && isfinite(pressure_pa);
}

/* ISA altitude above the reference, h(p) - h(ref) = T0/L (ref/P0)^n (1 - (p/ref)^n), with 1 - x^n
   taken through expm1 and log1p so that a few pascals off the reference keep their precision. Both
   pressures are good. */
static float altitude_above(float pressure_pa, float reference_pa) {
    float scale = (ISA_SEA_LEVEL_K / ISA_LAPSE_K_M) * powf(reference_pa / ISA_SEA_LEVEL_PA, ISA_EXPONENT);
    return -scale * expm1f(ISA_EXPONENT * log1pf((pressure_pa - reference_pa) / reference_pa));
}

/* One step of p' = v + k1 e, v' = a + b + k2 e, b' = k3 e on one axis, e the measured position less
   p, or 0 while it coasts. k1 = 3/tau, k2 = 3/tau^2 and k3 = 1/tau^3 put the error's three poles at
   -1/tau. The measurement is this tick's, so it corrects the prediction to this tick rather than the
   last tick's estimate, which would lead a moving quad by a tick. This discretisation is stable while
   dt/tau is under about 0.528, where its spectral radius reaches 1 (0.84 at 0.5), so a tau under 2 dt
   is taken as 2 dt. A step whose result would not be finite leaves the axis as it was. */
static void filter_axis(float *p, float *v, float *b, float accel, float measured, bool corrected, float tau_s,
                        float dt) {
    float c = 1.0f / fmaxf(tau_s, 2.0f * dt);
    float dv = (accel + *b) * dt;
    float predicted_p = *p + (*v + 0.5f * dv) * dt;
    float predicted_v = *v + dv;
    float e = corrected ? measured - predicted_p : 0.0f;
    float next_b = *b + c * c * c * e * dt;
    float next_v = predicted_v + 3.0f * c * c * e * dt;
    float next_p = predicted_p + 3.0f * c * e * dt;
    if (!isfinite(next_p) || !isfinite(next_v) || !isfinite(next_b)) return;
    *p = next_p;
    *v = next_v;
    *b = next_b;
}

/* Without the accelerometer, the axis carries on at its velocity. */
static void drift_axis(float *p, float v, float dt) {
    float next_p = *p + v * dt;
    if (isfinite(next_p)) *p = next_p;
}

void position_reset(PositionState *state) {
    *state = (PositionState){0};
}

static void window_add(PositionState *state, float pressure_pa) {
    if (state->window_count == 0) {
        state->window_first_pa = pressure_pa;
        state->window_sum_pa = 0.0f;
    } else {
        state->window_sum_pa += pressure_pa - state->window_first_pa;
    }
    state->window_count++;
}

/* The GPS side: home, the fix the filter corrects towards, and the acceleration. True when this fix
   reset north and east to itself. */
static bool take_fix(PositionState *state, const PositionParams *params, const GpsFix *fix, bool fresh, float dt) {
    PositionEstimate *estimate = &state->estimate;
    bool good = fresh && geo_latitude_valid(fix->latitude_bam) && finite3(&fix->velocity_m_s);
    if (!good) {
        state->fix_north_m += state->fix_velocity_m_s.x * dt;
        state->fix_east_m += state->fix_velocity_m_s.y * dt;
        return false;
    }
    if (!estimate->has_home) estimate->has_home = geo_reference(&estimate->home, fix->latitude_bam, fix->longitude_bam);
    Vec3 ned = geo_ned(&estimate->home, fix->latitude_bam, fix->longitude_bam, 0.0f);
    bool recent = state->has_fix && state->gps_age_s < params->gps_timeout_s;
    if (recent) {
        float interval = state->gps_age_s;
        const Vec3 *last = &state->fix_velocity_m_s;
        Vec3 raw = {(fix->velocity_m_s.x - last->x) / interval, (fix->velocity_m_s.y - last->y) / interval,
                    (fix->velocity_m_s.z - last->z) / interval};
        if (finite3(&raw)) {
            float cutoff = params->acceleration_cutoff_hz;
            float k = cutoff > 0.0f ? 1.0f - expf(-2.0f * PI_F * cutoff * interval) : 1.0f;
            /* The first change after a timeout primes the low-pass rather than rising from zero. */
            if (!state->acceleration_valid) k = 1.0f;
            Vec3 *a = &state->acceleration_m_s2;
            a->x += k * (raw.x - a->x);
            a->y += k * (raw.y - a->y);
            a->z += k * (raw.z - a->z);
            state->acceleration_valid = true;
        }
    } else {
        estimate->position_m.x = ned.x;
        estimate->position_m.y = ned.y;
        estimate->velocity_m_s.x = fix->velocity_m_s.x;
        estimate->velocity_m_s.y = fix->velocity_m_s.y;
        /* Even on the tick the timeout runs out, so the next fix primes the low-pass afresh. */
        state->acceleration_valid = false;
    }
    state->fix_north_m = ned.x;
    state->fix_east_m = ned.y;
    state->fix_velocity_m_s = fix->velocity_m_s;
    state->gps_age_s = 0.0f;
    state->has_fix = true;
    return !recent;
}

/* The barometer side: the reference and the altitude the filter corrects towards. True when this
   pressure reset down to itself. */
static bool take_pressure(PositionState *state, const PositionParams *params, float pressure_pa, bool fresh) {
    if (!fresh || !good_pressure(pressure_pa)) return false;
    float altitude = 0.0f;
    bool reset = true;
    if (!state->has_reference) {
        state->has_reference = true;
        state->reference_pa = pressure_pa;
    } else {
        altitude = altitude_above(pressure_pa, state->reference_pa);
        /* Far enough above a reference near 0 Pa it overflows, and the pressure is as good as none. */
        if (!isfinite(altitude)) return false;
        reset = !(state->has_pressure && state->baro_age_s < params->baro_timeout_s);
    }
    /* The vertical velocity carries on: only the altitude jumps. */
    if (reset) state->estimate.position_m.z = -altitude;
    state->baro_altitude_m = altitude;
    state->baro_age_s = 0.0f;
    state->has_pressure = true;
    return reset;
}

void position_update(PositionState *state, const PositionParams *params, const PositionInput *input, float dt) {
    if (!(dt > 0.0f) || !isfinite(dt)) return;
    PositionEstimate *estimate = &state->estimate;
    bool gps_on = side_on(params->horizontal_tau_s, params->gps_timeout_s);
    bool baro_on = side_on(params->vertical_tau_s, params->baro_timeout_s);
    if (state->gps_on && !gps_on) {
        estimate->horizontal_valid = false;
        state->acceleration_valid = false;
        state->has_fix = false;
    }
    if (state->baro_on && !baro_on) {
        estimate->vertical_valid = false;
        state->has_pressure = false;
        state->window_count = 0;
    }
    state->gps_on = gps_on;
    state->baro_on = baro_on;
    state->gps_age_s += dt;
    state->baro_age_s += dt;

    bool gps_fresh = input->gps_fresh && !input->rejected;
    bool pressure_fresh = input->pressure_fresh && !input->rejected;
    if (!input->aligned) {
        if (baro_on && pressure_fresh && good_pressure(input->pressure_pa)) {
            window_add(state, input->pressure_pa);
            state->baro_age_s = 0.0f;
            state->has_pressure = true;
        }
        if (input->window_empty) state->window_count = 0;
        return;
    }

    if (!state->started) {
        state->started = true;
        if (baro_on && pressure_fresh && good_pressure(input->pressure_pa)) {
            window_add(state, input->pressure_pa);
            state->baro_age_s = 0.0f;
            state->has_pressure = true;
            pressure_fresh = false;
        }
        /* A window without a pressure has no mean: 0/0 or x/0 is no good pressure either. Without a good
           mean the first good pressure after it is the reference. A side that is off holds no window,
           and down has stayed 0 without a reference. */
        float mean = state->window_first_pa + state->window_sum_pa / (float)state->window_count;
        if (good_pressure(mean)) {
            state->has_reference = true;
            state->reference_pa = mean;
        }
    }

    Vec3 accel = rotate(input->attitude, input->accel_m_s2);
    accel.z += STANDARD_GRAVITY_M_S2;

    if (gps_on) {
        bool reset = take_fix(state, params, &input->gps, gps_fresh, dt);
        bool valid = state->has_fix && state->gps_age_s < params->gps_timeout_s;
        estimate->horizontal_valid = valid;
        if (!valid) state->acceleration_valid = false;
        Vec3 *p = &estimate->position_m;
        Vec3 *v = &estimate->velocity_m_s;
        if (estimate->has_home && !reset) {
            if (input->rejected) {
                drift_axis(&p->x, v->x, dt);
                drift_axis(&p->y, v->y, dt);
            } else {
                float tau = params->horizontal_tau_s;
                filter_axis(&p->x, &v->x, &state->correction_m_s2.x, accel.x, state->fix_north_m, valid, tau, dt);
                filter_axis(&p->y, &v->y, &state->correction_m_s2.y, accel.y, state->fix_east_m, valid, tau, dt);
            }
        }
    }
    if (baro_on) {
        bool reset = take_pressure(state, params, input->pressure_pa, pressure_fresh);
        bool valid = state->has_reference && state->has_pressure && state->baro_age_s < params->baro_timeout_s;
        estimate->vertical_valid = valid;
        Vec3 *p = &estimate->position_m;
        Vec3 *v = &estimate->velocity_m_s;
        if (state->has_reference && !reset) {
            if (input->rejected) {
                drift_axis(&p->z, v->z, dt);
            } else {
                filter_axis(&p->z, &v->z, &state->correction_m_s2.z, accel.z, -state->baro_altitude_m, valid,
                            params->vertical_tau_s, dt);
            }
        }
    }
}
