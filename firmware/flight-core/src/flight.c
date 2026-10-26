#include <math.h>

#include "flight_core/flight.h"

#define PI_F 3.14159265f

static float clamp01(float x) {
    if (!(x > 0.0f)) return 0.0f;
    if (x > 1.0f) return 1.0f;
    return x;
}

static bool finite3(const Vec3 *v) {
    return isfinite(v->x) && isfinite(v->y) && isfinite(v->z);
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

/* The tilt of a body-to-world attitude q = twist * swing, the twist about world down (the heading)
   and the swing about a horizontal axis. The twist is (w, 0, 0, z) normalised; upside down w and z
   vanish, any heading is as good, and q is already a horizontal half turn. */
static Quat swing_of(Quat q) {
    float n = sqrtf(q.w * q.w + q.z * q.z);
    if (!(n > 1e-6f)) return q;
    Quat twist = {q.w / n, 0.0f, 0.0f, q.z / n};
    return multiply(conjugate(twist), q);
}

/* The swing whose rotation vector is (roll, pitch, 0) on the heading's forward and right axes. */
static Quat swing_from(float roll, float pitch) {
    float angle = sqrtf(roll * roll + pitch * pitch);
    if (!(angle > 0.0f)) {
        Quat identity = {1.0f, 0.0f, 0.0f, 0.0f};
        return identity;
    }
    float s = sinf(0.5f * angle) / angle;
    Quat q = {cosf(0.5f * angle), roll * s, pitch * s, 0.0f};
    return q;
}

/* Axis times angle, the short way round: q and -q are the same rotation. */
static Vec3 rotation_vector(Quat q) {
    if (q.w < 0.0f) q = (Quat){-q.w, -q.x, -q.y, -q.z};
    float s = sqrtf(q.x * q.x + q.y * q.y + q.z * q.z);
    if (!(s > 0.0f)) return (Vec3){0.0f, 0.0f, 0.0f};
    float k = 2.0f * atan2f(s, q.w) / s;
    Vec3 v = {q.x * k, q.y * k, q.z * k};
    return v;
}

Vec3 flight_rate_setpoint(const Quat *attitude, const ControlTarget *target, const FlightParams *params) {
    /* The target keeps the estimate's heading, so from estimate to target the heading cancels and
       the error is swing* * target swing, whatever the heading. */
    Quat swing = swing_of(*attitude);
    Vec3 error = rotation_vector(multiply(conjugate(swing), swing_from(target->roll_rad, target->pitch_rad)));
    /* Limited through the gain, on an error norm of at most pi, so a gain whose product would
       overflow still asks for the limit. */
    float norm = sqrtf(error.x * error.x + error.y * error.y);
    float gain = params->angle_kp;
    float limit = params->tilt_rate_limit_rad_s;
    if (!(gain * norm <= limit)) gain = limit > 0.0f && norm > 0.0f ? limit / norm : 0.0f;
    Vec3 setpoint = {gain * error.x, gain * error.y, target->yaw_rate_rad_s};
    return setpoint;
}

void flight_mix(float throttle, const Vec3 *command, FlightOutput *out) {
    if (!(throttle > 0.0f)) {
        out->motor_front_left = out->motor_front_right = out->motor_rear_right = out->motor_rear_left = 0.0f;
        return;
    }
    float t = throttle < 1.0f ? throttle : 1.0f;
    /* Body FRD: roll raises the left pair, pitch the front pair, yaw the counter-clockwise pair,
       whose reaction turns the nose right. */
    float m[4] = {
        t + command->x + command->y - command->z,
        t - command->x + command->y + command->z,
        t - command->x - command->y - command->z,
        t + command->x - command->y + command->z,
    };
    float hi = fmaxf(fmaxf(m[0], m[1]), fmaxf(m[2], m[3]));
    float lo = fminf(fminf(m[0], m[1]), fminf(m[2], m[3]));
    /* All four shift together, so the differences that turn the quad survive at the expense of
       collective thrust; a spread wider than the range is centred and clips at both ends alike. */
    float shift = 0.0f;
    if (hi - lo > 1.0f) {
        shift = 0.5f - 0.5f * (hi + lo);
    } else if (hi > 1.0f) {
        shift = 1.0f - hi;
    } else if (lo < 0.0f) {
        shift = -lo;
    }
    out->motor_front_left = clamp01(m[0] + shift);
    out->motor_front_right = clamp01(m[1] + shift);
    out->motor_rear_right = clamp01(m[2] + shift);
    out->motor_rear_left = clamp01(m[3] + shift);
}

static Vec3 prime(FlightState *state, const Vec3 *rate) {
    state->rate_primed = true;
    state->last_rate_rad_s = *rate;
    state->rate_derivative_rad_s2 = (Vec3){0.0f, 0.0f, 0.0f};
    return state->rate_derivative_rad_s2;
}

/* The measured rate's derivative through a first-order low-pass, discretised exactly for a
   derivative held over the tick: gain 1 - e^(-2 pi fc dt). */
static Vec3 rate_derivative(FlightState *state, const Vec3 *rate, float cutoff_hz, float dt) {
    /* Unprimed, the last rate is stale (no rate loop ran since) or was never measured. */
    if (!state->rate_primed) return prime(state, rate);
    float k = cutoff_hz > 0.0f ? 1.0f - expf(-2.0f * PI_F * cutoff_hz * dt) : 1.0f;
    const Vec3 *last = &state->last_rate_rad_s;
    Vec3 d = state->rate_derivative_rad_s2;
    Vec3 next = {
        d.x + k * ((rate->x - last->x) / dt - d.x),
        d.y + k * ((rate->y - last->y) / dt - d.y),
        d.z + k * ((rate->z - last->z) / dt - d.z),
    };
    /* A dt small enough to overflow it primes again rather than holding D at infinity. */
    if (!finite3(&next)) return prime(state, rate);
    state->last_rate_rad_s = *rate;
    state->rate_derivative_rad_s2 = next;
    return next;
}

void flight_reset(FlightState *state) {
    pid_reset(&state->roll_rate);
    pid_reset(&state->pitch_rate);
    pid_reset(&state->yaw_rate);
    state->rate_primed = false;
    state->last_rate_rad_s = (Vec3){0.0f, 0.0f, 0.0f};
    state->rate_derivative_rad_s2 = (Vec3){0.0f, 0.0f, 0.0f};
    estimator_reset(&state->attitude);
    position_reset(&state->position);
    navigation_reset(&state->navigation);
    mission_reset(&state->mission);
    state->collective = 0.0f;
    state->tilt_target_roll_rad = 0.0f;
    state->tilt_target_pitch_rad = 0.0f;
}

bool flight_load_mission(FlightState *state, const Waypoint *items, uint32_t count, uint32_t current) {
    return mission_load(&state->mission, items, count, current);
}

static bool pilot_finite(const ControlTarget *target) {
    return isfinite(target->roll_rad) && isfinite(target->pitch_rad) && isfinite(target->yaw_rate_rad_s);
}

/* Whether this core flies the target's mode, with every field the mode reads finite. */
static bool target_flyable(const ControlTarget *target) {
    if (!isfinite(target->throttle)) return false;
    switch (target->mode) {
    case FLIGHT_MODE_ANGLE:
        return pilot_finite(target);
    case FLIGHT_MODE_ALTITUDE:
        return pilot_finite(target) && isfinite(target->climb_rate_m_s);
    case FLIGHT_MODE_POSITION:
        return geo_latitude_valid(target->latitude_bam) && isfinite(target->altitude_m) &&
               isfinite(target->heading_rad);
    case FLIGHT_MODE_MISSION:
        return true;
    default:
        return false;
    }
}

static void stop_motors(FlightState *state, FlightOutput *out) {
    out->motor_front_left = out->motor_front_right = out->motor_rear_right = out->motor_rear_left = 0.0f;
    out->collective = 0.0f;
    state->collective = 0.0f;
    state->tilt_target_roll_rad = 0.0f;
    state->tilt_target_pitch_rad = 0.0f;
}

static NavigationCommand navigate(FlightState *state, const FlightParams *params, const ControlTarget *target,
                                  float dt) {
    const PositionEstimate *estimate = &state->position.estimate;
    NavigationTarget goal = {
        .mode = target->mode,
        .roll_rad = target->roll_rad,
        .pitch_rad = target->pitch_rad,
        .yaw_rate_rad_s = target->yaw_rate_rad_s,
        .climb_rate_m_s = target->climb_rate_m_s,
        /* Without home only its altitude is read, which needs no reference. */
        .position_m = geo_ned(&estimate->home, target->latitude_bam, target->longitude_bam, target->altitude_m),
        .heading_rad = target->heading_rad,
    };
    if (target->mode == FLIGHT_MODE_MISSION) {
        bool entering = state->navigation.mode != FLIGHT_MODE_MISSION;
        MissionGoal leg = mission_update(&state->mission, estimate, navigation_heading(&state->attitude.attitude),
                                         state->attitude.has_heading, params->navigation.acceptance_radius_m,
                                         entering);
        goal.position_m = leg.position_m;
        goal.heading_rad = leg.heading_rad;
    }
    NavigationInput input = {
        .attitude = state->attitude.attitude,
        .has_heading = state->attitude.has_heading,
        .position = *estimate,
        .collective = state->collective,
        .tilt_roll_rad = state->tilt_target_roll_rad,
        .tilt_pitch_rad = state->tilt_target_pitch_rad,
    };
    return navigation_update(&state->navigation, &params->navigation, &goal, &input, dt);
}

FlightOutput flight_update(FlightState *state, const FlightParams *params, const SensorFrame *sensors,
                           const ControlTarget *target, float dt) {
    FlightOutput out = {0};

    EstimatorInput input = {
        .gyro_rad_s = sensors->gyro_rad_s,
        .accel_m_s2 = sensors->accel_m_s2,
        .mag_ut = sensors->mag_ut,
        .mag_fresh = (sensors->fresh & SENSOR_FRESH_MAG) != 0,
        .acceleration_m_s2 = state->position.acceleration_m_s2,
        .has_acceleration = state->position.acceleration_valid,
    };
    EstimatorStatus status = estimator_update(&state->attitude, &params->attitude, &input, dt);
    /* A frame the attitude estimator rejects still passes its time, so the position timeouts and the
       interval between fixes keep to it. */
    PositionInput position = {
        .attitude = state->attitude.attitude,
        .aligned = state->attitude.aligned,
        .window_empty = state->attitude.window_count == 0,
        .accel_m_s2 = sensors->accel_m_s2,
        .pressure_pa = sensors->pressure_pa,
        .pressure_fresh = (sensors->fresh & SENSOR_FRESH_BARO) != 0,
        .gps = sensors->gps,
        .gps_fresh = (sensors->fresh & SENSOR_FRESH_GPS) != 0,
        .rejected = status == ESTIMATOR_REJECTED,
    };
    position_update(&state->position, &params->position, &position, dt);
    out.attitude = state->attitude.attitude;
    out.gyro_bias_rad_s = state->attitude.gyro_bias_rad_s;
    const PositionEstimate *estimate = &state->position.estimate;
    out.position_m = estimate->position_m;
    out.velocity_m_s = estimate->velocity_m_s;
    if (estimate->has_home) {
        out.home_latitude_bam = estimate->home.latitude_bam;
        out.home_longitude_bam = estimate->home.longitude_bam;
    }
    out.mission_index = state->mission.index;

    if (!state->attitude.has_heading) out.flags = FLIGHT_FLAG_NO_HEADING;
    if (!estimate->vertical_valid) out.flags |= FLIGHT_FLAG_NO_ALTITUDE;
    if (!estimate->horizontal_valid) out.flags |= FLIGHT_FLAG_NO_POSITION;
    bool failsafe = status == ESTIMATOR_REJECTED || !target_flyable(target);
    if (failsafe) out.flags |= FLIGHT_FLAG_FAILSAFE;
    /* A core that does not know its attitude never spins the motors, failsafe or not. */
    if (!state->attitude.aligned) {
        out.flags |= FLIGHT_FLAG_UNALIGNED;
        stop_motors(state, &out);
        return out;
    }
    /* Zero throttle stands in for disarmed until arming exists (M6/M7), in every mode. Failsafe comes
       before it: the PIDs stay as they were whatever the throttle. */
    bool throttle_on = target->throttle > 0.0f && isfinite(target->throttle);
    if (failsafe) {
        state->rate_primed = false;
        if (!throttle_on) {
            stop_motors(state, &out);
            return out;
        }
        /* Outside ANGLE the throttle only switches the motors on, so the collective it held stays. */
        float collective = target->mode == FLIGHT_MODE_ANGLE ? clamp01(target->throttle) : state->collective;
        out.motor_front_left = out.motor_front_right = out.motor_rear_right = out.motor_rear_left = collective;
        out.collective = state->collective = collective;
        return out;
    }
    /* Nothing winds up while the motors are off to kick them on the way back. */
    if (!throttle_on) {
        pid_reset(&state->roll_rate);
        pid_reset(&state->pitch_rate);
        pid_reset(&state->yaw_rate);
        state->rate_primed = false;
        navigation_reset(&state->navigation);
        stop_motors(state, &out);
        return out;
    }

    ControlTarget angle = *target;
    float collective = clamp01(target->throttle);
    if (target->mode == FLIGHT_MODE_ANGLE) {
        /* So that entering a navigation mode primes its loops. */
        navigation_reset(&state->navigation);
    } else {
        NavigationCommand command = navigate(state, params, target, dt);
        angle.roll_rad = command.roll_rad;
        angle.pitch_rad = command.pitch_rad;
        angle.yaw_rate_rad_s = command.yaw_rate_rad_s;
        collective = command.collective;
        out.velocity_setpoint_m_s = command.velocity_setpoint_m_s;
        out.acceleration_setpoint_m_s2 = command.acceleration_setpoint_m_s2;
        out.heading_target_rad = command.heading_target_rad;
        out.mission_index = state->mission.index;
    }

    Vec3 setpoint = flight_rate_setpoint(&state->attitude.attitude, &angle, params);
    const Vec3 *bias = &state->attitude.gyro_bias_rad_s;
    Vec3 rate = {sensors->gyro_rad_s.x - bias->x, sensors->gyro_rad_s.y - bias->y,
                 sensors->gyro_rad_s.z - bias->z};
    Vec3 derivative = rate_derivative(state, &rate, params->d_cutoff_hz, dt);
    out.rate_setpoint_rad_s = setpoint;
    out.roll_rate_pid = pid_update(&state->roll_rate, &params->roll_rate, setpoint.x - rate.x, derivative.x, dt);
    out.pitch_rate_pid = pid_update(&state->pitch_rate, &params->pitch_rate, setpoint.y - rate.y, derivative.y, dt);
    out.yaw_rate_pid = pid_update(&state->yaw_rate, &params->yaw_rate, setpoint.z - rate.z, derivative.z, dt);

    out.tilt_target_roll_rad = state->tilt_target_roll_rad = angle.roll_rad;
    out.tilt_target_pitch_rad = state->tilt_target_pitch_rad = angle.pitch_rad;

    Vec3 command = {out.roll_rate_pid.out, out.pitch_rate_pid.out, out.yaw_rate_pid.out};
    flight_mix(collective, &command, &out);
    out.collective = state->collective = collective;
    return out;
}
