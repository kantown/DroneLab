#include <math.h>

#include "flight_core/navigation.h"

#define STANDARD_GRAVITY_M_S2 9.80665f
#define PI_F 3.14159265f

static float clamp01(float x) {
    if (!(x > 0.0f)) return 0.0f;
    if (x > 1.0f) return 1.0f;
    return x;
}

static float clampf(float x, float lo, float hi) {
    if (x > hi) return hi;
    if (x < lo) return lo;
    return x;
}

static float dot(Vec3 a, Vec3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

/* Scales (x, y) down to at most `limit` long, keeping its direction. */
static void limit_length(float *x, float *y, float limit) {
    float n = sqrtf(*x * *x + *y * *y);
    if (n > limit) {
        float k = limit / n;
        *x *= k;
        *y *= k;
    }
}

/* Forward on the estimated heading's axes is (c, s) north and east. The heading is the attitude's
   turn about world down, q = twist * swing, as the angle loop takes it: upside down the twist
   vanishes and any heading is as good. */
typedef struct {
    float c;
    float s;
} Heading;

static Heading heading_of(const Quat *q) {
    Heading h = {1.0f, 0.0f};
    float n = sqrtf(q->w * q->w + q->z * q->z);
    if (n > 1e-6f) {
        float w = q->w / n;
        float z = q->z / n;
        h.c = w * w - z * z;
        h.s = 2.0f * w * z;
    }
    return h;
}

float navigation_heading(const Quat *attitude) {
    Heading h = heading_of(attitude);
    return atan2f(h.s, h.c);
}

/* The estimate's body down, on the heading's axes. */
static Vec3 estimate_down(const Quat *q, Heading h) {
    float north = 2.0f * (q->x * q->z + q->w * q->y);
    float east = 2.0f * (q->y * q->z - q->w * q->x);
    Vec3 d = {h.c * north + h.s * east, h.c * east - h.s * north, 1.0f - 2.0f * (q->x * q->x + q->y * q->y)};
    return d;
}

/* Body down, on the heading's axes, under the tilt with rotation vector (roll, pitch, 0) there. */
static Vec3 body_down(float roll, float pitch) {
    Vec3 d = {0.0f, 0.0f, 1.0f};
    float angle = sqrtf(roll * roll + pitch * pitch);
    if (angle > 0.0f) {
        float k = sinf(angle) / angle;
        d = (Vec3){pitch * k, -roll * k, cosf(angle)};
    }
    return d;
}

/* The tilt from level, the short way, that points body down along d on the heading's axes. */
static void tilt_toward(Vec3 d, float *roll, float *pitch) {
    *roll = 0.0f;
    *pitch = 0.0f;
    float s = sqrtf(d.x * d.x + d.y * d.y);
    if (s > 0.0f) {
        float k = atan2f(s, d.z) / s;
        *roll = -d.y * k;
        *pitch = d.x * k;
    }
}

/* Sets the integrator so that, without integrating, the output is `out` as far as its limits let it. */
static void prime(PidState *pid, const PidParams *params, float error, float out) {
    float i = out - params->kp * error;
    pid->i_term = isfinite(i) ? clampf(i, -params->i_limit, params->i_limit) : 0.0f;
}

void navigation_reset(NavigationState *state) {
    pid_reset(&state->velocity_north);
    pid_reset(&state->velocity_east);
    pid_reset(&state->climb);
    state->mode = FLIGHT_MODE_ANGLE;
    state->horizontal_running = false;
    state->vertical_running = false;
    state->altitude_target_m = 0.0f;
}

NavigationCommand navigation_update(NavigationState *state, const NavigationParams *params,
                                    const NavigationTarget *target, const NavigationInput *input, float dt) {
    NavigationCommand out = {0};
    if (target->mode != state->mode) {
        state->mode = target->mode;
        state->horizontal_running = false;
        state->vertical_running = false;
    }
    bool pilot = target->mode == FLIGHT_MODE_ALTITUDE;
    const PositionEstimate *estimate = &input->position;
    Heading heading = heading_of(&input->attitude);

    if (pilot) {
        out.yaw_rate_rad_s = target->yaw_rate_rad_s;
    } else if (input->has_heading) {
        float error = remainderf(target->heading_rad - atan2f(heading.s, heading.c), 2.0f * PI_F);
        float limit = params->max_yaw_rate_rad_s;
        out.yaw_rate_rad_s = clampf(params->heading_kp * error, -limit, limit);
        out.heading_target_rad = target->heading_rad;
    }

    if (!estimate->vertical_valid) {
        /* The last collective carries a tilt's 1/cos and the climb loop's transient, so held level it
           would climb or sink without end. Level, the hover throttle carries the weight. */
        state->horizontal_running = false;
        state->vertical_running = false;
        out.collective = clamp01(params->hover_throttle);
        return out;
    }

    bool horizontal = !pilot && input->has_heading && estimate->has_home && estimate->horizontal_valid;
    float roll = 0.0f;
    float pitch = 0.0f;
    if (pilot) {
        roll = target->roll_rad;
        pitch = target->pitch_rad;
    } else if (horizontal) {
        /* What the loop takes over if it starts; running, it sets its own below. */
        roll = input->tilt_roll_rad;
        pitch = input->tilt_pitch_rad;
        limit_length(&roll, &pitch, params->max_tilt_rad);
    }
    Vec3 down = body_down(roll, pitch);
    Vec3 current = estimate_down(&input->attitude, heading);
    /* The tilt's cosine, floored at the maximum tilt's so a pilot tilt near 90 degrees does not ask
       for full collective. */
    float vertical = fmaxf(down.z, cosf(params->max_tilt_rad));

    float altitude = -estimate->position_m.z;
    if (pilot) {
        if (!state->vertical_running) state->altitude_target_m = altitude;
        float rate = clampf(target->climb_rate_m_s, -params->max_descent_m_s, params->max_climb_m_s);
        state->altitude_target_m += rate * dt;
    }
    float altitude_target = pilot ? state->altitude_target_m : -target->position_m.z;
    float climb_setpoint =
        clampf(params->altitude_kp * (altitude_target - altitude), -params->max_descent_m_s, params->max_climb_m_s);
    float climb_error = climb_setpoint + estimate->velocity_m_s.z;
    float climb_dt = dt;
    if (!state->vertical_running) {
        float last = input->collective > 0.0f ? input->collective : params->hover_throttle;
        /* Thrust along the current body z per unit of vertical thrust. */
        float support = dot(down, current) / vertical;
        float up = support > 0.0f ? STANDARD_GRAVITY_M_S2 * last / (params->hover_throttle * support) -
                                        STANDARD_GRAVITY_M_S2
                                  : 0.0f;
        prime(&state->climb, &params->climb, climb_error, up);
        climb_dt = 0.0f;
    }
    /* There is no acceleration estimate for D to act on, so kd does nothing in these loops. */
    float down_acceleration = fminf(-pid_update(&state->climb, &params->climb, climb_error, 0.0f, climb_dt).out,
                                    params->max_descent_acceleration_m_s2);
    float lift = STANDARD_GRAVITY_M_S2 - down_acceleration;
    out.velocity_setpoint_m_s.z = -climb_setpoint;
    out.acceleration_setpoint_m_s2.z = down_acceleration;

    /* Minus the thrust per unit mass, on the heading's axes: along body down. */
    float scale = lift / vertical;
    Vec3 along = {down.x * scale, down.y * scale, down.z * scale};
    if (horizontal) {
        float north = params->position_kp * (target->position_m.x - estimate->position_m.x);
        float east = params->position_kp * (target->position_m.y - estimate->position_m.y);
        limit_length(&north, &east, params->max_speed_m_s);
        float north_error = north - estimate->velocity_m_s.x;
        float east_error = east - estimate->velocity_m_s.y;
        float horizontal_dt = dt;
        if (!state->horizontal_running) {
            /* With the vertical acceleration, this one points the thrust along the primed tilt. */
            float forward = -lift * down.x / down.z;
            float right = -lift * down.y / down.z;
            prime(&state->velocity_north, &params->velocity, north_error, heading.c * forward - heading.s * right);
            prime(&state->velocity_east, &params->velocity, east_error, heading.s * forward + heading.c * right);
            horizontal_dt = 0.0f;
        }
        float north_acceleration =
            pid_update(&state->velocity_north, &params->velocity, north_error, 0.0f, horizontal_dt).out;
        float east_acceleration =
            pid_update(&state->velocity_east, &params->velocity, east_error, 0.0f, horizontal_dt).out;
        limit_length(&north_acceleration, &east_acceleration, lift * tanf(params->max_tilt_rad));
        out.velocity_setpoint_m_s.x = north;
        out.velocity_setpoint_m_s.y = east;
        out.acceleration_setpoint_m_s2.x = north_acceleration;
        out.acceleration_setpoint_m_s2.y = east_acceleration;
        along = (Vec3){-(heading.c * north_acceleration + heading.s * east_acceleration),
                       heading.s * north_acceleration - heading.c * east_acceleration, lift};
        tilt_toward(along, &roll, &pitch);
    }
    state->vertical_running = true;
    state->horizontal_running = horizontal;

    out.roll_rad = roll;
    out.pitch_rad = pitch;
    float collective = dot(along, current) * params->hover_throttle / STANDARD_GRAVITY_M_S2;
    out.collective = clamp01(fmaxf(collective, params->min_collective));
    return out;
}
