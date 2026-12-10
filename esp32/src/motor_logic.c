#include "motor_logic.h"
#include "config.h"

#include <math.h>

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static int signf_i(float v)
{
    return (v > 0.0f) - (v < 0.0f);
}

float curve_duty_from_rpm(const motor_curve_t *c, float rpm)
{
    if (rpm <= 0.0f) return 0.0f;
    const curve_point_t *p = c->points;
    if (rpm <= p[0].rpm) return p[0].duty_pct;

    for (size_t i = 1; i < c->len; i++) {
        if (rpm <= p[i].rpm) {
            float t = (rpm - p[i - 1].rpm) / (p[i].rpm - p[i - 1].rpm);
            return p[i - 1].duty_pct + t * (p[i].duty_pct - p[i - 1].duty_pct);
        }
    }
    return p[c->len - 1].duty_pct;
}

float curve_rpm_from_duty(const motor_curve_t *c, float duty_pct)
{
    const curve_point_t *p = c->points;
    if (duty_pct < p[0].duty_pct) return 0.0f;

    for (size_t i = 1; i < c->len; i++) {
        if (duty_pct <= p[i].duty_pct) {
            float t = (duty_pct - p[i - 1].duty_pct) /
                      (p[i].duty_pct - p[i - 1].duty_pct);
            return p[i - 1].rpm + t * (p[i].rpm - p[i - 1].rpm);
        }
    }
    return p[c->len - 1].rpm;
}

void motor_channel_init(motor_channel_t *ch, const motor_curve_t *curve)
{
    *ch = (motor_channel_t){ .curve = curve, .mode = MOTOR_MODE_RPM };
}

// Convierte el valor de la rampa al cambiar de modo, para no dar un salto.
static float convert(const motor_curve_t *c, motor_mode_t to, float v)
{
    float mag = (to == MOTOR_MODE_DUTY) ? curve_duty_from_rpm(c, fabsf(v))
                                        : curve_rpm_from_duty(c, fabsf(v));
    return (float)signf_i(v) * mag;
}

void motor_channel_command(motor_channel_t *ch, motor_mode_t mode,
                           float value, uint32_t now_ms)
{
    if (!isfinite(value)) return;

    if (mode != ch->mode) {
        ch->ramped = convert(ch->curve, mode, ch->ramped);
        ch->mode   = mode;
    }

    float mag = fabsf(value);
    if (mode == MOTOR_MODE_DUTY) {
        mag = clampf(mag, 0.0f, MOTOR_MAX_DUTY_PCT);
    } else if (mag > 0.0f) {
        const curve_point_t *p = ch->curve->points;
        mag = clampf(mag, p[0].rpm, p[ch->curve->len - 1].rpm);
    }

    ch->target      = (float)signf_i(value) * mag;
    ch->last_cmd_ms = now_ms;
    ch->armed       = true;
    ch->timed_out   = false;
}

void motor_channel_stop(motor_channel_t *ch)
{
    ch->target    = 0.0f;
    ch->ramped    = 0.0f;
    ch->armed     = false;
    ch->timed_out = false;
}

motor_output_t motor_channel_step(motor_channel_t *ch,
                                  uint32_t now_ms, uint32_t dt_ms)
{
    if (ch->armed && (now_ms - ch->last_cmd_ms) >= CMD_TIMEOUT_MS) {
        motor_channel_stop(ch);
        ch->timed_out = true;
    }

    float rate = (ch->mode == MOTOR_MODE_DUTY) ? RAMP_DUTY_PER_S
                                               : RAMP_RPM_PER_S;
    float step = rate * (float)dt_ms / 1000.0f;
    float next = ch->ramped + clampf(ch->target - ch->ramped, -step, step);

    // Un cruce por cero siempre pasa por cero.
    if (next * ch->ramped < 0.0f) next = 0.0f;

    // Pausa antes de alimentar el motor en el sentido contrario.
    int dir = signf_i(next);
    if (dir != 0 && ch->last_dir != 0 && dir != ch->last_dir &&
        (now_ms - ch->last_run_ms) < REVERSE_HOLD_MS) {
        next = 0.0f;
        dir  = 0;
    }
    ch->ramped = next;

    float duty, rpm;
    if (ch->mode == MOTOR_MODE_DUTY) {
        duty = fabsf(next);
        rpm  = curve_rpm_from_duty(ch->curve, duty);
    } else {
        duty = clampf(curve_duty_from_rpm(ch->curve, fabsf(next)),
                      0.0f, MOTOR_MAX_DUTY_PCT);
        rpm  = curve_rpm_from_duty(ch->curve, duty);
    }

    if (duty > 0.0f) {
        ch->last_dir    = dir;
        ch->last_run_ms = now_ms;
    }

    return (motor_output_t){
        .duty_pct = (float)dir * duty,
        .rpm_est  = (float)dir * rpm,
        .rpm_ref  = (ch->mode == MOTOR_MODE_RPM) ? next : 0.0f,
    };
}
