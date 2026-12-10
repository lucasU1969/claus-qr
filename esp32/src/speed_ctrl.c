#include "speed_ctrl.h"
#include "config.h"

#include <math.h>

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void speed_pi_reset(speed_pi_t *pi)
{
    *pi = (speed_pi_t){0};
}

float speed_pi_step(speed_pi_t *pi, const speed_pi_params_t *prm,
                    const motor_curve_t *curve, float rpm_ref,
                    float meas_rpm, float dt_s)
{
    int dir = (rpm_ref > 0.0f) - (rpm_ref < 0.0f);
    float meas = (float)dir * meas_rpm;

    // Sin referencia (parado, o en la pausa al invertir) o cambio de sentido:
    // el integrador arranca de cero, y el modelo desde lo que gira el motor.
    if (dir == 0 || dir != pi->dir) {
        speed_pi_reset(pi);
        pi->rm = fmaxf(meas, 0.0f);
    }
    pi->dir = dir;
    if (dir == 0) return 0.0f;

    // Arrancando, la rampa pasa por debajo de la rpm minima de la curva, pero
    // el feedforward ya es el duty de arranque: la referencia tiene que ser
    // coherente con el, o el PI frenaria el motor hasta la zona muerta.
    float ref = fmaxf(fabsf(rpm_ref), curve->points[0].rpm);

    if (prm->tau_ref_s > 0.0f) {
        pi->rm += (ref - pi->rm) * dt_s / (prm->tau_ref_s + dt_s);
    } else {
        pi->rm = ref;
    }
    float e = pi->rm - meas;
    float ff = curve_duty_from_rpm(curve, ref);
    float p = prm->kp * e;

    // Anti-windup: no integrar si el duty ya esta recortado y el error empuja
    // a recortarlo mas.
    float u_prev = ff + p + pi->i;
    bool push_up   = u_prev >= prm->duty_max && e > 0.0f;
    bool push_down = u_prev <= 0.0f && e < 0.0f;
    if (!push_up && !push_down) {
        pi->i = clampf(pi->i + prm->ki * e * dt_s, -prm->i_max, prm->i_max);
    }

    float u = ff + p + pi->i;
    float duty = clampf(u, 0.0f, prm->duty_max);

    pi->ref = ref;
    pi->e = e;
    pi->ff = ff;
    pi->p = p;
    pi->saturated = duty != u;
    return (float)dir * duty;
}

void speed_loop_gate_init(speed_loop_gate_t *g)
{
    *g = (speed_loop_gate_t){ .state = SPEED_LOOP_OPEN };
}

speed_loop_state_t speed_loop_gate_update(speed_loop_gate_t *g, bool requested,
                                          const bool enc_ok[], int n,
                                          uint32_t now_ms)
{
    bool healthy = n > 0;
    for (int i = 0; i < n; i++) healthy = healthy && enc_ok[i];

    if (!healthy) {
        g->healthy = false;
    } else if (!g->healthy) {
        g->healthy = true;
        g->healthy_since_ms = now_ms;
    }

    if (!requested) {
        g->state = SPEED_LOOP_OPEN;
    } else if (g->healthy &&
               (uint32_t)(now_ms - g->healthy_since_ms) >= SPEED_REENTER_MS) {
        g->state = SPEED_LOOP_CLOSED;
    } else {
        g->state = SPEED_LOOP_OPEN_FAULT;
    }
    return g->state;
}

const char *speed_loop_state_name(speed_loop_state_t s)
{
    switch (s) {
    case SPEED_LOOP_OPEN:       return "abierto";
    case SPEED_LOOP_CLOSED:     return "cerrado";
    case SPEED_LOOP_OPEN_FAULT: return "abierto_falla";
    default:                    return "?";
    }
}

float speed_ctrl_duty(speed_pi_t *pi, const speed_pi_params_t *prm,
                      const motor_curve_t *curve, speed_loop_state_t gate,
                      motor_mode_t mode, const motor_output_t *out,
                      float meas_rpm, float dt_s,
                      speed_loop_state_t *motor_loop)
{
    if (gate == SPEED_LOOP_CLOSED && mode == MOTOR_MODE_RPM) {
        *motor_loop = SPEED_LOOP_CLOSED;
        return speed_pi_step(pi, prm, curve, out->rpm_ref, meas_rpm, dt_s);
    }
    speed_pi_reset(pi);
    *motor_loop = (gate == SPEED_LOOP_CLOSED) ? SPEED_LOOP_OPEN : gate;
    return out->duty_pct;
}
