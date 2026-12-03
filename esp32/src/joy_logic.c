#include "joy_logic.h"
#include "config.h"

#include <math.h>

static float clamp1(float v)
{
    if (!isfinite(v)) return 0.0f;
    return v > 1.0f ? 1.0f : (v < -1.0f ? -1.0f : v);
}

float joy_deadzone(float v)
{
    v = clamp1(v);
    float mag = fabsf(v);
    if (mag <= JOY_DEADZONE) return 0.0f;
    float out = (mag - JOY_DEADZONE) / (1.0f - JOY_DEADZONE);
    return v > 0.0f ? out : -out;
}

// Arcade: throttle adelante/atras, turn > 0 gira a la derecha (el motor A, el
// izquierdo, empuja mas). Si alguno se pasa de 1 se escalan los dos, para no
// perder el giro a fondo.
void joy_mix(float throttle, float turn, float *a, float *b)
{
    float l = throttle + turn;
    float r = throttle - turn;
    float m = fmaxf(fabsf(l), fabsf(r));
    if (m > 1.0f) {
        l /= m;
        r /= m;
    }
    *a = l;
    *b = r;
}

// Por debajo de JOY_DUTY_MIN el motor no arranca: el recorrido util del stick
// se reparte entre JOY_DUTY_MIN y JOY_DUTY_MAX.
float joy_to_duty(float v)
{
    v = clamp1(v);
    float mag = fabsf(v);
    if (mag < JOY_MIX_EPS) return 0.0f;
    float duty = JOY_DUTY_MIN + (JOY_DUTY_MAX - JOY_DUTY_MIN) * mag;
    return v > 0.0f ? duty : -duty;
}

static bool centered(const joy_input_t *in)
{
    return joy_deadzone(in->lx) == 0.0f && joy_deadzone(in->ly) == 0.0f &&
           joy_deadzone(in->rx) == 0.0f && joy_deadzone(in->ry) == 0.0f;
}

void joy_init(joy_state_t *s)
{
    *s = (joy_state_t){0};
}

joy_action_t joy_update(joy_state_t *s, const joy_input_t *in,
                        uint32_t now_ms, motor_cmd_t *out)
{
    if (in->disarm) {
        bool was = s->armed;
        s->armed = false;
        return was ? JOY_STOP : JOY_NONE;
    }
    if (!s->armed) {
        if (!in->arm || !centered(in)) return JOY_NONE;
        s->armed = true;
        s->sent  = false;
    }
    if (s->sent && (now_ms - s->last_send_ms) < JOY_SEND_PERIOD_MS) {
        return JOY_NONE;
    }

    float a, b;
#if JOY_MODE_TANK
    a = joy_deadzone(in->ly);
    b = joy_deadzone(in->ry);
#else
    joy_mix(joy_deadzone(in->ly), joy_deadzone(in->rx), &a, &b);
#endif
#if JOY_SWAP_MOTORS
    float t = a; a = b; b = t;
#endif

    *out = (motor_cmd_t){0};
    for (int i = 0; i < MOTOR_COUNT; i++) {
        out->set[i]  = true;
        out->mode[i] = MOTOR_MODE_DUTY;
    }
    out->value[0] = joy_to_duty(a);
    out->value[1] = joy_to_duty(b);

    s->sent         = true;
    s->last_send_ms = now_ms;
    return JOY_APPLY;
}

joy_action_t joy_disconnect(joy_state_t *s)
{
    bool was = s->armed;
    joy_init(s);
    return was ? JOY_STOP : JOY_NONE;
}
