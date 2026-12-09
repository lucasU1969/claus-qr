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

static float clamp_abs(float v)
{
    return fabsf(clamp1(v));
}

bool joy_activo(const joy_input_t *in)
{
    return joy_deadzone(in->lx) != 0.0f || joy_deadzone(in->ly) != 0.0f ||
           joy_deadzone(in->rx) != 0.0f || joy_deadzone(in->ry) != 0.0f;
}

float joy_stick_max(const joy_input_t *in)
{
    return fmaxf(fmaxf(clamp_abs(in->lx), clamp_abs(in->ly)),
                 fmaxf(clamp_abs(in->rx), clamp_abs(in->ry)));
}

void joy_init(joy_state_t *s)
{
    *s = (joy_state_t){0};
}

// En orden de prioridad: si se aprietan varios a la vez, la parada primero.
static const struct {
    uint16_t boton;
    fsm_ev_t orden;
} BOTONES[JOY_N_BOTONES] = {
    { JOY_BTN_PS,      FSM_EV_ORDEN_ESTOP },
    { JOY_BTN_CIRCULO, FSM_EV_ORDEN_IDLE },
    { JOY_BTN_X,       FSM_EV_ORDEN_RC },
    { JOY_BTN_TRIANG,  FSM_EV_ORDEN_AUTO },
    { JOY_BTN_R1,      FSM_EV_ORDEN_VOLVER },
    { JOY_BTN_OPTIONS, FSM_EV_ORDEN_RESET },
};

unsigned joy_ordenes(joy_state_t *s, uint16_t botones,
                     fsm_ev_t out[JOY_N_BOTONES])
{
    const uint16_t nuevos = (uint16_t)(botones & ~s->botones);
    s->botones = botones;
    unsigned n = 0;
    for (int i = 0; i < JOY_N_BOTONES; i++) {
        if (nuevos & BOTONES[i].boton) out[n++] = BOTONES[i].orden;
    }
    return n;
}

bool joy_comando(joy_state_t *s, const joy_input_t *in, uint32_t now_ms,
                 motor_cmd_t *out)
{
    if (s->sent && (now_ms - s->last_send_ms) < JOY_SEND_PERIOD_MS) {
        return false;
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
    return true;
}
