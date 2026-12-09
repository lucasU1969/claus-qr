#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "joy_logic.h"
#include "config.h"

static bool tiene(const fsm_ev_t *evs, unsigned n, fsm_ev_t e)
{
    for (unsigned i = 0; i < n; i++) if (evs[i] == e) return true;
    return false;
}

static void test_ordenes(void)
{
    joy_state_t s;
    fsm_ev_t out[JOY_N_BOTONES];
    joy_init(&s);

    // Cada boton, su orden, solo al apretarlo.
    const struct { uint16_t b; fsm_ev_t e; } mapa[] = {
        { JOY_BTN_X,       FSM_EV_ORDEN_RC },
        { JOY_BTN_CIRCULO, FSM_EV_ORDEN_IDLE },
        { JOY_BTN_PS,      FSM_EV_ORDEN_ESTOP },
        { JOY_BTN_TRIANG,  FSM_EV_ORDEN_AUTO },
        { JOY_BTN_R1,      FSM_EV_ORDEN_VOLVER },
        { JOY_BTN_OPTIONS, FSM_EV_ORDEN_RESET },
    };
    for (unsigned i = 0; i < JOY_N_BOTONES; i++) {
        assert(joy_ordenes(&s, mapa[i].b, out) == 1 && out[0] == mapa[i].e);
        // Mantenido: nada.
        assert(joy_ordenes(&s, mapa[i].b, out) == 0);
        assert(joy_ordenes(&s, mapa[i].b, out) == 0);
        // Soltar: nada. Volver a apretar: otra vez.
        assert(joy_ordenes(&s, 0, out) == 0);
        assert(joy_ordenes(&s, mapa[i].b, out) == 1);
        assert(joy_ordenes(&s, 0, out) == 0);
    }

    // Todos juntos: todas, con la parada primero.
    uint16_t todos = 0;
    for (unsigned i = 0; i < JOY_N_BOTONES; i++) todos |= mapa[i].b;
    assert(joy_ordenes(&s, todos, out) == JOY_N_BOTONES);
    assert(out[0] == FSM_EV_ORDEN_ESTOP);
    for (unsigned i = 0; i < JOY_N_BOTONES; i++) {
        assert(tiene(out, JOY_N_BOTONES, mapa[i].e));
    }

    // Con uno mantenido, apretar otro da solo la del nuevo.
    joy_ordenes(&s, 0, out);
    joy_ordenes(&s, JOY_BTN_X, out);
    assert(joy_ordenes(&s, JOY_BTN_X | JOY_BTN_PS, out) == 1);
    assert(out[0] == FSM_EV_ORDEN_ESTOP);

    // Botones que el barco no usa: nada.
    joy_init(&s);
    assert(joy_ordenes(&s, (uint16_t)(1u << 12), out) == 0);
}

static void test_sticks(void)
{
    joy_state_t s;
    motor_cmd_t c;
    joy_init(&s);

    // Sticks sueltos: comando de cero en duty a los dos motores.
    joy_input_t in = {0};
    assert(!joy_activo(&in) && joy_stick_max(&in) == 0.0f);
    assert(joy_comando(&s, &in, 1000, &c));
    assert(!c.stop && c.set[0] && c.set[1]);
    assert(c.mode[0] == MOTOR_MODE_DUTY && c.mode[1] == MOTOR_MODE_DUTY);
    assert(c.value[0] == 0.0f && c.value[1] == 0.0f);

    // A lo sumo uno cada JOY_SEND_PERIOD_MS.
    assert(!joy_comando(&s, &in, 1000 + JOY_SEND_PERIOD_MS - 1, &c));
    assert(joy_comando(&s, &in, 1000 + JOY_SEND_PERIOD_MS, &c));

    // Dentro de la zona muerta sigue sin estar activo.
    in = (joy_input_t){ .lx = JOY_DEADZONE, .ly = -JOY_DEADZONE,
                        .rx = JOY_DEADZONE * 0.5f };
    assert(!joy_activo(&in));
    assert(fabsf(joy_stick_max(&in) - JOY_DEADZONE) < 1e-6f);

    // Cualquier eje afuera lo activa.
    for (int eje = 0; eje < 4; eje++) {
        in = (joy_input_t){0};
        float *v[] = { &in.lx, &in.ly, &in.rx, &in.ry };
        *v[eje] = -(JOY_DEADZONE + 0.05f);
        assert(joy_activo(&in));
        assert(fabsf(joy_stick_max(&in) - (JOY_DEADZONE + 0.05f)) < 1e-6f);
    }

    // A fondo adelante: los dos motores a JOY_DUTY_MAX.
    joy_init(&s);
    in = (joy_input_t){ .ly = 1.0f };
    assert(joy_comando(&s, &in, 0, &c));
    assert(c.value[0] == JOY_DUTY_MAX && c.value[1] == JOY_DUTY_MAX);

    // Valores raros: se recortan a 1 (o 0 si no son numeros).
    in = (joy_input_t){ .lx = 3.0f, .ly = NAN };
    assert(joy_stick_max(&in) == 1.0f);
}

int main(void)
{
    test_ordenes();
    test_sticks();
    printf("joy_logic: OK\n");
    return 0;
}
