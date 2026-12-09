#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "fsm_logic.h"

// Entradas con todo en orden: cualquier guarda se cumple.
static fsm_entradas_t todo_ok(void)
{
    return (fsm_entradas_t){
        .joy_conectado = true, .joy_en_reposo = true, .mqtt_conectado = true,
        .imu_ok = true, .sonar_izq_ok = true, .sonar_frente_ok = true,
        .bat = BAT_OK,
    };
}

static uint32_t s_t;

// Manda un evento y devuelve si se aplico una fila.
static bool enviar(fsm_t *f, fsm_ev_t tipo, fsm_origen_t o,
                   const fsm_entradas_t *in)
{
    fsm_evento_t ev = { .tipo = tipo, .origen = o };
    return fsm_step(f, &ev, in, s_t += 20, NULL);
}

static bool ev_int(fsm_t *f, fsm_ev_t tipo, const fsm_entradas_t *in)
{
    return enviar(f, tipo, FSM_ORIGEN_INTERNO, in);
}

static bool ev_joy(fsm_t *f, fsm_ev_t tipo, const fsm_entradas_t *in)
{
    return enviar(f, tipo, FSM_ORIGEN_JOYSTICK, in);
}

// Pone la FSM en un estado por el camino normal.
static void llevar_a(fsm_t *f, fsm_estado_t destino)
{
    const fsm_entradas_t ok = todo_ok();
    fsm_init(f, 0);
    if (destino == FSM_INIT) return;
    if (destino == FSM_ERROR) { ev_int(f, FSM_EV_AUTOTEST_FALLA, &ok); return; }
    ev_int(f, FSM_EV_AUTOTEST_OK, &ok);
    switch (destino) {
    case FSM_IDLE: break;
    case FSM_RC:   ev_joy(f, FSM_EV_ORDEN_RC, &ok); break;
    case FSM_AUTO: ev_joy(f, FSM_EV_ORDEN_AUTO, &ok); break;
    case FSM_SAFE: ev_joy(f, FSM_EV_ORDEN_ESTOP, &ok); break;
    default: assert(0);
    }
    assert(f->estado == destino);
}

static void test_tabla(void)
{
    unsigned n;
    const fsm_fila_t *t = fsm_tabla(&n);
    const uint16_t todos = (uint16_t)(FSM_BIT(FSM_N_ESTADOS) - 1u);
    assert(n > 0);

    bool evento_usado[FSM_N_EVENTOS] = {0};
    uint16_t con_salida = 0;
    for (unsigned i = 0; i < n; i++) {
        assert(t[i].desde != 0 && (t[i].desde & ~todos) == 0);
        assert((unsigned)t[i].evento < FSM_N_EVENTOS);
        assert((unsigned)t[i].hacia < FSM_N_ESTADOS);
        evento_usado[t[i].evento] = true;

        // Pedir volver: solo en AUTO y sin cambiar de estado. Cualquier otra
        // fila cambia de estado (salvo una falla de sistema estando en
        // ERROR, que solo cambia la causa).
        if (t[i].accion == FSM_ACC_VOLVER) {
            assert(t[i].desde == FSM_BIT(FSM_AUTO) && t[i].hacia == FSM_AUTO);
            assert(t[i].causa == FSM_CAUSA_NINGUNA);
        } else {
            assert(t[i].accion == FSM_ACC_NINGUNA);
            if (t[i].evento != FSM_EV_FALLA_SISTEMA) {
                assert(!(t[i].desde & FSM_BIT(t[i].hacia)));
            }
            con_salida |= t[i].desde;
        }

        // Se entra a ERROR siempre con una causa. A SAFE, con causa salvo
        // desde ERROR (que conserva la suya). A los demas, sin causa.
        if (t[i].hacia == FSM_ERROR) {
            assert(t[i].causa != FSM_CAUSA_NINGUNA);
        } else if (t[i].hacia == FSM_SAFE) {
            assert((t[i].causa == FSM_CAUSA_NINGUNA) ==
                   (t[i].desde == FSM_BIT(FSM_ERROR)));
        } else {
            assert(t[i].causa == FSM_CAUSA_NINGUNA);
        }

        // Nunca dos filas para el mismo estado y evento: la primera taparia
        // a la otra sin que se note.
        for (unsigned j = i + 1; j < n; j++) {
            assert(!(t[i].evento == t[j].evento && (t[i].desde & t[j].desde)));
        }
    }
    for (int e = 0; e < FSM_N_EVENTOS; e++) assert(evento_usado[e]);
    assert(con_salida == todos);   // ningun estado sin salida

    // Todos los estados se alcanzan desde INIT (ignorando las guardas).
    uint16_t alcanzados = FSM_BIT(FSM_INIT), antes;
    do {
        antes = alcanzados;
        for (unsigned i = 0; i < n; i++) {
            if (t[i].desde & alcanzados) alcanzados |= FSM_BIT(t[i].hacia);
        }
    } while (alcanzados != antes);
    assert(alcanzados == todos);
}

static void test_recorridos(void)
{
    const fsm_entradas_t ok = todo_ok();
    fsm_t f;

    fsm_init(&f, 5);
    assert(f.estado == FSM_INIT && f.causa == FSM_CAUSA_NINGUNA);
    assert(!f.volver && f.desde_ms == 5);

    // Un evento sin fila no cambia nada y no toca el registro.
    fsm_transicion_t tr;
    memset(&tr, 0xAB, sizeof tr);
    fsm_transicion_t intacto = tr;
    fsm_evento_t ev = { FSM_EV_ORDEN_RC, FSM_ORIGEN_JOYSTICK };
    assert(!fsm_step(&f, &ev, &ok, 100, &tr));
    assert(f.estado == FSM_INIT && f.desde_ms == 5);
    assert(memcmp(&tr, &intacto, sizeof tr) == 0);

    // El registro de una transicion.
    ev = (fsm_evento_t){ FSM_EV_AUTOTEST_OK, FSM_ORIGEN_INTERNO };
    assert(fsm_step(&f, &ev, &ok, 200, &tr));
    assert(f.estado == FSM_IDLE && f.desde_ms == 200);
    assert(tr.t_ms == 200 && tr.desde == FSM_INIT && tr.hacia == FSM_IDLE);
    assert(tr.evento == FSM_EV_AUTOTEST_OK && tr.origen == FSM_ORIGEN_INTERNO);
    assert(tr.causa == FSM_CAUSA_NINGUNA && tr.accion == FSM_ACC_NINGUNA);
    ev = (fsm_evento_t){ FSM_EV_ORDEN_RC, FSM_ORIGEN_MQTT };
    assert(fsm_step(&f, &ev, &ok, 300, NULL));   // tr NULL vale
    assert(f.estado == FSM_RC);

    // RC <-> IDLE
    assert(ev_joy(&f, FSM_EV_ORDEN_IDLE, &ok) && f.estado == FSM_IDLE);

    // AUTO desde IDLE y desde RC; el navegador termina en la base.
    assert(ev_joy(&f, FSM_EV_ORDEN_AUTO, &ok) && f.estado == FSM_AUTO);
    assert(fsm_motores(f.estado) == FSM_MOTORES_NAVEGADOR);
    assert(ev_int(&f, FSM_EV_AUTO_FIN, &ok) && f.estado == FSM_IDLE);
    llevar_a(&f, FSM_RC);
    assert(ev_joy(&f, FSM_EV_ORDEN_AUTO, &ok) && f.estado == FSM_AUTO);

    // Los eventos del navegador solo valen en AUTO.
    llevar_a(&f, FSM_IDLE);
    assert(!ev_int(&f, FSM_EV_AUTO_FIN, &ok) && f.estado == FSM_IDLE);
    assert(!ev_int(&f, FSM_EV_AUTO_FALLA, &ok) && f.estado == FSM_IDLE);
    llevar_a(&f, FSM_RC);
    assert(!ev_int(&f, FSM_EV_AUTO_FALLA, &ok) && f.estado == FSM_RC);
}

static void test_volver(void)
{
    const fsm_entradas_t ok = todo_ok();
    const fsm_ev_t motivos[] = { FSM_EV_BAT_BAJA, FSM_EV_ORDEN_VOLVER,
                                 FSM_EV_ENLACES_PERDIDOS };
    fsm_t f;

    for (unsigned i = 0; i < 3; i++) {
        llevar_a(&f, FSM_AUTO);
        assert(!f.volver);
        uint32_t desde = f.desde_ms;
        fsm_transicion_t tr;
        fsm_evento_t ev = { motivos[i], FSM_ORIGEN_INTERNO };
        assert(fsm_step(&f, &ev, &ok, 9999, &tr));
        // Sigue en AUTO, con el pedido, y queda registrado.
        assert(f.estado == FSM_AUTO && f.volver && f.desde_ms == desde);
        assert(tr.desde == FSM_AUTO && tr.hacia == FSM_AUTO);
        assert(tr.evento == motivos[i] && tr.accion == FSM_ACC_VOLVER);
        // Repetir el pedido (u otro motivo) no genera otra transicion.
        for (unsigned j = 0; j < 3; j++) {
            assert(!ev_int(&f, motivos[j], &ok));
            assert(f.estado == FSM_AUTO && f.volver);
        }
        // Al llegar a la base, a IDLE sin el pedido.
        assert(ev_int(&f, FSM_EV_AUTO_FIN, &ok));
        assert(f.estado == FSM_IDLE && !f.volver);
        // Y en un AUTO nuevo arranca sin pedido.
        assert(ev_joy(&f, FSM_EV_ORDEN_AUTO, &ok) && !f.volver);
    }

    // Salir de AUTO por cualquier lado borra el pedido.
    llevar_a(&f, FSM_AUTO); ev_int(&f, FSM_EV_BAT_BAJA, &ok);
    assert(ev_joy(&f, FSM_EV_OVERRIDE, &ok) && f.estado == FSM_RC && !f.volver);
    llevar_a(&f, FSM_AUTO); ev_int(&f, FSM_EV_BAT_BAJA, &ok);
    assert(ev_int(&f, FSM_EV_FALLA_SENSOR, &ok) && !f.volver);
    llevar_a(&f, FSM_AUTO); ev_int(&f, FSM_EV_BAT_BAJA, &ok);
    assert(ev_joy(&f, FSM_EV_ORDEN_ESTOP, &ok) && !f.volver);

    // Fuera de AUTO no se pide volver: bateria baja en RC solo avisa,
    // y sin enlaces en IDLE no pasa nada.
    llevar_a(&f, FSM_RC);
    assert(!ev_int(&f, FSM_EV_BAT_BAJA, &ok) && f.estado == FSM_RC && !f.volver);
    assert(!ev_joy(&f, FSM_EV_ORDEN_VOLVER, &ok) && !f.volver);
    llevar_a(&f, FSM_IDLE);
    assert(!ev_int(&f, FSM_EV_ENLACES_PERDIDOS, &ok) && f.estado == FSM_IDLE);
}

static void test_guardas(void)
{
    const fsm_entradas_t ok = todo_ok();
    fsm_entradas_t in;
    fsm_t f;

    // puede_rc: hace falta algun enlace.
    llevar_a(&f, FSM_IDLE);
    in = ok; in.joy_conectado = false; in.mqtt_conectado = false;
    assert(!enviar(&f, FSM_EV_ORDEN_RC, FSM_ORIGEN_MQTT, &in));
    assert(f.estado == FSM_IDLE);
    in = ok; in.joy_conectado = false;
    assert(enviar(&f, FSM_EV_ORDEN_RC, FSM_ORIGEN_MQTT, &in));

    // Desde el joystick, con los sticks sueltos. Por MQTT da igual.
    llevar_a(&f, FSM_IDLE);
    in = ok; in.joy_en_reposo = false;
    assert(!ev_joy(&f, FSM_EV_ORDEN_RC, &in) && f.estado == FSM_IDLE);
    assert(enviar(&f, FSM_EV_ORDEN_RC, FSM_ORIGEN_MQTT, &in));

    // puede_auto: falta cualquiera de sus condiciones y no entra.
    for (int k = 0; k < 7; k++) {
        in = ok;
        switch (k) {
        case 0: in.imu_ok = false; break;
        case 1: in.sonar_izq_ok = false; break;
        case 2: in.sonar_frente_ok = false; break;
        case 3: in.bat = BAT_LOW; break;
        case 4: in.bat = BAT_CRITICAL; break;
        case 5: in.bat = BAT_ABSENT; break;
        case 6: in.mqtt_conectado = false; break;
        }
        assert(!fsm_puede_auto(&in));
        llevar_a(&f, FSM_IDLE);
        assert(!ev_joy(&f, FSM_EV_ORDEN_AUTO, &in) && f.estado == FSM_IDLE);
        llevar_a(&f, FSM_RC);
        assert(!ev_joy(&f, FSM_EV_ORDEN_AUTO, &in) && f.estado == FSM_RC);
    }
    assert(fsm_puede_auto(&ok));

    // Una vez en AUTO, perder el WiFi o un sensor no saca por la guarda:
    // solo los eventos sacan.
    llevar_a(&f, FSM_AUTO);
    in = ok; in.mqtt_conectado = false; in.imu_ok = false;
    assert(!ev_int(&f, FSM_EV_TICK, &in) && f.estado == FSM_AUTO);
}

static void test_override(void)
{
    const fsm_entradas_t ok = todo_ok();
    // Sin guardas: el operador siempre puede tomar el control, aunque los
    // sticks esten movidos o falten sensores.
    fsm_entradas_t nada = { .bat = BAT_ABSENT };
    fsm_t f;
    llevar_a(&f, FSM_AUTO);
    assert(ev_joy(&f, FSM_EV_OVERRIDE, &nada) && f.estado == FSM_RC);
    llevar_a(&f, FSM_AUTO);
    assert(enviar(&f, FSM_EV_ORDEN_RC, FSM_ORIGEN_MQTT, &nada));
    assert(f.estado == FSM_RC);
    llevar_a(&f, FSM_AUTO);
    assert(ev_joy(&f, FSM_EV_ORDEN_IDLE, &nada) && f.estado == FSM_IDLE);

    // Fuera de AUTO, el override no hace nada.
    llevar_a(&f, FSM_IDLE);
    assert(!ev_joy(&f, FSM_EV_OVERRIDE, &ok) && f.estado == FSM_IDLE);
    llevar_a(&f, FSM_RC);
    assert(!ev_joy(&f, FSM_EV_OVERRIDE, &ok) && f.estado == FSM_RC);
}

static void test_fallas(void)
{
    const fsm_entradas_t ok = todo_ok();
    fsm_t f;

    // Cada falla: ERROR con su causa, un tick despues SAFE con la misma
    // causa, y reset a IDLE sin causa.
    struct { fsm_estado_t desde; fsm_ev_t ev; fsm_causa_t causa; } casos[] = {
        { FSM_RC,   FSM_EV_BAT_CRITICA,      FSM_CAUSA_BATERIA },
        { FSM_IDLE, FSM_EV_BAT_CRITICA,      FSM_CAUSA_BATERIA },
        { FSM_AUTO, FSM_EV_BAT_CRITICA,      FSM_CAUSA_BATERIA },
        { FSM_AUTO, FSM_EV_FALLA_SENSOR,     FSM_CAUSA_SENSOR },
        { FSM_AUTO, FSM_EV_AUTO_FALLA,       FSM_CAUSA_AUTONOMO },
        { FSM_RC,   FSM_EV_ENLACES_PERDIDOS, FSM_CAUSA_ENLACE },
    };
    for (unsigned i = 0; i < sizeof casos / sizeof casos[0]; i++) {
        llevar_a(&f, casos[i].desde);
        assert(ev_int(&f, casos[i].ev, &ok));
        assert(f.estado == FSM_ERROR && f.causa == casos[i].causa);
        assert(fsm_motores(f.estado) == FSM_MOTORES_STOP);
        assert(ev_int(&f, FSM_EV_TICK, &ok));
        assert(f.estado == FSM_SAFE && f.causa == casos[i].causa);
        assert(ev_joy(&f, FSM_EV_ORDEN_RESET, &ok));
        assert(f.estado == FSM_IDLE && f.causa == FSM_CAUSA_NINGUNA);
    }

    // Lo que no es falla en ese estado se ignora.
    llevar_a(&f, FSM_RC);
    assert(!ev_int(&f, FSM_EV_FALLA_SENSOR, &ok) && f.estado == FSM_RC);
    llevar_a(&f, FSM_IDLE);
    assert(!ev_int(&f, FSM_EV_FALLA_SENSOR, &ok) && f.estado == FSM_IDLE);
    // La bateria critica durante el autotest la ve el autotest.
    llevar_a(&f, FSM_INIT);
    assert(!ev_int(&f, FSM_EV_BAT_CRITICA, &ok) && f.estado == FSM_INIT);

    // Parada de emergencia: directo a SAFE, desde cualquier estado operativo.
    const fsm_estado_t op[] = { FSM_INIT, FSM_IDLE, FSM_RC, FSM_AUTO };
    for (unsigned i = 0; i < sizeof op / sizeof op[0]; i++) {
        llevar_a(&f, op[i]);
        assert(enviar(&f, FSM_EV_ORDEN_ESTOP, FSM_ORIGEN_MQTT, &ok));
        assert(f.estado == FSM_SAFE && f.causa == FSM_CAUSA_ESTOP);
    }

    // En SAFE no se sale con otra cosa que el reset.
    for (int e = 0; e < FSM_N_EVENTOS; e++) {
        if (e == FSM_EV_ORDEN_RESET || e == FSM_EV_FALLA_SISTEMA) continue;
        llevar_a(&f, FSM_SAFE);
        assert(!ev_joy(&f, (fsm_ev_t)e, &ok));
        assert(f.estado == FSM_SAFE && f.causa == FSM_CAUSA_ESTOP);
    }

    // La parada de emergencia en ERROR no pisa la causa.
    llevar_a(&f, FSM_RC);
    ev_int(&f, FSM_EV_BAT_CRITICA, &ok);
    assert(!ev_joy(&f, FSM_EV_ORDEN_ESTOP, &ok));
    assert(f.estado == FSM_ERROR && f.causa == FSM_CAUSA_BATERIA);

    // Falla de sistema: desde el autotest, sin reset posible.
    llevar_a(&f, FSM_ERROR);
    assert(f.causa == FSM_CAUSA_SISTEMA);
    assert(ev_int(&f, FSM_EV_TICK, &ok) && f.estado == FSM_SAFE);
    assert(!ev_joy(&f, FSM_EV_ORDEN_RESET, &ok));
    assert(f.estado == FSM_SAFE && f.causa == FSM_CAUSA_SISTEMA);

    // Pisa cualquier otra causa, tambien en ERROR y en SAFE.
    llevar_a(&f, FSM_SAFE);                       // causa estop
    assert(ev_int(&f, FSM_EV_FALLA_SISTEMA, &ok));
    assert(f.estado == FSM_ERROR && f.causa == FSM_CAUSA_SISTEMA);
    ev_int(&f, FSM_EV_TICK, &ok);
    assert(!ev_joy(&f, FSM_EV_ORDEN_RESET, &ok) && f.estado == FSM_SAFE);
    llevar_a(&f, FSM_RC);
    ev_int(&f, FSM_EV_BAT_CRITICA, &ok);
    assert(ev_int(&f, FSM_EV_FALLA_SISTEMA, &ok));
    assert(f.estado == FSM_ERROR && f.causa == FSM_CAUSA_SISTEMA);
    llevar_a(&f, FSM_AUTO);
    assert(ev_int(&f, FSM_EV_FALLA_SISTEMA, &ok));
    assert(f.causa == FSM_CAUSA_SISTEMA);

    // Despues del reset por bateria critica se puede manejar en RC, pero no
    // entrar a AUTO mientras la bateria siga mal.
    llevar_a(&f, FSM_AUTO);
    ev_int(&f, FSM_EV_BAT_CRITICA, &ok);
    ev_int(&f, FSM_EV_TICK, &ok);
    fsm_entradas_t critica = ok; critica.bat = BAT_CRITICAL;
    assert(ev_joy(&f, FSM_EV_ORDEN_RESET, &critica) && f.estado == FSM_IDLE);
    assert(ev_joy(&f, FSM_EV_ORDEN_RC, &critica) && f.estado == FSM_RC);
    assert(!ev_joy(&f, FSM_EV_ORDEN_AUTO, &critica) && f.estado == FSM_RC);
}

// Desde cada estado, cada evento, origen, combinacion de entradas, causa y
// pedido de volver: el resultado es un estado valido, ERROR solo va a SAFE
// (o a ERROR por una falla de sistema), SAFE solo sale a IDLE o a ERROR, el
// pedido de volver solo existe en AUTO, y al navegador solo se le da el
// mando entrando a AUTO desde IDLE o RC.
static void test_exhaustivo(void)
{
    for (int s = 0; s < FSM_N_ESTADOS; s++) {
        for (int e = 0; e < FSM_N_EVENTOS; e++) {
            for (int o = 0; o <= FSM_ORIGEN_MQTT; o++) {
                for (unsigned m = 0; m < 256; m++) {
                    fsm_entradas_t in = {
                        .joy_conectado = m & 1, .joy_en_reposo = m & 2,
                        .mqtt_conectado = m & 4, .imu_ok = m & 8,
                        .sonar_izq_ok = m & 16, .sonar_frente_ok = m & 32,
                        .bat = (bat_level_t)((m >> 6) & 3),
                    };
                    const fsm_causa_t causas[] = { FSM_CAUSA_ESTOP,
                                                   FSM_CAUSA_SISTEMA };
                    for (int c = 0; c < 2; c++) {
                        for (int v = 0; v < 2; v++) {
                            bool volver = v && s == FSM_AUTO;
                            fsm_t f = { .estado = (fsm_estado_t)s,
                                        .causa = causas[c], .volver = volver };
                            fsm_evento_t ev = { (fsm_ev_t)e, (fsm_origen_t)o };
                            fsm_transicion_t tr;
                            bool cambio = fsm_step(&f, &ev, &in, 1, &tr);
                            assert((unsigned)f.estado < FSM_N_ESTADOS);
                            assert(!f.volver || f.estado == FSM_AUTO);
                            if (!cambio) {
                                assert(f.estado == (fsm_estado_t)s);
                                assert(f.volver == volver);
                                continue;
                            }
                            assert(tr.desde == (fsm_estado_t)s);
                            assert(tr.hacia == f.estado);
                            if (s == FSM_ERROR) {
                                assert(f.estado == FSM_SAFE ||
                                       f.estado == FSM_ERROR);
                            }
                            if (s == FSM_SAFE) {
                                assert(f.estado == FSM_IDLE ||
                                       f.estado == FSM_ERROR);
                                if (f.estado == FSM_IDLE) {
                                    assert(causas[c] != FSM_CAUSA_SISTEMA);
                                }
                            }
                            if (f.estado == FSM_ERROR || f.estado == FSM_SAFE) {
                                assert(f.causa != FSM_CAUSA_NINGUNA);
                            } else {
                                assert(f.causa == FSM_CAUSA_NINGUNA);
                            }
                            if (f.estado == FSM_AUTO && s != FSM_AUTO) {
                                assert(s == FSM_IDLE || s == FSM_RC);
                                assert(fsm_puede_auto(&in) && !f.volver);
                            }
                        }
                    }
                }
            }
        }
    }
}

// Procesa un tick con los eventos dados (todos internos salvo las ordenes y
// el override, que vienen del joystick) y devuelve cuantas transiciones hubo.
static unsigned tick(fsm_t *f, const fsm_ev_t *tipos, unsigned n,
                     const fsm_entradas_t *in, fsm_transicion_t out[])
{
    fsm_evento_t evs[8];
    assert(n <= 8);
    for (unsigned i = 0; i < n; i++) {
        bool del_joy = tipos[i] == FSM_EV_OVERRIDE ||
                       (tipos[i] >= FSM_EV_ORDEN_RC &&
                        tipos[i] <= FSM_EV_ORDEN_RESET);
        evs[i] = (fsm_evento_t){ tipos[i], del_joy ? FSM_ORIGEN_JOYSTICK
                                                   : FSM_ORIGEN_INTERNO };
    }
    return fsm_procesar(f, evs, n, in, s_t += 20, out);
}

static void test_prioridad(void)
{
    const fsm_entradas_t ok = todo_ok();
    fsm_transicion_t out[FSM_MAX_TR_TICK];
    fsm_t f;

    // Sin eventos, o sin ninguno que aplique, no pasa nada.
    llevar_a(&f, FSM_IDLE);
    assert(tick(&f, NULL, 0, &ok, out) == 0 && f.estado == FSM_IDLE);
    {
        const fsm_ev_t e[] = { FSM_EV_TICK, FSM_EV_OVERRIDE, FSM_EV_AUTO_FIN };
        assert(tick(&f, e, 3, &ok, out) == 0 && f.estado == FSM_IDLE);
    }

    // La parada de emergencia le gana a todo, aunque llegue ultima.
    llevar_a(&f, FSM_AUTO);
    {
        const fsm_ev_t e[] = { FSM_EV_OVERRIDE, FSM_EV_FALLA_SENSOR,
                               FSM_EV_BAT_CRITICA, FSM_EV_ORDEN_ESTOP };
        assert(tick(&f, e, 4, &ok, out) == 1);
        assert(f.estado == FSM_SAFE && f.causa == FSM_CAUSA_ESTOP);
        assert(out[0].evento == FSM_EV_ORDEN_ESTOP);
    }

    // Cada nivel le gana a los de abajo.
    const fsm_ev_t escalera[] = { FSM_EV_ORDEN_IDLE, FSM_EV_OVERRIDE,
                                  FSM_EV_FALLA_SENSOR, FSM_EV_BAT_CRITICA,
                                  FSM_EV_FALLA_SISTEMA };
    const fsm_causa_t causa[] = { FSM_CAUSA_NINGUNA, FSM_CAUSA_NINGUNA,
                                  FSM_CAUSA_SENSOR, FSM_CAUSA_BATERIA,
                                  FSM_CAUSA_SISTEMA };
    const fsm_estado_t hacia[] = { FSM_IDLE, FSM_RC, FSM_ERROR, FSM_ERROR,
                                   FSM_ERROR };
    for (unsigned k = 1; k <= 5; k++) {
        llevar_a(&f, FSM_AUTO);
        assert(tick(&f, escalera, k, &ok, out) == 1);
        assert(out[0].evento == escalera[k - 1]);
        assert(f.estado == hacia[k - 1] && f.causa == causa[k - 1]);
    }

    // Dentro del ultimo nivel, gana el que llego primero.
    llevar_a(&f, FSM_AUTO);
    {
        const fsm_ev_t e[] = { FSM_EV_AUTO_FALLA, FSM_EV_AUTO_FIN };
        assert(tick(&f, e, 2, &ok, out) == 1);
        assert(f.estado == FSM_ERROR && f.causa == FSM_CAUSA_AUTONOMO);
    }
    llevar_a(&f, FSM_AUTO);
    {
        const fsm_ev_t e[] = { FSM_EV_AUTO_FIN, FSM_EV_AUTO_FALLA };
        assert(tick(&f, e, 2, &ok, out) == 1 && f.estado == FSM_IDLE);
    }

    // Un evento sin fila, o con la guarda en contra, no gasta el tick.
    llevar_a(&f, FSM_IDLE);
    {
        fsm_entradas_t sin_auto = ok; sin_auto.imu_ok = false;
        const fsm_ev_t e[] = { FSM_EV_ORDEN_AUTO, FSM_EV_AUTO_FIN,
                               FSM_EV_ORDEN_RC };
        assert(tick(&f, e, 3, &sin_auto, out) == 1 && f.estado == FSM_RC);
        assert(out[0].evento == FSM_EV_ORDEN_RC);
    }

    // Una sola transicion de estado por tick: ERROR dura al menos un tick
    // aunque el TICK venga en el mismo lote que la falla.
    llevar_a(&f, FSM_RC);
    {
        const fsm_ev_t e[] = { FSM_EV_BAT_CRITICA, FSM_EV_TICK };
        assert(tick(&f, e, 2, &ok, out) == 1 && f.estado == FSM_ERROR);
        const fsm_ev_t t[] = { FSM_EV_TICK };
        assert(tick(&f, t, 1, &ok, out) == 1 && f.estado == FSM_SAFE);
    }

    // Pedir volver no corta el tick: lo que sigue tambien se procesa.
    llevar_a(&f, FSM_AUTO);
    {
        const fsm_ev_t e[] = { FSM_EV_BAT_BAJA, FSM_EV_AUTO_FIN };
        assert(tick(&f, e, 2, &ok, out) == 2);
        assert(out[0].evento == FSM_EV_BAT_BAJA);
        assert(out[0].desde == FSM_AUTO && out[0].hacia == FSM_AUTO);
        assert(out[1].evento == FSM_EV_AUTO_FIN && out[1].hacia == FSM_IDLE);
        assert(f.estado == FSM_IDLE && !f.volver);
    }
    // Varios motivos de volver juntos: un solo pedido.
    llevar_a(&f, FSM_AUTO);
    {
        const fsm_ev_t e[] = { FSM_EV_BAT_BAJA, FSM_EV_ENLACES_PERDIDOS,
                               FSM_EV_ORDEN_VOLVER, FSM_EV_TICK };
        assert(tick(&f, e, 4, &ok, out) == 1);
        assert(f.estado == FSM_AUTO && f.volver);
        assert(out[0].evento == FSM_EV_BAT_BAJA);
    }
    // Volver y una falla en el mismo tick: la falla va primero y el pedido
    // ya no aplica (no hay fila en ERROR).
    llevar_a(&f, FSM_AUTO);
    {
        const fsm_ev_t e[] = { FSM_EV_BAT_BAJA, FSM_EV_FALLA_SENSOR };
        assert(tick(&f, e, 2, &ok, out) == 1);
        assert(f.estado == FSM_ERROR && !f.volver);
    }

    // Lo que devuelve es lo mismo que daria fsm_step.
    llevar_a(&f, FSM_IDLE);
    {
        const fsm_ev_t e[] = { FSM_EV_ORDEN_RC };
        uint32_t t0 = s_t + 20;
        assert(tick(&f, e, 1, &ok, out) == 1);
        assert(out[0].t_ms == t0 && out[0].desde == FSM_IDLE);
        assert(out[0].hacia == FSM_RC && out[0].origen == FSM_ORIGEN_JOYSTICK);
        assert(f.desde_ms == t0);
    }
}

static void test_registro(void)
{
    fsm_registro_t r;
    fsm_registro_init(&r);
    assert(r.n == 0 && r.total == 0 && fsm_registro_leer(&r, 0) == NULL);

    // Hasta llenarse, guarda todo en orden.
    for (uint32_t i = 0; i < FSM_LOG_TRANSICIONES; i++) {
        fsm_transicion_t tr = { .t_ms = i };
        fsm_registro_agregar(&r, &tr);
        assert(r.n == i + 1 && r.total == i + 1);
    }
    for (unsigned i = 0; i < FSM_LOG_TRANSICIONES; i++) {
        assert(fsm_registro_leer(&r, i)->t_ms == i);
    }
    assert(fsm_registro_leer(&r, FSM_LOG_TRANSICIONES) == NULL);

    // Lleno, pisa la mas vieja y quedan las ultimas, de la mas vieja a la
    // mas nueva. Varias vueltas para pasar por todos los indices.
    const uint32_t total = 3 * FSM_LOG_TRANSICIONES + 5;
    for (uint32_t i = FSM_LOG_TRANSICIONES; i < total; i++) {
        fsm_transicion_t tr = { .t_ms = i };
        fsm_registro_agregar(&r, &tr);
        assert(r.n == FSM_LOG_TRANSICIONES && r.total == i + 1);
        assert(fsm_registro_leer(&r, FSM_LOG_TRANSICIONES - 1)->t_ms == i);
        assert(fsm_registro_leer(&r, 0)->t_ms ==
               i + 1 - FSM_LOG_TRANSICIONES);
    }
    for (unsigned i = 0; i < FSM_LOG_TRANSICIONES; i++) {
        assert(fsm_registro_leer(&r, i)->t_ms ==
               total - FSM_LOG_TRANSICIONES + i);
    }

    // Con la FSM: lo que sale de un tick va entero al registro.
    const fsm_entradas_t ok = todo_ok();
    fsm_transicion_t out[FSM_MAX_TR_TICK];
    fsm_t f;
    fsm_registro_init(&r);
    llevar_a(&f, FSM_AUTO);
    const fsm_ev_t e[] = { FSM_EV_BAT_BAJA, FSM_EV_AUTO_FIN };
    unsigned n = tick(&f, e, 2, &ok, out);
    for (unsigned i = 0; i < n; i++) fsm_registro_agregar(&r, &out[i]);
    assert(r.n == 2);
    assert(fsm_registro_leer(&r, 0)->accion == FSM_ACC_VOLVER);
    assert(fsm_registro_leer(&r, 1)->hacia == FSM_IDLE);
}

static bool tiene(const fsm_evento_t *evs, unsigned n, fsm_ev_t tipo,
                  fsm_origen_t origen)
{
    unsigned veces = 0;
    for (unsigned i = 0; i < n; i++) {
        if (evs[i].tipo == tipo) { veces++; assert(evs[i].origen == origen); }
    }
    assert(veces <= 1);
    return veces == 1;
}

static void test_flancos(void)
{
    fsm_evento_t out[FSM_MAX_FLANCOS];
    const fsm_condiciones_t bien = { .enlace = true, .sensores_auto = true,
                                     .bat = BAT_OK, .stick_fuera = false };
    fsm_condiciones_t a, b;

    // Sin cambios, nada; tampoco si una condicion sigue mal.
    assert(fsm_flancos(&bien, &bien, out) == 0);
    a = (fsm_condiciones_t){ .bat = BAT_CRITICAL, .stick_fuera = true };
    assert(fsm_flancos(&a, &a, out) == 0);

    // Cada condicion por separado, en las dos direcciones.
    b = bien; b.enlace = false;
    assert(fsm_flancos(&bien, &b, out) == 1);
    assert(tiene(out, 1, FSM_EV_ENLACES_PERDIDOS, FSM_ORIGEN_INTERNO));
    assert(fsm_flancos(&b, &bien, out) == 0);

    b = bien; b.sensores_auto = false;
    assert(fsm_flancos(&bien, &b, out) == 1);
    assert(tiene(out, 1, FSM_EV_FALLA_SENSOR, FSM_ORIGEN_INTERNO));
    assert(fsm_flancos(&b, &bien, out) == 0);

    b = bien; b.stick_fuera = true;
    assert(fsm_flancos(&bien, &b, out) == 1);
    assert(tiene(out, 1, FSM_EV_OVERRIDE, FSM_ORIGEN_JOYSTICK));
    assert(fsm_flancos(&b, &bien, out) == 0);

    // Bateria: todos los pares de niveles.
    for (int x = 0; x <= BAT_ABSENT; x++) {
        for (int y = 0; y <= BAT_ABSENT; y++) {
            a = bien; a.bat = (bat_level_t)x;
            b = bien; b.bat = (bat_level_t)y;
            unsigned n = fsm_flancos(&a, &b, out);
            bool baja = x != y && y == BAT_LOW;
            bool critica = x != y && y == BAT_CRITICAL;
            assert(n == (unsigned)(baja + critica));
            assert(tiene(out, n, FSM_EV_BAT_BAJA, FSM_ORIGEN_INTERNO) == baja);
            assert(tiene(out, n, FSM_EV_BAT_CRITICA, FSM_ORIGEN_INTERNO) ==
                   critica);
        }
    }

    // Todo junto: entran los cuatro.
    b = (fsm_condiciones_t){ .enlace = false, .sensores_auto = false,
                             .bat = BAT_CRITICAL, .stick_fuera = true };
    assert(fsm_flancos(&bien, &b, out) == FSM_MAX_FLANCOS);

    // Con la FSM: bateria critica que se recupera y vuelve a caer dispara
    // otra vez; mientras sigue critica, no.
    const fsm_entradas_t ok = todo_ok();
    fsm_transicion_t tr[FSM_MAX_TR_TICK];
    fsm_t f;
    llevar_a(&f, FSM_RC);
    a = bien; b = bien; b.bat = BAT_CRITICAL;
    unsigned n = fsm_flancos(&a, &b, out);
    assert(fsm_procesar(&f, out, n, &ok, 1, tr) == 1 && f.estado == FSM_ERROR);
    fsm_evento_t t = { FSM_EV_TICK, FSM_ORIGEN_INTERNO };
    fsm_procesar(&f, &t, 1, &ok, 2, tr);
    t = (fsm_evento_t){ FSM_EV_ORDEN_RESET, FSM_ORIGEN_JOYSTICK };
    fsm_procesar(&f, &t, 1, &ok, 3, tr);
    t = (fsm_evento_t){ FSM_EV_ORDEN_RC, FSM_ORIGEN_JOYSTICK };
    fsm_procesar(&f, &t, 1, &ok, 4, tr);
    assert(f.estado == FSM_RC);
    assert(fsm_flancos(&b, &b, out) == 0);          // sigue critica: nada
    a = b; b.bat = BAT_LOW;                          // se recupera un poco
    n = fsm_flancos(&a, &b, out);
    assert(fsm_procesar(&f, out, n, &ok, 5, tr) == 0 && f.estado == FSM_RC);
    a = b; b.bat = BAT_CRITICAL;                     // y vuelve a caer
    n = fsm_flancos(&a, &b, out);
    assert(fsm_procesar(&f, out, n, &ok, 6, tr) == 1 && f.estado == FSM_ERROR);
}

static void test_autotest(void)
{
    fsm_chq_res_t r[FSM_N_CHEQUEOS];
    const uint32_t T = FSM_AUTOTEST_MS;

    // Todo bien: termina enseguida.
    for (int c = 0; c < FSM_N_CHEQUEOS; c++) r[c] = FSM_CHQ_OK;
    assert(fsm_autotest(r, 0) == FSM_AUTOTEST_OK);
    assert(fsm_autotest(r, 10 * T) == FSM_AUTOTEST_OK);

    // Todo pendiente: espera, y al final falla (los criticos no dieron OK).
    for (int c = 0; c < FSM_N_CHEQUEOS; c++) r[c] = FSM_CHQ_PENDIENTE;
    assert(fsm_autotest(r, T - 1) == FSM_AUTOTEST_PENDIENTE);
    assert(fsm_autotest(r, T) == FSM_AUTOTEST_FALLA);

    // Un chequeo distinto de OK por vez, en sus dos variantes.
    int criticos = 0;
    for (int c = 0; c < FSM_N_CHEQUEOS; c++) {
        bool crit = fsm_chequeo_critico((fsm_chequeo_t)c);
        criticos += crit;
        for (int v = FSM_CHQ_PENDIENTE; v <= FSM_CHQ_FALLA; v += 2) {
            for (int k = 0; k < FSM_N_CHEQUEOS; k++) r[k] = FSM_CHQ_OK;
            r[c] = (fsm_chq_res_t)v;
            // Antes del tiempo, espera: puede recuperarse.
            assert(fsm_autotest(r, 0) == FSM_AUTOTEST_PENDIENTE);
            assert(fsm_autotest(r, T - 1) == FSM_AUTOTEST_PENDIENTE);
            // Al final, solo un critico frena el arranque.
            assert(fsm_autotest(r, T) ==
                   (crit ? FSM_AUTOTEST_FALLA : FSM_AUTOTEST_OK));
            // Si se recupera antes del tiempo, termina bien en ese momento.
            r[c] = FSM_CHQ_OK;
            assert(fsm_autotest(r, T / 2) == FSM_AUTOTEST_OK);
        }
        assert(strcmp(fsm_chequeo_name((fsm_chequeo_t)c), "?") != 0);
    }
    assert(criticos == 1);
    assert(fsm_chequeo_critico(FSM_CHQ_BATERIA));
    assert(strcmp(fsm_chequeo_name(FSM_N_CHEQUEOS), "?") == 0);

    // Sin IMU ni sonares: arranca igual, pero no puede entrar a AUTO.
    for (int k = 0; k < FSM_N_CHEQUEOS; k++) r[k] = FSM_CHQ_OK;
    r[FSM_CHQ_IMU] = r[FSM_CHQ_SONAR_IZQ] = FSM_CHQ_FALLA;
    assert(fsm_autotest(r, T) == FSM_AUTOTEST_OK);
    // Sin encoders: arranca igual, con el lazo abierto.
    for (int k = 0; k < FSM_N_CHEQUEOS; k++) r[k] = FSM_CHQ_OK;
    r[FSM_CHQ_ENCODER_A] = r[FSM_CHQ_ENCODER_B] = FSM_CHQ_FALLA;
    assert(fsm_autotest(r, T) == FSM_AUTOTEST_OK);
    // Sin bateria leida, falla aunque todo lo demas ande.
    for (int k = 0; k < FSM_N_CHEQUEOS; k++) r[k] = FSM_CHQ_OK;
    r[FSM_CHQ_BATERIA] = FSM_CHQ_PENDIENTE;
    assert(fsm_autotest(r, T) == FSM_AUTOTEST_FALLA);
}

static void test_arbitro(void)
{
    const fsm_origen_t J = FSM_ORIGEN_JOYSTICK, M = FSM_ORIGEN_MQTT;
    fsm_arbitro_t a;
    fsm_arbitro_init(&a);
    assert(a.maneja == FSM_ORIGEN_INTERNO && !a.joy_activo);

    // Fuera de RC no pasa ningun comando, salvo la parada.
    for (int e = 0; e < FSM_N_ESTADOS; e++) {
        if (e == FSM_RC) continue;
        for (int act = 0; act < 2; act++) {
            fsm_arbitro_init(&a);
            assert(fsm_arbitrar(&a, (fsm_estado_t)e, J, false, act) ==
                   FSM_ARB_DESCARTAR);
            assert(fsm_arbitrar(&a, (fsm_estado_t)e, M, false, act) ==
                   FSM_ARB_DESCARTAR);
            assert(fsm_arbitrar(&a, (fsm_estado_t)e, M, true, act) ==
                   FSM_ARB_APLICAR);
            assert(fsm_arbitrar(&a, (fsm_estado_t)e, J, true, act) ==
                   FSM_ARB_APLICAR);
            assert(a.maneja == FSM_ORIGEN_INTERNO);
        }
    }

    // En RC, MQTT solo.
    fsm_arbitro_init(&a);
    assert(fsm_arbitrar(&a, FSM_RC, M, false, false) == FSM_ARB_APLICAR);
    assert(a.maneja == M);
    // El joystick en reposo no le gana a MQTT ni manda ceros.
    assert(fsm_arbitrar(&a, FSM_RC, J, false, false) == FSM_ARB_DESCARTAR);
    assert(fsm_arbitrar(&a, FSM_RC, M, false, false) == FSM_ARB_APLICAR);
    // Un stick movido le gana a MQTT.
    assert(fsm_arbitrar(&a, FSM_RC, J, false, true) == FSM_ARB_APLICAR);
    assert(a.maneja == J);
    assert(fsm_arbitrar(&a, FSM_RC, M, false, false) == FSM_ARB_DESCARTAR);
    assert(fsm_arbitrar(&a, FSM_RC, J, false, true) == FSM_ARB_APLICAR);
    // Al soltar: frena una vez y MQTT vuelve a mandar.
    assert(fsm_arbitrar(&a, FSM_RC, J, false, false) == FSM_ARB_FRENAR);
    assert(a.maneja == FSM_ORIGEN_INTERNO && !a.joy_activo);
    assert(fsm_arbitrar(&a, FSM_RC, J, false, false) == FSM_ARB_DESCARTAR);
    assert(fsm_arbitrar(&a, FSM_RC, M, false, false) == FSM_ARB_APLICAR);
    // La parada de MQTT pasa aunque maneje el joystick, y olvida quien
    // manejaba.
    assert(fsm_arbitrar(&a, FSM_RC, J, false, true) == FSM_ARB_APLICAR);
    assert(fsm_arbitrar(&a, FSM_RC, M, true, false) == FSM_ARB_APLICAR);
    assert(a.maneja == FSM_ORIGEN_INTERNO && !a.joy_activo);
    // Un origen interno no maneja por aca.
    assert(fsm_arbitrar(&a, FSM_RC, FSM_ORIGEN_INTERNO, false, true) ==
           FSM_ARB_DESCARTAR);

    // Enlaces: frena solo si se perdio el que manejaba.
    fsm_arbitro_init(&a);
    fsm_arbitrar(&a, FSM_RC, M, false, false);
    assert(fsm_arbitro_enlace_perdido(&a, FSM_RC, J) == FSM_ARB_DESCARTAR);
    assert(a.maneja == M);
    assert(fsm_arbitro_enlace_perdido(&a, FSM_RC, M) == FSM_ARB_FRENAR);
    assert(a.maneja == FSM_ORIGEN_INTERNO);
    assert(fsm_arbitro_enlace_perdido(&a, FSM_RC, M) == FSM_ARB_DESCARTAR);

    fsm_arbitrar(&a, FSM_RC, J, false, true);
    assert(fsm_arbitro_enlace_perdido(&a, FSM_RC, M) == FSM_ARB_DESCARTAR);
    assert(fsm_arbitro_enlace_perdido(&a, FSM_RC, J) == FSM_ARB_FRENAR);
    assert(!a.joy_activo);
    // Sin el joystick, MQTT manda.
    assert(fsm_arbitrar(&a, FSM_RC, M, false, false) == FSM_ARB_APLICAR);
    assert(fsm_arbitro_enlace_perdido(&a, FSM_RC, FSM_ORIGEN_INTERNO) ==
           FSM_ARB_DESCARTAR);

    // Fuera de RC, perder un enlace no frena (ya frenaron al salir de RC, y
    // en AUTO maneja el navegador).
    fsm_arbitrar(&a, FSM_RC, J, false, true);
    assert(fsm_arbitro_enlace_perdido(&a, FSM_AUTO, J) == FSM_ARB_DESCARTAR);
    assert(a.maneja == FSM_ORIGEN_INTERNO);

    // Olvidar: despues de salir de RC y volver, nadie maneja.
    fsm_arbitrar(&a, FSM_RC, J, false, true);
    fsm_arbitro_olvidar(&a);
    assert(a.maneja == FSM_ORIGEN_INTERNO && !a.joy_activo);
    assert(fsm_arbitrar(&a, FSM_RC, J, false, false) == FSM_ARB_DESCARTAR);
    assert(fsm_arbitrar(&a, FSM_RC, M, false, false) == FSM_ARB_APLICAR);
}

static void test_varios(void)
{
    assert(fsm_motores(FSM_INIT) == FSM_MOTORES_STOP);
    assert(fsm_motores(FSM_IDLE) == FSM_MOTORES_STOP);
    assert(fsm_motores(FSM_ERROR) == FSM_MOTORES_STOP);
    assert(fsm_motores(FSM_SAFE) == FSM_MOTORES_STOP);
    assert(fsm_motores(FSM_RC) == FSM_MOTORES_RC);
    assert(fsm_motores(FSM_AUTO) == FSM_MOTORES_NAVEGADOR);

    // Un estado corrupto no hace nada.
    const fsm_entradas_t ok = todo_ok();
    fsm_t f = { .estado = FSM_N_ESTADOS };
    fsm_evento_t ev = { FSM_EV_ORDEN_ESTOP, FSM_ORIGEN_JOYSTICK };
    assert(!fsm_step(&f, &ev, &ok, 1, NULL));

    for (int s = 0; s < FSM_N_ESTADOS; s++) {
        assert(strcmp(fsm_estado_name((fsm_estado_t)s), "?") != 0);
    }
    for (int e = 0; e < FSM_N_EVENTOS; e++) {
        assert(strcmp(fsm_ev_name((fsm_ev_t)e), "?") != 0);
    }
    assert(strcmp(fsm_estado_name(FSM_N_ESTADOS), "?") == 0);
    assert(strcmp(fsm_ev_name(FSM_N_EVENTOS), "?") == 0);
    assert(strcmp(fsm_origen_name(FSM_ORIGEN_MQTT), "mqtt") == 0);
    assert(strcmp(fsm_causa_name(FSM_CAUSA_SISTEMA), "sistema") == 0);
}

int main(void)
{
    test_tabla();
    test_recorridos();
    test_volver();
    test_guardas();
    test_override();
    test_fallas();
    test_exhaustivo();
    test_prioridad();
    test_registro();
    test_flancos();
    test_autotest();
    test_arbitro();
    test_varios();
    printf("fsm_logic: OK\n");
    return 0;
}
