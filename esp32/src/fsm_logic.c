#include "fsm_logic.h"

#include <stddef.h>

#define B(e)  FSM_BIT(e)

#define GRUPO_OPERANDO  (B(FSM_IDLE) | B(FSM_RC) | B(FSM_AUTO))
#define TODOS           ((uint16_t)(B(FSM_N_ESTADOS) - 1u))

bool fsm_puede_rc(const fsm_entradas_t *in, fsm_origen_t origen)
{
    if (!in->joy_conectado && !in->mqtt_conectado) return false;
    // Desde el joystick, como al armar: con los sticks sueltos, para que el
    // barco no arranque de golpe.
    if (origen == FSM_ORIGEN_JOYSTICK && !in->joy_en_reposo) return false;
    return true;
}

bool fsm_puede_auto(const fsm_entradas_t *in)
{
    return in->imu_ok && in->sonar_izq_ok && in->sonar_frente_ok &&
           in->bat == BAT_OK && in->mqtt_conectado;
}

static bool g_puede_rc(const fsm_t *f, const fsm_evento_t *ev,
                       const fsm_entradas_t *in)
{
    (void)f;
    return fsm_puede_rc(in, ev->origen);
}

static bool g_puede_auto(const fsm_t *f, const fsm_evento_t *ev,
                         const fsm_entradas_t *in)
{
    (void)f; (void)ev;
    return fsm_puede_auto(in);
}

// Pedir volver una sola vez: las repeticiones no generan otra transicion.
static bool g_no_volviendo(const fsm_t *f, const fsm_evento_t *ev,
                           const fsm_entradas_t *in)
{
    (void)ev; (void)in;
    return !f->volver;
}

// Despues de una falla de sistema no hay reset: hay que reiniciar el ESP32.
static bool g_reset_permitido(const fsm_t *f, const fsm_evento_t *ev,
                              const fsm_entradas_t *in)
{
    (void)ev; (void)in;
    return f->causa != FSM_CAUSA_SISTEMA;
}

#define NADA   FSM_CAUSA_NINGUNA, FSM_ACC_NINGUNA

// Los numeros de fila son los de FSM.md. La primera fila que coincide gana,
// pero no hay dos filas para el mismo estado y evento (lo verifica el test).
// static const: en el ESP32 queda en flash.
static const fsm_fila_t TABLA[] = {
    // 1-2: autotest
    { B(FSM_INIT), FSM_EV_AUTOTEST_OK,    NULL, FSM_IDLE, NADA },
    { B(FSM_INIT), FSM_EV_AUTOTEST_FALLA, NULL, FSM_ERROR,
      FSM_CAUSA_SISTEMA, FSM_ACC_NINGUNA },

    // 3-6: IDLE, RC y entrada a AUTO
    { B(FSM_IDLE), FSM_EV_ORDEN_RC, g_puede_rc, FSM_RC, NADA },
    { B(FSM_IDLE) | B(FSM_RC), FSM_EV_ORDEN_AUTO, g_puede_auto, FSM_AUTO, NADA },
    { B(FSM_RC) | B(FSM_AUTO), FSM_EV_ORDEN_IDLE, NULL, FSM_IDLE, NADA },
    { B(FSM_RC), FSM_EV_ENLACES_PERDIDOS, NULL, FSM_ERROR,
      FSM_CAUSA_ENLACE, FSM_ACC_NINGUNA },

    // 7: tomar el control desde AUTO, siempre
    { B(FSM_AUTO), FSM_EV_OVERRIDE, NULL, FSM_RC, NADA },
    { B(FSM_AUTO), FSM_EV_ORDEN_RC, NULL, FSM_RC, NADA },

    // 8: volver a la base. No cambia de estado: se lo pide al navegador.
    { B(FSM_AUTO), FSM_EV_BAT_BAJA, g_no_volviendo, FSM_AUTO,
      FSM_CAUSA_NINGUNA, FSM_ACC_VOLVER },
    { B(FSM_AUTO), FSM_EV_ORDEN_VOLVER, g_no_volviendo, FSM_AUTO,
      FSM_CAUSA_NINGUNA, FSM_ACC_VOLVER },
    { B(FSM_AUTO), FSM_EV_ENLACES_PERDIDOS, g_no_volviendo, FSM_AUTO,
      FSM_CAUSA_NINGUNA, FSM_ACC_VOLVER },

    // 9-10: el navegador termina o no puede seguir
    { B(FSM_AUTO), FSM_EV_AUTO_FIN, NULL, FSM_IDLE, NADA },
    { B(FSM_AUTO), FSM_EV_AUTO_FALLA, NULL, FSM_ERROR,
      FSM_CAUSA_AUTONOMO, FSM_ACC_NINGUNA },

    // 11-12: fallas
    { B(FSM_AUTO), FSM_EV_FALLA_SENSOR, NULL, FSM_ERROR,
      FSM_CAUSA_SENSOR, FSM_ACC_NINGUNA },
    { GRUPO_OPERANDO, FSM_EV_BAT_CRITICA, NULL, FSM_ERROR,
      FSM_CAUSA_BATERIA, FSM_ACC_NINGUNA },

    // 13: una falla de sistema pisa cualquier otra causa, tambien en ERROR y
    // en SAFE: si no, un reset la dejaria pasar.
    { TODOS, FSM_EV_FALLA_SISTEMA, NULL, FSM_ERROR,
      FSM_CAUSA_SISTEMA, FSM_ACC_NINGUNA },

    // 14: parada de emergencia. No desde ERROR ni SAFE: ya estan parados y
    // pisaria la causa de la falla.
    { (uint16_t)(TODOS & ~(B(FSM_ERROR) | B(FSM_SAFE))), FSM_EV_ORDEN_ESTOP,
      NULL, FSM_SAFE, FSM_CAUSA_ESTOP, FSM_ACC_NINGUNA },

    // 15-16: salida de ERROR y de SAFE
    { B(FSM_ERROR), FSM_EV_TICK, NULL, FSM_SAFE, NADA },
    { B(FSM_SAFE), FSM_EV_ORDEN_RESET, g_reset_permitido, FSM_IDLE, NADA },
};

#define N_FILAS  (sizeof TABLA / sizeof TABLA[0])

const fsm_fila_t *fsm_tabla(unsigned *n)
{
    if (n) *n = (unsigned)N_FILAS;
    return TABLA;
}

void fsm_init(fsm_t *f, uint32_t now_ms)
{
    *f = (fsm_t){ .estado = FSM_INIT, .causa = FSM_CAUSA_NINGUNA,
                  .volver = false, .desde_ms = now_ms };
}

bool fsm_step(fsm_t *f, const fsm_evento_t *ev, const fsm_entradas_t *in,
              uint32_t now_ms, fsm_transicion_t *tr)
{
    if ((unsigned)f->estado >= FSM_N_ESTADOS) return false;

    for (unsigned i = 0; i < N_FILAS; i++) {
        const fsm_fila_t *r = &TABLA[i];
        if (!(r->desde & B(f->estado)) || r->evento != ev->tipo) continue;
        if (r->guarda && !r->guarda(f, ev, in)) return false;

        fsm_estado_t desde = f->estado;
        if (r->hacia != desde) {
            f->estado   = r->hacia;
            f->desde_ms = now_ms;
            f->volver   = false;      // el pedido vale solo dentro de un AUTO
        }
        if (r->accion == FSM_ACC_VOLVER) f->volver = true;

        // La causa se fija al entrar a ERROR o a SAFE con una fila que la
        // trae (la que va de ERROR a SAFE la conserva) y se borra al salir.
        if (r->causa != FSM_CAUSA_NINGUNA) {
            f->causa = r->causa;
        } else if (r->hacia != FSM_ERROR && r->hacia != FSM_SAFE) {
            f->causa = FSM_CAUSA_NINGUNA;
        }

        if (tr) {
            *tr = (fsm_transicion_t){
                .t_ms = now_ms, .desde = desde, .hacia = f->estado,
                .evento = ev->tipo, .origen = ev->origen, .causa = f->causa,
                .accion = r->accion,
            };
        }
        return true;
    }
    return false;
}

// 0 es la mas alta. Lo que no esta en la lista va ultimo.
static int prioridad(fsm_ev_t e)
{
    switch (e) {
    case FSM_EV_ORDEN_ESTOP:   return 0;
    case FSM_EV_FALLA_SISTEMA: return 1;
    case FSM_EV_BAT_CRITICA:   return 2;
    case FSM_EV_FALLA_SENSOR:  return 3;
    case FSM_EV_OVERRIDE:      return 4;
    default:                   return 5;
    }
}
#define N_PRIORIDADES  6

unsigned fsm_procesar(fsm_t *f, const fsm_evento_t *evs, unsigned n_evs,
                      const fsm_entradas_t *in, uint32_t now_ms,
                      fsm_transicion_t out[FSM_MAX_TR_TICK])
{
    unsigned n_out = 0;
    // Una pasada por nivel: los eventos de un tick son pocos, y asi se
    // respeta el orden de llegada dentro de cada nivel sin ordenar.
    for (int p = 0; p < N_PRIORIDADES; p++) {
        for (unsigned i = 0; i < n_evs; i++) {
            if (prioridad(evs[i].tipo) != p) continue;
            fsm_transicion_t tr;
            if (!fsm_step(f, &evs[i], in, now_ms, &tr)) continue;
            // Pedir volver solo pasa una vez por AUTO (la guarda lo
            // impide despues), asi que no se llena out[] de mas.
            if (n_out < FSM_MAX_TR_TICK) out[n_out++] = tr;
            if (tr.accion != FSM_ACC_VOLVER) return n_out;
        }
    }
    return n_out;
}

void fsm_registro_init(fsm_registro_t *r)
{
    *r = (fsm_registro_t){0};
}

void fsm_registro_agregar(fsm_registro_t *r, const fsm_transicion_t *tr)
{
    if (r->n < FSM_LOG_TRANSICIONES) {
        r->buf[(r->inicio + r->n) % FSM_LOG_TRANSICIONES] = *tr;
        r->n++;
    } else {
        // Lleno: se pisa la mas vieja.
        r->buf[r->inicio] = *tr;
        r->inicio = (r->inicio + 1) % FSM_LOG_TRANSICIONES;
    }
    r->total++;
}

const fsm_transicion_t *fsm_registro_leer(const fsm_registro_t *r, unsigned i)
{
    if (i >= r->n) return NULL;
    return &r->buf[(r->inicio + i) % FSM_LOG_TRANSICIONES];
}

unsigned fsm_flancos(const fsm_condiciones_t *antes,
                     const fsm_condiciones_t *ahora,
                     fsm_evento_t out[FSM_MAX_FLANCOS])
{
    unsigned n = 0;
    if (antes->enlace && !ahora->enlace) {
        out[n++] = (fsm_evento_t){ FSM_EV_ENLACES_PERDIDOS, FSM_ORIGEN_INTERNO };
    }
    if (antes->sensores_auto && !ahora->sensores_auto) {
        out[n++] = (fsm_evento_t){ FSM_EV_FALLA_SENSOR, FSM_ORIGEN_INTERNO };
    }
    if (antes->bat != ahora->bat) {
        if (ahora->bat == BAT_LOW) {
            out[n++] = (fsm_evento_t){ FSM_EV_BAT_BAJA, FSM_ORIGEN_INTERNO };
        } else if (ahora->bat == BAT_CRITICAL) {
            out[n++] = (fsm_evento_t){ FSM_EV_BAT_CRITICA, FSM_ORIGEN_INTERNO };
        }
    }
    if (!antes->stick_fuera && ahora->stick_fuera) {
        out[n++] = (fsm_evento_t){ FSM_EV_OVERRIDE, FSM_ORIGEN_JOYSTICK };
    }
    return n;
}

bool fsm_chequeo_critico(fsm_chequeo_t c)
{
    return c == FSM_CHQ_BATERIA;
}

fsm_autotest_t fsm_autotest(const fsm_chq_res_t res[FSM_N_CHEQUEOS],
                            uint32_t transcurrido_ms)
{
    bool todo_ok = true, critico_mal = false;
    for (int c = 0; c < FSM_N_CHEQUEOS; c++) {
        if (res[c] == FSM_CHQ_OK) continue;
        todo_ok = false;
        if (fsm_chequeo_critico((fsm_chequeo_t)c)) critico_mal = true;
    }
    if (todo_ok) return FSM_AUTOTEST_OK;
    if (transcurrido_ms < FSM_AUTOTEST_MS) return FSM_AUTOTEST_PENDIENTE;
    return critico_mal ? FSM_AUTOTEST_FALLA : FSM_AUTOTEST_OK;
}

const char *fsm_chequeo_name(fsm_chequeo_t c)
{
    static const char *const N[FSM_N_CHEQUEOS] = {
        [FSM_CHQ_BATERIA] = "bateria",
        [FSM_CHQ_ENCODER_A] = "encoder_a",
        [FSM_CHQ_ENCODER_B] = "encoder_b",
        [FSM_CHQ_IMU] = "imu",
        [FSM_CHQ_SONAR_IZQ] = "sonar_izq",
        [FSM_CHQ_SONAR_FRENTE] = "sonar_frente",
    };
    return (unsigned)c < FSM_N_CHEQUEOS ? N[c] : "?";
}

void fsm_arbitro_init(fsm_arbitro_t *a)
{
    *a = (fsm_arbitro_t){ .maneja = FSM_ORIGEN_INTERNO, .joy_activo = false };
}

void fsm_arbitro_olvidar(fsm_arbitro_t *a)
{
    fsm_arbitro_init(a);
}

fsm_arb_t fsm_arbitrar(fsm_arbitro_t *a, fsm_estado_t estado,
                       fsm_origen_t origen, bool es_stop, bool joy_activo)
{
    if (es_stop) {
        // Frenar nunca es peligroso.
        fsm_arbitro_init(a);
        return FSM_ARB_APLICAR;
    }
    if (estado != FSM_RC) return FSM_ARB_DESCARTAR;

    if (origen == FSM_ORIGEN_JOYSTICK) {
        if (joy_activo) {
            a->joy_activo = true;
            a->maneja     = FSM_ORIGEN_JOYSTICK;
            return FSM_ARB_APLICAR;
        }
        if (a->joy_activo) {
            // Se soltaron los sticks: frenar y dejarle lugar a MQTT.
            fsm_arbitro_init(a);
            return FSM_ARB_FRENAR;
        }
        return FSM_ARB_DESCARTAR;
    }
    if (origen == FSM_ORIGEN_MQTT) {
        if (a->joy_activo) return FSM_ARB_DESCARTAR;
        a->maneja = FSM_ORIGEN_MQTT;
        return FSM_ARB_APLICAR;
    }
    return FSM_ARB_DESCARTAR;
}

fsm_arb_t fsm_arbitro_enlace_perdido(fsm_arbitro_t *a, fsm_estado_t estado,
                                     fsm_origen_t origen)
{
    if (origen == FSM_ORIGEN_INTERNO || a->maneja != origen) {
        return FSM_ARB_DESCARTAR;
    }
    fsm_arbitro_init(a);
    return estado == FSM_RC ? FSM_ARB_FRENAR : FSM_ARB_DESCARTAR;
}

fsm_motores_t fsm_motores(fsm_estado_t e)
{
    switch (e) {
    case FSM_RC:   return FSM_MOTORES_RC;
    case FSM_AUTO: return FSM_MOTORES_NAVEGADOR;
    default:       return FSM_MOTORES_STOP;
    }
}

const char *fsm_estado_name(fsm_estado_t e)
{
    static const char *const N[FSM_N_ESTADOS] = {
        [FSM_INIT] = "INIT", [FSM_IDLE] = "IDLE", [FSM_RC] = "RC",
        [FSM_AUTO] = "AUTO", [FSM_ERROR] = "ERROR", [FSM_SAFE] = "SAFE",
    };
    return (unsigned)e < FSM_N_ESTADOS ? N[e] : "?";
}

const char *fsm_ev_name(fsm_ev_t e)
{
    static const char *const N[FSM_N_EVENTOS] = {
        [FSM_EV_TICK] = "TICK",
        [FSM_EV_ORDEN_RC] = "ORDEN_RC",
        [FSM_EV_ORDEN_IDLE] = "ORDEN_IDLE",
        [FSM_EV_ORDEN_AUTO] = "ORDEN_AUTO",
        [FSM_EV_ORDEN_VOLVER] = "ORDEN_VOLVER",
        [FSM_EV_ORDEN_ESTOP] = "ORDEN_ESTOP",
        [FSM_EV_ORDEN_RESET] = "ORDEN_RESET",
        [FSM_EV_OVERRIDE] = "OVERRIDE",
        [FSM_EV_AUTOTEST_OK] = "AUTOTEST_OK",
        [FSM_EV_AUTOTEST_FALLA] = "AUTOTEST_FALLA",
        [FSM_EV_BAT_BAJA] = "BAT_BAJA",
        [FSM_EV_BAT_CRITICA] = "BAT_CRITICA",
        [FSM_EV_FALLA_SENSOR] = "FALLA_SENSOR",
        [FSM_EV_FALLA_SISTEMA] = "FALLA_SISTEMA",
        [FSM_EV_ENLACES_PERDIDOS] = "ENLACES_PERDIDOS",
        [FSM_EV_AUTO_FIN] = "AUTO_FIN",
        [FSM_EV_AUTO_FALLA] = "AUTO_FALLA",
    };
    return (unsigned)e < FSM_N_EVENTOS ? N[e] : "?";
}

const char *fsm_origen_name(fsm_origen_t o)
{
    switch (o) {
    case FSM_ORIGEN_INTERNO:  return "interno";
    case FSM_ORIGEN_JOYSTICK: return "joystick";
    case FSM_ORIGEN_MQTT:     return "mqtt";
    }
    return "?";
}

const char *fsm_causa_name(fsm_causa_t c)
{
    switch (c) {
    case FSM_CAUSA_NINGUNA:  return "ninguna";
    case FSM_CAUSA_ESTOP:    return "estop";
    case FSM_CAUSA_BATERIA:  return "bateria";
    case FSM_CAUSA_SENSOR:   return "sensor";
    case FSM_CAUSA_ENLACE:   return "enlace";
    case FSM_CAUSA_AUTONOMO: return "autonomo";
    case FSM_CAUSA_SISTEMA:  return "sistema";
    }
    return "?";
}
