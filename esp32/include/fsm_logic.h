// Logica pura de la maquina de estados del barco (ver FSM.md): estados,
// eventos, guardas y tabla de transiciones. Sin hardware ni FreeRTOS: se
// prueba en la PC (tests/test_fsm_logic.c). La task que la alimenta arma los
// eventos y las entradas, y aplica las salidas.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "bat_logic.h"
#include "config.h"

// AUTO es un solo estado: sus fases (esperar la largada, buscar la isla, dar
// vueltas, volver) son del navegador, no de la FSM.
typedef enum {
    FSM_INIT = 0,
    FSM_IDLE,
    FSM_RC,
    FSM_AUTO,
    FSM_ERROR,
    FSM_SAFE,
    FSM_N_ESTADOS,
} fsm_estado_t;

typedef enum {
    FSM_EV_TICK = 0,          // lo manda la task en cada periodo
    FSM_EV_ORDEN_RC,
    FSM_EV_ORDEN_IDLE,
    FSM_EV_ORDEN_AUTO,
    FSM_EV_ORDEN_VOLVER,
    FSM_EV_ORDEN_ESTOP,
    FSM_EV_ORDEN_RESET,
    FSM_EV_OVERRIDE,          // un stick paso el umbral
    FSM_EV_AUTOTEST_OK,
    FSM_EV_AUTOTEST_FALLA,
    FSM_EV_BAT_BAJA,
    FSM_EV_BAT_CRITICA,
    FSM_EV_FALLA_SENSOR,
    FSM_EV_FALLA_SISTEMA,
    FSM_EV_ENLACES_PERDIDOS,
    FSM_EV_AUTO_FIN,          // el navegador llego a la base
    FSM_EV_AUTO_FALLA,        // el navegador no puede seguir (timeout, reflejo)
    FSM_N_EVENTOS,
} fsm_ev_t;

typedef enum {
    FSM_ORIGEN_INTERNO = 0,
    FSM_ORIGEN_JOYSTICK,
    FSM_ORIGEN_MQTT,
} fsm_origen_t;

// Por que el barco esta en ERROR o en SAFE.
typedef enum {
    FSM_CAUSA_NINGUNA = 0,
    FSM_CAUSA_ESTOP,
    FSM_CAUSA_BATERIA,
    FSM_CAUSA_SENSOR,
    FSM_CAUSA_ENLACE,
    FSM_CAUSA_AUTONOMO,
    FSM_CAUSA_SISTEMA,
} fsm_causa_t;

// Lo que hace una fila ademas de cambiar de estado.
typedef enum {
    FSM_ACC_NINGUNA = 0,
    FSM_ACC_VOLVER,           // pedirle al navegador que vuelva a la base
} fsm_accion_t;

// Quien comanda los motores en cada estado.
typedef enum {
    FSM_MOTORES_STOP = 0,
    FSM_MOTORES_RC,           // joystick, o MQTT si el joystick esta en reposo
    FSM_MOTORES_NAVEGADOR,
} fsm_motores_t;

typedef struct {
    fsm_ev_t     tipo;
    fsm_origen_t origen;
} fsm_evento_t;

// Lo que las guardas necesitan saber del barco. Lo arma la task en cada tick.
typedef struct {
    bool        joy_conectado;
    bool        joy_en_reposo;     // los dos sticks dentro de la zona muerta
    bool        mqtt_conectado;
    bool        imu_ok;            // datos frescos
    bool        sonar_izq_ok;
    bool        sonar_frente_ok;
    bat_level_t bat;
} fsm_entradas_t;

typedef struct {
    fsm_estado_t estado;
    fsm_causa_t  causa;           // vale en ERROR y en SAFE
    bool         volver;          // en AUTO: el navegador tiene que volver
    uint32_t     desde_ms;        // cuando se entro al estado actual
} fsm_t;

// Lo que paso en un fsm_step que aplico una fila: para el registro. desde y
// hacia son iguales cuando la fila no cambia de estado (pedir volver).
typedef struct {
    uint32_t     t_ms;
    fsm_estado_t desde;
    fsm_estado_t hacia;
    fsm_ev_t     evento;
    fsm_origen_t origen;
    fsm_causa_t  causa;
    fsm_accion_t accion;
} fsm_transicion_t;

// Una fila de la tabla de transiciones. desde es una mascara de estados
// (FSM_BIT(estado)); guarda NULL significa que siempre se cumple. causa se
// guarda en el fsm_t al entrar a ERROR o a SAFE.
#define FSM_BIT(e)  (1u << (e))

typedef bool (*fsm_guarda_t)(const fsm_t *f, const fsm_evento_t *ev,
                             const fsm_entradas_t *in);

typedef struct {
    uint16_t     desde;
    fsm_ev_t     evento;
    fsm_guarda_t guarda;
    fsm_estado_t hacia;
    fsm_causa_t  causa;
    fsm_accion_t accion;
} fsm_fila_t;

// La tabla, para los tests (que no haya dos filas para el mismo estado y
// evento, que todo estado alcanzable tenga salida, etc.).
const fsm_fila_t *fsm_tabla(unsigned *n);

void fsm_init(fsm_t *f, uint32_t now_ms);

// Procesa un evento. Si hay una fila de la tabla para el estado actual y el
// evento, y su guarda se cumple, la aplica, completa *tr (si no es NULL) y
// devuelve true. Si no, no cambia nada y devuelve false.
bool fsm_step(fsm_t *f, const fsm_evento_t *ev, const fsm_entradas_t *in,
              uint32_t now_ms, fsm_transicion_t *tr);

// Procesa los eventos de un tick, en orden de prioridad: ORDEN_ESTOP >
// FALLA_SISTEMA > BAT_CRITICA > FALLA_SENSOR > OVERRIDE > el resto, en orden
// de llegada. El primero que aplica una fila gana y los demas se descartan,
// salvo que esa fila solo pida volver: ahi se sigue con los siguientes, para
// no perder, por ejemplo, un AUTO_FIN del mismo tick. Por eso hay a lo sumo
// dos transiciones por tick; quedan en out[] y se devuelve cuantas.
#define FSM_MAX_TR_TICK  2

unsigned fsm_procesar(fsm_t *f, const fsm_evento_t *evs, unsigned n_evs,
                      const fsm_entradas_t *in, uint32_t now_ms,
                      fsm_transicion_t out[FSM_MAX_TR_TICK]);

// Registro circular con las ultimas FSM_LOG_TRANSICIONES transiciones.
typedef struct {
    fsm_transicion_t buf[FSM_LOG_TRANSICIONES];
    unsigned         inicio;      // indice de la mas vieja
    unsigned         n;           // cuantas hay guardadas
    uint32_t         total;       // cuantas se agregaron desde el arranque
} fsm_registro_t;

void fsm_registro_init(fsm_registro_t *r);
void fsm_registro_agregar(fsm_registro_t *r, const fsm_transicion_t *tr);
// i = 0 es la mas vieja que queda; NULL si i >= r->n.
const fsm_transicion_t *fsm_registro_leer(const fsm_registro_t *r, unsigned i);

// ---- Eventos por flanco ----
//
// Las condiciones que la task saca del barco en cada tick. fsm_flancos()
// compara con las del tick anterior y arma los eventos de las que aparecen.
typedef struct {
    bool        enlace;         // joystick o MQTT conectado
    bool        sensores_auto;  // IMU, sonar izquierdo y delantero frescos
    bat_level_t bat;
    bool        stick_fuera;    // algun stick pasa FSM_OVERRIDE_UMBRAL
} fsm_condiciones_t;

#define FSM_MAX_FLANCOS  4

// Escribe en out[] los eventos y devuelve cuantos:
//   enlace true -> false              ENLACES_PERDIDOS
//   sensores_auto true -> false       FALLA_SENSOR
//   bat pasa a BAT_LOW                BAT_BAJA
//   bat pasa a BAT_CRITICAL           BAT_CRITICA
//   stick_fuera false -> true         OVERRIDE (origen joystick)
unsigned fsm_flancos(const fsm_condiciones_t *antes,
                     const fsm_condiciones_t *ahora,
                     fsm_evento_t out[FSM_MAX_FLANCOS]);

// ---- Autotest ----
//
// Lo que se revisa al arrancar. Solo la bateria es critica: sin lectura no
// se sabe si se puede manejar, y va a ERROR(SISTEMA). Un encoder caido deja
// el lazo abierto (motor_task lo maneja solo); la IMU y los sonares caidos
// bloquean AUTO (por puede_auto). Esos se informan, pero no frenan.
typedef enum {
    FSM_CHQ_BATERIA = 0,
    FSM_CHQ_ENCODER_A,
    FSM_CHQ_ENCODER_B,
    FSM_CHQ_IMU,
    FSM_CHQ_SONAR_IZQ,
    FSM_CHQ_SONAR_FRENTE,
    FSM_N_CHEQUEOS,
} fsm_chequeo_t;

typedef enum {
    FSM_CHQ_PENDIENTE = 0,      // todavia no hay datos
    FSM_CHQ_OK,
    FSM_CHQ_FALLA,
} fsm_chq_res_t;

typedef enum {
    FSM_AUTOTEST_PENDIENTE = 0,
    FSM_AUTOTEST_OK,
    FSM_AUTOTEST_FALLA,
} fsm_autotest_t;

// Termina en cuanto todo da OK. Si algo falla o sigue pendiente, espera hasta
// FSM_AUTOTEST_MS (los encoders y la IMU se reintentan solos) y ahi decide:
// FALLA si algun critico no dio OK, si no OK.
fsm_autotest_t fsm_autotest(const fsm_chq_res_t res[FSM_N_CHEQUEOS],
                            uint32_t transcurrido_ms);
bool fsm_chequeo_critico(fsm_chequeo_t c);
const char *fsm_chequeo_name(fsm_chequeo_t c);

// ---- Arbitraje de los comandos de motor ----
//
// El joystick y barco/motor/cmd no mandan a los motores: le piden al arbitro,
// que decide con el estado de la FSM. Recuerda quien estaba manejando, para
// frenar cuando ese deja de mandar.
typedef struct {
    fsm_origen_t maneja;      // INTERNO = nadie
    bool         joy_activo;  // el ultimo comando del joystick tenia un stick
                              // fuera de la zona muerta
} fsm_arbitro_t;

typedef enum {
    FSM_ARB_DESCARTAR = 0,
    FSM_ARB_APLICAR,          // aplicar el comando que se pidio
    FSM_ARB_FRENAR,           // frenar los dos motores
} fsm_arb_t;

void fsm_arbitro_init(fsm_arbitro_t *a);

// Un comando de motor de origen JOYSTICK o MQTT. es_stop: el comando es la
// parada ({"stop":true}), que se acepta siempre. joy_activo: con origen
// JOYSTICK, si algun stick esta fuera de la zona muerta.
//   - Fuera de RC, se descarta.
//   - En RC manda el joystick mientras tenga un stick movido; si no, MQTT.
//   - Cuando el joystick vuelve al reposo, FRENAR una vez: si no, el ultimo
//     comando seguiria hasta el timeout de los motores.
fsm_arb_t fsm_arbitrar(fsm_arbitro_t *a, fsm_estado_t estado,
                       fsm_origen_t origen, bool es_stop, bool joy_activo);

// Se perdio un enlace (JOYSTICK o MQTT). FRENAR si era el que manejaba en RC;
// si no, el otro sigue.
fsm_arb_t fsm_arbitro_enlace_perdido(fsm_arbitro_t *a, fsm_estado_t estado,
                                     fsm_origen_t origen);

// Una transicion cambio quien manda (fsm_motores): nadie maneja.
void fsm_arbitro_olvidar(fsm_arbitro_t *a);

fsm_motores_t fsm_motores(fsm_estado_t e);

// Guardas, publicas para que la task y los tests las consulten.
bool fsm_puede_rc(const fsm_entradas_t *in, fsm_origen_t origen);
bool fsm_puede_auto(const fsm_entradas_t *in);

const char *fsm_estado_name(fsm_estado_t e);
const char *fsm_ev_name(fsm_ev_t e);
const char *fsm_origen_name(fsm_origen_t o);
const char *fsm_causa_name(fsm_causa_t c);
