// Logica pura del joystick: sticks -> comando de motores (en duty) y botones
// -> ordenes para la maquina de estados. Sin dependencias de ESP-IDF ni de
// Bluepad32.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "motor_cmd.h"
#include "fsm_logic.h"

// Botones que usa el barco (mapeo en FSM.md).
enum {
    JOY_BTN_X        = 1u << 0,   // cruz      -> ORDEN_RC
    JOY_BTN_CIRCULO  = 1u << 1,   //           -> ORDEN_IDLE
    JOY_BTN_PS       = 1u << 2,   //           -> ORDEN_ESTOP
    JOY_BTN_TRIANG   = 1u << 3,   // triangulo -> ORDEN_AUTO
    JOY_BTN_R1       = 1u << 4,   //           -> ORDEN_VOLVER
    JOY_BTN_OPTIONS  = 1u << 5,   //           -> ORDEN_RESET
};
#define JOY_N_BOTONES  6

typedef struct {
    float    lx, ly;     // stick izquierdo, -1..1. y > 0 = hacia adelante
    float    rx, ry;     // stick derecho, idem
    uint16_t botones;    // JOY_BTN_* apretados
} joy_input_t;

typedef struct {
    uint16_t botones;        // los del reporte anterior
    bool     sent;           // ya se mando al menos un comando
    uint32_t last_send_ms;
} joy_state_t;

void joy_init(joy_state_t *s);

// Las ordenes de los botones que se acaban de apretar (flanco), con
// ORDEN_ESTOP primero. Devuelve cuantas escribio en out[].
unsigned joy_ordenes(joy_state_t *s, uint16_t botones,
                     fsm_ev_t out[JOY_N_BOTONES]);

// Comando de motores con los sticks, a lo sumo uno cada JOY_SEND_PERIOD_MS.
// Devuelve false si todavia no toca mandar.
bool joy_comando(joy_state_t *s, const joy_input_t *in, uint32_t now_ms,
                 motor_cmd_t *out);

// Algun stick fuera de la zona muerta.
bool joy_activo(const joy_input_t *in);

// El eje mas desplazado de los dos sticks, 0..1.
float joy_stick_max(const joy_input_t *in);

// Expuestas para tests.
float joy_deadzone(float v); // -1..1 -> -1..1
void  joy_mix(float throttle, float turn, float *a, float *b);
float joy_to_duty(float v); // -1..1 -> duty %
