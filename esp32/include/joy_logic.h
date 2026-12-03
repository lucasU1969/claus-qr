// Logica pura del joystick: ejes y botones -> comando de motores (en duty).
// Sin dependencias de ESP-IDF ni de Bluepad32.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "cmd_parser.h"

typedef struct {
    float lx, ly;    // stick izquierdo, -1..1. y > 0 = hacia adelante
    float rx, ry;    // stick derecho, idem
    bool  arm;       // X (cruz)
    bool  disarm;    // O (circulo) o PS
} joy_input_t;

typedef enum {
    JOY_NONE = 0,    // no hay que hacer nada
    JOY_APPLY,       // aplicar el comando devuelto
    JOY_STOP,        // frenar los dos motores
} joy_action_t;

typedef struct {
    bool     armed;
    bool     sent;           // ya se mando al menos un comando armado
    uint32_t last_send_ms;
} joy_state_t;

void joy_init(joy_state_t *s);

// Procesa un reporte del joystick. Con JOY_APPLY, `out` trae duty para los dos
// motores. Limita los envios a uno cada JOY_SEND_PERIOD_MS.
joy_action_t joy_update(joy_state_t *s, const joy_input_t *in,
                        uint32_t now_ms, motor_cmd_t *out);

// El joystick se desconecto: desarma. Devuelve JOY_STOP si estaba armado.
joy_action_t joy_disconnect(joy_state_t *s);

// Expuestas para tests.
float joy_deadzone(float v); // -1..1 -> -1..1
void  joy_mix(float throttle, float turn, float *a, float *b);
float joy_to_duty(float v); // -1..1 -> duty %
