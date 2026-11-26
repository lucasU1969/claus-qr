// Parser del JSON de grupo/motor/cmd (contrato en COMMS.md). Solo depende de
// cJSON: se testea en la PC.
#pragma once

#include <stdbool.h>
#include "motor_logic.h"

#define MOTOR_COUNT 2   // 0 = motor A, 1 = motor B

typedef struct {
    bool stop;                       // parada inmediata de ambos
    bool set[MOTOR_COUNT];           // el mensaje trae setpoint para el motor
    motor_mode_t mode[MOTOR_COUNT];
    float value[MOTOR_COUNT];
} motor_cmd_t;

// Valida el mensaje completo: si algo es invalido devuelve false y no hay que
// aplicar ningun campo. `data` no necesita terminar en '\0'.
bool cmd_parse(const char *data, size_t len, motor_cmd_t *out);
