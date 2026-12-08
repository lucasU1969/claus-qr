// Parser del JSON de grupo/motor/cmd (contrato en COMMS.md): lo traduce al
// comando de motores (motor_cmd.h). Solo depende de cJSON: se testea en la PC.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include "motor_cmd.h"

// Valida el mensaje completo: si algo es invalido devuelve false y no hay que
// aplicar ningun campo. `data` no necesita terminar en '\0'.
bool cmd_parse(const char *data, size_t len, motor_cmd_t *out);

// JSON de grupo/motor/tune. Igual que cmd_parse: todo o nada. Ademas rechaza
// claves desconocidas (un "Kp" mal escrito no pasa sin aviso) y valores fuera
// de rango (TUNE_*_MAX).
#define TUNE_KP_MAX         10.0f
#define TUNE_KI_MAX         100.0f
#define TUNE_I_MAX_MAX      100.0f
#define TUNE_TAU_REF_MAX_MS 5000.0f
bool tune_parse(const char *data, size_t len, motor_tune_t *out);
