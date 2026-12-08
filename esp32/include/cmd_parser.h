// Parser del JSON de grupo/motor/cmd (contrato en COMMS.md): lo traduce al
// comando de motores (motor_cmd.h). Solo depende de cJSON: se testea en la PC.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include "motor_cmd.h"

// Valida el mensaje completo: si algo es invalido devuelve false y no hay que
// aplicar ningun campo. `data` no necesita terminar en '\0'.
bool cmd_parse(const char *data, size_t len, motor_cmd_t *out);
