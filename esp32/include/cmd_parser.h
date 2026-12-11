// Parser del JSON de grupo/motor/cmd (contrato en COMMS.md): lo traduce al
// comando de motores (motor_cmd.h). Solo depende de cJSON: se testea en la PC.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include "motor_cmd.h"
#include "fsm_logic.h"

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

// JSON de grupo/fsm/cmd: una orden para la maquina de estados, o el pedido
// del registro de transiciones. Una sola clave, "orden", con un string:
//   "rc", "idle", "auto", "volver", "estop", "reset"  -> FSM_EV_ORDEN_*
//   "registro"                                        -> publicar el registro
// Cualquier otra cosa se rechaza (todo o nada, como los demas).
typedef enum {
    FSM_CMD_ORDEN = 0,
    FSM_CMD_REGISTRO,
} fsm_cmd_tipo_t;

typedef struct {
    fsm_cmd_tipo_t tipo;
    fsm_ev_t       orden;   // con FSM_CMD_ORDEN
} fsm_cmd_t;

bool fsm_cmd_parse(const char *data, size_t len, fsm_cmd_t *out);

// JSON de grupo/joy/cmd: el Bluetooth del joystick. Mismo formato que
// fsm/cmd, una sola clave "orden":
//   "parear"  -> abrir la ventana de emparejamiento
//   "olvidar" -> borrar los joysticks emparejados
typedef enum {
    JOY_CMD_PAREAR = 0,
    JOY_CMD_OLVIDAR,
} joy_cmd_t;

bool joy_cmd_parse(const char *data, size_t len, joy_cmd_t *out);
