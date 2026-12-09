// Task de la maquina de estados (ver FSM.md): cada FSM_PERIOD_MS arma los
// eventos (ordenes de la cola, flancos de las condiciones del barco, autotest
// y TICK), los pasa por fsm_logic, registra y publica las transiciones.
//
// Por ahora solo decide y publica: los motores los siguen comandando el
// joystick y barco/motor/cmd directamente.
#pragma once

#include <stdbool.h>
#include "fsm_logic.h"

// Lanza la task. Despues de los modulos que lee (motores, sensores,
// mqtt_link).
void fsm_task_start(void);

// Encola una orden (FSM_EV_ORDEN_*) para el proximo tick. No bloquea:
// devuelve false si la cola esta llena o la task no arranco.
bool fsm_task_orden(fsm_ev_t orden, fsm_origen_t origen);

// Pide publicar el registro de transiciones en TOPIC_FSM_REGISTRO. Lo hace
// la task en el proximo tick. No bloquea.
void fsm_task_pedir_registro(void);

// Copia el estado actual de la FSM. Thread-safe.
void fsm_task_get(fsm_t *out);
