// Task de la maquina de estados (ver FSM.md): cada FSM_PERIOD_MS arma los
// eventos (ordenes de la cola, flancos de las condiciones del barco, autotest
// y TICK), los pasa por fsm_logic, registra y publica las transiciones.
//
// Tambien es la puerta de los motores: el joystick, barco/motor/cmd y el
// navegador piden con fsm_task_motor() y el arbitro (fsm_arbitrar) decide
// con el estado.
#pragma once

#include <stdbool.h>
#include "fsm_logic.h"
#include "motor_cmd.h"

// Lanza la task. Despues de los modulos que lee (motores, sensores,
// mqtt_link).
void fsm_task_start(void);

// Encola una orden (FSM_EV_ORDEN_*), o un evento del navegador
// (FSM_EV_AUTO_FALLA), para el proximo tick. No bloquea: devuelve false si la
// cola esta llena o la task no arranco.
bool fsm_task_orden(fsm_ev_t orden, fsm_origen_t origen);

// Pide publicar el registro de transiciones en TOPIC_FSM_REGISTRO. Lo hace
// la task en el proximo tick. No bloquea.
void fsm_task_pedir_registro(void);

// Un comando de motor del joystick, de MQTT o del navegador. joy_activo:
// con origen JOYSTICK, algun stick fuera de la zona muerta. Lo aplica, lo
// descarta o frena segun el estado (ver fsm_arbitrar). Devuelve si se aplico.
bool fsm_task_motor(fsm_origen_t origen, const motor_cmd_t *cmd,
                    bool joy_activo);

// Se perdio el joystick o MQTT: frena si era el que manejaba en RC.
void fsm_task_enlace_perdido(fsm_origen_t origen);

// Copia el estado actual de la FSM. Thread-safe.
void fsm_task_get(fsm_t *out);
