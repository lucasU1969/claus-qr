// Recibe TOPIC_MOTOR_CMD (pasa por el arbitro de la maquina de estados),
// TOPIC_MOTOR_TUNE (va a motor_task), TOPIC_FSM_CMD (ordenes a la maquina de
// estados) y TOPIC_JOY_CMD (Bluetooth del joystick). Si se cae el broker,
// frena solo si MQTT era el que manejaba.
#pragma once

// Llamar entre mqtt_link_init() y mqtt_link_start().
void motor_cmd_subscriber_init(void);
