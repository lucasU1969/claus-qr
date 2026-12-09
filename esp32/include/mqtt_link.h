// Propietario unico del cliente MQTT (como en la practica 11), y nombres de
// los topics. Orden: mqtt_link_init -> registrar handlers -> mqtt_link_start.
#pragma once

#include "mqtt_client.h"

// Llega por build_flags desde esp32/secrets.ini.
#ifndef TOPIC_PREFIX
#define TOPIC_PREFIX "barco"
#endif

#define TOPIC_MOTOR_CMD    TOPIC_PREFIX "/motor/cmd"
#define TOPIC_MOTOR_TUNE   TOPIC_PREFIX "/motor/tune"
#define TOPIC_MOTOR_STATE  TOPIC_PREFIX "/motor/state"
#define TOPIC_MOTOR_LOG    TOPIC_PREFIX "/motor/log"
#define TOPIC_SONAR_STATE  TOPIC_PREFIX "/sonar/state"
#define TOPIC_BAT_STATE    TOPIC_PREFIX "/bat/state"
#define TOPIC_IMU_STATE    TOPIC_PREFIX "/imu/state"
#define TOPIC_TELEMETRIA   TOPIC_PREFIX "/telemetria"
#define TOPIC_FSM_CMD      TOPIC_PREFIX "/fsm/cmd"
#define TOPIC_FSM_ESTADO   TOPIC_PREFIX "/fsm/estado"
#define TOPIC_FSM_EVENTO   TOPIC_PREFIX "/fsm/evento"
#define TOPIC_FSM_REGISTRO TOPIC_PREFIX "/fsm/registro"

#include <stdbool.h>

bool mqtt_link_init(void);
void mqtt_link_start(void);
esp_mqtt_client_handle_t mqtt_link_get_client(void);
bool mqtt_link_publish(const char *topic, const char *msg, int len);
// Igual, pero el broker lo guarda y se lo da a quien se suscriba despues.
bool mqtt_link_publish_retained(const char *topic, const char *msg, int len);
// Conectado al broker. false si no hay cliente (sin WiFi o sin secrets.ini).
bool mqtt_link_connected(void);
