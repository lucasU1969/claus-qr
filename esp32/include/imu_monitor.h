// IMU: task que lee el MPU-6050 a 100 Hz, calibra el giroscopio al arrancar,
// calcula rumbo e inclinacion (imu_logic.c) y publica en TOPIC_IMU_STATE.
#pragma once

#include <stdint.h>

typedef enum {
    IMU_STATE_INIT = 0,      // esperando al sensor
    IMU_STATE_CALIBRATING,   // midiendo el bias: no mover el barco
    IMU_STATE_OK,
    IMU_STATE_FAIL,          // el sensor no responde; se reintenta solo
} imu_state_t;

typedef struct {
    imu_state_t state;
    float heading_deg;    // 0..360, relativo al arranque, crece a estribor
    float yaw_rate_dps;   // > 0 girando a estribor
    float roll_deg;       // > 0 estribor abajo
    float pitch_deg;      // > 0 proa arriba
    uint32_t ts_ms;       // ultima lectura buena (esp_timer, ms); 0: ninguna
} imu_status_t;

// Si el sensor no esta, lo informa y lo sigue buscando: no frena el arranque.
void imu_monitor_start(void);

// Copia el ultimo estado. Se puede llamar desde cualquier task.
void imu_monitor_get(imu_status_t *out);

const char *imu_state_name(imu_state_t s);
