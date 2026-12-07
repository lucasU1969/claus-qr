// Foto del barco en un instante: motores, sonares, bateria e IMU juntos, con la
// edad de cada dato. La arma la task de telemetria; la va a usar tambien la
// maquina de estados.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "motor_task.h"
#include "sonar_task.h"
#include "bat_monitor.h"
#include "imu_monitor.h"

#define ESTADO_SONARES  3

// valid en false: el sensor esta deshabilitado o todavia no dio ningun dato
// (edad_ms no significa nada). Una edad grande indica un sensor que dejo de
// actualizar.
typedef struct {
    bool            enabled;
    bool            valid;
    uint32_t        edad_ms;
    sonar_reading_t r;
} estado_sonar_t;

typedef struct {
    uint32_t       ts_ms;   // cuando se armo la foto (esp_timer, ms)

    motor_status_t motor[MOTOR_COUNT];
    estado_sonar_t sonar[ESTADO_SONARES];   // [0] = sonar 1

    bat_status_t   bat;
    uint32_t       bat_edad_ms;

    imu_status_t   imu;
    bool           imu_valid;   // hubo al menos una lectura buena
    uint32_t       imu_edad_ms;
} estado_barco_t;

// Copia el ultimo dato de cada modulo. Cada uno protege lo suyo, asi que se
// puede llamar desde cualquier task.
void estado_barco_get(estado_barco_t *e);
