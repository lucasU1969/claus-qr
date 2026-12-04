// Logica pura de la IMU, sin hardware: ejes del sensor -> ejes del 
// barco, calibracion del giroscopio, rumbo e inclinacion.
//
// Ejes del barco: [0] adelante (proa), [1] izquierda (babor), [2] arriba.
#pragma once

#include <stdbool.h>

typedef enum {
    IMU_AXIS_X_POS = 0, IMU_AXIS_X_NEG,
    IMU_AXIS_Y_POS,     IMU_AXIS_Y_NEG,
    IMU_AXIS_Z_POS,     IMU_AXIS_Z_NEG,
} imu_axis_t;

// true si forward y up son ejes distintos del sensor (no X y -X, por ejemplo).
bool imu_axes_valid(imu_axis_t forward, imu_axis_t up);

// Vector en ejes del sensor -> ejes del barco. La izquierda sale de
// up x forward, asi que no hay que configurarla.
void imu_to_body(const float sensor[3], imu_axis_t forward, imu_axis_t up,
                 float body[3]);

// ---- Calibracion del giroscopio (barco quieto) ----

typedef struct {
    int   n;
    float gyro_sum[3], gyro_min[3], gyro_max[3];   // grad/s, ejes del sensor
    float acc_sum[3];                              // g, ejes del sensor
} imu_cal_t;

typedef enum {
    IMU_CAL_PENDING = 0,   // faltan muestras
    IMU_CAL_DONE,
    IMU_CAL_MOVED,         // se movio: empezar de nuevo
} imu_cal_result_t;

void imu_cal_reset(imu_cal_t *c);

// Agrega una muestra. Con IMU_CAL_SAMPLES muestras, termina: si ningun eje
// del giroscopio varió mas de IMU_CAL_MAX_RANGE_DPS, devuelve el bias (lo que
// marca quieto) y la gravedad media.
imu_cal_result_t imu_cal_add(imu_cal_t *c, const float gyro_dps[3],
                             const float acc_g[3], float bias_dps[3],
                             float acc_mean_g[3]);

// ---- Rumbo e inclinacion ----

typedef struct {
    bool  started;
    float heading_deg;    // 0..360, crece girando a estribor (como brujula)
    float yaw_rate_dps;   // > 0 girando a estribor
    float roll_deg;       // > 0 estribor abajo
    float pitch_deg;      // > 0 proa arriba
} imu_att_t;

void imu_att_reset(imu_att_t *a);

// gyro y acc en ejes del barco, el giroscopio ya sin bias; dt en segundos.
// El rumbo es relativo al arranque y deriva unos grados por minuto.
void imu_att_update(imu_att_t *a, const float gyro_dps[3],
                    const float acc_g[3], float dt_s);

// Lleva un angulo a 0..360.
float imu_wrap360(float deg);
