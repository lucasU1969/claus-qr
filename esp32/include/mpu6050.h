// Driver del MPU-6050 (GY-521) por I2C.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef struct {
    int16_t acc[3];    // LSB; +-2 g -> 16384 LSB/g
    int16_t gyro[3];   // LSB; +-250 grad/s -> 131 LSB/(grad/s)
} mpu_raw_t;

#define MPU_ACC_LSB_PER_G     16384.0f
#define MPU_GYRO_LSB_PER_DPS  131.0f

// Se agrega al bus I2C 0 (la primera vez; i2c_buses_init() ya tiene que
// haber corrido), verifica WHO_AM_I y configura el sensor.
// ESP_ERR_NOT_FOUND: WHO_AM_I desconocido. Sirve tambien para recuperarlo
// despues de una falla. No resetea el bus: lo comparte con otros sensores.
esp_err_t mpu_init(bool log_errors);

// Lectura de 14 bytes: acelerometro y giroscopio.
esp_err_t mpu_read(mpu_raw_t *out);
