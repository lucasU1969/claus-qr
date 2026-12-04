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

// Crea el bus (la primera vez), libera el bus si quedo colgado, verifica
// WHO_AM_I y configura el sensor. ESP_ERR_NOT_FOUND: WHO_AM_I desconocido.
// Sirve tambien para recuperarlo despues de una falla.
esp_err_t mpu_init(bool log_errors);

// Lectura de 14 bytes: acelerometro y giroscopio.
esp_err_t mpu_read(mpu_raw_t *out);
