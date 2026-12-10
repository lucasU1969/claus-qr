// Driver I2C del AS5600 (encoder magnetico absoluto, direccion fija 0x36).
// Solo lee: nunca escribe la configuracion ni el registro BURN (0xFF), que
// graba la OTP del chip para siempre. La configuracion de fabrica sirve
// (filtro 16x, sin histeresis, sin watchdog de bajo consumo).
#pragma once

#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

typedef struct {
    i2c_master_dev_handle_t dev;
} as5600_t;

// Agrega el chip al bus (no habla con el: no falla si no esta conectado).
esp_err_t as5600_init(as5600_t *s, i2c_master_bus_handle_t bus);

// RAW ANGLE, 0..4095.
esp_err_t as5600_read_raw(as5600_t *s, uint16_t *angle);

// STATUS (iman detectado / debil / fuerte) y AGC (ganancia automatica: a mitad
// de rango con el iman a buena distancia).
esp_err_t as5600_read_status(as5600_t *s, uint8_t *status, uint8_t *agc);
