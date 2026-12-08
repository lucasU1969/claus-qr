// Los dos buses I2C del ESP32, compartidos por todos los sensores.
//
//   bus 0 (SDA 21, SCL 22): MPU-6050 (0x68) + AS5600 del motor A (0x36)
//   bus 1 (SDA 14, SCL 17): AS5600 del motor B (0x36)
//
// Los dos AS5600 tienen la misma direccion fija: por eso van en buses
// distintos. La velocidad se fija por dispositivo, al agregarlo al bus.
//
// Ningun sensor resetea el bus a mano: el driver ya lo hace (con el bus
// tomado) cuando una transaccion falla, y un reset desde afuera cortaria la
// transaccion de otro dispositivo del mismo bus.
#pragma once

#include "driver/i2c_master.h"
#include "esp_err.h"

typedef enum {
    I2C_BUS_0 = 0,
    I2C_BUS_1,
    I2C_BUS_COUNT,
} i2c_bus_id_t;

// Crea los dos buses. Llamar una vez al arrancar, antes que cualquier
// sensor. Si un bus no se puede crear lo informa y sigue: los sensores de ese
// bus fallan al iniciar. Devuelve el primer error, o ESP_OK.
esp_err_t i2c_buses_init(void);

// Handle del bus, o NULL si no se pudo crear (o no se llamo a init).
i2c_master_bus_handle_t i2c_bus_get(i2c_bus_id_t bus);
