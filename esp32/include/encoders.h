// Los dos encoders AS5600 del barco: A en el bus I2C 0, B en el bus 1.
//
// La task de control llama a encoders_sample() en cada periodo; cualquier
// task lee el resultado con encoders_get(). Un encoder que no responde se
// vuelve a probar cada ENC_RETRY_MS, sin frenar el control.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "enc_logic.h"

#define ENCODER_COUNT  2

typedef enum {
    ENC_ST_DISABLED = 0,   // ENC_x_ENABLED en 0
    ENC_ST_INIT,           // todavia no se lo probo
    ENC_ST_OK,
    ENC_ST_NO_RESPONSE,    // no contesta por I2C (cableado, VCC, bus)
    ENC_ST_NO_MAGNET,      // contesta, pero no detecta el iman
} encoder_state_t;

typedef struct {
    encoder_state_t state;
    bool         valid;      // rpm sirve (estado ok y ventana llena)
    float        rpm;        // filtrada, con signo (ENC_x_SIGN aplicado)
    float        rpm_raw;    // sin filtrar
    int32_t      position;   // odometria en cuentas (4096 por vuelta)
    uint16_t     angle;      // ultimo RAW ANGLE leido, 0..4095
    enc_magnet_t magnet;
    uint8_t      agc;
    uint32_t     errors;     // lecturas I2C fallidas desde el arranque
} encoder_status_t;

// Agrega los encoders habilitados a sus buses (i2c_buses_init() ya tiene que
// haber corrido). No habla con los chips: la primera lectura es en sample.
void encoders_init(void);

// Lee los encoders y actualiza la velocidad. Solo desde la task de control.
void encoders_sample(void);

void encoders_get(int i, encoder_status_t *out);

const char *encoder_state_name(encoder_state_t s);
