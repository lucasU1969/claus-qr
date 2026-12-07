// Medicion de la bateria por el ADC1 (GPIO35): task que mide, clasifica el
// nivel (bat_logic.c) y publica en TOPIC_BAT_STATE.
#pragma once

#include <stdbool.h>
#include "bat_logic.h"

typedef struct {
    bool        valid;     // false hasta la primera medicion
    float       pack_v;    // tension del pack, filtrada (V)
    int         pin_mv;    // tension en el pin, sin filtrar (mV)
    int         percent;   // carga aproximada
    bat_level_t level;
    uint32_t    ts_ms;     // cuando se midio (esp_timer, ms desde el arranque)
} bat_status_t;

// Si el ADC no arranca lo informa en el monitor y sigue sin bateria.
void bat_monitor_start(void);

// Copia el ultimo estado. Se puede llamar desde cualquier task.
void bat_monitor_get(bat_status_t *out);
