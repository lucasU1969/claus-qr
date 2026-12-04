// Logica pura de la bateria (2S 18650): tension del pin -> tension del pack,
// filtro, nivel con histeresis y carga aproximada. Sin hardware: se prueba en
// la PC (tests/test_bat_logic.c).
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    BAT_OK = 0,
    BAT_LOW,        // cargar pronto
    BAT_CRITICAL,   // cargar ya: debajo de esto se daña la celda
    BAT_ABSENT,
} bat_level_t;

typedef struct {
    bool        started;
    float       v_filt;          // tension del pack filtrada (V)
    bat_level_t level;           // nivel confirmado
    bat_level_t pending;         // nivel candidato a reemplazarlo
    uint32_t    pending_since_ms;
} bat_state_t;

// Tension en el pin (V) -> tension del pack (V), con el divisor de config.h.
float bat_pin_to_pack(float pin_v);

void bat_init(bat_state_t *s);

// Agrega una medicion del pack (V). El nivel cambia solo si el nuevo se
// sostiene BAT_HOLD_MS: los picos de corriente de los motores no lo disparan.
// Devuelve true si el nivel cambio.
bool bat_update(bat_state_t *s, float pack_v, uint32_t now_ms);

// Carga aproximada (0..100 %) segun la tension.
int bat_percent(float pack_v);

const char *bat_level_name(bat_level_t l);
