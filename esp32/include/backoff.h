// Espera entre reintentos que se duplica en cada falla (backoff exponencial),
// con un poco de azar para que dos clientes no reintenten sincronizados. La
// usan el WiFi y MQTT. Logica pura: se prueba en la PC (tests/test_backoff.c).
#pragma once

#include <stdint.h>

typedef struct {
    uint32_t min_ms;
    uint32_t max_ms;
    uint32_t actual_ms;   // la base del proximo reintento
} backoff_t;

void backoff_init(backoff_t *b, uint32_t min_ms, uint32_t max_ms);

// Espera para el proximo reintento: la base actual +-25 % segun azar (un
// numero cualquiera, por ejemplo esp_random()). Despues duplica la base,
// hasta max_ms.
uint32_t backoff_siguiente(backoff_t *b, uint32_t azar);

// Se conecto: el proximo corte vuelve a empezar desde min_ms.
void backoff_reset(backoff_t *b);
