#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "bat_logic.h"
#include "config.h"

static int near(float a, float b, float tol) { return fabsf(a - b) < tol; }

// Alimenta una tension constante durante ms milisegundos, de a BAT_SAMPLE_MS.
static uint32_t feed(bat_state_t *s, float v, uint32_t t, uint32_t ms)
{
    for (uint32_t end = t + ms; t < end; t += BAT_SAMPLE_MS) {
        bat_update(s, v, t);
    }
    return t;
}

int main(void)
{
    // Divisor: el pin por el factor (R_TOP + R_BOTTOM) / R_BOTTOM.
    const float k = (BAT_R_TOP_OHM + BAT_R_BOTTOM_OHM) / BAT_R_BOTTOM_OHM;
    assert(near(bat_pin_to_pack(1.0f), k * BAT_CAL_FACTOR, 1e-4f));
    assert(bat_pin_to_pack(0.0f) == 0.0f);

    // Carga aproximada.
    assert(bat_percent(8.4f) == 100);
    assert(bat_percent(9.0f) == 100);
    assert(bat_percent(6.6f) == 0);
    assert(bat_percent(5.0f) == 0);
    assert(bat_percent(7.4f) == 40); // 3.7 V por celda
    assert(bat_percent(7.5f) == 50); // a mitad de 3.7 y 3.8
    assert(bat_percent(NAN) == 0);

    bat_state_t s;
    uint32_t t = 0;

    // La primera medicion fija el nivel sin esperar.
    bat_init(&s);
    assert(bat_update(&s, 8.0f, t) && s.level == BAT_OK);
    bat_init(&s);
    assert(bat_update(&s, 6.0f, t) && s.level == BAT_CRITICAL);
    bat_init(&s);
    assert(bat_update(&s, 0.1f, t) && s.level == BAT_ABSENT);

    // Un pico corto (arranque de motor, ~150 ms) no cambia el nivel.
    bat_init(&s);
    t = feed(&s, 7.2f, 0, 2000);
    assert(s.level == BAT_OK);
    t = feed(&s, 5.7f, t, 200);
    t = feed(&s, 7.2f, t, 5000);
    assert(s.level == BAT_OK);

    // Por debajo del umbral, sostenido: pasa a baja despues de BAT_HOLD_MS.
    t = feed(&s, 6.9f, t, BAT_HOLD_MS / 2);
    assert(s.level == BAT_OK);
    t = feed(&s, 6.9f, t, BAT_HOLD_MS + 2000);
    assert(s.level == BAT_LOW);

    // Histeresis: apenas sobre el umbral sigue baja; sobre umbral + hist sube.
    t = feed(&s, BAT_LOW_V + BAT_HYST_V / 2, t, 10000);
    assert(s.level == BAT_LOW);
    t = feed(&s, BAT_LOW_V + BAT_HYST_V + 0.1f, t, 10000);
    assert(s.level == BAT_OK);

    // Critica, y no sale con solo cruzar el umbral.
    t = feed(&s, 6.3f, t, 10000);
    assert(s.level == BAT_CRITICAL);
    t = feed(&s, BAT_CRITICAL_V + BAT_HYST_V / 2, t, 10000);
    assert(s.level == BAT_CRITICAL);

    // Apagar el interruptor con el USB conectado: pasa de ok a sin_bateria
    // sin confirmar critica en el camino. Prenderlo: vuelve directo a ok.
    bat_init(&s);
    t = feed(&s, 8.2f, 0, 2000);
    for (uint32_t end = t + 10000; t < end; t += BAT_SAMPLE_MS) {
        if (bat_update(&s, 0.0f, t)) assert(s.level == BAT_ABSENT);
    }
    assert(s.level == BAT_ABSENT);
    for (uint32_t end = t + 10000; t < end; t += BAT_SAMPLE_MS) {
        if (bat_update(&s, 8.2f, t)) assert(s.level == BAT_OK);
    }
    assert(s.level == BAT_OK);

    // Valores invalidos no rompen el filtro.
    bat_update(&s, NAN, t + BAT_SAMPLE_MS);
    assert(isfinite(s.v_filt));

    puts("bat_logic: OK");
    return 0;
}
