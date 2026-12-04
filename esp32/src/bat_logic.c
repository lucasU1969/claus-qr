#include "bat_logic.h"
#include "config.h"

#include <math.h>

float bat_pin_to_pack(float pin_v)
{
    const float k = (BAT_R_TOP_OHM + BAT_R_BOTTOM_OHM) / BAT_R_BOTTOM_OHM;
    return pin_v * k * BAT_CAL_FACTOR;
}

// Para bajar de nivel alcanza con cruzar el umbral; para volver a subir hay
// que pasarlo por BAT_HYST_V. Sin esto, cerca del umbral el nivel oscila.
static bat_level_t classify(float v, bat_level_t cur)
{
    if (v < BAT_ABSENT_V) return BAT_ABSENT;

    float low  = BAT_LOW_V;
    float crit = BAT_CRITICAL_V;
    if (cur == BAT_LOW || cur == BAT_CRITICAL) low += BAT_HYST_V;
    if (cur == BAT_CRITICAL) crit += BAT_HYST_V;

    if (v < crit) return BAT_CRITICAL;
    if (v < low) return BAT_LOW;
    return BAT_OK;
}

void bat_init(bat_state_t *s)
{
    *s = (bat_state_t){0};
}

bool bat_update(bat_state_t *s, float pack_v, uint32_t now_ms)
{
    if (!isfinite(pack_v) || pack_v < 0.0f) pack_v = 0.0f;

    // La primera medicion fija el nivel sin esperar.
    if (!s->started) {
        s->started = true;
        s->v_filt  = pack_v;
        s->level   = s->pending = classify(pack_v, BAT_OK);
        return true;
    }

    s->v_filt += BAT_FILTER_ALPHA * (pack_v - s->v_filt);

    bat_level_t cand = classify(s->v_filt, s->level);
    if (cand == s->level) {
        s->pending = s->level;
        return false;
    }
    if (cand != s->pending) {
        s->pending          = cand;
        s->pending_since_ms = now_ms;
    }
    if (now_ms - s->pending_since_ms >= BAT_HOLD_MS) {
        s->level = cand;
        return true;
    }
    return false;
}

// Tension en reposo de una celda de litio vs carga. Es aproximada: depende
// de la celda, de la temperatura y de la corriente.
static const float CELL_CURVE[][2] = {
    {3.30f,   0}, {3.50f,  10}, {3.60f,  20}, {3.70f,  40}, {3.80f,  60},
    {3.90f,  75}, {4.00f,  85}, {4.10f,  95}, {4.20f, 100},
};
#define CURVE_LEN (int)(sizeof CELL_CURVE / sizeof CELL_CURVE[0])

int bat_percent(float pack_v)
{
    if (!isfinite(pack_v)) return 0;
    float cell = pack_v / BAT_CELLS;
    if (cell <= CELL_CURVE[0][0]) return 0;
    if (cell >= CELL_CURVE[CURVE_LEN - 1][0]) return 100;
    for (int i = 1; i < CURVE_LEN; i++) {
        if (cell < CELL_CURVE[i][0]) {
            float v0 = CELL_CURVE[i - 1][0], p0 = CELL_CURVE[i - 1][1];
            float v1 = CELL_CURVE[i][0],     p1 = CELL_CURVE[i][1];
            return (int)lroundf(p0 + (p1 - p0) * (cell - v0) / (v1 - v0));
        }
    }
    return 100;
}

const char *bat_level_name(bat_level_t l)
{
    switch (l) {
    case BAT_OK:       return "ok";
    case BAT_LOW:      return "baja";
    case BAT_CRITICAL: return "critica";
    case BAT_ABSENT:   return "sin_bateria";
    }
    return "?";
}
