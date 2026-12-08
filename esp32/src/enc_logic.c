#include "enc_logic.h"
#include "config.h"

#include <string.h>

enc_magnet_t enc_magnet_from_status(uint8_t status)
{
    if (!(status & 0x20u)) return ENC_MAGNET_NONE;     // MD
    if (status & 0x08u)    return ENC_MAGNET_STRONG;   // MH
    if (status & 0x10u)    return ENC_MAGNET_WEAK;     // ML
    return ENC_MAGNET_OK;
}

const char *enc_magnet_name(enc_magnet_t m)
{
    switch (m) {
    case ENC_MAGNET_OK:     return "ok";
    case ENC_MAGNET_WEAK:   return "debil";
    case ENC_MAGNET_STRONG: return "fuerte";
    case ENC_MAGNET_NONE:   return "ausente";
    default:                return "?";
    }
}

uint16_t enc_raw_from_bytes(uint8_t hi, uint8_t lo)
{
    return (uint16_t)(((uint16_t)(hi & 0x0Fu) << 8) | lo);
}

void enc_est_init(enc_est_t *e, int sign, unsigned window, float tau_ms,
                  unsigned fail_limit)
{
    memset(e, 0, sizeof *e);
    e->sign       = sign < 0 ? -1 : 1;
    e->window     = (uint8_t)(window < 1 ? 1
                            : window > ENC_WINDOW_MAX ? ENC_WINDOW_MAX
                            : window);
    e->tau_ms     = tau_ms > 0.0f ? tau_ms : 0.0f;
    e->fail_limit = (uint8_t)(fail_limit < 1 ? 1 : fail_limit);
}

void enc_est_resync(enc_est_t *e)
{
    e->have_prev = false;
    e->win_idx   = 0;
    e->win_fill  = 0;
    e->valid     = false;
    e->rpm_raw   = 0.0f;
    e->rpm       = 0.0f;
}

void enc_est_fail(enc_est_t *e)
{
    if (e->fails < 255u) e->fails++;
    if (e->fails >= e->fail_limit) {
        e->sensor_ok = false;
        enc_est_resync(e);
    }
}

void enc_est_sample(enc_est_t *e, uint16_t angle, uint32_t t_us)
{
    angle &= (ENC_COUNTS_PER_REV - 1);
    e->fails     = 0;
    e->sensor_ok = true;

    // Con un hueco largo no se sabe cuantas vueltas dio: empezar de nuevo.
    if (e->have_prev && (uint32_t)(t_us - e->prev_us) > ENC_MAX_GAP_US) {
        enc_est_resync(e);
    }
    if (!e->have_prev) {
        e->prev_angle = angle;
        e->prev_us    = t_us;
        e->have_prev  = true;
        e->win_pos[0] = e->position;
        e->win_us[0]  = t_us;
        e->win_idx    = 1 % e->window;
        e->win_fill   = 1;
        return;
    }

    // Delta corregido por el salto 4095 <-> 0: queda en [-2048, 2047].
    int32_t d = (int32_t)angle - (int32_t)e->prev_angle;
    if      (d >= ENC_COUNTS_PER_REV / 2) d -= ENC_COUNTS_PER_REV;
    else if (d < -ENC_COUNTS_PER_REV / 2) d += ENC_COUNTS_PER_REV;
    e->position  += e->sign * d;
    e->prev_angle = angle;
    uint32_t dt_us = t_us - e->prev_us;
    e->prev_us    = t_us;

    // Velocidad sobre la ventana: posicion contra la de hace `window`
    // muestras, con el tiempo real transcurrido (las lecturas tienen jitter).
    if (e->win_fill == e->window) {
        int32_t  dpos = e->position - e->win_pos[e->win_idx];
        uint32_t span = t_us - e->win_us[e->win_idx];
        if (span > 0) {
            e->rpm_raw = (float)dpos * 60.0e6f /
                         ((float)ENC_COUNTS_PER_REV * (float)span);
            if (!e->valid || e->tau_ms <= 0.0f) {
                e->rpm = e->rpm_raw;   // primera estimacion: sin arrastrar 0
            } else {
                float dt_ms = (float)dt_us / 1000.0f;
                float alpha = dt_ms / (e->tau_ms + dt_ms);
                e->rpm += alpha * (e->rpm_raw - e->rpm);
            }
            e->valid = true;
        }
    } else {
        e->win_fill++;
    }
    e->win_pos[e->win_idx] = e->position;
    e->win_us[e->win_idx]  = t_us;
    e->win_idx = (uint8_t)((e->win_idx + 1u) % e->window);
}

bool enc_stall_update(enc_stall_t *s, float duty_abs, float rpm_abs,
                      bool rpm_valid, uint32_t now_ms)
{
    bool suspicious = rpm_valid && duty_abs >= ENC_STALL_DUTY_PCT &&
                      rpm_abs < ENC_STALL_RPM;
    if (!suspicious) {
        s->counting = false;
        s->stalled  = false;
        return false;
    }
    if (!s->counting) {
        s->counting = true;
        s->since_ms = now_ms;
    }
    s->stalled = (now_ms - s->since_ms) >= ENC_STALL_MS;
    return s->stalled;
}
