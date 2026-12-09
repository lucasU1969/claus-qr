#include "backoff.h"

void backoff_init(backoff_t *b, uint32_t min_ms, uint32_t max_ms)
{
    if (min_ms == 0) min_ms = 1;
    if (max_ms < min_ms) max_ms = min_ms;
    *b = (backoff_t){ .min_ms = min_ms, .max_ms = max_ms, .actual_ms = min_ms };
}

uint32_t backoff_siguiente(backoff_t *b, uint32_t azar)
{
    const uint32_t base = b->actual_ms;
    // base - 25 % + (0..50 %). En 64 bits: con bases enormes no desborda.
    const uint64_t e = (uint64_t)(base - base / 4) +
                       azar % ((uint64_t)base / 2 + 1);
    const uint32_t espera = e > UINT32_MAX ? UINT32_MAX : (uint32_t)e;

    b->actual_ms = base > b->max_ms / 2 ? b->max_ms : base * 2;
    return espera;
}

void backoff_reset(backoff_t *b)
{
    b->actual_ms = b->min_ms;
}
