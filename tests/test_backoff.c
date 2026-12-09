#include <assert.h>
#include <stdio.h>

#include "backoff.h"

int main(void)
{
    backoff_t b;

    // Sin azar (0): 75 % de la base; la base se duplica hasta el maximo.
    backoff_init(&b, 1000, 10000);
    const uint32_t bases[] = { 1000, 2000, 4000, 8000, 10000, 10000, 10000 };
    for (unsigned i = 0; i < sizeof bases / sizeof bases[0]; i++) {
        assert(b.actual_ms == bases[i]);
        assert(backoff_siguiente(&b, 0) == bases[i] - bases[i] / 4);
    }

    // El azar queda dentro de +-25 % de la base, y llega a los dos bordes.
    for (uint32_t azar = 0; azar < 5000; azar += 7) {
        backoff_reset(&b);
        uint32_t e = backoff_siguiente(&b, azar);
        assert(e >= 750 && e <= 1250);
    }
    backoff_reset(&b);
    assert(backoff_siguiente(&b, 500) == 1250);
    backoff_reset(&b);
    assert(backoff_siguiente(&b, 0xFFFFFFFFu) <= 1250);

    // Reset: vuelve a empezar.
    backoff_reset(&b);
    assert(b.actual_ms == 1000);

    // Un maximo que no es potencia de 2 del minimo no se pasa.
    backoff_init(&b, 300, 1000);
    uint32_t vistos[6];
    for (int i = 0; i < 6; i++) {
        vistos[i] = b.actual_ms;
        backoff_siguiente(&b, 0);
        assert(b.actual_ms <= 1000);
    }
    assert(vistos[0] == 300 && vistos[1] == 600 && vistos[2] == 1000);

    // Sin desborde con valores grandes.
    backoff_init(&b, 0x80000000u, 0xFFFFFFFFu);
    backoff_siguiente(&b, 0);
    assert(b.actual_ms == 0xFFFFFFFFu);
    uint32_t e = backoff_siguiente(&b, 0xFFFFFFFFu);
    assert(e >= 0xFFFFFFFFu - 0xFFFFFFFFu / 4);

    // Parametros invalidos: minimo 1, maximo al menos el minimo.
    backoff_init(&b, 0, 0);
    assert(b.min_ms == 1 && b.max_ms == 1 && backoff_siguiente(&b, 0) >= 1);
    backoff_init(&b, 500, 100);
    assert(b.max_ms == 500);

    printf("backoff: OK\n");
    return 0;
}
