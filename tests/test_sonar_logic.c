#include <assert.h>
#include <stdio.h>

#include "sonar_logic.h"
#include "config.h"

int main(void)
{
    assert(sonar_evaluate(false, false, 0, 1.0f, 0).status == SONAR_NO_ECHO);
    assert(sonar_evaluate(true, false, 0, 1.0f, 0).status == SONAR_OUT_OF_RANGE);

    sonar_result_t r = sonar_evaluate(true, true, 2915, 1.0f, 0);   // ~50 cm
    assert(r.status == SONAR_OK && r.mm == 500 && r.echo_us == 2915);

    assert(sonar_evaluate(true, true, 50, 1.0f, 0).status == SONAR_OUT_OF_RANGE);
    assert(sonar_evaluate(true, true, 38000, 1.0f, 0).status == SONAR_OUT_OF_RANGE);
    assert(sonar_evaluate(true, true, UINT32_MAX, 1.0f, 0).status == SONAR_OUT_OF_RANGE);

    // Correccion de sesgo: no cambia el pulso crudo ni rescata un invalido.
    r = sonar_evaluate(true, true, 2915, 1.0f, -10);
    assert(r.status == SONAR_OK && r.mm == 490 && r.echo_us == 2915);
    assert(sonar_evaluate(true, true, 2915, 1.0f, 10).mm == 510);
    assert(sonar_evaluate(true, true, 175, 1.0f, -100).mm == 0);
    assert(sonar_evaluate(true, true, 50, 1.0f, 100).status == SONAR_OUT_OF_RANGE);
    assert(sonar_evaluate(false, false, 0, 1.0f, 10).mm == 0);

    // Escala: se aplica antes del offset, sobre la distancia medida.
    r = sonar_evaluate(true, true, 11662, 1.02f, 0);           // 2000 mm
    assert(r.status == SONAR_OK && r.mm == 2040 && r.echo_us == 11662);
    assert(sonar_evaluate(true, true, 11662, 0.98f, 0).mm == 1960);
    assert(sonar_evaluate(true, true, 11662, 1.02f, -15).mm == 2025);
    assert(sonar_evaluate(true, true, 2915, 1.0f, 0).mm == 500);
    // Redondeo al mm mas cercano: 500 * 1.001 = 500.5 -> 501.
    assert(sonar_evaluate(true, true, 2915, 1.001f, 0).mm == 501);
    // El rango se evalua con la distancia sin corregir.
    assert(sonar_evaluate(true, true, 23324, 1.5f, 0).mm == 6000);
    assert(sonar_evaluate(true, true, 175, 0.5f, -100).mm == 0);
    assert(sonar_evaluate(true, true, 50, 2.0f, 0).status == SONAR_OUT_OF_RANGE);

    puts("sonar_logic: OK");
    return 0;
}
