#include <assert.h>
#include <stdio.h>

#include "sonar_logic.h"
#include "config.h"

int main(void)
{
    assert(sonar_evaluate(false, false, 0, 0).status == SONAR_NO_ECHO);
    assert(sonar_evaluate(true, false, 0, 0).status == SONAR_OUT_OF_RANGE);

    sonar_result_t r = sonar_evaluate(true, true, 2915, 0);   // ~50 cm
    assert(r.status == SONAR_OK && r.mm == 500 && r.echo_us == 2915);

    assert(sonar_evaluate(true, true, 50, 0).status == SONAR_OUT_OF_RANGE);
    assert(sonar_evaluate(true, true, 38000, 0).status == SONAR_OUT_OF_RANGE);
    assert(sonar_evaluate(true, true, UINT32_MAX, 0).status == SONAR_OUT_OF_RANGE);

    // Correccion de sesgo: no cambia el pulso crudo ni rescata un invalido.
    r = sonar_evaluate(true, true, 2915, -10);
    assert(r.status == SONAR_OK && r.mm == 490 && r.echo_us == 2915);
    assert(sonar_evaluate(true, true, 2915, 10).mm == 510);
    assert(sonar_evaluate(true, true, 175, -100).mm == 0);
    assert(sonar_evaluate(true, true, 50, 100).status == SONAR_OUT_OF_RANGE);
    assert(sonar_evaluate(false, false, 0, 10).mm == 0);

    puts("sonar_logic: OK");
    return 0;
}
