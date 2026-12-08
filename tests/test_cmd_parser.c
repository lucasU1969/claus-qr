#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "cmd_parser.h"

static bool parse(const char *s, motor_cmd_t *c)
{
    return cmd_parse(s, strlen(s), c);
}

static bool tune(const char *s, motor_tune_t *t)
{
    return tune_parse(s, strlen(s), t);
}

static bool test_tune(void)
{
    motor_tune_t t;

    assert(tune("{\"kp\":0.3,\"ki\":2,\"i_max\":20,\"tau_ref_ms\":120,"
                "\"lazo\":true,\"log\":false}", &t));
    assert(t.set_kp && t.kp == 0.3f && t.set_ki && t.ki == 2.0f);
    assert(t.set_i_max && t.i_max == 20.0f);
    assert(t.set_tau_ref && t.tau_ref_ms == 120.0f);
    assert(t.set_lazo && t.lazo && t.set_log && !t.log);

    // Solo lo que viene.
    assert(tune("{\"ki\":0}", &t));
    assert(t.set_ki && t.ki == 0.0f);
    assert(!t.set_kp && !t.set_i_max && !t.set_tau_ref && !t.set_lazo && !t.set_log);

    assert(tune("{\"log\":true}", &t));
    assert(t.set_log && t.log && !t.set_kp);

    // Limites incluidos.
    assert(tune("{\"kp\":10,\"ki\":100,\"i_max\":100,\"tau_ref_ms\":5000}", &t));

    const char *bad[] = {
        "", "{}", "[1]", "{\"kp\":0.3",
        "{\"Kp\":0.3}",                    // clave desconocida
        "{\"kp\":0.3,\"rpm_a\":90}",      // un comando no es un ajuste
        "{\"kp\":-0.1}", "{\"kp\":10.01}", "{\"ki\":101}",
        "{\"i_max\":-1}", "{\"i_max\":101}",
        "{\"tau_ref_ms\":-1}", "{\"tau_ref_ms\":5001}",
        "{\"kp\":\"0.3\"}", "{\"kp\":null}", "{\"kp\":1e999}",
        "{\"lazo\":1}", "{\"lazo\":\"true\"}", "{\"log\":null}",
        "{\"kp\":0.3,\"kp\":0.4}",        // repetida
    };
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        if (tune(bad[i], &t)) {
            printf("tune acepto: %s\n", bad[i]);
            return false;
        }
        // Rechazado: nada para aplicar.
        assert(!t.set_kp && !t.set_ki && !t.set_i_max && !t.set_tau_ref &&
               !t.set_lazo && !t.set_log);
    }
    return true;
}

int main(void)
{
    motor_cmd_t c;

    assert(parse("{\"rpm_a\":90,\"rpm_b\":-70.5}", &c));
    assert(c.set[0] && c.set[1] && !c.stop);
    assert(c.value[0] == 90.0f && c.value[1] == -70.5f);
    assert(c.mode[0] == MOTOR_MODE_RPM);

    assert(parse("{\"duty_b\":80}", &c));
    assert(!c.set[0] && c.set[1] && c.mode[1] == MOTOR_MODE_DUTY);

    assert(parse("{\"stop\":true,\"rpm_a\":90}", &c));
    assert(c.stop && !c.set[0]);

    const char *bad[] = {
        "", "hola", "[1]", "{}", "{\"rpm\":90}", "{\"RPM_A\":90}",
        "{\"stop\":false}", "{\"rpm_a\":\"90\"}", "{\"rpm_a\":1e999}",
        "{\"rpm_a\":90,\"duty_a\":50}", "{\"rpm_a\":90,\"rpm_b\":null}",
        "{\"rpm_a\":90",
    };
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        if (parse(bad[i], &c)) {
            printf("se acepto: %s\n", bad[i]);
            return 1;
        }
    }

    if (!test_tune()) return 1;

    puts("cmd_parser: OK");
    return 0;
}
