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

static bool fsm(const char *s, fsm_cmd_t *c)
{
    return fsm_cmd_parse(s, strlen(s), c);
}

static bool test_fsm_cmd(void)
{
    fsm_cmd_t c;
    const struct { const char *json; fsm_ev_t orden; } bien[] = {
        { "{\"orden\":\"rc\"}",     FSM_EV_ORDEN_RC },
        { "{\"orden\":\"idle\"}",   FSM_EV_ORDEN_IDLE },
        { "{\"orden\":\"auto\"}",   FSM_EV_ORDEN_AUTO },
        { "{\"orden\":\"volver\"}", FSM_EV_ORDEN_VOLVER },
        { "{\"orden\":\"estop\"}",  FSM_EV_ORDEN_ESTOP },
        { " { \"orden\" : \"reset\" } ", FSM_EV_ORDEN_RESET },
    };
    for (size_t i = 0; i < sizeof bien / sizeof bien[0]; i++) {
        assert(fsm(bien[i].json, &c));
        assert(c.tipo == FSM_CMD_ORDEN && c.orden == bien[i].orden);
    }
    assert(fsm("{\"orden\":\"registro\"}", &c) && c.tipo == FSM_CMD_REGISTRO);

    // data no necesita terminar en '\0'.
    const char buf[] = "{\"orden\":\"estop\"}xxxx";
    assert(fsm_cmd_parse(buf, sizeof buf - 5, &c));
    assert(c.orden == FSM_EV_ORDEN_ESTOP);

    const char *bad[] = {
        "", "{}", "[\"estop\"]", "\"estop\"", "{\"orden\":\"estop\"",
        "{\"orden\":\"ESTOP\"}",                 // distingue mayusculas
        "{\"orden\":\"parar\"}", "{\"orden\":\"\"}",
        "{\"orden\":\"rc \"}",
        "{\"Orden\":\"rc\"}", "{\"cmd\":\"rc\"}",
        "{\"orden\":1}", "{\"orden\":null}", "{\"orden\":true}",
        "{\"orden\":[\"rc\"]}",
        "{\"orden\":\"rc\",\"orden\":\"auto\"}",  // repetida
        "{\"orden\":\"rc\",\"rpm_a\":90}",       // clave de mas
        "{\"rpm_a\":90}", "{\"stop\":true}",
    };
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        memset(&c, 0x5A, sizeof c);
        if (fsm(bad[i], &c)) {
            printf("fsm_cmd acepto: %s\n", bad[i]);
            return false;
        }
        assert(c.tipo == FSM_CMD_ORDEN && c.orden == FSM_EV_TICK);  // limpio
    }
    return true;
}

static bool joy(const char *s, joy_cmd_t *c)
{
    return joy_cmd_parse(s, strlen(s), c);
}

static bool test_joy_cmd(void)
{
    joy_cmd_t c;
    assert(joy("{\"orden\":\"parear\"}", &c) && c == JOY_CMD_PAREAR);
    assert(joy(" { \"orden\" : \"olvidar\" } ", &c) && c == JOY_CMD_OLVIDAR);

    // data no necesita terminar en '\0'.
    const char buf[] = "{\"orden\":\"olvidar\"}xxxx";
    assert(joy_cmd_parse(buf, sizeof buf - 5, &c) && c == JOY_CMD_OLVIDAR);

    const char *bad[] = {
        "", "{}", "\"parear\"", "{\"orden\":\"parear\"",
        "{\"orden\":\"PAREAR\"}", "{\"orden\":\"rc\"}",
        "{\"orden\":\"\"}", "{\"Orden\":\"parear\"}",
        "{\"orden\":1}", "{\"orden\":null}",
        "{\"orden\":\"parear\",\"orden\":\"olvidar\"}",
        "{\"orden\":\"parear\",\"x\":1}",
    };
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        if (joy(bad[i], &c)) {
            printf("joy_cmd acepto: %s\n", bad[i]);
            return false;
        }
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
    if (!test_fsm_cmd()) return 1;
    if (!test_joy_cmd()) return 1;

    puts("cmd_parser: OK");
    return 0;
}
