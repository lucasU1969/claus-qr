#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "cmd_parser.h"

static bool parse(const char *s, motor_cmd_t *c)
{
    return cmd_parse(s, strlen(s), c);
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

    puts("cmd_parser: OK");
    return 0;
}
