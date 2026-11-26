#include "cmd_parser.h"

#include <math.h>
#include <string.h>
#include "cJSON.h"

static const char *RPM_KEYS[MOTOR_COUNT]  = { "rpm_a",  "rpm_b"  };
static const char *DUTY_KEYS[MOTOR_COUNT] = { "duty_a", "duty_b" };

bool cmd_parse(const char *data, size_t len, motor_cmd_t *out)
{
    memset(out, 0, sizeof *out);

    cJSON *root = cJSON_ParseWithLength(data, len);
    if (!root) return false;

    bool ok  = cJSON_IsObject(root);
    bool any = false;

    const cJSON *stop = cJSON_GetObjectItemCaseSensitive(root, "stop");
    if (ok && stop) {
        // Solo se acepta "stop": true.
        ok = cJSON_IsTrue(stop);
        out->stop = ok;
        any = ok;
    }

    for (int i = 0; ok && !out->stop && i < MOTOR_COUNT; i++) {
        const cJSON *rpm  = cJSON_GetObjectItemCaseSensitive(root, RPM_KEYS[i]);
        const cJSON *duty = cJSON_GetObjectItemCaseSensitive(root, DUTY_KEYS[i]);
        if (rpm && duty) { ok = false; break; }

        const cJSON *v = rpm ? rpm : duty;
        if (!v) continue;
        if (!cJSON_IsNumber(v) || !isfinite(v->valuedouble)) { ok = false; break; }

        out->set[i]   = true;
        out->mode[i]  = rpm ? MOTOR_MODE_RPM : MOTOR_MODE_DUTY;
        out->value[i] = (float)v->valuedouble;
        any = true;
    }

    cJSON_Delete(root);
    return ok && any;
}
