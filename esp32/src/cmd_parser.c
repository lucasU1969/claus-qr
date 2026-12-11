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

// Numero finito en [0, max].
static bool get_num(const cJSON *v, float max, float *out)
{
    if (!cJSON_IsNumber(v) || !isfinite(v->valuedouble)) return false;
    if (v->valuedouble < 0.0 || v->valuedouble > max) return false;
    *out = (float)v->valuedouble;
    return true;
}

static bool get_bool(const cJSON *v, bool *out)
{
    if (!cJSON_IsBool(v)) return false;
    *out = cJSON_IsTrue(v);
    return true;
}

bool tune_parse(const char *data, size_t len, motor_tune_t *out)
{
    memset(out, 0, sizeof *out);

    cJSON *root = cJSON_ParseWithLength(data, len);
    if (!root) return false;

    bool ok  = cJSON_IsObject(root);
    bool any = false;
    for (const cJSON *it = ok ? root->child : NULL; ok && it; it = it->next) {
        const char *k = it->string;
        if      (!strcmp(k, "kp"))
            ok = !out->set_kp && get_num(it, TUNE_KP_MAX, &out->kp) && (out->set_kp = true);
        else if (!strcmp(k, "ki"))
            ok = !out->set_ki && get_num(it, TUNE_KI_MAX, &out->ki) && (out->set_ki = true);
        else if (!strcmp(k, "i_max"))
            ok = !out->set_i_max && get_num(it, TUNE_I_MAX_MAX, &out->i_max) && (out->set_i_max = true);
        else if (!strcmp(k, "tau_ref_ms"))
            ok = !out->set_tau_ref && get_num(it, TUNE_TAU_REF_MAX_MS, &out->tau_ref_ms) && (out->set_tau_ref = true);
        else if (!strcmp(k, "lazo"))
            ok = !out->set_lazo && get_bool(it, &out->lazo) && (out->set_lazo = true);
        else if (!strcmp(k, "log"))
            ok = !out->set_log && get_bool(it, &out->log) && (out->set_log = true);
        else
            ok = false;
        any = true;
    }

    cJSON_Delete(root);
    if (!(ok && any)) memset(out, 0, sizeof *out);
    return ok && any;
}

static const struct {
    const char *nombre;
    fsm_ev_t    orden;
} ORDENES[] = {
    { "rc",     FSM_EV_ORDEN_RC },
    { "idle",   FSM_EV_ORDEN_IDLE },
    { "auto",   FSM_EV_ORDEN_AUTO },
    { "volver", FSM_EV_ORDEN_VOLVER },
    { "estop",  FSM_EV_ORDEN_ESTOP },
    { "reset",  FSM_EV_ORDEN_RESET },
};

bool fsm_cmd_parse(const char *data, size_t len, fsm_cmd_t *out)
{
    memset(out, 0, sizeof *out);

    cJSON *root = cJSON_ParseWithLength(data, len);
    if (!root) return false;

    // Exactamente una clave, "orden", con un string conocido.
    const cJSON *v = cJSON_IsObject(root) ? root->child : NULL;
    bool ok = v && !v->next && !strcmp(v->string, "orden") &&
              cJSON_IsString(v);
    bool encontrada = false;
    if (ok && !strcmp(v->valuestring, "registro")) {
        out->tipo = FSM_CMD_REGISTRO;
        encontrada = true;
    }
    for (size_t i = 0; ok && !encontrada && i < sizeof ORDENES / sizeof ORDENES[0]; i++) {
        if (!strcmp(v->valuestring, ORDENES[i].nombre)) {
            out->tipo  = FSM_CMD_ORDEN;
            out->orden = ORDENES[i].orden;
            encontrada = true;
        }
    }

    cJSON_Delete(root);
    return ok && encontrada;
}

bool joy_cmd_parse(const char *data, size_t len, joy_cmd_t *out)
{
    *out = JOY_CMD_PAREAR;

    cJSON *root = cJSON_ParseWithLength(data, len);
    if (!root) return false;

    // Exactamente una clave, "orden", con un string conocido.
    const cJSON *v = cJSON_IsObject(root) ? root->child : NULL;
    bool ok = v && !v->next && !strcmp(v->string, "orden") &&
              cJSON_IsString(v);
    if (ok && !strcmp(v->valuestring, "parear")) {
        *out = JOY_CMD_PAREAR;
    } else if (ok && !strcmp(v->valuestring, "olvidar")) {
        *out = JOY_CMD_OLVIDAR;
    } else {
        ok = false;
    }

    cJSON_Delete(root);
    return ok;
}
