#include "estado_barco.h"
#include "config.h"

#include "esp_timer.h"

static const bool SONAR_ENABLED[ESTADO_SONARES] = {
    SONAR_1_ENABLED, SONAR_2_ENABLED, SONAR_3_ENABLED,
};

// Edad de un dato tomado en ts_ms. Todos los modulos usan el mismo reloj
// (esp_timer), asi que la resta es directa.
static uint32_t edad(uint32_t now, uint32_t ts_ms)
{
    return now >= ts_ms ? now - ts_ms : 0;
}

void estado_barco_get(estado_barco_t *e)
{
    const uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    e->ts_ms = now;

    motor_task_get_status(e->motor);

    for (int i = 0; i < ESTADO_SONARES; i++) {
        estado_sonar_t *s = &e->sonar[i];
        s->enabled = SONAR_ENABLED[i];
        s->valid   = s->enabled && sonar_task_last(i + 1, &s->r);
        s->edad_ms = s->valid ? edad(now, s->r.ts_ms) : 0;
    }

    bat_monitor_get(&e->bat);
    e->bat_edad_ms = e->bat.valid ? edad(now, e->bat.ts_ms) : 0;

    imu_monitor_get(&e->imu);
    e->imu_valid   = e->imu.ts_ms != 0;
    e->imu_edad_ms = e->imu_valid ? edad(now, e->imu.ts_ms) : 0;
}
