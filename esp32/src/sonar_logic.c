#include "sonar_logic.h"
#include "config.h"

// Sonido a ~20 C: 343 m/s. El pulso cubre ida y vuelta.
#define SOUND_UM_PER_US  343u

sonar_result_t sonar_evaluate(bool rose, bool fell, uint32_t echo_us,
                              int offset_mm)
{
    if (!rose) return (sonar_result_t){ .status = SONAR_NO_ECHO };
    if (!fell) return (sonar_result_t){ .status = SONAR_OUT_OF_RANGE };

    uint64_t mm = ((uint64_t)echo_us * SOUND_UM_PER_US + 1000u) / 2000u;
    if (mm < SONAR_MIN_MM || mm > SONAR_MAX_MM) {
        return (sonar_result_t){ .status = SONAR_OUT_OF_RANGE,
                                 .echo_us = echo_us };
    }
    int64_t corrected = (int64_t)mm + offset_mm;
    if (corrected < 0) corrected = 0;
    return (sonar_result_t){ .status = SONAR_OK, .echo_us = echo_us,
                             .mm = (uint32_t)corrected };
}

const char *sonar_status_name(sonar_status_t s)
{
    switch (s) {
    case SONAR_OK:           return "ok";
    case SONAR_NO_ECHO:      return "sin_eco";
    case SONAR_OUT_OF_RANGE: return "fuera_de_rango";
    case SONAR_ECHO_STUCK:   return "eco_trabado";
    default:                 return "?";
    }
}
