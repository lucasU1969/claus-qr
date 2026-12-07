// Logica pura del HC-SR04: ancho del pulso ECHO -> distancia y estado.
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SONAR_OK = 0,
    SONAR_NO_ECHO,        // ECHO nunca subio: cableado, alimentacion o sensor
    SONAR_OUT_OF_RANGE,   // sin obstaculo, o fuera de [MIN, MAX]
    SONAR_ECHO_STUCK,     // ECHO en alto antes de disparar
} sonar_status_t;

typedef struct {
    sonar_status_t status;
    uint32_t       echo_us;   // 0 si no se midio un pulso completo
    uint32_t       mm;        // valido solo con SONAR_OK
} sonar_result_t;

// rose / fell: se vio el flanco de subida / bajada de ECHO. La distancia se
// corrige como medido * scale + offset_mm (error de escala y sesgo del
// sensor); el rango se evalua antes de corregir.
sonar_result_t sonar_evaluate(bool rose, bool fell, uint32_t echo_us,
                              float scale, int offset_mm);

const char *sonar_status_name(sonar_status_t s);
