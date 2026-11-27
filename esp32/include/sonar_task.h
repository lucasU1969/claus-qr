// Task que dispara los sonares habilitados por turno y encola cada medicion.
// El ancho de ECHO se mide con interrupciones en ambos flancos y esp_timer.
#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "sonar_logic.h"

typedef struct {
    int            id;       // 1..3, como en PINMAP.md
    uint32_t       seq;      // numero de medicion de ese sensor
    uint32_t       ts_ms;
    sonar_result_t result;
} sonar_reading_t;

// Lanza la task. Las mediciones van a `out` (elementos sonar_reading_t); si la
// cola esta llena se descartan.
void sonar_task_start(QueueHandle_t out);
