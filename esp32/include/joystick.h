// Joystick de PS4 por Bluetooth (Bluepad32 + BTstack) manejando los motores.
#pragma once

#include <stdbool.h>

// Lanza la task de Bluetooth: inicializa BTstack y corre su loop. No bloquea.
void joystick_start(void);

typedef struct {
    bool  conectado;    // hay un joystick aceptado
    float stick_max;    // el eje mas desplazado de los dos sticks, 0..1
} joystick_estado_t;

// Lo que la maquina de estados necesita del joystick. Thread-safe.
void joystick_get(joystick_estado_t *out);
