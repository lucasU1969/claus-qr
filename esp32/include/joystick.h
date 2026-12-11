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

// Abre la ventana de emparejamiento (JOY_PAREO_MS): busca joysticks en modo
// PS + SHARE. Se cierra sola al conectar uno o al vencer. Thread-safe; si el
// Bluetooth no arranco (JOY_ENABLED 0) solo avisa y devuelve false.
bool joystick_parear(void);

// Borra los joysticks emparejados: el que este conectado sigue hasta que se
// apague, y despues hay que emparejar de nuevo. Thread-safe, como parear.
bool joystick_olvidar(void);
