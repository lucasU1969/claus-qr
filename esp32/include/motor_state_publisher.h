// Publica el estado de ambos motores en TOPIC_MOTOR_STATE.
#pragma once

// Llamar despues de mqtt_link_start() y motor_task_start().
void motor_state_publisher_start(void);
