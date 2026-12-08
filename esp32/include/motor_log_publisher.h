// Publica en TOPIC_MOTOR_LOG las muestras a 100 Hz del lazo de velocidad,
// mientras el registro esta activado (barco/motor/tune {"log":true}).
#pragma once

// Llamar despues de mqtt_link_start() y motor_task_start().
void motor_log_publisher_start(void);
