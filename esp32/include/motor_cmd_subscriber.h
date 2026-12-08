// Recibe TOPIC_MOTOR_CMD y TOPIC_MOTOR_TUNE y los pasa a motor_task. Detiene
// los motores si se cae la conexion con el broker.
#pragma once

// Llamar entre mqtt_link_init() y mqtt_link_start().
void motor_cmd_subscriber_init(void);
