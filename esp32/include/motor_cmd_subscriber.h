// Recibe TOPIC_MOTOR_CMD y lo pasa a motor_task. Detiene los motores si se
// cae la conexion con el broker.
#pragma once

// Llamar entre mqtt_link_init() y mqtt_link_start().
void motor_cmd_subscriber_init(void);
