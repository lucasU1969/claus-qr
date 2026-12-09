// Task del navegador (ver "Modo autonomo" en FSM.md): mientras la FSM esta
// en AUTO, cada NAV_PERIOD_MS lee el rumbo (IMU), la odometria (RPM de los
// motores) y los sonares, corre nav_logic y manda las RPM a los motores por
// la FSM (origen NAVEGADOR). Si el navegador no puede seguir, le avisa a la
// FSM con FSM_EV_AUTO_FALLA. Publica su estado en TOPIC_NAV_ESTADO.
#pragma once

// Lanza la task. Despues de fsm_task_start().
void nav_task_start(void);
