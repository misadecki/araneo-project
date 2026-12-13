#ifndef SERVO_THREAD_H
#define SERVO_THREAD_H

#include <stdbool.h>
#include "servo.h"

void servo_manual_set(bool on);
bool servo_manual_get(void);
int servo_rest_write(void);
float servo_rest_rad(servo_id_t id);
int servo_sleep(void);
int servo_wakeup(void);
void servo_angle_log_set(uint32_t period_ms);

#endif // SERVO_THREAD_H
