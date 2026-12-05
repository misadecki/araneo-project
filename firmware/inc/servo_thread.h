#ifndef SERVO_THREAD_H
#define SERVO_THREAD_H

#include <stdbool.h>
#include "servo.h"

void servo_manual_set(bool on);
bool servo_manual_get(void);
void servo_rest_write(void);
float servo_rest_rad(servo_id_t id);

#endif // SERVO_THREAD_H
