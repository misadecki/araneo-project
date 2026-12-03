#ifndef MICRO_ROS_CLIENT_H
#define MICRO_ROS_CLIENT_H

#include <zephyr/kernel.h>
#include "servo.h"

#define CMD_TIMEOUT_MS 250
#define PING_PERIOD_MS 1000

int micro_ros_get_cmd(float out[SERVO_COUNT], int64_t timeout_ms);
uint32_t micro_ros_lost_count(void);

#endif // MICRO_ROS_CLIENT_H
