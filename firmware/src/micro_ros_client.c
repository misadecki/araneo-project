#include <zephyr/logging/log.h>
#include <rcl/rcl.h>
#include <math.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <microros_transports.h>
#include <quadruped_msgs/msg/servo_cmd.h>
#include "rcl/context.h"
#include "rcl/node.h"
#include "rcl/subscription.h"
#include "rmw_microros/ping.h"
#include "rmw_microros/timing.h"
#include "servo.h"
#include "zephyr/kernel.h"
#include "micro_ros_client.h"
#include <zephyr/task_wdt/task_wdt.h>


#define CHECK(x) do {rcl_ret_t r_ = (x); if (r_ != RCL_RET_OK) { \
  LOG_ERR(#x " failed: %d", (int)r_); goto cleanup; }} while (0)

#define MICRO_ROS_STACK_SIZE 16384
#define MICRO_ROS_PRIO 5

LOG_MODULE_REGISTER(micro_ros_client, LOG_LEVEL_INF);
K_MUTEX_DEFINE(cmd_lock);

static quadruped_msgs__msg__ServoCmd servo_msg;
static float latest[SERVO_COUNT];
static int64_t latest_ms;
static uint32_t latest_seq, lost_count;
static bool have_cmd;

BUILD_ASSERT(ARRAY_SIZE(servo_msg.angle_rad) == SERVO_COUNT, "ServoCmd angle size != SERVO_COUNT");
BUILD_ASSERT(sizeof(latest) == sizeof(servo_msg.angle_rad), "latest[] and ServoCmd differ in size");

uint32_t micro_ros_lost_count(void) {
  return lost_count;
}

static void servo_callback(const void* msg_in) {
  const quadruped_msgs__msg__ServoCmd* m = (const
                                            quadruped_msgs__msg__ServoCmd*)msg_in;
  for (int i = 0; i < SERVO_COUNT; ++i)
    if (!isfinite(m->angle_rad[i])) return;

  k_mutex_lock(&cmd_lock, K_FOREVER);
  memcpy(latest, m->angle_rad, sizeof(latest));
  latest_seq = m->seq;
  latest_ms = k_uptime_get();
  have_cmd = true;
  k_mutex_unlock(&cmd_lock);

  if (have_cmd && m->seq > latest_seq)
    lost_count += m->seq - latest_seq - 1;
  latest_seq = m->seq;
}

int micro_ros_get_cmd(float out[SERVO_COUNT], int64_t timeout_ms) {
  int rc = 0;
  k_mutex_lock(&cmd_lock, K_FOREVER);
  if (!have_cmd) rc = -EAGAIN;
  else if (k_uptime_get() - latest_ms > timeout_ms) rc = -ETIMEDOUT;
  else memcpy(out, latest, sizeof(latest));
  k_mutex_unlock(&cmd_lock);

  return rc;
}

static void micro_ros_thread(void *a, void *b, void *c) {
  rmw_uros_set_custom_transport(MICRO_ROS_FRAMING_REQUIRED,
                                (void*)&default_params, zephyr_transport_open,
                                zephyr_transport_close, zephyr_transport_write,
                                zephyr_transport_read);

  while (1) {
    while (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) {
      k_msleep(500);
    }

    LOG_INF("Agent found.");

    int wdt_id = -1;

    rcl_allocator_t alloc = rcl_get_default_allocator();
    rclc_support_t support;
    rcl_node_t node = rcl_get_zero_initialized_node();
    rcl_subscription_t sub = rcl_get_zero_initialized_subscription();
    rclc_executor_t exec;
    bool have_sup = false, have_node = false, have_sub = false, have_exec = false;

    CHECK(rclc_support_init(&support, 0, NULL, &alloc));
    have_sup = true;
    CHECK(rclc_node_init_default(&node, "araneo_firmware", "", &support));
    have_node = true;
    CHECK(rclc_subscription_init_best_effort(&sub, &node,
                                   ROSIDL_GET_MSG_TYPE_SUPPORT(quadruped_msgs, msg,
                                                               ServoCmd),
                                             "/servo_cmd"));
    have_sub = true;
    CHECK(rclc_executor_init(&exec, &support.context, 1, &alloc));
    have_exec = true;
    CHECK(rclc_executor_add_subscription(&exec, &sub, &servo_msg, servo_callback,
                                   ON_NEW_DATA));
    wdt_id = task_wdt_add(PING_PERIOD_MS, NULL, NULL);

    if (wdt_id < 0) {
      LOG_WRN("task_wdt_add failed: %d", wdt_id);
    }

    int missed = 0;
    int64_t last_ping = k_uptime_get();
    while (missed < 3) {
      rclc_executor_spin_some(&exec, RCL_MS_TO_NS(10));
      task_wdt_feed(wdt_id);
      if (k_uptime_get() - last_ping >= PING_PERIOD_MS) {
        last_ping = k_uptime_get();
        
        if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) missed = 0;
        else ++missed;
      }
    }

    LOG_WRN("Agent lost. Reconnecting..");

    cleanup:
      if (wdt_id >= 0) {
        task_wdt_delete(wdt_id);
        wdt_id = -1;
      }

      if (have_sup) {
        rmw_context_t* ctx = rcl_context_get_rmw_context(&support.context);
        rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);
      }

      if (have_exec) rclc_executor_fini(&exec);
      if (have_sub) (void)rcl_subscription_fini(&sub, &node);
      if (have_node) (void)rcl_node_fini(&node);
      if (have_sup) rclc_support_fini(&support);
      k_msleep(500);
  }
}

K_THREAD_DEFINE(micro_ros_thread_id, MICRO_ROS_STACK_SIZE, micro_ros_thread,
                NULL, NULL, NULL, MICRO_ROS_PRIO, 0, 0);
