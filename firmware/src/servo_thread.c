#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <math.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/task_wdt/task_wdt.h>
#include "micro_ros_client.h"
#include "servo.h"
#include "servo_thread.h"

#define WDT_TIMEOUT_MS 500
#define CMD_TIMEOUT_MS 250
#define RAMP_ACTIVE_RAD_S 10.0f // track: following ROS 2 commands speed
#define RAMP_SYNC_RAD_S 0.5f    // sync: syncing poses speed
#define RAMP_RETURN_RAD_S 0.5f  // locked: slowly return to REST
#define SYNC_TOL_RAD 0.05f
#define SERVO_PERIOD_MS 10
#define PWM_OFF_AFTER_MS 500
#define SERVO_STACK_SIZE 2048
#define SERVO_PRIORITY 4
#define POSE_SPEED_DPS 60.0f
#define POSE_STEP_MS 10
#define ANGLE_LOG_DEFAULT_MS 100

LOG_MODULE_REGISTER(servo_thread, LOG_LEVEL_INF);

static const float REST[SERVO_COUNT] = {0.0f};
static const float SLEEP[SERVO_COUNT] = { 40.0f, 0.0f, 
                                         170.0f, 180.0f, 
                                          10.0f, 0.0f, 
                                         10.0f, 180.0f};
static atomic_t servo_manual = ATOMIC_INIT(0);
static atomic_t angle_log_ms = ATOMIC_INIT(0);

enum servo_state {
  LOCKED,
  SYNC,
  TRACK
};

enum servo_group {
  COXA,
  TIBIA
};

static enum servo_group group_of(int i) {
  return (i % 2) ? TIBIA : COXA;
}

void servo_angle_log_set(uint32_t period_ms) {
  atomic_set(&angle_log_ms, (atomic_val_t)period_ms);
}

bool servo_manual_get(void) {
  return atomic_get(&servo_manual) != 0;
}

void servo_manual_set(bool on) {
  atomic_set(&servo_manual, on ? 1 : 0);
}

int servo_rest_write(void) {
  return servo_write_all_rad(REST);
}

float servo_rest_rad(servo_id_t id) {
  return REST[id];
}

static void log_angles(const char *state, const float rad[SERVO_COUNT]) {
  LOG_INF("%s FL %6.1f %6.1f | FR %6.1f %6.1f | BL %6.1f %6.1f | BR %6.1f %6.1f",
          state,
          (double)(rad[0] * RAD_TO_DEG), (double)(rad[1] * RAD_TO_DEG),
          (double)(rad[2] * RAD_TO_DEG), (double)(rad[3] * RAD_TO_DEG),
          (double)(rad[4] * RAD_TO_DEG), (double)(rad[5] * RAD_TO_DEG),
          (double)(rad[6] * RAD_TO_DEG), (double)(rad[7] * RAD_TO_DEG));
}

static int servos_move_to(const float target[SERVO_COUNT], enum servo_group g) {
  const float step = POSE_SPEED_DPS * (POSE_STEP_MS / 1000.0f);
  bool done = false;

  while (!done) {
    done = true;
    for (int i = 0; i < SERVO_COUNT; ++i) {
      if (group_of(i) != g) continue;
      const float cur = servo_get_deg((servo_id_t)i);
      const float d = target[i] - cur;
      if (fabsf(d) <= step) {
        servo_set_deg_raw((servo_id_t)i, target[i]);
      } else {
        servo_set_deg_raw((servo_id_t)i, cur + (d > 0 ? step: -step));
        done = false;
      }
    }
    k_msleep(POSE_STEP_MS);
  }
  return 0;
}

int servo_sleep(void) {
  servo_manual_set(true);
  servos_move_to(SLEEP, TIBIA);
  servos_move_to(SLEEP, COXA);
  for (int i = 0; i < SERVO_COUNT; ++i) servo_off((servo_id_t)i);
  return 0;
}

int servo_wakeup(void) {
  servo_manual_set(true);
  float rest_deg[SERVO_COUNT];
  for (int i = 0; i < SERVO_COUNT; ++i) {
    const struct servo_config *c = servo_cfg((servo_id_t)i);
    rest_deg[i] = c->zero_deg + c->dir * REST[i] * RAD_TO_DEG;
  }
  servos_move_to(rest_deg, COXA);
  servos_move_to(rest_deg, TIBIA);
  return 0;
}

static float max_dev(const float a[SERVO_COUNT], const float b[SERVO_COUNT]) {
  float m = 0.0f;
  for (int i = 0; i < SERVO_COUNT; ++i)
    m = fmaxf(m, fabsf(a[i] - b[i]));

  return m;
}

// cur -- last set angles
// tgt -- target
// compare std::clamp
static float ramp(float cur, float tgt, float step) {
  const float d = tgt - cur;
  if (d > step) return cur + step;
  if (d < -step) return cur - step;
  return tgt;
}

static void set_state(enum servo_state *st, enum servo_state next) {
  static const char* const names[] = {"LOCKED", "SYNC", "TRACK"};
  if (*st != next) {
    LOG_INF("-> %s", names[next]);
    *st = next;
  }
}

static void servo_thread(void *a, void *b, void *c) {
  if (servo_init_all() < 0) {
    LOG_ERR("Servo init failed.");
    return;
  }

  float cur[SERVO_COUNT], cmd[SERVO_COUNT], tgt[SERVO_COUNT];
  memcpy(cur, REST, sizeof(cur));
  servo_write_all_rad(cur);

  const int wdt_id = task_wdt_add(WDT_TIMEOUT_MS, NULL, NULL);
  if (wdt_id < 0) {
    LOG_ERR("Servo watchdog add failed %d.", wdt_id);
  }

  enum servo_state st = LOCKED;
  bool pwm_off = false;
  bool was_manual = false;
  int64_t last_fresh = k_uptime_get();
  int64_t next = last_fresh;
  int64_t last_log = 0;

  while (1) {
    const int64_t now = k_uptime_get();

    if (servo_manual_get()) {
      was_manual = true;
    } else {
      if (was_manual) {
        for (int i = 0; i < SERVO_COUNT; ++i)
          cur[i] = servo_get_rad((servo_id_t)i);
        set_state(&st, LOCKED);
        pwm_off = false;
        was_manual = false;
      }

      const bool fresh = (micro_ros_get_cmd(cmd, CMD_TIMEOUT_MS) == 0);

      if (!fresh) {
        set_state(&st, LOCKED);
      } else {
        last_fresh = now;
        if (st == LOCKED) set_state(&st, SYNC);
        if (st == SYNC && max_dev(cur, cmd) < SYNC_TOL_RAD)
          set_state(&st, TRACK);
      }

      float rate;
      switch (st) {
        case TRACK:
          memcpy(tgt, cmd, sizeof(tgt));
          rate = RAMP_ACTIVE_RAD_S;
          break;
        case SYNC:
          memcpy(tgt, cmd, sizeof(tgt));
          rate = RAMP_SYNC_RAD_S;
          break;
        default:
          memcpy(tgt, REST, sizeof(tgt));
          rate = RAMP_RETURN_RAD_S;
          break;
      }

      const float step = rate * (SERVO_PERIOD_MS / 1000.0f);
      for (int i = 0; i < SERVO_COUNT; ++i) {
        cur[i] = ramp(cur[i], tgt[i], step);
      }

      #if PWM_OFF_AFTER_MS > 0
        const bool want_off = (st == LOCKED) && (now - last_fresh > PWM_OFF_AFTER_MS) 
        && max_dev(cur, REST) < 0.01f;
        
        if (want_off && !pwm_off) {
          for (int i = 0; i < SERVO_COUNT; ++i) servo_off((servo_id_t)i);
          pwm_off = true;
        } else if (!want_off) pwm_off = false;
        if (!pwm_off) servo_write_all_rad(cur);
      #else
        servo_write_all_rad(cur);
      #endif

      const uint32_t log_ms = (uint32_t)atomic_get(&angle_log_ms);
      if (log_ms > 0 && (now - last_log) >= log_ms) {
        static const char * const names[] = {"LOCKED", "SYNC", "TRACK"};
        last_log = now;
        log_angles(names[st], cur);
      }
    }

    if (wdt_id >= 0 && task_wdt_feed(wdt_id) != 0) {
      LOG_ERR("Servo watchdog feed error.");
    }

    next += SERVO_PERIOD_MS;
    if (next < k_uptime_get())
      next = k_uptime_get();
    k_sleep(K_TIMEOUT_ABS_MS(next));
  }
}

K_THREAD_DEFINE(servo_thread_id, SERVO_STACK_SIZE, servo_thread, NULL, NULL,
                NULL, SERVO_PRIORITY, 0, 0);

static int wdt_sys_init(void) {
  return task_wdt_init(DEVICE_DT_GET(DT_ALIAS(watchdog0)));
}

SYS_INIT(wdt_sys_init, POST_KERNEL, CONFIG_APPLICATION_INIT_PRIORITY);
