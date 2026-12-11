#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <math.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/task_wdt/task_wdt.h>
#include "micro_ros_client.h"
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

LOG_MODULE_REGISTER(servo_thread, LOG_LEVEL_INF);

static const float REST[SERVO_COUNT] = {0};
static atomic_t servo_manual = ATOMIC_INIT(0);

enum servo_state_t {
  LOCKED,
  SYNC,
  TRACK
};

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

static void set_state(enum servo_state_t *st, enum servo_state_t next) {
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

  enum servo_state_t st = LOCKED;
  bool pwm_off = false;
  bool was_manual = false;
  int64_t last_fresh = k_uptime_get();
  int64_t next = last_fresh;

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
