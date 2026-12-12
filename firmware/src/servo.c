#include "servo.h"
#include "zephyr/drivers/pwm.h"
#include <zephyr/logging/log.h>
#include <strings.h>
#include <math.h>

LOG_MODULE_REGISTER(servo, LOG_LEVEL_INF);
BUILD_ASSERT(SERVO_COUNT == 8);

#define SERVO_DT(node) \
  .pwm = PWM_DT_SPEC_GET(node), \
  .min_pulse_ns = DT_PROP(node, min_pulse), \
  .max_pulse_ns = DT_PROP(node, max_pulse)

#define ZERO(z) .zero_deg = (z), .current_deg = (z)

static const char* const NAMES[SERVO_COUNT] = {
  [SERVO_FRONT_LEFT_COXA] = "flc",
  [SERVO_FRONT_LEFT_TIBIA] = "flt",
  [SERVO_FRONT_RIGHT_COXA] = "frc",
  [SERVO_FRONT_RIGHT_TIBIA] = "frt",
  [SERVO_BACK_LEFT_COXA] = "blc",
  [SERVO_BACK_LEFT_TIBIA] = "blt",
  [SERVO_BACK_RIGHT_COXA] = "brc",
  [SERVO_BACK_RIGHT_TIBIA] = "brt"
};

const char* servo_name(servo_id_t id) {
  return (id < SERVO_COUNT) ? NAMES[id] : "?";
}

int servo_id_from_str(const char *str, servo_id_t *id) {
  if (str == NULL || id == NULL) return -EINVAL;
  for (int i = 0; i < SERVO_COUNT; ++i)
    if (strcasecmp(str, NAMES[i]) == 0) {
      *id = (servo_id_t)i;
      return 0;
    }
  return -ENOENT;
}

static struct servo_config servos[SERVO_COUNT] = {
  [SERVO_FRONT_LEFT_COXA] = {
    SERVO_DT(DT_NODELABEL(servo_flc)), ZERO(100.0f), .dir = -1, .min_deg =
    40.0f, .max_deg = 150.0f
  },

  [SERVO_FRONT_LEFT_TIBIA] = {
    SERVO_DT(DT_NODELABEL(servo_flt)), ZERO(150.0f), .dir = -1, .min_deg =
    20.0f, .max_deg = 160.0f
  },

  [SERVO_FRONT_RIGHT_COXA] = {
    SERVO_DT(DT_NODELABEL(servo_frc)), ZERO(120.0f), .dir = -1, .min_deg =
    70.0f, .max_deg = 150.0f
  },

  [SERVO_FRONT_RIGHT_TIBIA] = {
    SERVO_DT(DT_NODELABEL(servo_frt)), ZERO(30.0f), .dir = -1, .min_deg = 20.0f,
    .max_deg = 150.0f
  },

  [SERVO_BACK_LEFT_COXA] = {
    SERVO_DT(DT_NODELABEL(servo_blc)), ZERO(100.0f), .dir = -1, .min_deg =
    50.0f, .max_deg = 160.0f
  },

  [SERVO_BACK_LEFT_TIBIA] = {
    SERVO_DT(DT_NODELABEL(servo_blt)), ZERO(150.0f), .dir = -1, .min_deg =
    20.0f, .max_deg = 160.0f
  },

  [SERVO_BACK_RIGHT_COXA] = {
    SERVO_DT(DT_NODELABEL(servo_brc)), ZERO(100.0f), .dir = -1, .min_deg = 50.0f,
    .max_deg = 160.0f
  },

  [SERVO_BACK_RIGHT_TIBIA] = {
    SERVO_DT(DT_NODELABEL(servo_brt)), ZERO(30.0f), .dir = -1, .min_deg = 20.0f,
    .max_deg = 150.0f
  },
};

const struct servo_config* servo_cfg(servo_id_t id) {
  return (id < SERVO_COUNT ? &servos[id] : NULL);
}

int servo_set_zero_deg(servo_id_t id, float zero_deg) {
  if (id >= SERVO_COUNT || !isfinite(zero_deg)) return -EINVAL;
  servos[id].zero_deg = zero_deg;
  return 0;
}

int servo_set_dir(servo_id_t id, int8_t dir) {
  if (id >= SERVO_COUNT || (dir != 1 && dir != -1)) return -EINVAL;
  servos[id].dir = dir;
  return 0;
}

int servo_set_limits(servo_id_t id, float min_deg, float max_deg) {
  if (id >= SERVO_COUNT || !isfinite(min_deg) || !isfinite(max_deg) || 
      min_deg > max_deg)
    return -EINVAL;

  servos[id].min_deg = min_deg;
  servos[id].max_deg = max_deg;
  return 0;
}

float servo_get_deg(servo_id_t id) {
  if (id >= SERVO_COUNT)
    return NAN;

  return servos[id].current_deg;
}

float servo_get_rad(servo_id_t id) {
  if (id >= SERVO_COUNT) 
    return NAN;

  const struct servo_config *s = &servos[id];
  return s->dir * (s->current_deg - s->zero_deg) / RAD_TO_DEG;
}

int servo_init(servo_id_t id) {
  if (id >= SERVO_COUNT)
    return -EINVAL;
  const struct servo_config *s = &servos[id];
  if (!pwm_is_ready_dt(&s->pwm)) {
    LOG_ERR("PWM for %d servo isn't ready.", id);
    return -ENODEV;
  }
  if (s->dir != 1 && s->dir != -1) {
    LOG_ERR("Servo: %d: dir must be 1 or -1.", id);
    return -EINVAL;
  }

  return 0;
}

int servo_init_all(void) {
  for (size_t i = 0; i < SERVO_COUNT; ++i) {
    const int r = servo_init((servo_id_t)i);
    if (r < 0)
      return r;
  }

  LOG_INF("Initialized %d servos.", SERVO_COUNT);
  return 0;
}

int servo_set_deg_raw(servo_id_t id, float deg) {
  if (id >= SERVO_COUNT) return -EINVAL;
  struct servo_config *s = &servos[id];
  if (!pwm_is_ready_dt(&s->pwm)) return -ENODEV;
  if (!isfinite(deg)) return -EINVAL;

  deg = fminf(fmaxf(deg, 0.0f), 180.0f);
  const float ns = s->min_pulse_ns + (s->max_pulse_ns - s->min_pulse_ns) * 
                  (deg / 180.0f);
  const int ret = pwm_set_pulse_dt(&s->pwm, (uint32_t)ns);
  if (ret == 0) s->current_deg = deg;
  return ret;
}

int servo_set_deg(servo_id_t id, float deg) {
  if (id >= SERVO_COUNT)
    return -EINVAL;
  struct servo_config *s = &servos[id];
  if (!pwm_is_ready_dt(&s->pwm))
    return -ENODEV;
  if (!isfinite(deg))
    return -EINVAL;

  deg = fminf(fmaxf(deg, s->min_deg), s->max_deg);
  const float ns = s->min_pulse_ns + (s->max_pulse_ns - s->min_pulse_ns) * (deg / 180.0f);
  const int ret = pwm_set_pulse_dt(&s->pwm, (uint32_t)ns);
  if (ret == 0) s->current_deg = deg;

  return ret;
}

int servo_set_rad(servo_id_t id, float rad) {
  if (id >= SERVO_COUNT)
    return -EINVAL;
  const struct servo_config *s = &servos[id];
  return servo_set_deg(id, s->zero_deg + s->dir * rad * RAD_TO_DEG);
}

int servo_off(servo_id_t id) {
  if (id >= SERVO_COUNT)
    return -EINVAL;
  return pwm_set_pulse_dt(&servos[id].pwm, 0);
}

int servo_write_all_rad(const float *rad) {
  for (int i = 0; i < SERVO_COUNT; ++i)
    if (servo_set_rad((servo_id_t)i, rad[i]) < 0)
      LOG_ERR("%d servo failed.", i);
  return 0;
}
