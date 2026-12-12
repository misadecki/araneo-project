#ifndef SERVO_H__
#define SERVO_H__

#include <zephyr/kernel.h>
#include <zephyr/drivers/pwm.h>

#define RAD_TO_DEG 57.2957795f

typedef enum {
  SERVO_FRONT_LEFT_COXA = 0,
  SERVO_FRONT_LEFT_TIBIA,
  SERVO_FRONT_RIGHT_COXA,
  SERVO_FRONT_RIGHT_TIBIA,
  SERVO_BACK_LEFT_COXA,
  SERVO_BACK_LEFT_TIBIA,
  SERVO_BACK_RIGHT_COXA,
  SERVO_BACK_RIGHT_TIBIA,

  SERVO_COUNT
} servo_id_t;

BUILD_ASSERT(SERVO_FRONT_LEFT_COXA   == 0, "order must match ServoCmd.msg");
BUILD_ASSERT(SERVO_FRONT_LEFT_TIBIA  == 1, "order must match ServoCmd.msg");
BUILD_ASSERT(SERVO_FRONT_RIGHT_COXA  == 2, "order must match ServoCmd.msg");
BUILD_ASSERT(SERVO_FRONT_RIGHT_TIBIA == 3, "order must match ServoCmd.msg");
BUILD_ASSERT(SERVO_BACK_LEFT_COXA    == 4, "order must match ServoCmd.msg");
BUILD_ASSERT(SERVO_BACK_LEFT_TIBIA   == 5, "order must match ServoCmd.msg");
BUILD_ASSERT(SERVO_BACK_RIGHT_COXA   == 6, "order must match ServoCmd.msg");
BUILD_ASSERT(SERVO_BACK_RIGHT_TIBIA  == 7, "order must match ServoCmd.msg");

struct servo_config {
  struct pwm_dt_spec pwm;
  float zero_deg;
  int8_t dir;
  float min_deg, max_deg;
  uint32_t min_pulse_ns, max_pulse_ns;
  float current_deg;
};

int servo_init_all(void);
int servo_init(servo_id_t id);
int servo_set_deg_raw(servo_id_t id, float deg);
int servo_set_deg(servo_id_t id, float deg);
int servo_set_rad(servo_id_t id, float rad);
int servo_off(servo_id_t id);
float servo_get_deg(servo_id_t id);
float servo_get_rad(servo_id_t id);
int servo_write_all_rad(const float rad[SERVO_COUNT]);
const struct servo_config* servo_cfg(servo_id_t id);
const char* servo_name(servo_id_t id);
int servo_id_from_str(const char* str, servo_id_t *id);
int servo_set_zero_deg(servo_id_t id, float zero_deg);
int servo_set_dir(servo_id_t id, int8_t dir);
int servo_set_limits(servo_id_t id, float min_deg, float max_deg);

#endif // SERVO_H__
