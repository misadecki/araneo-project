#include "commands.h"
#include <stdlib.h>
#include "icons.h"
#include "oled.h"
#include "servo.h"
#include "servo_thread.h"
#include "zephyr/shell/shell.h"
#include <math.h>

int cmd_oled_set_face(const struct shell *sh, size_t argc, char **argv) {
  if (argc < 2) {
    shell_error(sh, "Usage: face [face_id] <standard | angry | sad | smile | "
                "kidding | eliza | sleep | shocked | excited>");
    return -EINVAL;
  }

  icon_id_t icon_id;

  if (icon_id_from_str(argv[1], &icon_id) < 0) {
    shell_error(sh, "Unknown icon.");
    return -EINVAL;
  }

  draw_img(get_icon(icon_id));
  return 0;
}

static int parse_servo_id(const struct shell *sh, const char *s, servo_id_t *id) {
  if (servo_id_from_str(s, id) < 0) {
    shell_error(sh, "Unknown servo: %s", s);
    return -EINVAL;
  }
  return 0;
}

static int parse_float(const struct shell *sh, const char *s, float *out) {
  char *end;
  *out = strtof(s, &end);
  if (end == s || *end != '\0' || !isfinite(*out)) {
    shell_error(sh, "Invalid number %s", s);
    return -EINVAL;
  }
  return 0;
}

static int servo_cmd_log(const struct shell *sh, size_t argc, char **argv) {
  if (strcmp(argv[1], "off") == 0) {
    servo_angle_log_set(0);
    shell_print(sh, "Angle log off.");
    return 0;
  }

  if (strcmp(argv[1], "on") != 0) {
    shell_error(sh, "Usage: servo log on [period_ms] | off");
    return -EINVAL;
  }
  long ms = (argc > 2) ? strtol(argv[2], NULL, 10) : 100;
  if (ms < 20) ms = 20;
  servo_angle_log_set((uint32_t)ms);
  shell_print(sh, "Angle log every %ld ms", ms);
  return 0;
}

// servo deg <id> <deg>
static int servo_cmd_deg(const struct shell *sh, size_t argc, char **argv) {
  servo_id_t id;
  float deg;
  if (parse_servo_id(sh, argv[1], &id) < 0 || parse_float(sh, argv[2], &deg) < 0)
    return -EINVAL;
  
  servo_manual_set(true);
  const int ret = servo_set_deg(id, deg);
  if (ret < 0) {
    shell_error(sh, "Failed to set servo: %d.", ret);
    return ret;
  }
  shell_print(sh, "%s: %.1f deg", servo_name(id), (double)servo_get_deg(id));
  return 0;
}
//servo rad <id> <rad>
static int servo_cmd_rad(const struct shell *sh, size_t argc, char **argv) {
  servo_id_t id;
  float rad;

  if (parse_servo_id(sh, argv[1], &id) < 0 || parse_float(sh, argv[2], &rad) < 0)
    return -EINVAL;

  servo_manual_set(true);
  const int ret = servo_set_rad(id, rad);
  if (ret < 0) {
    shell_error(sh, "Failed to set servo: %d.", ret);
    return ret;
  }
  shell_print(sh, "%s: %.3f, rad (%.1f) deg", servo_name(id), (double)rad,
              (double)servo_get_deg(id));
  return 0;
}
// servo off <id|all>
static int servo_cmd_off(const struct shell *sh, size_t argc, char **argv) {
  servo_manual_set(true);
  if (strcmp(argv[1], "all") == 0) {
    for (int i = 0; i < SERVO_COUNT; ++i) servo_off((servo_id_t)i);

    shell_print(sh, "All servos disabled.");
    return 0;
  }

  servo_id_t id;
  if (parse_servo_id(sh, argv[1], &id) < 0) return -EINVAL;
  const int ret = servo_off(id);
  if (ret < 0) {
    shell_error(sh, "Failed to disable servo: %d.", ret);
  }
  return ret;
}
// servo rest -- all servos to default position
static int servo_cmd_rest(const struct shell *sh, size_t argc, char **argv) {
  servo_manual_set(true);
  const int ret = servo_rest_write();
  if (ret < 0) return -EINVAL;
  shell_print(sh, "Rest pose written.");
  return 0;
}
// servo run -- disable manual control (activate ROS 2 control)
static int servo_cmd_run(const struct shell *sh, size_t argc, char **argv) {
  servo_manual_set(false);
  shell_print(sh, "Manual control disabled.");
  return 0;
}
// servo zero <id> -- set servo to rest position
static int servo_cmd_zero(const struct shell *sh, size_t argc, char **argv) {
  servo_id_t id;
  if (parse_servo_id(sh, argv[1], &id) < 0) return -EINVAL;

  const struct servo_config *c = servo_cfg(id);
  const float zero = c->current_deg - (float)c->dir * servo_rest_rad(id) * RAD_TO_DEG;
  const int ret = servo_set_zero_deg(id, zero);
  if (ret < 0) return ret;
  shell_print(sh, "%s: zero_deg = %.1f (angle_rest = %.1f, rest = %.3f rad)",
              servo_name(id), (double)zero, (double)c->current_deg,
              (double)servo_rest_rad(id));
  return 0;
}
// servo dir <id> <1|-1> -- set servo direction
static int servo_cmd_dir(const struct shell *sh, size_t argc, char **argv) {
  servo_id_t id;
  if (parse_servo_id(sh, argv[1], &id) < 0) return -EINVAL;

  char *end;
  const long dir = strtol(argv[2], &end, 10);
  if (*end != '\0' || (dir != 1 && dir != -1)) {
    shell_error(sh, "dir must be 1 or -1.");
    return -EINVAL;
  }
  return servo_set_dir(id, (int8_t)dir);
}
// servo min|max <id> -- set min or max angle
static int set_limits(const struct shell *sh, const char *name, bool is_min) {
  servo_id_t id;
  if (parse_servo_id(sh, name, &id) < 0) return -EINVAL;

  const struct servo_config *c = servo_cfg(id);
  const float cur = c->current_deg;
  const int ret = is_min ? servo_set_limits(id, cur, c->max_deg) :
    servo_set_limits(id, c->min_deg, cur);
  if (ret < 0) {
    shell_error(sh, "Limits must be min < max: %d.", ret);
    return ret;
  }
  shell_print(sh, "%s: %s = %.1f", servo_name(id), is_min ? "min" : "max",
              (double)cur);
  return 0;
}

static int servo_cmd_min(const struct shell *sh, size_t argc, char **argv) {
  return set_limits(sh, argv[1], true);
}

static int servo_cmd_max(const struct shell *sh, size_t argc, char **argv) {
  return set_limits(sh, argv[1], false);
}
// servo table -- print calibration params
static int servo_cmd_table(const struct shell *sh, size_t argc, char **argv) {
  for (int i = 0; i < SERVO_COUNT; ++i) {
    const struct servo_config *c = servo_cfg((servo_id_t)i);
    shell_print(sh, "%-8s zero=%6.1f dir=%+d min=%6.1f max=%6.1f",
                servo_name((servo_id_t)i), (double)(c->zero_deg), (int)c->dir,
                (double)c->min_deg, (double)c->max_deg);
  }
  return 0;
}
// servo jog <id> <deg> -- change servo angle by dangle
static int servo_cmd_jog(const struct shell *sh, size_t argc, char **argv) {
  servo_id_t id;
  float da;
  if (parse_servo_id(sh, argv[1], &id) < 0 || parse_float(sh, argv[2], &da) < 0) {
    return -EINVAL;
  }

  servo_manual_set(true);
  const int ret = servo_set_deg(id, servo_get_deg(id) + da);
  if (ret < 0) {
    shell_error(sh, "Failed to set angle %d.", ret);
    return ret;
  }
  shell_print(sh, "%s: %.1f deg", servo_name(id), (double)servo_get_deg(id));
  return 0;
}
// servo raw <id> <deg> -- set angle without limits
static int servo_cmd_raw(const struct shell *sh, size_t argc, char **argv) {
  servo_id_t id;
  float deg;
  if (parse_servo_id(sh, argv[1], &id) < 0 || parse_float(sh, argv[2], &deg) < 0)
    return -EINVAL;
  servo_manual_set(true);
  const int ret = servo_set_deg_raw(id, deg);
  if (ret < 0) {
    shell_error(sh, "Failed: %d", ret);
    return ret;
  }
  shell_print(sh, "%s: %.1f deg (no limits)", servo_name(id),
              (double)servo_get_deg(id));
  return 0;
}
// sleep -- put the robot in sleep pose
static int servo_cmd_sleep(const struct shell *sh, size_t argc, char **argv) {
  shell_print(sh, "Folding..");
  servo_sleep();
  shell_print(sh, "Folded, servos off.");
  return 0;
}
// wakeup -- wakeup the robot from sleep pose
static int servo_cmd_wakeup(const struct shell *sh, size_t argc, char **argv) {
  shell_print(sh, "Unfolding..");
  servo_wakeup();
  shell_print(sh, "Rest pose achieved. Use 'servo run' to enable ROS 2 control.");
  return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(servo_cmds,
  SHELL_CMD_ARG(deg, NULL, "<id> <deg> -- set angle [deg]", servo_cmd_deg, 3, 0),
  SHELL_CMD_ARG(rad, NULL, "<id> <rad> -- set angle [rad]", servo_cmd_rad, 3, 0),
  SHELL_CMD_ARG(off, NULL, "<id|all> -- disable servo/all servos", servo_cmd_off, 2, 0),

  SHELL_CMD(rest, NULL, "Rest pose for current calibration", servo_cmd_rest),
  SHELL_CMD(run, NULL, "Disable manual control (activate ROS 2 control)",
                servo_cmd_run),
  SHELL_CMD_ARG(zero, NULL, "<id> -- set zero_deg from current pose at rest",
                servo_cmd_zero, 2, 0),
  SHELL_CMD_ARG(dir, NULL, "<id> <1|-1> -- set servo direction", servo_cmd_dir, 3, 0),
  SHELL_CMD_ARG(min, NULL, "<id> -- set min limit to current angle",
                servo_cmd_min, 2, 0),
  SHELL_CMD_ARG(max, NULL, "<id> -- set max limit to current angle",
                servo_cmd_max, 2, 0),
  SHELL_CMD(table, NULL, "print calibration table", servo_cmd_table),
  SHELL_CMD_ARG(jog, NULL, "<id> <delta_deg> -- shift angle by delta_deg",
                servo_cmd_jog, 3, 0),
  SHELL_CMD_ARG(raw, NULL, "<id> <deg> -- set angle ignoring limits",
                servo_cmd_raw, 3, 0),
  SHELL_CMD(sleep, NULL, "Fold the robot for transport, servos off",
            servo_cmd_sleep),
  SHELL_CMD(wakeup, NULL, "Unfold the robot to the rest pose", servo_cmd_wakeup),
  SHELL_CMD_ARG(log, NULL, "on [period_ms] | off -- periodic angle log",
                servo_cmd_log, 2, 1),
  SHELL_SUBCMD_SET_END
);

SHELL_CMD_REGISTER(servo, &servo_cmds, "Servo commands", NULL);
SHELL_CMD_REGISTER(face, NULL, "OLED commands", cmd_oled_set_face);
