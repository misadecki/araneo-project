#include "button.h"
#include "led.h"
#include "buck.h"
// #include "wifi.h"
// #include "communication.h"
#include <zephyr/kernel.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/task_wdt/task_wdt.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/hwinfo.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

int main(void) {
  uint32_t cause = 0;
  if (hwinfo_get_reset_cause(&cause) == 0) {
    LOG_INF("reset cause: 0x%08x", cause);
    hwinfo_clear_reset_cause();
  }

  button_init();
  led_init();
  buck_init();
  buck_on();

  //wifi_init();
  //communication_start_thread();

  while (1) {
    toggle_led();
    k_msleep(500);
  }
  return 0;
}
