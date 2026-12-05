#include "button.h"
#include "led.h"
#include "buck.h"
// #include "wifi.h"
// #include "communication.h"
#include <zephyr/kernel.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/task_wdt/task_wdt.h>

int main(void) {
  button_init();
  led_init();
  buck_init();

  //wifi_init();
  //communication_start_thread();
  buck_on();
  set_led_on();

  while (1) {
    k_msleep(2000);
  }
  return 0;
}
