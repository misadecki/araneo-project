cmake_minimum_required(VERSION 3.20.0)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(DTC_OVERLAY_FILE "${CMAKE_CURRENT_SOURCE_DIR}/boards/rpi_pico2.overlay")
list(APPEND ZEPHYR_EXTRA_MODULES
  "/workspace/zephyrproject/modules/lib/micro_ros_zephyr_module/modules/libmicroros"
)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(araneo LANGUAGES C)

target_include_directories(app PRIVATE inc)
target_sources(app PRIVATE
  src/main.c
  src/oled.c
  src/icons.c
  src/servo.c
  src/commands.c
  src/button.c
  src/display_manager.c
  src/led.c
  src/buck.c
  src/micro_ros_client.c
  src/servo_thread.c
  # src/wifi.c
  # src/communication.c
)
