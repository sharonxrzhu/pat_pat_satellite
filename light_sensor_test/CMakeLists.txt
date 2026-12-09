# Light-centre test for the Pat Pat satellite (Pico 2 W). Build on its own:
#   cmake -S light_sensor_test -B build-light -DPICO_BOARD=pico2_w && cmake --build build-light
cmake_minimum_required(VERSION 3.13)
set(PICO_BOARD pico2_w CACHE STRING "Board")
include(pico_sdk_import.cmake)
project(lightled C CXX ASM)
pico_sdk_init()

add_executable(lightled lightled.c)
target_link_libraries(lightled pico_stdlib hardware_i2c pico_cyw43_arch_none)
pico_enable_stdio_usb(lightled 1)
pico_enable_stdio_uart(lightled 0)
pico_add_extra_outputs(lightled)
