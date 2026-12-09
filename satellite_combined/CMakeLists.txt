cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD pico2_w CACHE STRING "Board")
include(pico_sdk_import.cmake)

project(satellite C CXX ASM)
# Combined Pat Pat satellite: Nina's firmware (src/, her pins and hardware) plus
# Ashee's X15 remote receiver and Xinrong's face (ours/, ../satellite, ../common).
set(PP_ROOT ${CMAKE_CURRENT_LIST_DIR}/..)
pico_sdk_init()

add_executable(satellite
    src/main.c
    src/motor.c
    src/sensors.c
    src/foc_math.c
    src/pointing.c
    src/eyes.c
    src/servos.c
    src/wings.c
    src/link.c
    src/selftest.c
    src/ble.c
    # [combined]
    ours/remote_link.c
    ours/drive.c
    ours/face.c
    ours/bench.c        # the bench test menu, in the same firmware
    ours/boot_select.c  # starts the full satellite; `bench` there restarts into the test menu
    ${PP_ROOT}/satellite/control.c
    ${PP_ROOT}/common/protocol.c
)
# control.c includes "config.h" meaning OUR common/config.h, not Nina's src/config.h.
set_source_files_properties(${PP_ROOT}/satellite/control.c PROPERTIES COMPILE_OPTIONS "-iquote${PP_ROOT}/common")

target_compile_options(satellite PRIVATE -Wall -Wextra)
target_compile_definitions(satellite PRIVATE PATPAT_ALL=1)

target_link_libraries(satellite
    pico_stdlib
    pico_multicore
    hardware_i2c
    hardware_pwm
    hardware_clocks
    hardware_watchdog
)

# Wi-Fi to the ground station (link.c), on boards with the radio. lwipopts.h is in src/.
target_include_directories(satellite PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src)
# [combined] after src/, so Nina's lwipopts.h / btstack_config.h / config.h win for everything else
target_include_directories(satellite PRIVATE ${CMAKE_CURRENT_LIST_DIR}/ours ${PP_ROOT}/satellite ${PP_ROOT}/common)
if (PICO_CYW43_SUPPORTED)
    target_sources(satellite PRIVATE src/dhcpserver.c)
    target_link_libraries(satellite pico_cyw43_arch_lwip_poll)
    target_compile_definitions(satellite PRIVATE LINK_HAS_WIFI=1 CYW43_HOST_NAME="patpat")
    # Bluetooth LE (ble.c) on the same radio, so the Mac can stay on its own Wi-Fi. btstack_config.h is in src/.
    target_link_libraries(satellite pico_btstack_ble pico_btstack_cyw43)
    target_compile_definitions(satellite PRIVATE LINK_HAS_BLE=1)
    pico_btstack_make_gatt_header(satellite PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src/patpat.gatt)
    suppress_btstack_warnings()
    set_source_files_properties(${PICO_BTSTACK_PATH}/src/ble/sm.c PROPERTIES COMPILE_OPTIONS "-Wno-unused-function")
    # To join your own network instead of making one: copy wifi.example.cmake to wifi.local.cmake (kept out of git)
    include(${CMAKE_CURRENT_LIST_DIR}/wifi.local.cmake OPTIONAL)
    if (WIFI_SSID)
        target_compile_definitions(satellite PRIVATE WIFI_SSID="${WIFI_SSID}" WIFI_PASSWORD="${WIFI_PASSWORD}")
    endif()
else()
    target_compile_definitions(satellite PRIVATE LINK_HAS_WIFI=0 LINK_HAS_BLE=0)
endif()

# Serial over the USB cable, not the UART pins
pico_enable_stdio_usb(satellite 1)
pico_enable_stdio_uart(satellite 0)

pico_add_extra_outputs(satellite)

# [combined] Bench test: open-loop motor spin + I2C scan, no encoder or battery reading needed.
add_executable(bench ours/bench.c src/servos.c)
target_include_directories(bench PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src)
target_compile_options(bench PRIVATE -Wall -Wextra)
target_link_libraries(bench pico_stdlib hardware_pwm hardware_i2c hardware_clocks)
pico_enable_stdio_usb(bench 1)
pico_enable_stdio_uart(bench 0)
pico_add_extra_outputs(bench)

# Same bench firmware, but it starts the motor on its own and ramps to full speed (no keys needed)
add_executable(bench_max ours/bench.c src/servos.c)
target_include_directories(bench_max PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src)
target_compile_definitions(bench_max PRIVATE BENCH_AUTO_MAX=1)
target_compile_options(bench_max PRIVATE -Wall -Wextra)
target_link_libraries(bench_max pico_stdlib hardware_pwm hardware_i2c hardware_clocks)
pico_enable_stdio_usb(bench_max 1)
pico_enable_stdio_uart(bench_max 0)
pico_add_extra_outputs(bench_max)

# Same bench firmware, but at power-up it spins the wheel to 1000 rpm and drops 100 rpm every 5 s (no keys needed)
add_executable(bench_steps ours/bench.c src/servos.c)
target_include_directories(bench_steps PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src)
target_compile_definitions(bench_steps PRIVATE BENCH_AUTO_STEPS=1)
target_compile_options(bench_steps PRIVATE -Wall -Wextra)
target_link_libraries(bench_steps pico_stdlib hardware_pwm hardware_i2c hardware_clocks)
pico_enable_stdio_usb(bench_steps 1)
pico_enable_stdio_uart(bench_steps 0)
pico_add_extra_outputs(bench_steps)

# Same as bench_steps, but 5 s after power-up it spins up to 800 rpm, runs 4 minutes, then stops
add_executable(bench_800 ours/bench.c src/servos.c)
target_include_directories(bench_800 PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src)
target_compile_definitions(bench_800 PRIVATE BENCH_AUTO_STEPS=1 STEP_TOP_RPM=800.0f STEP_RPM=0.0f STEP_RUN_MS=240000u STEP_COUNTDOWN_S=5)
target_compile_options(bench_800 PRIVATE -Wall -Wextra)
target_link_libraries(bench_800 pico_stdlib hardware_pwm hardware_i2c hardware_clocks)
pico_enable_stdio_usb(bench_800 1)
pico_enable_stdio_uart(bench_800 0)
pico_add_extra_outputs(bench_800)

# 10 s countdown (open the serial monitor), then 100 -> 600 rpm in 100 rpm steps, 5 s each, then stop
add_executable(bench_climb ours/bench.c src/servos.c)
target_include_directories(bench_climb PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src)
target_compile_definitions(bench_climb PRIVATE BENCH_AUTO_STEPS=1 STEP_UP=1 STEP_START_RPM=100.0f STEP_TOP_RPM=600.0f STEP_RPM=100.0f STEP_HOLD_MS=5000u STEP_COUNTDOWN_S=10)
target_compile_options(bench_climb PRIVATE -Wall -Wextra)
target_link_libraries(bench_climb pico_stdlib hardware_pwm hardware_i2c hardware_clocks)
pico_enable_stdio_usb(bench_climb 1)
pico_enable_stdio_uart(bench_climb 0)
pico_add_extra_outputs(bench_climb)

# 10 s countdown (open the serial monitor), then 500 rpm for 30 s, then stop. R reruns, 0 stops
add_executable(bench_hold ours/bench.c src/servos.c)
target_include_directories(bench_hold PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src)
target_compile_definitions(bench_hold PRIVATE BENCH_AUTO_STEPS=1 STEP_TOP_RPM=500.0f STEP_RPM=0.0f STEP_RUN_MS=30000u STEP_COUNTDOWN_S=10)
target_compile_options(bench_hold PRIVATE -Wall -Wextra)
target_link_libraries(bench_hold pico_stdlib hardware_pwm hardware_i2c hardware_clocks)
pico_enable_stdio_usb(bench_hold 1)
pico_enable_stdio_uart(bench_hold 0)
pico_add_extra_outputs(bench_hold)

# 10 s countdown (pull the cable or open the monitor), then rock the wheel +500 / -500 rpm every 3 s, 20 swings. R reruns, 0 stops
add_executable(bench_rock ours/bench.c src/servos.c)
target_include_directories(bench_rock PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src)
target_compile_definitions(bench_rock PRIVATE BENCH_AUTO_STEPS=1 STEP_ROCK=1 STEP_TOP_RPM=500.0f STEP_HOLD_MS=3000u ROCK_SWINGS=20 STEP_COUNTDOWN_S=10)
target_compile_options(bench_rock PRIVATE -Wall -Wextra)
target_link_libraries(bench_rock pico_stdlib hardware_pwm hardware_i2c hardware_clocks)
pico_enable_stdio_usb(bench_rock 1)
pico_enable_stdio_uart(bench_rock 0)
pico_add_extra_outputs(bench_rock)
