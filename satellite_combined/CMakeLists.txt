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
    src/compass.c
    src/pointing.c
    src/eyes.c
    src/servos.c
    src/wings.c
    src/link.c
    src/selftest.c
    src/ble.c
    src/ota.c
    src/swi2c.c
    src/winglight.c
    src/screens.c
    src/vbatt.c
    src/hud.c
    src/ident.c
    src/calstore.c
    src/calib.c
    # [combined]
    ours/remote_link.c
    ours/drive.c
    ours/face.c
    ${PP_ROOT}/satellite/control.c
    ${PP_ROOT}/common/protocol.c
)
# control.c includes "config.h" meaning OUR common/config.h, not Nina's src/config.h.
set_source_files_properties(${PP_ROOT}/satellite/control.c PROPERTIES COMPILE_OPTIONS "-iquote${PP_ROOT}/common")

target_compile_options(satellite PRIVATE -Wall -Wextra)
# Feature switches from the command line, for test/build_switches.sh: -DPP_DEFINES="VBAT_SENSE=0;SOLAR_SENSE=0"
if (PP_DEFINES)
    target_compile_definitions(satellite PRIVATE ${PP_DEFINES})
endif()

target_link_libraries(satellite
    pico_stdlib
    pico_multicore
    hardware_i2c
    hardware_adc
    hardware_pwm
    hardware_clocks
    pico_flash
    boot_uf2_headers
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

# Serial over the USB cable, not the UART pins. A terminal left open but not reading would otherwise block each
# printf for 500 ms, as long as core 1 waits before stopping the motor for a stalled main loop: give up after 2 ms.
target_compile_definitions(satellite PRIVATE PICO_STDIO_USB_STDOUT_TIMEOUT_US=2000)
# Serial over the USB cable, not the UART pins
pico_enable_stdio_usb(satellite 1)
pico_enable_stdio_uart(satellite 0)

# Flashing over Wi-Fi (src/ota.c) on the Pico 2 W: the flash holds two slots, A and B (partitions.json, installed
# once over USB by flash_usb_first.sh). Each build is hashed, so the boot ROM refuses a damaged copy, and marked
# "try before you buy": after an update it boots on trial and goes back to the old slot unless it keeps itself.
if (PICO_RP2350)
    target_compile_definitions(satellite PRIVATE PICO_CRT0_IMAGE_TYPE_TBYB=1)
    pico_hash_binary(satellite)
endif()

pico_add_extra_outputs(satellite)

# [combined] Bench test: open-loop motor spin + I2C scan, no encoder or battery reading needed.
add_executable(bench ours/bench.c src/servos.c src/swi2c.c)
target_include_directories(bench PRIVATE ${CMAKE_CURRENT_LIST_DIR}/src)
target_compile_options(bench PRIVATE -Wall -Wextra)
target_link_libraries(bench pico_stdlib hardware_pwm hardware_i2c hardware_clocks)
pico_enable_stdio_usb(bench 1)
pico_enable_stdio_uart(bench 0)
pico_add_extra_outputs(bench)
