cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================

# Pico 2 W (RP2350 + CYW43439), confirmed with picotool on 2026-12-05.
# Use pico_w instead only for original RP2040 Pico W boards.
set(PICO_BOARD pico2_w CACHE STRING "Board type")

include(pico_sdk_import.cmake)
project(patpat C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

set(COMMON ${CMAKE_CURRENT_LIST_DIR}/common)

# ---------------- satellite receiver (Wi-Fi access point) ----------------
add_executable(patpat_satellite
    satellite/main.c
    satellite/control.c
    satellite/face.c                 # Xinrong: OLED face, touch, servos (core 1)
    satellite/motion_mock.c          # <- replace with Nina's motion code
    satellite/dhcpserver/dhcpserver.c
    common/protocol.c
)
target_include_directories(patpat_satellite PRIVATE
    ${COMMON} satellite satellite/dhcpserver)
target_link_libraries(patpat_satellite
    pico_cyw43_arch_lwip_threadsafe_background
    pico_stdlib pico_sync pico_multicore hardware_sync hardware_pwm hardware_i2c)
pico_enable_stdio_usb(patpat_satellite 1)
pico_enable_stdio_uart(patpat_satellite 0)
pico_add_extra_outputs(patpat_satellite)

# ---------------- remote: Bluetooth controller -> Wi-Fi bridge ----------------
include(cmake/bluepad32.cmake)
if (BLUEPAD32_FOUND)
    add_executable(patpat_remote
        remote/main.c
        remote/gamepad.c
        common/protocol.c
    )
    # remote/bt holds btstack_config.h + sdkconfig.h, needed by BTstack and Bluepad32
    target_include_directories(patpat_remote PRIVATE ${COMMON} remote remote/bt)
    target_link_libraries(patpat_remote
        pico_cyw43_arch_lwip_threadsafe_background
        pico_stdlib pico_sync hardware_sync pico_rand
        bluepad32_pico)
    pico_enable_stdio_usb(patpat_remote 1)
    pico_enable_stdio_uart(patpat_remote 0)
    pico_add_extra_outputs(patpat_remote)
endif()

# ---------------- Xinrong's original standalone face demo ----------------
# emotion.c as she wrote it (no Wi-Fi). The satellite build above uses the
# merged copy in satellite/face.c instead. Kept so the face can be tested alone.
if (EXISTS ${CMAKE_CURRENT_LIST_DIR}/emotion.c)
    add_executable(emotion_standalone emotion.c)
    target_compile_definitions(emotion_standalone PRIVATE
        PICO_BOOTSEL_VIA_DOUBLE_RESET_TIMEOUT_MS=500)
    target_link_libraries(emotion_standalone
        pico_stdlib pico_cyw43_arch_none pico_bootsel_via_double_reset
        hardware_i2c hardware_pwm hardware_clocks)
    pico_add_extra_outputs(emotion_standalone)
endif()
