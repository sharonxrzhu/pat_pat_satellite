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
set(PICO_BOARD pico2_w CACHE STRING "Board type")

# cmake version
cmake_minimum_required(VERSION 3.13)

# include the sdk.cmake file
include(pico_sdk_import.cmake)

# give the project a name (anything you want)
project(Blinky C CXX ASM)

# initialize the sdk
pico_sdk_init()

add_executable(Blinky)

target_sources(Blinky PRIVATE emotion.c)

# Allow two presses of a momentary RUN-to-GND reset button within 500 ms to
# enter the ROM USB bootloader (BOOTSEL mode). The linked library performs
# this check automatically before main() starts.
target_compile_definitions(Blinky PRIVATE
    PICO_BOOTSEL_VIA_DOUBLE_RESET_TIMEOUT_MS=500
)

# Pull in the standard library and the CYW43 driver used by the Pico 2 W's
# onboard LED. The "none" variant initializes CYW43 without enabling Wi-Fi.
target_link_libraries(Blinky
    pico_stdlib
    pico_cyw43_arch_none
    pico_bootsel_via_double_reset
    hardware_i2c
    hardware_pwm
    hardware_clocks
)

# create map/bin/hex file etc.
pico_add_extra_outputs(Blinky)

