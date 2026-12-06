# bluepad32.cmake - builds Bluepad32 (Bluetooth game controllers) for the remote.
#
# Bluepad32's own CMakeLists links pico_cyw43_arch_none (CYW43_LWIP=0), which
# clashes with the Wi-Fi + lwIP driver the remote needs (CYW43_LWIP=1). So the
# same source list is compiled here as an INTERFACE library: its files are built
# inside the remote target with the remote's settings.
#
# Get Bluepad32 (tested at commit d49ff7a):
#   git clone https://github.com/ricardoquesada/bluepad32.git external/bluepad32
#   git -C external/bluepad32 checkout d49ff7afb30ea29317d913b1fdea4434515cfe6e
# or point -DBLUEPAD32_PATH=... at an existing copy. Its btstack submodule is NOT
# needed: the BTstack bundled with the Pico SDK is used.

set(BLUEPAD32_PATH ${CMAKE_CURRENT_LIST_DIR}/../external/bluepad32
    CACHE PATH "Path to a Bluepad32 checkout")
set(BP32 ${BLUEPAD32_PATH}/src/components/bluepad32)

if (NOT EXISTS ${BP32}/uni_init.c)
    set(BLUEPAD32_FOUND FALSE)
    message(WARNING "Bluepad32 not found at ${BLUEPAD32_PATH}: skipping patpat_remote. "
                    "See cmake/bluepad32.cmake for the two commands that fetch it.")
    return()
endif()
set(BLUEPAD32_FOUND TRUE)

add_library(bluepad32_pico INTERFACE)
target_sources(bluepad32_pico INTERFACE
    ${BP32}/bt/uni_bt.c
    ${BP32}/bt/uni_bt_allowlist.c
    ${BP32}/bt/uni_bt_conn.c
    ${BP32}/bt/uni_bt_hci_cmd.c
    ${BP32}/bt/uni_bt_le.c
    ${BP32}/bt/uni_bt_service.c
    ${BP32}/bt/uni_bt_setup.c
    ${BP32}/bt/uni_bt_bredr.c
    ${BP32}/bt/uni_bt_sdp.c
    ${BP32}/controller/uni_balance_board.c
    ${BP32}/controller/uni_controller.c
    ${BP32}/controller/uni_controller_type.c
    ${BP32}/controller/uni_gamepad.c
    ${BP32}/controller/uni_keyboard.c
    ${BP32}/controller/uni_mouse.c
    ${BP32}/parser/uni_hid_parser.c
    ${BP32}/parser/uni_hid_parser_8bitdo.c
    ${BP32}/parser/uni_hid_parser_android.c
    ${BP32}/parser/uni_hid_parser_atari.c
    ${BP32}/parser/uni_hid_parser_ds3.c
    ${BP32}/parser/uni_hid_parser_ds4.c
    ${BP32}/parser/uni_hid_parser_ds5.c
    ${BP32}/parser/uni_hid_parser_generic.c
    ${BP32}/parser/uni_hid_parser_icade.c
    ${BP32}/parser/uni_hid_parser_keyboard.c
    ${BP32}/parser/uni_hid_parser_mouse.c
    ${BP32}/parser/uni_hid_parser_nimbus.c
    ${BP32}/parser/uni_hid_parser_ouya.c
    ${BP32}/parser/uni_hid_parser_psmove.c
    ${BP32}/parser/uni_hid_parser_rumble.c
    ${BP32}/parser/uni_hid_parser_sinput.c
    ${BP32}/parser/uni_hid_parser_smarttvremote.c
    ${BP32}/parser/uni_hid_parser_stadia.c
    ${BP32}/parser/uni_hid_parser_steam.c
    ${BP32}/parser/uni_hid_parser_steam_triton.c
    ${BP32}/parser/uni_hid_parser_switch.c
    ${BP32}/parser/uni_hid_parser_switch2.c
    ${BP32}/parser/uni_hid_parser_wii.c
    ${BP32}/parser/uni_hid_parser_xboxone.c
    ${BP32}/platform/uni_platform.c
    ${BP32}/uni_circular_buffer.c
    ${BP32}/uni_hid_device.c
    ${BP32}/uni_init.c
    ${BP32}/uni_joystick.c
    ${BP32}/uni_log.c
    ${BP32}/uni_property.c
    ${BP32}/uni_utils.c
    ${BP32}/uni_version.c
    ${BP32}/uni_virtual_device.c
    ${BP32}/arch/uni_console_pico.c
    ${BP32}/arch/uni_system_pico.c
    ${BP32}/arch/uni_log_pico.c
    ${BP32}/arch/uni_property_btstack_tlv.c
)
target_include_directories(bluepad32_pico INTERFACE ${BP32}/include)
target_link_libraries(bluepad32_pico INTERFACE
    pico_btstack_ble
    pico_btstack_classic
    pico_btstack_cyw43)
