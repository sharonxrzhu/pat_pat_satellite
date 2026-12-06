// gamepad.c - Bluepad32 "custom platform" for the Pat Pat remote.
// Structure follows Bluepad32's Pico W example (examples/pico_w/src/my_platform.c,
// public domain); the callbacks are cut down to what the remote needs.
#include "gamepad.h"

#include <stdio.h>
#include <string.h>
#include "pico/cyw43_arch.h"
#include "pico/sync.h"
#include "btstack_run_loop.h"
#include <uni.h>

#include "sdkconfig.h"

#ifndef CONFIG_BLUEPAD32_PLATFORM_CUSTOM
#error "Pico W must use BLUEPAD32_PLATFORM_CUSTOM"
#endif

static critical_section_t lock;
static gamepad_t          state;          // guarded by lock
static uni_hid_device_t  *active;         // Bluetooth context only
static char               name[48];

// ------------------------------------------------------------------ helpers
static float clamp01(float v) { return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v); }

static uint32_t to_bits(const uni_gamepad_t *gp) {
    uint32_t b = 0;
    if (gp->buttons & BUTTON_A)          b |= GP_A;
    if (gp->buttons & BUTTON_B)          b |= GP_B;
    if (gp->buttons & BUTTON_X)          b |= GP_X;
    if (gp->buttons & BUTTON_Y)          b |= GP_Y;
    if (gp->buttons & BUTTON_SHOULDER_L) b |= GP_LB;
    if (gp->buttons & BUTTON_SHOULDER_R) b |= GP_RB;
    if (gp->dpad & DPAD_UP)              b |= GP_DUP;
    if (gp->dpad & DPAD_DOWN)            b |= GP_DDOWN;
    if (gp->dpad & DPAD_LEFT)            b |= GP_DLEFT;
    if (gp->dpad & DPAD_RIGHT)           b |= GP_DRIGHT;
    if (gp->misc_buttons & MISC_BUTTON_START)  b |= GP_MENU;
    if (gp->misc_buttons & MISC_BUTTON_SELECT) b |= GP_VIEW;
    if (gp->misc_buttons & MISC_BUTTON_SYSTEM) b |= GP_HOME;
    return b;
}

static void clear_state(void) {
    critical_section_enter_blocking(&lock);
    uint32_t reports = state.reports;
    memset(&state, 0, sizeof state);
    state.reports = reports;
    critical_section_exit(&lock);
}

// ------------------------------------------------------------------ Bluepad32 callbacks
// All of these run in the Bluetooth stack's context ("unsafe" calls are allowed).
static void plat_init(int argc, const char **argv) {
    (void)argc; (void)argv;
}

static void plat_on_init_complete(void) {
    uni_bt_start_scanning_and_autoconnect_unsafe();
    // Keep stored pairings so the controller reconnects by itself after a power
    // cycle. (Bluepad32's example deletes them on every boot.)
    uni_bt_list_keys_unsafe();
    printf("Bluetooth ready: turn the controller on (put it in pairing mode the first time)\n");
}

static uni_error_t plat_on_device_discovered(bd_addr_t addr, const char *dev_name,
                                             uint16_t cod, uint8_t rssi) {
    (void)addr; (void)cod; (void)rssi;
    printf("Bluetooth: found '%s'\n", dev_name ? dev_name : "?");
    return UNI_ERROR_SUCCESS;
}

static void plat_on_device_connected(uni_hid_device_t *d) {
    (void)d;
    printf("Bluetooth: controller connected, setting up...\n");
}

static void plat_on_device_disconnected(uni_hid_device_t *d) {
    if (d == active) active = NULL;
    name[0] = '\0';
    clear_state();
    printf("Bluetooth: controller disconnected\n");
}

static uni_error_t plat_on_device_ready(uni_hid_device_t *d) {
    active = d;
    snprintf(name, sizeof name, "%s", d->name[0] ? d->name : "controller");
    printf("Bluetooth: '%s' ready\n", name);
    if (d->report_parser.play_dual_rumble)          // short buzz = "connected"
        d->report_parser.play_dual_rumble(d, 0, 150, 120, 60);
    return UNI_ERROR_SUCCESS;
}

static void plat_on_controller_data(uni_hid_device_t *d, uni_controller_t *ctl) {
    if (d != active || ctl->klass != UNI_CONTROLLER_CLASS_GAMEPAD) return;
    const uni_gamepad_t *gp = &ctl->gamepad;
    float lx = (float)gp->axis_x / 512.0f;          // Bluepad32 axes: -512 .. 511
    if (lx > 1.0f) lx = 1.0f;
    if (lx < -1.0f) lx = -1.0f;

    critical_section_enter_blocking(&lock);
    state.connected = true;
    state.lx        = lx;
    state.lt        = clamp01((float)gp->brake / 1023.0f);     // triggers: 0 .. 1023
    state.rt        = clamp01((float)gp->throttle / 1023.0f);
    state.buttons   = to_bits(gp);
    state.reports++;
    critical_section_exit(&lock);
}

static const uni_property_t *plat_get_property(uni_property_idx_t idx) {
    (void)idx;
    return NULL;
}

static void plat_on_oob_event(uni_platform_oob_event_t event, void *data) {
    (void)event; (void)data;
}

static struct uni_platform platform = {
    .name                   = "Pat Pat remote",
    .init                   = plat_init,
    .on_init_complete       = plat_on_init_complete,
    .on_device_discovered   = plat_on_device_discovered,
    .on_device_connected    = plat_on_device_connected,
    .on_device_disconnected = plat_on_device_disconnected,
    .on_device_ready        = plat_on_device_ready,
    .on_oob_event           = plat_on_oob_event,
    .on_controller_data     = plat_on_controller_data,
    .get_property           = plat_get_property,
};

// ------------------------------------------------------------------ rumble
// Rumble must run in the Bluetooth context, so the request is handed over with
// btstack_run_loop_execute_on_main_thread() (thread-safe in the Pico SDK).
static struct { uint16_t ms; uint8_t weak, strong; volatile bool pending; } rumble_req;
static btstack_context_callback_registration_t rumble_cb;

static void rumble_in_bt_context(void *arg) {
    (void)arg;
    uni_hid_device_t *d = active;
    if (d && d->report_parser.play_dual_rumble)
        d->report_parser.play_dual_rumble(d, 0, rumble_req.ms, rumble_req.weak, rumble_req.strong);
    rumble_req.pending = false;
}

void gamepad_rumble(uint16_t ms, uint8_t weak, uint8_t strong) {
    if (rumble_req.pending) return;        // one at a time; feedback buzzes are short
    rumble_req.ms = ms;
    rumble_req.weak = weak;
    rumble_req.strong = strong;
    rumble_req.pending = true;
    rumble_cb.callback = rumble_in_bt_context;
    rumble_cb.context = NULL;
    btstack_run_loop_execute_on_main_thread(&rumble_cb);
}

// ------------------------------------------------------------------ public
void gamepad_init(void) {
    critical_section_init(&lock);
    uni_platform_set_custom(&platform);    // must be before uni_init()
    uni_init(0, NULL);                     // runs in the background from now on
}

void gamepad_read(gamepad_t *out) {
    critical_section_enter_blocking(&lock);
    *out = state;
    critical_section_exit(&lock);
}

const char *gamepad_name(void) { return name; }
