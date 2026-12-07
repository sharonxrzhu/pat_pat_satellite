// gamepad.c - Bluepad32 "custom platform" for the Pat Pat remote.
// Structure follows Bluepad32's Pico W example (examples/pico_w/src/my_platform.c,
// public domain); the callbacks are cut down to what the remote needs.
#include "gamepad.h"

#include <stdio.h>
#include <string.h>
#include "pico/cyw43_arch.h"
#include "pico/sync.h"
#include "btstack_run_loop.h"
#include "btstack_event.h"
#include "ad_parser.h"
#include "bluetooth_data_types.h"
#include "hci.h"
#include "gap.h"
#include <uni.h>

#include "sdkconfig.h"

#ifndef CONFIG_BLUEPAD32_PLATFORM_CUSTOM
#error "Pico W must use BLUEPAD32_PLATFORM_CUSTOM"
#endif

static critical_section_t lock;
static gamepad_t          state;          // guarded by lock
static uni_hid_device_t  *active;         // Bluetooth context only
static char               name[48];
static volatile bool      bt_ready;       // Bluepad32 finished init and is scanning
static volatile uint32_t  heard;          // advertisements + inquiry replies seen
static volatile uint32_t  connecting_ms;  // when a controller connection began (0 = none)
#define CONNECT_WINDOW_MS 25000           // Bluepad32 gives up after ~20 s anyway

static volatile uint32_t  window_end_ms;  // after a window expires, Wi-Fi gets 15 s first

static void connecting_start(void) {
    uint32_t t = to_ms_since_boot(get_absolute_time());
    if (window_end_ms && t - window_end_ms < 15000) return;
    if (!connecting_ms) connecting_ms = t ? t : 1;
}

// ------------------------------------------------------------------ radio sniffer
// Diagnostic: prints every NAMED Bluetooth device the Pico hears, once each,
// whether or not Bluepad32 accepts it as a controller. If the X15 shows up here
// but never as "ready", it's advertising in a way Bluepad32 filters out.
static btstack_packet_callback_registration_t sniff_reg;
static bd_addr_t named[24];
static int       n_named;

// Set to 1 to print every named Bluetooth device nearby (pairing debug).
#ifndef BT_SNIFF_PRINT
#define BT_SNIFF_PRINT 0
#endif

static void note_name(const bd_addr_t addr, const char *nm, const char *kind, uint32_t extra) {
    if (!BT_SNIFF_PRINT) return;
    for (int i = 0; i < n_named; i++)
        if (memcmp(named[i], addr, sizeof(bd_addr_t)) == 0) return;
    if (n_named < (int)(sizeof named / sizeof named[0])) memcpy(named[n_named++], addr, sizeof(bd_addr_t));
    printf("BT heard (%s): '%s' %s %s=0x%lx\n", kind, nm, bd_addr_to_str(addr),
           kind[0] == 'B' ? "appearance" : "class", (unsigned long)extra);
}

static void sniff(uint8_t type, uint16_t channel, uint8_t *packet, uint16_t size) {
    (void)channel; (void)size;
    if (type != HCI_EVENT_PACKET) return;
    uint8_t ev = hci_event_packet_get_type(packet);
    if (ev == GAP_EVENT_ADVERTISING_REPORT) {                 // BLE
        heard++;
        bd_addr_t addr;
        gap_event_advertising_report_get_address(packet, addr);
        const uint8_t *d = gap_event_advertising_report_get_data(packet);
        uint8_t len = gap_event_advertising_report_get_data_length(packet);
        char nm[32] = {0};
        uint16_t appearance = 0;
        bool hid = false;
        ad_context_t c;
        for (ad_iterator_init(&c, len, d); ad_iterator_has_more(&c); ad_iterator_next(&c)) {
            uint8_t t = ad_iterator_get_data_type(&c), l = ad_iterator_get_data_len(&c);
            const uint8_t *v = ad_iterator_get_data(&c);
            if ((t == BLUETOOTH_DATA_TYPE_COMPLETE_LOCAL_NAME || t == BLUETOOTH_DATA_TYPE_SHORTENED_LOCAL_NAME) && l)
                memcpy(nm, v, l < sizeof nm - 1 ? l : sizeof nm - 1);
            if (t == BLUETOOTH_DATA_TYPE_APPEARANCE && l >= 2) appearance = little_endian_read_16(v, 0);
            // 16-bit service UUID lists: 0x1812 = HID over GATT (BLE controllers, keyboards)
            if ((t == 0x02 || t == 0x03) && l >= 2)
                for (uint8_t k = 0; k + 1 < l; k += 2)
                    if (little_endian_read_16(v, k) == 0x1812) hid = true;
        }
        bool input_dev = hid || (appearance >= 0x3c0 && appearance <= 0x3c4);
        if (nm[0] || input_dev)
            note_name(addr, nm[0] ? nm : "(no name)", input_dev ? "BLE, INPUT DEVICE" : "BLE", appearance);
    } else if (ev == GAP_EVENT_INQUIRY_RESULT) {              // Bluetooth Classic
        heard++;
        bd_addr_t addr;
        gap_event_inquiry_result_get_bd_addr(packet, addr);
        char nm[32] = "(no name)";
        if (gap_event_inquiry_result_get_name_available(packet)) {
            uint8_t l = gap_event_inquiry_result_get_name_len(packet);
            if (l > sizeof nm - 1) l = sizeof nm - 1;
            memcpy(nm, gap_event_inquiry_result_get_name(packet), l);
            nm[l] = 0;
        }
        note_name(addr, nm, "Classic", gap_event_inquiry_result_get_class_of_device(packet));
    }
}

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

// Scanning only runs while the remote is on Wi-Fi: both share the CYW43 radio.
// Bluepad32's defaults scan BLE at 100% duty (window = interval = 30 ms) PLUS a
// periodic Bluetooth Classic inquiry. We keep the Classic inquiry (the X15
// pairs as an "Xbox Wireless Controller", the Classic Xbox One S profile) and
// cut BLE scanning to 20% duty so Wi-Fi gets the radio.
static volatile bool scan_wanted, init_done;
static btstack_context_callback_registration_t scan_cb;

static void apply_scan_in_bt_context(void *arg) {
    (void)arg;
    bool want = scan_wanted;
    if (want == bt_ready) return;
    if (want) {
        uni_bt_start_scanning_and_autoconnect_unsafe();   // sets Bluepad32's autoconnect flag
        gap_stop_scan();
        gap_set_scan_parameters(0 /* passive */, 160 /* 100 ms */, 32 /* 20 ms */);
        gap_start_scan();
        printf("Bluetooth scanning (Classic + BLE at 20%% duty): turn the controller on (pairing mode the first time)\n");
    } else {
        uni_bt_stop_scanning_unsafe();
        printf("Bluetooth scanning paused (Wi-Fi down)\n");
    }
    bt_ready = want;
}

static void plat_on_init_complete(void) {
    // Keep stored pairings so the controller reconnects by itself after a power
    // cycle. (Bluepad32's example deletes them on every boot.)
    uni_bt_list_keys_unsafe();
    sniff_reg.callback = sniff;
    hci_add_event_handler(&sniff_reg);
    init_done = true;
    if (scan_wanted) apply_scan_in_bt_context(NULL);
    else printf("Bluetooth ready; scanning starts once Wi-Fi is up\n");
}

static void request_scan(bool on) {
    if (scan_wanted == on) return;
    scan_wanted = on;
    if (init_done) {
        scan_cb.callback = apply_scan_in_bt_context;
        scan_cb.context = NULL;
        btstack_run_loop_execute_on_main_thread(&scan_cb);
    }
}

void gamepad_stop_scanning(void) { request_scan(false); }

void gamepad_start_scanning(void) { request_scan(true); }

static uni_error_t plat_on_device_discovered(bd_addr_t addr, const char *dev_name,
                                             uint16_t cod, uint8_t rssi) {
    (void)addr; (void)rssi;
    // Mice and keyboards (e.g. a gaming mouse nearby) are HID too; Bluepad32 would
    // happily spend 20 s trying to connect to one. Only take controllers.
    if (cod & UNI_BT_COD_MINOR_KEYBOARD_AND_MICE) {
        printf("Bluetooth: ignoring mouse/keyboard '%s'\n", dev_name ? dev_name : "?");
        return UNI_ERROR_IGNORE_DEVICE;
    }
    printf("Bluetooth: found '%s' (class 0x%04x), connecting (Wi-Fi joins paused)\n",
           dev_name ? dev_name : "?", cod);
    connecting_start();
    return UNI_ERROR_SUCCESS;
}

static void plat_on_device_connected(uni_hid_device_t *d) {
    (void)d;
    connecting_start();
    printf("Bluetooth: controller connected, setting up...\n");
}

static void plat_on_device_disconnected(uni_hid_device_t *d) {
    if (d == active) active = NULL;
    connecting_ms = 0;
    name[0] = '\0';
    clear_state();
    printf("Bluetooth: controller disconnected\n");
}

static uni_error_t plat_on_device_ready(uni_hid_device_t *d) {
    active = d;
    connecting_ms = 0;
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

void gamepad_status(bool *ready, uint32_t *n) {
    *ready = bt_ready;
    *n = heard;
}

bool gamepad_connecting(void) {
    uint32_t t0 = connecting_ms;
    if (!t0) return false;
    uint32_t now = to_ms_since_boot(get_absolute_time());
    if (now - t0 > CONNECT_WINDOW_MS) { connecting_ms = 0; window_end_ms = now ? now : 1; return false; }
    return true;
}
