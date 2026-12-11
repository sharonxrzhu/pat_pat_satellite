// Bluetooth LE link to the ground station. AI-written, see README.md.
//
// The satellite advertises as "PatPat" with the Nordic UART service: the station writes command lines to the RX
// characteristic and gets everything the satellite prints as notifications on TX. Like the Wi-Fi link it is just
// another stdio driver, so every serial command works. BTstack runs from cyw43_arch_poll() in link_poll() on core 0,
// so none of this interrupts the control code.
#include "ble.h"

#include <stdio.h>
#include <string.h>

#include "pico/stdio/driver.h"
#include "pico/stdlib.h"

#if LINK_HAS_BLE

#include "ble/gatt-service/nordic_spp_service_server.h"
#include "btstack.h"
#include "patpat.h" // generated from patpat.gatt

#define TX_SIZE 8192 // Bluetooth is slower than Wi-Fi: about 10-20 kB/s on a Mac
#define RX_SIZE 2048 // the station sends about 600 bytes at once on connect (calibration); 256 dropped the end
// The station sends a blank line every 2 s. If nothing comes for this long, the Mac has gone without the link
// closing (seen 2026-12-10: the satellite went on "connected", silent and not advertising), so hang up.
#define STATION_SILENT_MS 10000
#define SEND_STUCK_MS 2000 // a send slot asked for and never given: ask again

static struct {
    bool on;
    hci_con_handle_t con;
    bool listening; // the station turned notifications on
    char tx[TX_SIZE];
    volatile uint32_t tx_head, tx_tail;
    char rx[RX_SIZE];
    volatile uint32_t rx_head, rx_tail;
    uint32_t dropped;
    btstack_context_callback_registration_t send_request;
    bool send_pending;
    uint32_t pending_ms, heard_ms;
    btstack_packet_callback_registration_t hci_callback;
} b = {.con = HCI_CON_HANDLE_INVALID};

static const uint8_t adv_data[] = {
    2, BLUETOOTH_DATA_TYPE_FLAGS, 0x06,
    7, BLUETOOTH_DATA_TYPE_COMPLETE_LOCAL_NAME, 'P', 'a', 't', 'P', 'a', 't',
    // the Nordic UART service, 6E400001-B5A3-F393-E0A9-E50E24DCCA9E, little-endian
    17, BLUETOOTH_DATA_TYPE_COMPLETE_LIST_OF_128_BIT_SERVICE_CLASS_UUIDS,
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0, 0x93, 0xf3, 0xa3, 0xb5, 0x01, 0x00, 0x40, 0x6e,
};

static void request_send(void);

// --- stdio: the Bluetooth connection is another serial port -----------------------------------------

static void out_chars(const char *buf, int len) {
    if (!b.listening) return; // nobody there: don't save up old output for the next station
    uint32_t used = (b.tx_head + TX_SIZE - b.tx_tail) % TX_SIZE;
    if ((uint32_t)len > TX_SIZE - 1 - used) { // all or nothing, so a full buffer never splices two lines together
        b.dropped++;
        return;
    }
    for (int i = 0; i < len; i++) {
        uint32_t next = (b.tx_head + 1) % TX_SIZE;
        if (next == b.tx_tail) {
            b.dropped++;
            return; // full: printing faster than Bluetooth can carry it, drop the rest
        }
        b.tx[b.tx_head] = buf[i];
        b.tx_head = next;
    }
}

static int in_chars(char *buf, int len) {
    int n = 0;
    while (n < len && b.rx_tail != b.rx_head) {
        buf[n++] = b.rx[b.rx_tail];
        b.rx_tail = (b.rx_tail + 1) % RX_SIZE;
    }
    return n ? n : PICO_ERROR_NO_DATA;
}

static stdio_driver_t ble_stdio = {
    .out_chars = out_chars,
    .in_chars = in_chars,
#if PICO_STDIO_ENABLE_CRLF_SUPPORT
    .crlf_enabled = PICO_STDIO_DEFAULT_CRLF,
#endif
};

// --- sending: one notification each time BTstack says there is room ----------------------------------

static void can_send(void *context) {
    (void)context;
    b.send_pending = false;
    if (!b.listening || b.tx_tail == b.tx_head) return;
    uint16_t room = att_server_get_mtu(b.con) - 3; // what fits in one notification
    uint32_t end = b.tx_head >= b.tx_tail ? b.tx_head : TX_SIZE;
    uint32_t n = end - b.tx_tail;
    if (n > room) n = room;
    if (nordic_spp_service_server_send(b.con, (const uint8_t *)b.tx + b.tx_tail, (uint16_t)n) == 0)
        b.tx_tail = (b.tx_tail + n) % TX_SIZE;
    request_send();
}

static void request_send(void) {
    if (b.send_pending || !b.listening || b.tx_tail == b.tx_head) return;
    b.send_pending = true;
    b.pending_ms = to_ms_since_boot(get_absolute_time());
    b.send_request.callback = can_send;
    nordic_spp_service_server_request_can_send_now(&b.send_request, b.con);
}

// --- events -------------------------------------------------------------------------------------------

static void forget_station(void) {
    b.listening = false;
    b.send_pending = false;
    b.tx_head = b.tx_tail = 0;
    b.rx_head = b.rx_tail = 0;
}

static void spp_handler(uint8_t type, uint16_t channel, uint8_t *packet, uint16_t size) {
    if (type == RFCOMM_DATA_PACKET) { // the station sent text
        (void)channel;
        b.heard_ms = to_ms_since_boot(get_absolute_time());
        for (uint16_t i = 0; i < size; i++) {
            uint32_t next = (b.rx_head + 1) % RX_SIZE;
            if (next == b.rx_tail) break;
            b.rx[b.rx_head] = (char)packet[i];
            b.rx_head = next;
        }
        return;
    }
    if (type != HCI_EVENT_PACKET || hci_event_packet_get_type(packet) != HCI_EVENT_GATTSERVICE_META) return;
    switch (hci_event_gattservice_meta_get_subevent_code(packet)) {
    case GATTSERVICE_SUBEVENT_SPP_SERVICE_CONNECTED:
        b.con = gattservice_subevent_spp_service_connected_get_con_handle(packet);
        b.listening = true;
        b.heard_ms = to_ms_since_boot(get_absolute_time());
        printf("ground station connected over Bluetooth\n");
        printf("hello Pat Pat satellite, firmware " __DATE__ " " __TIME__ "\n");
        request_send();
        break;
    case GATTSERVICE_SUBEVENT_SPP_SERVICE_DISCONNECTED:
        forget_station();
        break;
    default:
        break;
    }
}

static void hci_handler(uint8_t type, uint16_t channel, uint8_t *packet, uint16_t size) {
    (void)channel, (void)size;
    if (type != HCI_EVENT_PACKET) return;
    switch (hci_event_packet_get_type(packet)) {
    case BTSTACK_EVENT_STATE:
        b.on = btstack_event_state_get_state(packet) == HCI_STATE_WORKING;
        if (b.on) printf("bluetooth: on, advertising as \"%s\"\n", BLE_NAME);
        break;
    case HCI_EVENT_META_GAP:
        if (hci_event_gap_meta_get_subevent_code(packet) == GAP_SUBEVENT_LE_CONNECTION_COMPLETE) {
            b.con = gap_subevent_le_connection_complete_get_connection_handle(packet);
            gap_request_connection_parameter_update(b.con, 12, 24, 0, 400); // 15-30 ms: quicker than the default
        }
        break;
    case HCI_EVENT_DISCONNECTION_COMPLETE:
        b.con = HCI_CON_HANDLE_INVALID;
        forget_station(); // advertising starts again by itself
        break;
    default:
        break;
    }
}

void ble_init(void) {
    l2cap_init();
    sm_init();
    att_server_init(profile_data, NULL, NULL);
    nordic_spp_service_server_init(spp_handler);
    b.hci_callback.callback = hci_handler;
    hci_add_event_handler(&b.hci_callback);

    bd_addr_t none = {0};
    gap_advertisements_set_params(0x00a0, 0x00a0, 0, 0, none, 0x07, 0x00); // every 100 ms
    gap_advertisements_set_data(sizeof adv_data, (uint8_t *)adv_data);
    gap_advertisements_enable(1);
    stdio_set_driver_enabled(&ble_stdio, true);
    hci_power_control(HCI_POWER_ON);
}

bool ble_connected(void) {
    return b.listening;
}

bool ble_on(void) {
    return b.on;
}

void ble_print_status(void) {
    printf("bluetooth: %s", !b.on ? "off" : b.listening ? "station connected" : "advertising as \"" BLE_NAME "\"");
    if (b.listening) printf(", %u-byte packets", (unsigned)(att_server_get_mtu(b.con) - 3));
    if (b.dropped) printf(", %lu bytes dropped", (unsigned long)b.dropped);
    printf("\n");
}

void ble_poll(void) {
    if (b.listening) {
        uint32_t now = to_ms_since_boot(get_absolute_time());
        if (now - b.heard_ms > STATION_SILENT_MS && b.con != HCI_CON_HANDLE_INVALID) {
            b.heard_ms = now;
            gap_disconnect(b.con); // DISCONNECTION_COMPLETE then forgets the station and advertising starts again
            return;
        }
        if (b.send_pending && now - b.pending_ms > SEND_STUCK_MS) b.send_pending = false;
    }
    request_send(); // new output since the last poll: ask BTstack for a slot
}

#else // no Bluetooth on this board

void ble_init(void) {}
bool ble_connected(void) { return false; }
bool ble_on(void) { return false; }
void ble_poll(void) {}
void ble_print_status(void) { printf("bluetooth: none on this board\n"); }

#endif
