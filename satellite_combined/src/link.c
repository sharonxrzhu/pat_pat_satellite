// Wi-Fi link to the ground station. AI-written, see README.md.
//
// Runs on core 0 only. lwIP is in polled mode, so every network callback below runs inside link_poll(), called
// from the main loop: nothing here can interrupt the control code halfway through.
#include "link.h"

#include "ble.h"

#include <stdio.h>
#include <string.h>

#include "config.h"
#include "pico/stdio/driver.h"
#include "pico/stdlib.h"

#if LINK_HAS_WIFI

#include "dhcpserver.h"
#include "lwip/ip4_addr.h"
#include "lwip/netif.h"
#include "lwip/pbuf.h"
#include "lwip/tcp.h"
#include "lwip/udp.h"
#include "pico/cyw43_arch.h"

#define TX_SIZE 16384 // what was printed, waiting for the network
#define RX_SIZE 512   // what the station typed, waiting for the command reader
#define JOIN_TIMEOUT_MS 20000
#define REJOIN_AFTER_MS 10000

typedef enum { LINK_OFF, LINK_JOINING, LINK_STATION, LINK_ACCESS_POINT, LINK_FAILED } link_mode_t;
static const char *mode_names[] = {"off", "joining", "on your network", "own network", "radio failed"};

static struct {
    link_mode_t mode;
    uint32_t join_started, down_since;
    struct tcp_pcb *listener, *client;
    struct udp_pcb *beacon;
    uint32_t beacon_ms;
    dhcp_server_t dhcp;
    char tx[TX_SIZE];
    volatile uint32_t tx_head, tx_tail; // head: next byte to write; tail: next byte to send
    char rx[RX_SIZE];
    volatile uint32_t rx_head, rx_tail;
    uint32_t dropped;
    char ip[16];
} k;

// --- stdio: the connection is another serial port -------------------------------------------------

static void out_chars(const char *buf, int len) {
    if (!k.client) return; // nobody listening: don't queue up stale output for the next station
    uint32_t used = (k.tx_head + TX_SIZE - k.tx_tail) % TX_SIZE;
    if ((uint32_t)len > TX_SIZE - 1 - used) { // all or nothing, so a full buffer never splices two lines together
        k.dropped++;
        return;
    }
    for (int i = 0; i < len; i++) {
        uint32_t next = (k.tx_head + 1) % TX_SIZE;
        if (next == k.tx_tail) {
            k.dropped++;
            return; // full: the network is slower than the printing, drop the rest
        }
        k.tx[k.tx_head] = buf[i];
        k.tx_head = next;
    }
}

static int in_chars(char *buf, int len) {
    int n = 0;
    while (n < len && k.rx_tail != k.rx_head) {
        buf[n++] = k.rx[k.rx_tail];
        k.rx_tail = (k.rx_tail + 1) % RX_SIZE;
    }
    return n ? n : PICO_ERROR_NO_DATA;
}

static stdio_driver_t link_stdio = {
    .out_chars = out_chars,
    .in_chars = in_chars,
#if PICO_STDIO_ENABLE_CRLF_SUPPORT
    .crlf_enabled = PICO_STDIO_DEFAULT_CRLF,
#endif
};

// --- TCP server: one ground station at a time ------------------------------------------------------

static void drop_client(void) {
    k.client = NULL;
    k.tx_head = k.tx_tail = 0;
    k.rx_head = k.rx_tail = 0;
}

static void on_error(void *arg, err_t err) {
    (void)arg, (void)err;
    drop_client(); // lwIP has already freed the connection
}

static err_t on_receive(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err) {
    (void)arg, (void)err;
    if (!p) { // the station closed the connection
        tcp_arg(pcb, NULL);
        tcp_recv(pcb, NULL);
        tcp_err(pcb, NULL);
        bool aborted = tcp_close(pcb) != ERR_OK;
        if (aborted) tcp_abort(pcb);
        if (pcb == k.client) drop_client(); // only forgets it and empties the buffers
        return aborted ? ERR_ABRT : ERR_OK; // lwIP must not touch an aborted pcb again
    }
    for (struct pbuf *q = p; q; q = q->next) {
        const char *d = q->payload;
        for (int i = 0; i < q->len; i++) {
            uint32_t next = (k.rx_head + 1) % RX_SIZE;
            if (next == k.rx_tail) break; // full: the command reader is behind, drop it
            k.rx[k.rx_head] = d[i];
            k.rx_head = next;
        }
    }
    tcp_recved(pcb, p->tot_len);
    pbuf_free(p);
    return ERR_OK;
}

static err_t on_accept(void *arg, struct tcp_pcb *pcb, err_t err) {
    (void)arg;
    if (err != ERR_OK || !pcb) return ERR_VAL;
    if (k.client) { // a newer station wins: the old one has probably gone away without saying
        tcp_arg(k.client, NULL);
        tcp_recv(k.client, NULL);
        tcp_err(k.client, NULL);
        tcp_abort(k.client);
        drop_client();
    }
    k.client = pcb;
    tcp_nagle_disable(pcb); // short lines, send them now
    tcp_recv(pcb, on_receive);
    tcp_err(pcb, on_error);
    printf("ground station connected\n");
    printf("hello Pat Pat satellite, firmware " __DATE__ " " __TIME__ "\n");
    return ERR_OK;
}

static void flush_tx(void) {
    if (!k.client) return;
    while (k.tx_tail != k.tx_head) {
        uint32_t end = k.tx_head >= k.tx_tail ? k.tx_head : TX_SIZE; // one contiguous run at a time
        uint32_t n = end - k.tx_tail;
        uint32_t room = tcp_sndbuf(k.client);
        if (n > room) n = room;
        if (n == 0) break;
        if (tcp_write(k.client, k.tx + k.tx_tail, (u16_t)n, TCP_WRITE_FLAG_COPY) != ERR_OK) break;
        k.tx_tail = (k.tx_tail + n) % TX_SIZE;
    }
    tcp_output(k.client);
}

static void start_server(void) {
    struct tcp_pcb *pcb = tcp_new_ip_type(IPADDR_TYPE_ANY);
    if (!pcb || tcp_bind(pcb, IP_ANY_TYPE, LINK_TCP_PORT) != ERR_OK) return;
    k.listener = tcp_listen_with_backlog(pcb, 1);
    tcp_accept(k.listener, on_accept);
    k.beacon = udp_new_ip_type(IPADDR_TYPE_ANY);
    if (k.beacon) ip_set_option(k.beacon, SOF_BROADCAST);
}

static struct netif *active_netif(void) {
    return &cyw43_state.netif[k.mode == LINK_ACCESS_POINT ? CYW43_ITF_AP : CYW43_ITF_STA];
}

// "PATPAT <ip> <port> <client yes/no>" once a second, so the station finds the satellite without being told
static void send_beacon(uint32_t now) {
    if (!k.beacon || now - k.beacon_ms < 1000) return;
    k.beacon_ms = now;
    char msg[64];
    int n = snprintf(msg, sizeof msg, "PATPAT %s %d %s", k.ip, LINK_TCP_PORT, k.client ? "busy" : "free");
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, (u16_t)n, PBUF_RAM);
    if (!p) return;
    memcpy(p->payload, msg, (size_t)n);
    udp_sendto_if(k.beacon, p, IP_ADDR_BROADCAST, LINK_BEACON_PORT, active_netif());
    pbuf_free(p);
}

// --- joining or making a network --------------------------------------------------------------------

static void note_ip(void) {
    snprintf(k.ip, sizeof k.ip, "%s", ip4addr_ntoa(netif_ip4_addr(active_netif())));
}

static void start_access_point(void) {
    cyw43_arch_disable_sta_mode();
    cyw43_wifi_ap_set_channel(&cyw43_state, WIFI_AP_CHANNEL); // [combined] default 3 was congested
    cyw43_arch_enable_ap_mode(WIFI_AP_SSID, WIFI_AP_PASSWORD, CYW43_AUTH_WPA2_AES_PSK);
    k.mode = LINK_ACCESS_POINT;
    ip4_addr_t gw, mask;
    IP4_ADDR(&gw, 192, 168, 4, 1);
    IP4_ADDR(&mask, 255, 255, 255, 0);
    netif_set_addr(active_netif(), &gw, &mask, &gw);
    dhcp_server_init(&k.dhcp, &gw, &mask);
    note_ip();
    printf("wifi: made network \"%s\", satellite at %s\n", WIFI_AP_SSID, k.ip);
}

static void start_joining(uint32_t now) {
    cyw43_arch_enable_sta_mode();
    netif_set_hostname(&cyw43_state.netif[CYW43_ITF_STA], WIFI_HOSTNAME);
    cyw43_arch_wifi_connect_async(WIFI_SSID, WIFI_PASSWORD, CYW43_AUTH_WPA2_AES_PSK);
    k.mode = LINK_JOINING;
    k.join_started = now;
}

void link_init(void) {
    if (cyw43_arch_init()) {
        k.mode = LINK_FAILED;
        printf("wifi: radio did not start\n");
        return;
    }
    stdio_set_driver_enabled(&link_stdio, true);
    ble_init(); // Bluetooth shares the radio: the Mac can stay on its own Wi-Fi
    start_server();
    uint32_t now = to_ms_since_boot(get_absolute_time());
    if (strlen(WIFI_SSID) > 0) start_joining(now);
    else start_access_point();
}

void link_poll(void) {
    if (k.mode == LINK_OFF || k.mode == LINK_FAILED) return;
    cyw43_arch_poll();
    uint32_t now = to_ms_since_boot(get_absolute_time());

    if (k.mode == LINK_JOINING) {
        int st = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
        if (st == CYW43_LINK_UP) {
            k.mode = LINK_STATION;
            note_ip();
            printf("wifi: joined \"%s\", satellite at %s\n", WIFI_SSID, k.ip);
        } else if (now - k.join_started > JOIN_TIMEOUT_MS || st == CYW43_LINK_BADAUTH) {
            printf("wifi: could not join \"%s\" (%d), making own network instead\n", WIFI_SSID, st);
            start_access_point();
        }
    } else if (k.mode == LINK_STATION) {
        // Dropped off the network: wait a little, then try again
        if (cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA) != CYW43_LINK_UP) {
            if (!k.down_since) k.down_since = now;
            else if (now - k.down_since > REJOIN_AFTER_MS) {
                k.down_since = 0;
                start_joining(now);
            }
        } else {
            k.down_since = 0;
        }
    }
    if (link_up()) send_beacon(now);
    flush_tx();
    ble_poll();
}

bool link_up(void) {
    return k.mode == LINK_STATION || k.mode == LINK_ACCESS_POINT;
}

bool link_client(void) {
    return k.client != NULL;
}

int link_rssi(void) {
    int32_t rssi;
    if (k.mode == LINK_STATION && cyw43_wifi_get_rssi(&cyw43_state, &rssi) == 0) return (int)rssi;
    return 0;
}

const char *link_mode(void) {
    return mode_names[k.mode];
}

unsigned long link_dropped(void) {
    return (unsigned long)k.dropped;
}

void link_print_status(void) {
    printf("wifi: %s", mode_names[k.mode]);
    if (link_up()) printf(", %s port %d, station %s", k.ip, LINK_TCP_PORT, k.client ? "connected" : "not connected");
    if (k.mode == LINK_STATION) {
        int32_t rssi;
        if (cyw43_wifi_get_rssi(&cyw43_state, &rssi) == 0) printf(", signal %ld dBm", (long)rssi);
    }
    if (k.dropped) printf(", %lu bytes dropped", (unsigned long)k.dropped);
    printf("\n");
    ble_print_status();
}

#else // a Pico without the radio: everything stays on USB

void link_init(void) {}
void link_poll(void) {}
bool link_up(void) { return false; }
bool link_client(void) { return false; }
int link_rssi(void) { return 0; }
const char *link_mode(void) { return "none"; }
unsigned long link_dropped(void) { return 0; }
void link_print_status(void) { printf("wifi and bluetooth: none on this board\n"); }

#endif
