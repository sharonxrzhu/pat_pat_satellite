// remote/main.c - Pat Pat remote: Bluetooth game controller -> Wi-Fi bridge (Pico 2 W)
//
// A Bluetooth controller (EasySMX X15 / Xbox-style) pairs with this Pico. The Pico
// turns its buttons into Pat Pat commands and sends them over Wi-Fi to the satellite,
// exactly as the joystick version did (same packets, same retries, same safety).
//
// Wiring (physical pin numbers): only two status LEDs, no joystick or buttons.
//   pin 13 GND      -> bottom - rail
//   Green LED: pin 19 GP14 -> 330R -> LED anode, cathode -> bottom - rail
//              solid = satellite answering, blinking = someone is patting it
//   Red   LED: pin 20 GP15 -> 330R -> LED anode, cathode -> bottom - rail
//              solid = no Wi-Fi link to the satellite
//              slow blink (1 Hz) = linked, but no controller connected
//              short flash = STOP being sent
//
// Controller (Xbox layout):
//   left stick left / right   -> turn CCW / CW, speed proportional (SET_RATE stream)
//   LT / RT triggers          -> same, as an alternative (used when the stick is centred)
//   B                         -> STOP
//   Y                         -> AUTO (light tracking)
//   A                         -> DANCE
//   D-pad left / right        -> short nudge turn
//   View (two squares)        -> 1000-packet loss/latency bench test
// Feedback: a short buzz when a command is ACKed, a longer one when the satellite is patted.
//
// Threads (course protothreads, core 0; Bluetooth + Wi-Fi run in the background):
//   thread_input  10 ms : controller snapshot -> turn rate + button-press events
//   thread_tx     50 ms : one packet per tick (event retry > manual rate > heartbeat)
//   thread_link  100 ms : Wi-Fi (re)connect, status LEDs, rumble feedback
//   thread_stats    5 s : packet loss + round-trip latency on serial
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "pico/rand.h"
#include "lwip/udp.h"
#include "lwip/pbuf.h"

#include "gamepad.h"
#include "config.h"
#include "protocol.h"
#include "pt_cornell_rp2040_v1_4.h"

// ------------------------------------------------------------------ pins
#define PIN_LED_GREEN 14
#define PIN_LED_RED   15

// ------------------------------------------------------------------ tuning
#define INVERT_X      0       // set 1 if pushing right turns the satellite left
#define DEADZONE      0.10f   // stick: fraction of travel ignored around centre
#define TRIG_DEADZONE 0.08f   // triggers: ignore light resting pressure
#define EVENT_TRIES   5       // one-shot commands resent until ACKed, max 5 times...
#define STOP_TRIES    200     // ...but STOP keeps going until ACKed, about 10 s, so a Wi-Fi gap can't eat it

// ------------------------------------------------------------------ input state
static gamepad_t pad;                  // latest controller snapshot
static float     turn;                 // -1 .. +1 after dead zone (+ = clockwise)
static uint32_t  pressed_evt;          // GP_* buttons pressed since the tx thread last looked
static volatile bool ack_buzz;         // set when a one-shot command is ACKed

// ------------------------------------------------------------------ link state
static struct udp_pcb *tx_pcb, *rx_pcb;
static ip_addr_t       sat_addr;
static uint32_t        session, seq;
static bool            wifi_up;

static volatile uint64_t last_tlm_us;
static volatile pp_tlm_msg_t last_tlm;

// one-shot event waiting for an ACK
static struct { uint8_t cmd; uint8_t tries; uint32_t last_seq; bool active; } ev;
static bool manual_active;
static uint32_t bench_left;            // >0 while running the 1000-packet test

// ------------------------------------------------------------------ stats
#define RING 256
static uint64_t sent_at[RING];          // send time by seq % RING
static uint32_t stat_sent, stat_acked;
static uint32_t rtt_hist[201];          // 1 ms bins, [200] = 200 ms or more
static uint64_t rtt_sum_us, rtt_max_us;

// ================================================================== input
static float apply_deadzone(float v, float dz) {
    float a = fabsf(v);
    if (a < dz) return 0.0f;
    a = (a - dz) / (1.0f - dz);               // rescale so output starts at 0
    if (a > 1.0f) a = 1.0f;
    return copysignf(a, v);
}

static PT_THREAD(thread_input(struct pt *pt)) {
    PT_BEGIN(pt);
    PT_INTERVAL_INIT();
    static uint32_t prev_buttons;
    static bool     was_connected;
    while (1) {
        gamepad_read(&pad);
        if (pad.connected != was_connected) {
            if (pad.connected) printf("controller: %s connected\n", gamepad_name());
            else               printf("controller: disconnected (satellite stops within 0.3 s if it was turning)\n");
            was_connected = pad.connected;
            prev_buttons = pad.buttons;        // a button held while connecting is not a press
        }
        // press edges only: holding a button sends one command
        pressed_evt |= pad.buttons & ~prev_buttons;
        prev_buttons = pad.buttons;

        float x = apply_deadzone(INVERT_X ? -pad.lx : pad.lx, DEADZONE);
        if (x == 0.0f) {                       // stick centred: triggers can steer instead
            float t = apply_deadzone(pad.rt, TRIG_DEADZONE) - apply_deadzone(pad.lt, TRIG_DEADZONE);
            x = t;
        }
        turn = pad.connected ? x : 0.0f;
        PT_YIELD_INTERVAL(PP_INPUT_PERIOD_US);
    }
    PT_END(pt);
}

// ================================================================== network
static void tlm_recv(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                     const ip_addr_t *addr, u16_t port) {
    (void)arg; (void)pcb; (void)addr; (void)port;
    if (!p) return;
    uint8_t buf[PP_TLM_LEN];
    pp_tlm_msg_t t;
    bool ok = p->tot_len == PP_TLM_LEN &&
              pbuf_copy_partial(p, buf, PP_TLM_LEN, 0) == PP_TLM_LEN &&
              pp_decode_tlm(buf, PP_TLM_LEN, &t) == RES_OK;
    pbuf_free(p);
    if (!ok) return;

    uint64_t now = time_us_64();
    last_tlm_us = now;
    last_tlm = t;

    // Round-trip time: the satellite echoes the seq it is answering.
    if (t.result == RES_OK && seq - t.ack_seq < RING && sent_at[t.ack_seq % RING]) {
        uint64_t rtt = now - sent_at[t.ack_seq % RING];
        sent_at[t.ack_seq % RING] = 0;          // count each packet once
        stat_acked++;
        rtt_sum_us += rtt;
        if (rtt > rtt_max_us) rtt_max_us = rtt;
        uint32_t ms = rtt / 1000;
        rtt_hist[ms > 200 ? 200 : ms]++;
    }
    if (ev.active && t.ack_seq == ev.last_seq) {
        if (t.result == RES_OK) { ev.active = false; ack_buzz = true; }   // delivered
        else printf("%s rejected: %s\n", pp_cmd_name(ev.cmd), pp_result_name(t.result));
    }
}

static void send_cmd(uint8_t cmd, int16_t value) {
    pp_cmd_msg_t m = {.cmd = cmd, .session = session, .seq = ++seq, .value = value};
    cyw43_arch_lwip_begin();
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, PP_CMD_LEN, PBUF_RAM);
    if (p) {
        pp_encode_cmd(&m, (uint8_t *)p->payload);
        if (udp_sendto(tx_pcb, p, &sat_addr, PP_CMD_PORT) == ERR_OK) {
            sent_at[m.seq % RING] = time_us_64();
            stat_sent++;
        }
        pbuf_free(p);
    }
    cyw43_arch_lwip_end();
}

static void queue_event(uint8_t cmd) {
    if (ev.active && ev.cmd == CMD_STOP && cmd != CMD_STOP) return;  // STOP wins
    ev.cmd = cmd; ev.tries = 0; ev.active = true;
    printf("input: %s\n", pp_cmd_name(cmd));
}

static PT_THREAD(thread_tx(struct pt *pt)) {
    PT_BEGIN(pt);
    PT_INTERVAL_INIT();
    while (1) {
        uint32_t e = pressed_evt;
        pressed_evt = 0;
        if (e & GP_B)      { queue_event(CMD_STOP); manual_active = false; bench_left = 0; } // STOP first: it wins, ends the bench test
        if (e & GP_Y)      queue_event(CMD_AUTO);
        if (e & GP_A)      queue_event(CMD_DANCE);
        if (e & GP_DLEFT)  queue_event(CMD_LEFT);
        if (e & GP_DRIGHT) queue_event(CMD_RIGHT);
        if ((e & GP_VIEW) && !bench_left) {
            bench_left = 1000;
            printf("View pressed: sending 1000 packets for the loss/latency test\n");
        }

        if (wifi_up) {
            float x = turn;
            if (bench_left) {
                send_cmd(CMD_HEARTBEAT, 0);
                if (--bench_left == 0) printf("bench test sent; results in the next stats line\n");
            } else if (ev.active) {
                // one-shot command: resend (new seq each time) until ACKed
                send_cmd(ev.cmd, 0);
                ev.last_seq = seq;
                int max_tries = ev.cmd == CMD_STOP ? STOP_TRIES : EVENT_TRIES;
                if (++ev.tries >= max_tries) {
                    if (ev.active) printf("%s: no ACK after %d tries\n", pp_cmd_name(ev.cmd), max_tries);
                    ev.active = false;
                }
            } else if (x != 0.0f) {
                // stick deflected: stream rate (this is what takes manual control)
                send_cmd(CMD_SET_RATE, (int16_t)lroundf(x * PP_MAX_RATE_CDPS));
                manual_active = true;
            } else if (manual_active) {
                send_cmd(CMD_SET_RATE, 0);      // released: one explicit zero
                manual_active = false;
            } else {
                send_cmd(CMD_HEARTBEAT, 0);     // centred stick never sends STOP
            }
        }
        // Compute the period first: PT_YIELD_INTERVAL pastes its argument into
        // "now + (uint64_t)ARG" without brackets, so passing "a ? b : c" made the
        // loop never wait and flood ~100 packets/s. Must be static (protothread).
        static uint32_t tx_period;
        tx_period = bench_left ? 20000 : PP_TX_PERIOD_US;
        PT_YIELD_INTERVAL(tx_period);
    }
    PT_END(pt);
}

static bool link_ok(uint64_t now) {
    return now - last_tlm_us < PP_LINK_TIMEOUT_US && last_tlm.session == session;
}

static PT_THREAD(thread_link(struct pt *pt)) {
    PT_BEGIN(pt);
    PT_INTERVAL_INIT();
    static uint64_t connect_started;
    static int last_st = 99;
    while (1) {
        uint64_t now = time_us_64();
        int st = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
        bool up = st == CYW43_LINK_UP;
        if (st != last_st) {   // print every step of the join so problems are visible
            static const char *names[] = {"BADAUTH (wrong password?)", "NONET (SSID not found)",
                                          "FAIL", "DOWN", "JOINING", "JOINED, waiting for IP (DHCP)", "UP"};
            printf("[%llu ms] Wi-Fi link: %s\n", now / 1000,
                   (st >= -3 && st <= 3) ? names[st + 3] : "?");
            last_st = st;
        }
        if (up && !wifi_up) {
            // Default power-save (PM2) lets the radio nap ~200 ms: replies arrive late or
            // get dropped (we measured ~40% loss, 900 ms spikes). A remote wants the
            // radio always awake.
            cyw43_wifi_pm(&cyw43_state, CYW43_NONE_PM);
            printf("Wi-Fi up, IP %s (power-save off)\n", ip4addr_ntoa(netif_ip4_addr(netif_default)));
            gamepad_start_scanning();   // Bluetooth only after Wi-Fi: they share the radio
        }
        if (!up && wifi_up) {
            printf("Wi-Fi lost, reconnecting\n");
            gamepad_stop_scanning();    // give the rejoin the radio
        }
        wifi_up = up;
        // Watchdog: Wi-Fi says "up" but the satellite hasn't answered for 3 s
        // (e.g. it rebooted; the radio doesn't always notice). Leave and rejoin.
        // A controller is pairing: don't start Wi-Fi scans/joins (they share the
        // radio with Bluetooth and make the pairing time out). Resume after.
        bool bt_busy = gamepad_connecting();
        static bool was_busy;
        if (bt_busy != was_busy) {
            printf("[%llu ms] %s\n", now / 1000, bt_busy ? "controller pairing: Wi-Fi joins paused"
                                                         : "Wi-Fi joins resumed");
            if (bt_busy && !up) cyw43_wifi_leave(&cyw43_state, CYW43_ITF_STA);   // abort a join in progress
            was_busy = bt_busy;
        }
        if (up && !bt_busy && now - connect_started > 6000000 && now - last_tlm_us > 3000000) {
            printf("[%llu ms] no reply from satellite for 3 s: rejoining\n", now / 1000);
            cyw43_wifi_leave(&cyw43_state, CYW43_ITF_STA);
            wifi_up = false;
            gamepad_stop_scanning();
            connect_started = now - 10000000;   // retry on the next tick
            PT_YIELD_INTERVAL(100000);
            continue;
        }
        bool failed = st == CYW43_LINK_FAIL || st == CYW43_LINK_BADAUTH || st == CYW43_LINK_NONET;
        // retry: 3 s after a failed attempt, or 10 s if an attempt seems stuck.
        // (Retrying instantly restarted the scan every 0.4 s and never gave it a chance.)
        if (!up && !bt_busy && (connect_started == 0 || now - connect_started > 10000000 ||
                    (failed && now - connect_started > 3000000))) {
            int rc = cyw43_arch_wifi_connect_async(PP_WIFI_SSID, PP_WIFI_PASSWORD, CYW43_AUTH_WPA2_AES_PSK);
            printf("[%llu ms] connecting to '%s' (rc=%d)\n", now / 1000, PP_WIFI_SSID, rc);
            connect_started = now;
        }

        // LEDs: green = satellite answering us. red = no link, or a STOP in flight.
        bool linked = link_ok(now);
        bool stop_flash = ev.active && ev.cmd == CMD_STOP;
        // Satellite reports a pat (Xinrong's touch sensor): blink green for ~0.6 s.
        bool patted = linked && (last_tlm.flags & PP_FLAG_PATTED);
        static bool was_patted;
        if (patted && !was_patted) {
            printf("[%llu ms] satellite was patted!\n", now / 1000);
            gamepad_rumble(250, 60, 200);              // you feel the pat in your hands
        } else if (ack_buzz) {
            gamepad_rumble(40, 120, 0);                // tiny tick: command arrived
        }
        ack_buzz = false;
        was_patted = patted;
        gpio_put(PIN_LED_GREEN, linked && !(patted && (now / 100000) % 2));
        bool red;
        if (!linked)            red = true;                          // no satellite
        else if (!pad.connected) red = (now / 500000) % 2;           // waiting for controller
        else                    red = stop_flash || last_tlm.result == RES_NOT_OWNER;
        gpio_put(PIN_LED_RED, red);
        // The onboard LED is wired through the Wi-Fi chip: every write is a radio
        // command. Writing it 10x/s caused ioctl timeouts that stalled everything
        // and dropped ~40% of packets, so only write it when it changes.
        static int led_state = -1;
        if (led_state != (int)up) { cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, up); led_state = up; }
        PT_YIELD_INTERVAL(100000);
    }
    PT_END(pt);
}

static PT_THREAD(thread_stats(struct pt *pt)) {
    PT_BEGIN(pt);
    PT_INTERVAL_INIT();
    while (1) {
        PT_YIELD_INTERVAL(5000000);
        static bool bt_ready;
        static uint32_t bt_heard;
        gamepad_status(&bt_ready, &bt_heard);
        if (!stat_sent) { printf("waiting for Wi-Fi... (bt=%s heard=%lu)\n",
                                 bt_ready ? "scanning" : "off (waits for Wi-Fi)", (unsigned long)bt_heard); continue; }
        // percentiles from the 1 ms histogram
        uint32_t p50 = 0, p95 = 0, cum = 0;
        for (int i = 0; i <= 200; i++) {
            cum += rtt_hist[i];
            if (!p50 && cum * 2 >= stat_acked) p50 = i;
            if (!p95 && cum * 100 >= stat_acked * 95) { p95 = i; break; }
        }
        printf("stats: sent=%lu acked=%lu loss=%.2f%% rtt mean=%.1fms p50<=%lums p95<=%lums max=%.1fms | sat mode=%s link=%d | pad=%s bt=%s heard=%lu\n",
               (unsigned long)stat_sent, (unsigned long)stat_acked,
               100.0 * (stat_sent - stat_acked) / stat_sent,
               stat_acked ? rtt_sum_us / 1000.0 / stat_acked : 0.0,
               (unsigned long)p50 + 1, (unsigned long)p95 + 1, rtt_max_us / 1000.0,
               pp_mode_name(last_tlm.mode), link_ok(time_us_64()),
               pad.connected ? gamepad_name() : "none",
               bt_ready ? "scanning" : "off (waits for Wi-Fi)", (unsigned long)bt_heard);
    }
    PT_END(pt);
}

// ================================================================== main
int main(void) {
    stdio_init_all();
    sleep_ms(1500);
    printf("\n=== Pat Pat remote (Bluetooth controller) ===\n");

    gpio_init(PIN_LED_GREEN); gpio_set_dir(PIN_LED_GREEN, GPIO_OUT);
    gpio_init(PIN_LED_RED);   gpio_set_dir(PIN_LED_RED, GPIO_OUT);
    gpio_put(PIN_LED_RED, 1);

    // With pico_btstack_cyw43 linked, this also brings up Bluetooth on the same chip.
    if (cyw43_arch_init_with_country(CYW43_COUNTRY_USA)) {
        printf("cyw43 init failed\n");
        while (1) { gpio_put(PIN_LED_RED, 1); sleep_ms(200); gpio_put(PIN_LED_RED, 0); sleep_ms(200); }
    }
    cyw43_arch_enable_sta_mode();
    gamepad_init();                            // Bluetooth scanning starts in the background

    do { session = get_rand_32(); } while (session == 0);
    printf("session %08lx, joining '%s'\n", (unsigned long)session, PP_WIFI_SSID);

    ipaddr_aton(PP_SAT_IP, &sat_addr);
    cyw43_arch_lwip_begin();
    tx_pcb = udp_new_ip_type(IPADDR_TYPE_ANY);
    rx_pcb = udp_new_ip_type(IPADDR_TYPE_ANY);
    udp_bind(rx_pcb, IP_ANY_TYPE, PP_TLM_PORT);
    udp_recv(rx_pcb, tlm_recv, NULL);
    cyw43_arch_lwip_end();

    pt_add_thread(thread_input);
    pt_add_thread(thread_tx);
    pt_add_thread(thread_link);
    pt_add_thread(thread_stats);
    pt_schedule_start;
    return 0;
}
