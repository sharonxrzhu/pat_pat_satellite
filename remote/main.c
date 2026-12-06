// remote/main.c - Pat Pat handheld remote (Pico W, Wi-Fi station)
//
// Wiring (physical pin numbers on the Pico W; see the breadboard drawing):
//   pin 36 3V3(OUT) -> top + rail          pin 38 GND -> top - rail
//   pin 13 GND      -> bottom - rail
//   Joystick +5V pin -> top + rail (3.3 V!) Joystick GND -> pin 33 AGND
//   Joystick VRx     -> pin 31 GP26 (ADC0)  Joystick VRy -> pin 32 GP27 (ADC1)
//   Joystick SW      -> pin 21 GP16
//   STOP  button     -> pin 16 GP12, diagonal leg -> top - rail
//   Green LED: pin 19 GP14 -> 330R -> LED anode, cathode -> bottom - rail
//              (on = linked, blinking = someone is patting the satellite)
//   Red   LED: pin 20 GP15 -> 330R -> LED anode, cathode -> bottom - rail
//
// Controls:
//   stick left / right  -> turn CCW / CW, speed proportional (SET_RATE stream)
//   flick stick up      -> AUTO   (light tracking)
//   flick stick down    -> STOP
//   press stick in (SW) -> DANCE
//   STOP button         -> STOP   (dedicated, always works)
//   hold stick pressed while powering up -> 1000-packet loss/latency bench test
//
// Threads (course protothreads):
//   thread_input  10 ms : ADC + buttons -> filtered stick, flick + press events
//   thread_tx     50 ms : one packet per tick (event retry > manual rate > heartbeat)
//   thread_link  100 ms : Wi-Fi (re)connect, status LEDs
//   thread_stats    5 s : packet loss + round-trip latency on serial
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "pico/rand.h"
#include "hardware/adc.h"
#include "lwip/udp.h"
#include "lwip/pbuf.h"

#include "config.h"
#include "protocol.h"
#include "pt_cornell_rp2040_v1_4.h"

// ------------------------------------------------------------------ pins
#define PIN_VRX       26   // ADC0
#define PIN_VRY       27   // ADC1
#define PIN_STICK_SW  16
#define PIN_STOP      12
#define PIN_LED_GREEN 14
#define PIN_LED_RED   15

// ------------------------------------------------------------------ tuning
#define INVERT_X      0       // set 1 if pushing right turns the satellite left
#define INVERT_Y      1       // KY-023 modules usually read LOWER when pushed up;
                              // set 0 if flicking up sends STOP instead of AUTO
#define ALPHA         0.2f    // exponential smoothing, higher = snappier
#define DEADZONE      0.15f   // fraction of travel ignored around centre
#define DEBOUNCE_US   25000
#define EVENT_TRIES   5       // one-shot commands resent until ACKed, max 5 times

// A flick counts only if the stick is pushed mostly vertically, far enough,
// for long enough. This stops a diagonal "turn left" from also sending STOP.
#define FLICK_ON      0.70f   // |y| needed to trigger
#define FLICK_OFF     0.30f   // |y| must fall below this before the next flick
#define FLICK_MAX_X   0.35f   // |x| must stay below this (mostly vertical)
#define FLICK_HOLD_US 120000  // held this long = deliberate, not a wobble

// ------------------------------------------------------------------ input state
typedef struct { uint ch; bool invert; uint16_t lo, mid, hi; float filt, out; } axis_t;
static axis_t ax_x = {.ch = 0, .invert = INVERT_X};   // + = right
static axis_t ax_y = {.ch = 1, .invert = INVERT_Y};   // + = up

typedef struct { uint pin; bool stable; bool last_raw; uint64_t t_change; bool pressed_evt; } button_t;
static button_t btn_stop = {PIN_STOP}, btn_stick = {PIN_STICK_SW};

static bool flick_up_evt, flick_down_evt;
static bool vertical_busy;     // stick is in a vertical flick: don't stream turn rate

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
static uint16_t adc_read_ch(uint ch) { adc_select_input(ch); return adc_read(); }

static void axis_calibrate(axis_t *a) {
    uint32_t sum = 0;
    for (int i = 0; i < 64; i++) { sum += adc_read_ch(a->ch); sleep_ms(2); }
    a->mid = sum / 64;
    // conservative initial travel; widened automatically as the stick is pushed
    a->lo = a->mid > 1200 ? a->mid - 1200 : 0;
    a->hi = a->mid + 1200 < 4095 ? a->mid + 1200 : 4095;
}

static float axis_normalize(axis_t *a, uint16_t raw) {
    if (raw < a->lo) a->lo = raw;
    if (raw > a->hi) a->hi = raw;
    float v = raw >= a->mid ? (float)(raw - a->mid) / (float)(a->hi - a->mid + 1)
                            : -(float)(a->mid - raw) / (float)(a->mid - a->lo + 1);
    return a->invert ? -v : v;
}

static float apply_deadzone(float v) {
    float a = fabsf(v);
    if (a < DEADZONE) return 0.0f;
    a = (a - DEADZONE) / (1.0f - DEADZONE);   // rescale so output starts at 0
    if (a > 1.0f) a = 1.0f;
    return copysignf(a, v);
}

static void button_init(button_t *b) {
    gpio_init(b->pin);
    gpio_set_dir(b->pin, GPIO_IN);
    gpio_pull_up(b->pin);               // released = 1, pressed = 0
    b->stable = b->last_raw = false;
}

static void button_poll(button_t *b, uint64_t now) {
    bool raw = !gpio_get(b->pin);       // true = pressed
    if (raw != b->last_raw) { b->last_raw = raw; b->t_change = now; }
    if (raw != b->stable && now - b->t_change >= DEBOUNCE_US) {
        b->stable = raw;
        if (raw) b->pressed_evt = true; // press edge only: holding does nothing more
    }
}

static PT_THREAD(thread_input(struct pt *pt)) {
    PT_BEGIN(pt);
    PT_INTERVAL_INIT();
    static uint64_t flick_since;
    static int8_t   flick_dir;        // +1 up, -1 down, 0 none
    static bool     flick_fired;
    while (1) {
        uint64_t now = time_us_64();
        axis_t *axes[2] = {&ax_x, &ax_y};
        for (int i = 0; i < 2; i++) {
            axis_t *a = axes[i];
            a->filt = ALPHA * axis_normalize(a, adc_read_ch(a->ch)) + (1.0f - ALPHA) * a->filt;
            a->out = apply_deadzone(a->filt);
        }
        button_poll(&btn_stop, now);
        button_poll(&btn_stick, now);

        // --- vertical flick detection (AUTO up / STOP down) ---
        float y = ax_y.filt, x = ax_x.filt;
        int8_t dir = (fabsf(y) > FLICK_ON && fabsf(x) < FLICK_MAX_X) ? (y > 0 ? 1 : -1) : 0;
        if (dir != flick_dir) { flick_dir = dir; flick_since = now; }
        if (dir && !flick_fired && now - flick_since >= FLICK_HOLD_US) {
            if (dir > 0) flick_up_evt = true; else flick_down_evt = true;
            flick_fired = true;                       // one event per flick
        }
        if (fabsf(y) < FLICK_OFF) flick_fired = false; // re-arm once back near centre
        vertical_busy = fabsf(y) > FLICK_OFF && fabsf(y) > fabsf(x);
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
        if (t.result == RES_OK) ev.active = false;            // delivered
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
        if (btn_stop.pressed_evt)  { btn_stop.pressed_evt = false;  queue_event(CMD_STOP);  manual_active = false; }
        if (flick_down_evt)        { flick_down_evt = false;        queue_event(CMD_STOP);  manual_active = false; }
        if (flick_up_evt)          { flick_up_evt = false;          queue_event(CMD_AUTO); }
        if (btn_stick.pressed_evt) { btn_stick.pressed_evt = false; queue_event(CMD_DANCE); }

        if (wifi_up) {
            // While the stick is being flicked vertically or clicked in, its small
            // sideways wobble must not be sent as a turn.
            float x = (vertical_busy || btn_stick.stable) ? 0.0f : ax_x.out;
            if (bench_left) {
                send_cmd(CMD_HEARTBEAT, 0);
                if (--bench_left == 0) printf("bench test sent; results in the next stats line\n");
            } else if (ev.active) {
                // one-shot command: resend (new seq each time) until ACKed
                send_cmd(ev.cmd, 0);
                ev.last_seq = seq;
                if (++ev.tries >= EVENT_TRIES) {
                    if (ev.active) printf("%s: no ACK after %d tries\n", pp_cmd_name(ev.cmd), EVENT_TRIES);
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
        }
        if (!up && wifi_up) printf("Wi-Fi lost, reconnecting\n");
        wifi_up = up;
        // Watchdog: Wi-Fi says "up" but the satellite hasn't answered for 3 s
        // (e.g. it rebooted; the radio doesn't always notice). Leave and rejoin.
        if (up && now - connect_started > 6000000 && now - last_tlm_us > 3000000) {
            printf("[%llu ms] no reply from satellite for 3 s: rejoining\n", now / 1000);
            cyw43_wifi_leave(&cyw43_state, CYW43_ITF_STA);
            wifi_up = false;
            connect_started = now - 10000000;   // retry on the next tick
            PT_YIELD_INTERVAL(100000);
            continue;
        }
        bool failed = st == CYW43_LINK_FAIL || st == CYW43_LINK_BADAUTH || st == CYW43_LINK_NONET;
        // retry: 3 s after a failed attempt, or 10 s if an attempt seems stuck.
        // (Retrying instantly restarted the scan every 0.4 s and never gave it a chance.)
        if (!up && (connect_started == 0 || now - connect_started > 10000000 ||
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
        if (patted && !was_patted) printf("[%llu ms] satellite was patted!\n", now / 1000);
        was_patted = patted;
        gpio_put(PIN_LED_GREEN, linked && !(patted && (now / 100000) % 2));
        gpio_put(PIN_LED_RED, !linked || stop_flash || last_tlm.result == RES_NOT_OWNER);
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
        if (!stat_sent) { printf("waiting for Wi-Fi...\n"); continue; }
        // percentiles from the 1 ms histogram
        uint32_t p50 = 0, p95 = 0, cum = 0;
        for (int i = 0; i <= 200; i++) {
            cum += rtt_hist[i];
            if (!p50 && cum * 2 >= stat_acked) p50 = i;
            if (!p95 && cum * 100 >= stat_acked * 95) { p95 = i; break; }
        }
        printf("stats: sent=%lu acked=%lu loss=%.2f%% rtt mean=%.1fms p50<=%lums p95<=%lums max=%.1fms | sat mode=%s link=%d\n",
               (unsigned long)stat_sent, (unsigned long)stat_acked,
               100.0 * (stat_sent - stat_acked) / stat_sent,
               stat_acked ? rtt_sum_us / 1000.0 / stat_acked : 0.0,
               (unsigned long)p50 + 1, (unsigned long)p95 + 1, rtt_max_us / 1000.0,
               pp_mode_name(last_tlm.mode), link_ok(time_us_64()));
    }
    PT_END(pt);
}

// ================================================================== main
int main(void) {
    stdio_init_all();
    sleep_ms(1500);
    printf("\n=== Pat Pat remote ===\n");

    adc_init();
    adc_gpio_init(PIN_VRX);
    adc_gpio_init(PIN_VRY);
    button_init(&btn_stop);
    button_init(&btn_stick);
    sleep_ms(5);                               // let the pull-ups settle
    gpio_init(PIN_LED_GREEN); gpio_set_dir(PIN_LED_GREEN, GPIO_OUT);
    gpio_init(PIN_LED_RED);   gpio_set_dir(PIN_LED_RED, GPIO_OUT);
    gpio_put(PIN_LED_RED, 1);

    axis_calibrate(&ax_x);                     // keep hands off the stick at power-up
    axis_calibrate(&ax_y);
    printf("joystick centre x=%u y=%u\n", ax_x.mid, ax_y.mid);
    if (!gpio_get(PIN_STICK_SW)) {
        bench_left = 1000;
        btn_stick.stable = btn_stick.last_raw = true;   // this hold is not a DANCE press
        printf("stick pressed at boot: will send 1000 packets for the loss/latency test\n");
    }

    if (cyw43_arch_init_with_country(CYW43_COUNTRY_USA)) {
        printf("cyw43 init failed\n");
        while (1) { gpio_put(PIN_LED_RED, 1); sleep_ms(200); gpio_put(PIN_LED_RED, 0); sleep_ms(200); }
    }
    cyw43_arch_enable_sta_mode();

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
