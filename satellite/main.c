// satellite/main.c - Pat Pat Satellite receiver (Pico 2 W, Wi-Fi access point + face)
//
// Wi-Fi AP "PatPat-Satellite" at 192.168.4.1, DHCP for the remote.
// UDP 5000 <- 16-byte commands. UDP 5001 -> 18-byte ACK/telemetry.
//
// Threading model (course protothreads, core 0):
//   lwIP rx callback : decode + validate only, push into a queue. No motor calls.
//   thread_control   : every 10 ms, apply queued commands, run safety timeouts,
//                      call motion_update(), send ACKs.
//   thread_telemetry : every 100 ms, broadcast status to the owner.
//   thread_status    : every 1 s, print a status line on USB serial.
//   motion_update()  : motor + MPU6050 + light sensors (motion.c), same 10 ms tick.
// Core 1: Xinrong's OLED face, touch sensor and arm servos (face.c), ~30 fps.
//   It only reads patpat_get_snapshot() and never touches Wi-Fi or the CYW43 LED.
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "pico/util/queue.h"
#include "pico/sync.h"
#include "pico/multicore.h"
#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include "dhcpserver.h"

#include "config.h"
#include "protocol.h"
#include "control.h"
#include "motion.h"
#include "patpat_state.h"
#include "face.h"
#include "pt_cornell_rp2040_v1_4.h"

// ------------------------------------------------------------------ state
typedef struct {
    pp_cmd_msg_t m;
    pp_result_t  res;        // decode result (RES_OK or reason for rejection)
    uint64_t     t_us;       // receiver-local arrival time
    ip_addr_t    from;
} rx_item_t;

static queue_t        rx_q;
static struct udp_pcb *cmd_pcb, *tlm_pcb;
static ctl_t          ctl;
static ip_addr_t      owner_addr;
static bool           have_owner_addr;
static uint32_t       rx_bad_decode;

static critical_section_t snap_lock;
static patpat_snapshot_t  snap;

void patpat_get_snapshot(patpat_snapshot_t *out) {
    critical_section_enter_blocking(&snap_lock);
    *out = snap;
    critical_section_exit(&snap_lock);
}

// ------------------------------------------------------------------ network
// Runs in lwIP context: keep it short. Copy, decode, queue, free.
static void cmd_recv(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                     const ip_addr_t *addr, u16_t port) {
    (void)arg; (void)pcb; (void)port;
    if (!p) return;
    rx_item_t it;
    uint8_t buf[PP_CMD_LEN];
    uint16_t n = p->tot_len;
    if (n == PP_CMD_LEN && pbuf_copy_partial(p, buf, PP_CMD_LEN, 0) == PP_CMD_LEN)
        it.res = pp_decode_cmd(buf, n, &it.m);
    else
        it.res = RES_BAD_LEN;
    pbuf_free(p);
    if (it.res != RES_OK) { rx_bad_decode++; return; }
    it.t_us = time_us_64();
    ip_addr_copy(it.from, *addr);
    if (!queue_try_add(&rx_q, &it)) rx_bad_decode++;   // queue full: drop
}

// An accelerometer jolt counts as a pat too (the proposal's "pat = jolt").
static bool bumped_recently(uint64_t now_us) {
    motion_status_t ms;
    motion_get_status(&ms);
    return ms.bumps && (uint32_t)(now_us / 1000) - ms.last_bump_ms < 600;
}

static void send_tlm(const ip_addr_t *to, uint32_t ack_seq, pp_result_t res, uint64_t now) {
    pp_tlm_msg_t t = {
        .mode = ctl.mode, .session = ctl.owner, .ack_seq = ack_seq,
        .rate = ctl.rate_cdps, .result = res,
        .flags = (ctl_link_ok(&ctl, now) ? PP_FLAG_LINK_OK : 0) | (ctl.fault ? PP_FLAG_FAULT : 0)
               | (face_patted_recently((uint32_t)(now / 1000)) || bumped_recently(now) ? PP_FLAG_PATTED : 0),
    };
    cyw43_arch_lwip_begin();
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, PP_TLM_LEN, PBUF_RAM);
    if (p) {
        pp_encode_tlm(&t, (uint8_t *)p->payload);
        udp_sendto(tlm_pcb, p, to, PP_TLM_PORT);
        pbuf_free(p);
    }
    cyw43_arch_lwip_end();
}

static int start_access_point(void) {
    if (cyw43_arch_init_with_country(CYW43_COUNTRY_USA)) {
        printf("cyw43 init failed\n");
        return 1;
    }
    cyw43_wifi_ap_set_channel(&cyw43_state, PP_WIFI_CHANNEL);   // before enabling the AP
    cyw43_arch_enable_ap_mode(PP_WIFI_SSID, PP_WIFI_PASSWORD, CYW43_AUTH_WPA2_AES_PSK);

    static dhcp_server_t dhcp;
    ip_addr_t gw, mask;
    ipaddr_aton(PP_SAT_IP, &gw);
    ipaddr_aton("255.255.255.0", &mask);
    dhcp_server_init(&dhcp, &cyw43_state.netif[CYW43_ITF_AP], &gw, &mask);

    cyw43_arch_lwip_begin();
    cmd_pcb = udp_new_ip_type(IPADDR_TYPE_ANY);
    tlm_pcb = udp_new_ip_type(IPADDR_TYPE_ANY);
    udp_bind(cmd_pcb, IP_ANY_TYPE, PP_CMD_PORT);
    udp_recv(cmd_pcb, cmd_recv, NULL);
    cyw43_arch_lwip_end();

    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);   // onboard LED = AP up
    printf("AP '%s' up at %s on channel %d, listening on UDP %d\n", PP_WIFI_SSID, PP_SAT_IP,
           PP_WIFI_CHANNEL, PP_CMD_PORT);
    return 0;
}

// ------------------------------------------------------------------ threads
static PT_THREAD(thread_control(struct pt *pt)) {
    PT_BEGIN(pt);
    PT_INTERVAL_INIT();
    static uint8_t last_mode = 0xFF;
    while (1) {
        uint64_t now = time_us_64();
        rx_item_t it;

        // Apply everything that arrived since the last tick, in order. A STOP
        // in the batch takes effect this tick, before motion_update().
        while (queue_try_remove(&rx_q, &it)) {
            pp_result_t r = ctl_apply(&ctl, &it.m, it.t_us);
            if (r == RES_OK && it.m.session == ctl.owner) {
                ip_addr_copy(owner_addr, it.from);
                have_owner_addr = true;
            }
            if (it.m.cmd != CMD_HEARTBEAT && it.m.cmd != CMD_SET_RATE)
                printf("[%8llu ms] %-9s seq=%lu -> %s\n", now / 1000,
                       pp_cmd_name(it.m.cmd), (unsigned long)it.m.seq, pp_result_name(r));
            send_tlm(&it.from, it.m.seq, r, now);   // ACK every command (RTT measurement)
        }

        ctl_set_fault(&ctl, motion_fault());
        ctl_tick(&ctl, now);
        motion_update(ctl.mode, ctl.rate_cdps);
        motion_status_t ms;
        motion_get_status(&ms);

        if (ctl.mode != last_mode) {
            printf("[%8llu ms] mode -> %s\n", now / 1000, pp_mode_name(ctl.mode));
            last_mode = ctl.mode;
        }

        critical_section_enter_blocking(&snap_lock);
        snap.mode = ctl.mode;
        snap.target_rate_cdps = ctl.rate_cdps;
        snap.last_command_ms = (uint32_t)(ctl.last_rx_us / 1000);
        snap.link_ok = ctl_link_ok(&ctl, now);
        snap.fault = ctl.fault;
        snap.measured_rate_cdps = (int16_t)(ms.rate_dps * 100.0f);
        snap.sun = (uint8_t)ms.sun;
        snap.sun_err_pct = (int8_t)(ms.sun_err * 100.0f);
        snap.light_pct = (uint8_t)(ms.light_level > 1.0f ? 100 : ms.light_level * 100.0f);
        snap.energy = (uint8_t)ms.energy;
        snap.last_bump_ms = ms.bumps ? ms.last_bump_ms : 0;
        critical_section_exit(&snap_lock);

        PT_YIELD_INTERVAL(PP_CONTROL_PERIOD_US);
    }
    PT_END(pt);
}

static PT_THREAD(thread_telemetry(struct pt *pt)) {
    PT_BEGIN(pt);
    PT_INTERVAL_INIT();
    while (1) {
        uint64_t now = time_us_64();
        if (have_owner_addr && ctl_link_ok(&ctl, now))
            send_tlm(&owner_addr, ctl.last_seq, RES_OK, now);
        PT_YIELD_INTERVAL(PP_TLM_PERIOD_US);
    }
    PT_END(pt);
}

static PT_THREAD(thread_status(struct pt *pt)) {
    PT_BEGIN(pt);
    PT_INTERVAL_INIT();
    while (1) {
        uint64_t now = time_us_64();
        motion_status_t ms;
        motion_get_status(&ms);
        printf("status: mode=%s rate=%d link=%d owner=%08lx ok=%lu rejected=%lu bad=%lu gaps=%lu"
               " | oled=%d pats=%lu\n",
               pp_mode_name(ctl.mode), ctl.rate_cdps, ctl_link_ok(&ctl, now),
               (unsigned long)ctl.owner, (unsigned long)ctl.rx_ok,
               (unsigned long)ctl.rx_rejected, (unsigned long)rx_bad_decode,
               (unsigned long)ctl.seq_gaps, face_oled_ok(), (unsigned long)face_pat_count());
        printf("motion: imu=%d gz=%+.1f target=%+.1f duty=%d yaw=%.0f | light=%d lux=%.0f peak=%.0f"
               " sun=%s | E=%.0f bumps=%lu%s%s\n",
               ms.imu_ok, ms.rate_dps, ms.target_dps, ms.duty, ms.yaw_deg,
               ms.light_ok, ms.lux, ms.peak_lux, motion_sun_name(ms.sun), ms.energy,
               (unsigned long)ms.bumps, ms.fault ? " FAULT " : "", ms.fault ? ms.fault_why : "");
        PT_YIELD_INTERVAL(1000000);
    }
    PT_END(pt);
}

// ------------------------------------------------------------------ core 1
// Face loop. A fixed 33 ms frame clock; the OLED write takes ~25 ms of it.
static void core1_main(void) {
    face_init();
    absolute_time_t next = get_absolute_time();
    while (1) {
        face_step(to_ms_since_boot(get_absolute_time()));
        next = delayed_by_ms(next, FACE_FRAME_MS);
        if (absolute_time_diff_us(get_absolute_time(), next) < 0)
            next = get_absolute_time();          // fell behind: don't try to catch up
        sleep_until(next);
    }
}

// ------------------------------------------------------------------ main
int main(void) {
    stdio_init_all();
    sleep_ms(1500);                     // time to open the serial monitor
    printf("\n=== Pat Pat Satellite receiver ===\n");

    queue_init(&rx_q, sizeof(rx_item_t), 32);
    critical_section_init(&snap_lock);
    ctl_init(&ctl);
    motion_init();
    multicore_launch_core1(core1_main);   // face starts sleepy until the remote connects

    if (start_access_point()) {
        while (1) { motion_update(MODE_IDLE, 0); sleep_ms(100); }   // fail safe
    }

    pt_add_thread(thread_control);
    pt_add_thread(thread_telemetry);
    pt_add_thread(thread_status);
    pt_schedule_start;
    return 0;
}
