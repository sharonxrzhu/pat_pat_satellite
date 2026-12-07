// Flashing new firmware over Wi-Fi. AI-written, see README.md ("Flashing over Wi-Fi").
//
// The laptop (ground/flash_wifi.py) connects to OTA_TCP_PORT and sends a 16-byte header, then the firmware:
//   "PPOTA1\0\0", size (uint32, little-endian), CRC-32 of the firmware (uint32, little-endian), then <size> bytes
// The satellite answers with text lines: "OK ..." or "ERR ...". The last line before it reboots is "OK done".
//
// Runs on core 0 only, from link_poll() (lwIP polled mode). Each 4 KB is erased and written with
// flash_safe_execute(), which parks core 1 in RAM for those ~50 ms; the motor must be stopped first.
#include "ota.h"

#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"

#if LINK_HAS_WIFI && PICO_RP2350

#include "boot/bootrom_constants.h"
#include "boot/picobin.h"
#include "boot/picoboot_constants.h"
#include "boot/uf2.h" // RP2350_ARM_S_FAMILY_ID (boot_uf2_headers)
#include "hardware/flash.h"
#include "hardware/regs/addressmap.h"
#include "lwip/pbuf.h"
#include "lwip/tcp.h"
#include "pico/bootrom.h"
#include "pico/flash.h"

#define MAGIC "PPOTA1\0\0"
#define HEADER_LEN 16
#define BUY_AFTER_MS 5000 // a trial firmware is kept once it has run this long with the radio up
#define IDLE_TIMEOUT_MS 10000

typedef enum { OTA_IDLE, OTA_HEADER, OTA_DATA, OTA_REBOOT } ota_state_t;

static struct {
    bool (*allowed)(void);
    void (*stop)(void);
    struct tcp_pcb *listener, *client;
    ota_state_t state;
    uint8_t header[HEADER_LEN];
    uint32_t header_got;
    uint32_t part_start, part_size; // the slot being written, flash offsets
    uint32_t size, crc_want, crc, got, written;
    uint32_t last_rx_ms, reboot_at_ms;
    bool trial, bought;
    char last[80]; // the last result, for `ota`
} o;

// 4 KB: one flash sector being filled, and the boot ROM's work area (it needs 3264 bytes) when not receiving
static uint8_t page[FLASH_SECTOR_SIZE] __attribute__((aligned(4)));
static uint32_t page_fill;

static uint32_t crc32_update(uint32_t crc, const uint8_t *p, uint32_t n) {
    crc = ~crc;
    while (n--) {
        crc ^= *p++;
        for (int i = 0; i < 8; i++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

static void reply(const char *fmt, const char *detail) {
    char line[96];
    int n = snprintf(line, sizeof line, fmt, detail ? detail : "");
    if (n < 0) return;
    if (n >= (int)sizeof line) n = sizeof line - 1;
    snprintf(o.last, sizeof o.last, "%.*s", n > 0 && line[n - 1] == '\n' ? n - 1 : n, line);
    printf("ota: %s\n", o.last);
    if (o.client) {
        tcp_write(o.client, line, (u16_t)n, TCP_WRITE_FLAG_COPY);
        tcp_output(o.client);
    }
}

static void drop_client(void) {
    if (!o.client) return;
    tcp_arg(o.client, NULL);
    tcp_recv(o.client, NULL);
    tcp_err(o.client, NULL);
    if (tcp_close(o.client) != ERR_OK) tcp_abort(o.client);
    o.client = NULL;
}

static void fail(const char *why) {
    reply("ERR %s\n", why);
    drop_client();
    if (o.state != OTA_REBOOT) o.state = OTA_IDLE;
}

// --- flash ------------------------------------------------------------------------------------------

typedef struct {
    uint32_t offset;
    const uint8_t *data;
} sector_job_t;

static void write_sector(void *arg) { // core 1 is parked and interrupts are off while this runs
    const sector_job_t *j = arg;
    flash_range_erase(j->offset, FLASH_SECTOR_SIZE);
    flash_range_program(j->offset, j->data, FLASH_SECTOR_SIZE);
}

static bool flush_page(void) {
    if (!page_fill) return true;
    memset(page + page_fill, 0xFF, FLASH_SECTOR_SIZE - page_fill); // the tail of the last sector stays erased
    sector_job_t j = {o.part_start + o.written, page};
    if (flash_safe_execute(write_sector, &j, 100) != PICO_OK) return false;
    o.written += FLASH_SECTOR_SIZE;
    page_fill = 0;
    return true;
}

// The slot a UF2 would go to: the A/B partition that is not running
static bool pick_slot(void) {
    resident_partition_t part;
    int r = rom_get_uf2_target_partition(page, sizeof page, RP2350_ARM_S_FAMILY_ID, &part);
    if (r < 0) return false;
    uint32_t loc = part.permissions_and_location;
    uint32_t first = (loc & PICOBIN_PARTITION_LOCATION_FIRST_SECTOR_BITS) >> PICOBIN_PARTITION_LOCATION_FIRST_SECTOR_LSB;
    uint32_t last = (loc & PICOBIN_PARTITION_LOCATION_LAST_SECTOR_BITS) >> PICOBIN_PARTITION_LOCATION_LAST_SECTOR_LSB;
    o.part_start = first * FLASH_SECTOR_SIZE;
    o.part_size = (last + 1 - first) * FLASH_SECTOR_SIZE;
    // Never the slot this code is running from
    boot_info_t bi;
    if (rom_get_boot_info(&bi) && bi.partition == r) return false;
    return o.part_size > 0;
}

// --- receiving --------------------------------------------------------------------------------------

static void start(void) {
    uint32_t size = o.header[8] | o.header[9] << 8 | o.header[10] << 16 | (uint32_t)o.header[11] << 24;
    uint32_t crc = o.header[12] | o.header[13] << 8 | o.header[14] << 16 | (uint32_t)o.header[15] << 24;
    if (memcmp(o.header, MAGIC, 8)) return fail("not a Pat Pat firmware upload");
    if (!o.allowed()) return fail("stop the motor first (`stop`), then try again");
    if (!pick_slot())
        return fail("no A/B partition table on this Pico: install once over USB with satellite/flash_usb_first.sh");
    if (size < 256 || size > o.part_size) return fail("firmware size does not fit the spare slot");
    o.stop();
    o.size = size, o.crc_want = crc, o.crc = 0, o.got = 0, o.written = 0;
    page_fill = 0;
    o.state = OTA_DATA;
    char d[64];
    snprintf(d, sizeof d, "%lu bytes into the slot at 0x%06lx", (unsigned long)size, (unsigned long)o.part_start);
    reply("OK receiving %s\n", d);
}

static void finish(void) {
    if (!flush_page()) return fail("flash write failed (core 1 did not park)");
    if (o.crc != o.crc_want) return fail("CRC mismatch: the upload was damaged, nothing changed");
    // Read it back from flash itself, past the cache and the address translation
    uint32_t back = crc32_update(0, (const uint8_t *)(XIP_NOCACHE_NOALLOC_NOTRANSLATE_BASE + o.part_start), o.size);
    if (back != o.crc_want) return fail("read-back CRC mismatch: flash did not take it");
    o.state = OTA_REBOOT;
    o.reboot_at_ms = to_ms_since_boot(get_absolute_time()) + 500; // let "OK done" reach the laptop
    reply("OK done: rebooting into the new firmware on trial%s\n", "");
}

static void take(const uint8_t *p, uint32_t n) {
    while (n && o.client) {
        if (o.state == OTA_HEADER) {
            uint32_t k = HEADER_LEN - o.header_got;
            if (k > n) k = n;
            memcpy(o.header + o.header_got, p, k);
            o.header_got += k, p += k, n -= k;
            if (o.header_got == HEADER_LEN) start();
        } else if (o.state == OTA_DATA) {
            uint32_t k = FLASH_SECTOR_SIZE - page_fill;
            if (k > n) k = n;
            if (k > o.size - o.got) k = o.size - o.got;
            if (!k) return fail("more data than the header said");
            memcpy(page + page_fill, p, k);
            o.crc = crc32_update(o.crc, p, k);
            page_fill += k, o.got += k, p += k, n -= k;
            if (page_fill == FLASH_SECTOR_SIZE && !flush_page()) return fail("flash write failed (core 1 did not park)");
            if (o.got == o.size) finish();
        } else {
            return; // done or failed: ignore the rest
        }
    }
}

static void on_error(void *arg, err_t err) {
    (void)arg, (void)err;
    o.client = NULL; // lwIP has already freed it
    if (o.state != OTA_REBOOT) o.state = OTA_IDLE;
}

static err_t on_receive(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err) {
    (void)arg, (void)err;
    if (!p) { // the laptop closed the connection
        if (o.state == OTA_DATA) snprintf(o.last, sizeof o.last, "ERR connection closed after %lu of %lu bytes",
                                          (unsigned long)o.got, (unsigned long)o.size);
        drop_client();
        if (o.state != OTA_REBOOT) o.state = OTA_IDLE;
        return ERR_OK;
    }
    o.last_rx_ms = to_ms_since_boot(get_absolute_time());
    for (struct pbuf *q = p; q && o.client; q = q->next) take(q->payload, q->len);
    if (o.client == pcb) tcp_recved(pcb, p->tot_len);
    pbuf_free(p);
    return ERR_OK;
}

static err_t on_accept(void *arg, struct tcp_pcb *pcb, err_t err) {
    (void)arg;
    if (err != ERR_OK || !pcb) return ERR_VAL;
    if (o.client || o.state == OTA_REBOOT) {
        tcp_abort(pcb); // one update at a time
        return ERR_ABRT;
    }
    o.client = pcb;
    o.state = OTA_HEADER;
    o.header_got = 0;
    o.last_rx_ms = to_ms_since_boot(get_absolute_time());
    tcp_nagle_disable(pcb);
    tcp_recv(pcb, on_receive);
    tcp_err(pcb, on_error);
    return ERR_OK;
}

void ota_init(bool (*allowed)(void), void (*stop)(void)) {
    o.allowed = allowed, o.stop = stop;
    boot_info_t bi;
    o.trial = rom_get_boot_info(&bi) && (bi.tbyb_and_update_info & BOOT_TBYB_AND_UPDATE_FLAG_BUY_PENDING);
    if (o.trial) printf("ota: new firmware on trial: kept once it runs %d s with the radio up\n", BUY_AFTER_MS / 1000);
    struct tcp_pcb *pcb = tcp_new_ip_type(IPADDR_TYPE_ANY);
    if (!pcb || tcp_bind(pcb, IP_ANY_TYPE, OTA_TCP_PORT) != ERR_OK) {
        printf("ota: could not open port %d\n", OTA_TCP_PORT);
        return;
    }
    o.listener = tcp_listen_with_backlog(pcb, 1);
    if (o.listener) tcp_accept(o.listener, on_accept);
}

void ota_poll(bool radio_ok) {
    uint32_t now = to_ms_since_boot(get_absolute_time());
    // (the buy borrows `page` as its work area, so not while an upload is filling it)
    if (o.trial && !o.bought && radio_ok && o.listener && now > BUY_AFTER_MS && o.state != OTA_DATA) {
        o.bought = rom_explicit_buy(page, sizeof page) == BOOTROM_OK;
        printf(o.bought ? "ota: new firmware kept\n" : "ota: could not keep the new firmware, the old one comes back\n");
    }
    if (o.client && (o.state == OTA_HEADER || o.state == OTA_DATA) && now - o.last_rx_ms > IDLE_TIMEOUT_MS)
        fail("nothing received for 10 s");
    if (o.state == OTA_REBOOT && (int32_t)(now - o.reboot_at_ms) >= 0) {
        drop_client();
        rom_reboot(REBOOT2_FLAG_REBOOT_TYPE_FLASH_UPDATE | REBOOT2_FLAG_NO_RETURN_ON_SUCCESS, 10,
                   XIP_BASE + o.part_start, 0);
    }
}

bool ota_busy(void) {
    return o.state == OTA_DATA || o.state == OTA_REBOOT;
}

void ota_print_status(void) {
    printf("ota: port %d, %s%s\n", OTA_TCP_PORT,
           o.state == OTA_DATA ? "receiving" : o.state == OTA_REBOOT ? "rebooting" : o.listener ? "ready" : "not running",
           o.trial ? (o.bought ? ", this firmware came on trial and was kept" : ", this firmware is on trial") : "");
    if (o.state == OTA_DATA) printf("ota: %lu of %lu bytes\n", (unsigned long)o.got, (unsigned long)o.size);
    if (o.last[0]) printf("ota: last: %s\n", o.last);
}

#else // no radio, or an RP2040 (no A/B boot): nothing to do

void ota_init(bool (*allowed)(void), void (*stop)(void)) {
    (void)allowed, (void)stop;
}
void ota_poll(bool radio_ok) {
    (void)radio_ok;
}
bool ota_busy(void) {
    return false;
}
void ota_print_status(void) {
    printf("ota: not on this board (needs a Pico 2 W)\n");
}

#endif
