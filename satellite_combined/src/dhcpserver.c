// A tiny DHCP server, just enough for a laptop or phone to join the satellite's own network. AI-written.
// Answers DISCOVER with an OFFER and REQUEST with an ACK; leases are kept by MAC address for a day.
#include "dhcpserver.h"

#include <string.h>

#include "lwip/ip.h"
#include "lwip/pbuf.h"
#include "lwip/udp.h"
#include "pico/time.h"

#define SERVER_PORT 67
#define CLIENT_PORT 68
#define FIRST_HOST 16
#define LEASE_S (24 * 3600)

#define DISCOVER 1
#define OFFER 2
#define REQUEST 3
#define ACK 5
#define NAK 6

#define OPT_PAD 0
#define OPT_MASK 1
#define OPT_ROUTER 3
#define OPT_DNS 6
#define OPT_REQUESTED_IP 50
#define OPT_LEASE 51
#define OPT_MSG_TYPE 53
#define OPT_SERVER_ID 54
#define OPT_END 255

typedef struct {
    uint8_t op, htype, hlen, hops;
    uint8_t xid[4];
    uint8_t secs[2], flags[2];
    uint8_t ciaddr[4], yiaddr[4], siaddr[4], giaddr[4];
    uint8_t chaddr[16];
    uint8_t sname[64];
    uint8_t file[128];
    uint8_t options[312];
} msg_t;

static const uint8_t MAGIC[4] = {99, 130, 83, 99};

static const uint8_t *find_opt(const uint8_t *opt, const uint8_t *end, uint8_t code) {
    while (opt < end && *opt != OPT_END) {
        if (*opt == OPT_PAD) {
            opt++;
            continue;
        }
        if (opt + 1 >= end) break;
        if (*opt == code) return opt;
        opt += 2 + opt[1];
    }
    return NULL;
}

static uint8_t *put(uint8_t *o, uint8_t code, const void *v, uint8_t n) {
    *o++ = code;
    *o++ = n;
    memcpy(o, v, n);
    return o + n;
}

static int slot_for(dhcp_server_t *d, const uint8_t *mac) {
    uint32_t now = to_ms_since_boot(get_absolute_time());
    int free_slot = -1;
    for (int i = 0; i < DHCPS_LEASES; i++) {
        if (memcmp(d->mac[i], mac, 6) == 0) return i;
        if (free_slot < 0 && (d->expires[i] == 0 || (int32_t)(now - d->expires[i]) > 0)) free_slot = i;
    }
    return free_slot;
}

static void reply(dhcp_server_t *d, struct netif *nif, msg_t *m, uint8_t type, int slot) {
    uint8_t ip4[4], mask4[4], lease[4] = {LEASE_S >> 24, (LEASE_S >> 16) & 0xFF, (LEASE_S >> 8) & 0xFF, LEASE_S & 0xFF};
    memcpy(ip4, &d->ip.addr, 4);
    memcpy(mask4, &d->mask.addr, 4);
    m->op = 2; // reply
    memset(m->sname, 0, sizeof m->sname);
    memset(m->file, 0, sizeof m->file);
    memset(m->yiaddr, 0, 4);
    if (slot >= 0) {
        memcpy(m->yiaddr, ip4, 4);
        m->yiaddr[3] = (uint8_t)(FIRST_HOST + slot);
    }
    memcpy(m->siaddr, ip4, 4);
    uint8_t *o = m->options;
    memcpy(o, MAGIC, 4);
    o += 4;
    o = put(o, OPT_MSG_TYPE, &type, 1);
    o = put(o, OPT_SERVER_ID, ip4, 4);
    if (type != NAK) {
        o = put(o, OPT_MASK, mask4, 4);
        o = put(o, OPT_ROUTER, ip4, 4);
        o = put(o, OPT_DNS, ip4, 4);
        o = put(o, OPT_LEASE, lease, 4);
    }
    *o++ = OPT_END;

    int len = (int)(o - (uint8_t *)m);
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, (u16_t)len, PBUF_RAM);
    if (!p) return;
    memcpy(p->payload, m, (size_t)len);
    udp_sendto_if(d->pcb, p, IP_ADDR_BROADCAST, CLIENT_PORT, nif);
    pbuf_free(p);
}

static void on_packet(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *src, u16_t port) {
    (void)pcb, (void)src, (void)port;
    dhcp_server_t *d = arg;
    msg_t m;
    memset(&m, 0, sizeof m);
    size_t len = pbuf_copy_partial(p, &m, sizeof m, 0);
    struct netif *nif = ip_current_input_netif();
    pbuf_free(p);
    if (len < 240 || m.op != 1 || memcmp(m.options, MAGIC, 4) != 0) return;

    const uint8_t *opts = m.options + 4, *end = (const uint8_t *)&m + len;
    const uint8_t *t = find_opt(opts, end, OPT_MSG_TYPE);
    if (!t) return;
    int slot = slot_for(d, m.chaddr);
    if (t[2] == DISCOVER) {
        if (slot >= 0) reply(d, nif, &m, OFFER, slot);
    } else if (t[2] == REQUEST) {
        const uint8_t *want = find_opt(opts, end, OPT_REQUESTED_IP);
        uint8_t host = want ? want[5] : m.ciaddr[3];
        if (slot < 0 || host != FIRST_HOST + slot) {
            reply(d, nif, &m, NAK, -1);
            return;
        }
        memcpy(d->mac[slot], m.chaddr, 6);
        d->expires[slot] = to_ms_since_boot(get_absolute_time()) + LEASE_S * 1000u;
        reply(d, nif, &m, ACK, slot);
    }
}

void dhcp_server_init(dhcp_server_t *d, const ip4_addr_t *ip, const ip4_addr_t *mask) {
    memset(d, 0, sizeof *d);
    d->ip = *ip;
    d->mask = *mask;
    d->pcb = udp_new();
    if (!d->pcb) return;
    ip_set_option(d->pcb, SOF_BROADCAST);
    udp_bind(d->pcb, IP_ANY_TYPE, SERVER_PORT);
    udp_recv(d->pcb, on_packet, d);
}
