// A tiny DHCP server for the satellite's own Wi-Fi network: hands out 192.168.4.16 to .23. AI-written.
#pragma once
#include <stdint.h>

#include "lwip/ip_addr.h"

#define DHCPS_LEASES 8

typedef struct {
    struct udp_pcb *pcb;
    ip4_addr_t ip, mask;
    uint8_t mac[DHCPS_LEASES][6];
    uint32_t expires[DHCPS_LEASES]; // ms since boot, 0 = free
} dhcp_server_t;

void dhcp_server_init(dhcp_server_t *d, const ip4_addr_t *ip, const ip4_addr_t *mask);
