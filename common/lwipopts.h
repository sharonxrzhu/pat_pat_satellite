// lwipopts.h - lwIP settings for both boards (based on the pico-examples defaults)
#ifndef _LWIPOPTS_H
#define _LWIPOPTS_H

#include "lwipopts_examples_common.h"

// UDP only: we don't need TCP keepalive spam or DNS, but leaving them on is harmless.
#undef  LWIP_DEBUG
#define LWIP_DEBUG 0
#undef  LWIP_STATS_DISPLAY
#define LWIP_STATS_DISPLAY 0

#endif
