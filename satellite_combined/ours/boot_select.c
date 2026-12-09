// boot_select.c - picks the bench menu or the full satellite at start-up (see boot_select.h).
#include "boot_select.h"

#include "pico/stdlib.h"
#include "hardware/watchdog.h"
#include "hardware/structs/watchdog.h"

// Watchdog scratch registers survive a reset but not a power cut. The SDK uses 4-7.
#define BOOT_REG 0
#define BOOT_BENCH 0xBE7C4001u

void boot_into(bool satellite) {
    watchdog_hw->scratch[BOOT_REG] = satellite ? 0u : BOOT_BENCH;
    sleep_ms(50); // let the last serial line out
    watchdog_reboot(0, 0, 10);
    for (;;) tight_loop_contents();
}

int main(void) {
    if (watchdog_hw->scratch[BOOT_REG] == BOOT_BENCH) return bench_main();
    return satellite_main(); // the default: power-up, flashing, any normal reset
}
