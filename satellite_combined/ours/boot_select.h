// boot_select.h - one firmware, two programs: the bench test menu and the full satellite.
// A key / command restarts the Pico into the other one (a clean restart, so they never
// share pins, the motor core or the radio). The full satellite is the default: it
// starts at power-up. `bench` there opens the test menu, which sticks across resets
// until `F` or a power cut.
#pragma once
#include <stdbool.h>

int bench_main(void);        // ours/bench.c
int satellite_main(void);    // src/main.c
void boot_into(bool satellite);  // restart the Pico into the full satellite (true) or the bench menu (false)
