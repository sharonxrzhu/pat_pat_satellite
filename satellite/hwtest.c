// hwtest.c - bench test for the motion hardware. No Wi-Fi, no face: just the
// motor, MPU6050 and light sensors, driven from the USB serial monitor.
//
// Build target: satellite_hwtest. Flash it, open the serial monitor, type keys:
//
//   direct motor (no feedback)        closed loop (the real motion.c)
//   w / s : duty +50 / -50 permille   1 / 2 : turn +15 / -15 deg/s
//   space : brake    c : coast        3     : dance-ish: +-25 deg/s every 1 s
//   k     : sweep duty, print table   a     : AUTO (sun tracking)
//   l     : light sensor check        0     : IDLE (brake)
//
// A line every 200 ms:  duty, gz (deg/s, + = clockwise), yaw, |a|, lux (BH1750),
// AUTO state and best lux found, energy.
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "pico/stdlib.h"
#include "motion.h"
#include "motion_config.h"
#include "motor.h"
#include "imu.h"
#include "light.h"

typedef enum { DIRECT, LOOP } drive_t;

static void print_line(const char *tag, int direct_duty, drive_t drive) {
    motion_status_t s;
    motion_get_status(&s);
    printf("%-6s duty=%5d gz=%7.2f yaw=%7.1f |a|=%.2f  light=%d lux=%7.1f"
           "  sun=%-7s peak=%6.0f E=%3.0f imu=%d%s%s\n",
           tag, drive == DIRECT ? direct_duty : s.duty,
           drive == DIRECT ? imu_rate_cw() : s.rate_dps, s.yaw_deg, imu_accel_g(),
           light_ok(), light_lux(), motion_sun_name(s.sun), s.peak_lux, s.energy, imu_ok(),
           s.fault ? " FAULT: " : "", s.fault ? s.fault_why : "");
}

// Hold each duty for 1.5 s and report the average speed: gives MIN_DUTY and KFF.
static void duty_sweep(void) {
    printf("\n--- duty sweep (keep hands clear). duty -> mean deg/s ---\n");
    for (int sign = 1; sign >= -1; sign -= 2) {
        for (int d = 50; d <= DUTY_MAX; d += 50) {
            motor_set((int16_t)(sign * d));
            float sum = 0; int n = 0;
            for (int i = 0; i < 150; i++) {
                imu_update(false, time_us_64());
                if (i >= 50) { sum += imu_rate_cw(); n++; }   // skip the first 0.5 s
                sleep_ms(10);
            }
            printf("  duty %+5d  ->  %+7.2f deg/s\n", sign * d, sum / n);
        }
        motor_brake();
        sleep_ms(800);
    }
    printf("MIN_DUTY = first duty that moves steadily. KFF = (duty difference) / (deg/s difference)\n"
           "between two rows in the useful range (5..30 deg/s). Put both in motion_config.h.\n\n");
}

int main(void) {
    stdio_init_all();
    sleep_ms(2000);
    printf("\n=== Pat Pat motion hardware test ===\n");
    motion_init();
    printf("Keep it still for 2 s while the gyro learns its bias...\n");

    drive_t drive = LOOP;
    pp_mode_t mode = MODE_IDLE;
    int16_t rate = 0;
    int duty = 0;
    uint32_t next_print = 0, dance_flip = 0;
    bool dance = false;

    while (true) {
        int c = getchar_timeout_us(0);
        if (c != PICO_ERROR_TIMEOUT) {
            switch (c) {
            case 'w': drive = DIRECT; duty += 50; if (duty > DUTY_MAX) duty = DUTY_MAX; break;
            case 's': drive = DIRECT; duty -= 50; if (duty < -DUTY_MAX) duty = -DUTY_MAX; break;
            case ' ': drive = DIRECT; duty = 0; motor_brake(); break;
            case 'c': drive = DIRECT; duty = 0; motor_coast(); printf("coasting\n"); break;
            case 'k': duty_sweep(); drive = DIRECT; duty = 0; break;
            case '1': drive = LOOP; mode = MODE_MANUAL; rate = 1500;  dance = false; break;
            case '2': drive = LOOP; mode = MODE_MANUAL; rate = -1500; dance = false; break;
            case '3': drive = LOOP; mode = MODE_DANCE;  rate = 2500;  dance = true;  break;
            case 'a': drive = LOOP; mode = MODE_AUTO;   rate = 0;     dance = false; break;
            case '0': drive = LOOP; mode = MODE_IDLE;   rate = 0;     dance = false; break;
            case 'l':
                printf("light: BH1750 %s, %.1f lux. Cover it: should drop to ~0-5 lux.\n"
                       "Room light: ~50-500. Phone torch held close: thousands.\n"
                       "If 'light=0': check VCC 3V3, GND, SDA->GP2, SCL->GP3, ADDR unconnected.\n",
                       light_ok() ? "found" : "NOT FOUND", light_lux());
                break;
            default: break;
            }
            printf("> %s  mode=%s rate=%d duty=%d\n", drive == DIRECT ? "DIRECT" : "LOOP",
                   pp_mode_name(mode), rate, duty);
        }

        uint32_t now = to_ms_since_boot(get_absolute_time());
        if (dance && now >= dance_flip) { rate = -rate; dance_flip = now + 1000; }

        if (drive == DIRECT) {
            // Sensors still update; the controller is bypassed.
            imu_update(duty == 0, time_us_64());
            light_update(time_us_64());
            if (duty) motor_set((int16_t)duty);
        } else {
            motion_update(mode, rate);
        }

        if (now >= next_print) {
            print_line(drive == DIRECT ? "DIRECT" : pp_mode_name(mode), duty, drive);
            next_print = now + 200;
        }
        sleep_ms(10);
    }
}
