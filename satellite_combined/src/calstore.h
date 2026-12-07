// The calibration record in flash: what `cal` (and `calbody`) measured, kept over power-off. AI-written, see README.md.
//
// One 4 KB sector at 0x3FC000, 16 KB from the end of the Pico 2 W's 4 MB flash. Clear of everything else there:
// the A/B firmware slots (partitions.json: 2 x 1900 KB from the start, ending near 0x3B8000), the Bluetooth pairing
// bank (the two sectors at 0x3FD000, pico_btstack's default on the RP2350) and the last sector (left alone on the
// RP2350). The space past the slots is "unpartitioned" in partitions.json, readable and writable by this firmware.
// `picotool erase -a` (flash_usb_first.sh) wipes it, so after that the satellite asks for `cal` again.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define CALSTORE_OFFSET (4u * 1024u * 1024u - 4u * 4096u)

enum {
    CAL_HAVE_GYRO_BIAS = 1u << 0,
    CAL_HAVE_GYRO_SIGN = 1u << 1,
    CAL_HAVE_GYRO_SCALE = 1u << 2,
    CAL_HAVE_WHEEL_SIGN = 1u << 3,
    CAL_HAVE_BODY = 1u << 4, // the bottom compass's fit (the nine BODYCAL numbers)
    CAL_HAVE_WING_GAIN = 1u << 5, // the eight wing light sensors' equalising gains
};

typedef struct {
    uint32_t magic, version, have; // `have`: which of the values below were measured (CAL_HAVE_*)
    float gyro_bias;               // rad/s, raw (before sign and scale)
    float gyro_sign, gyro_scale, wheel_sign;
    float body[9];
    float wing_gain[2][4];         // [wing][UI, DI, UO, DO], as winglight.h
    uint32_t crc;                  // over everything before it
} calrec_t;

bool calstore_load(calrec_t *r);       // false: nothing saved, or damaged
bool calstore_save(calrec_t *r);       // fills magic, version, crc; parks core 1 for ~50 ms: motor stopped first
bool calstore_erase(void);
