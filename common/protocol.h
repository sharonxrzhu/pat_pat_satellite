// protocol.h - Pat Pat Satellite remote <-> satellite wire format.
// Shared by remote/, satellite/ and tools/ so both ends always agree.
//
// All multi-byte fields are BIG-ENDIAN and packed byte-by-byte
// (never memcpy a C struct onto the wire: padding/endianness are not portable).
//
// COMMAND packet (remote -> satellite, UDP port 5000), 16 bytes:
//   off len field
//    0   2  magic     0x50 0x50 ("PP")
//    2   1  version   PP_VERSION
//    3   1  command   pp_cmd_t
//    4   4  session   random per remote boot; identifies the controller
//    8   4  sequence  +1 for every packet sent in this session
//   12   2  value     int16, SET_RATE: centi-deg/s (+ = clockwise)
//   14   2  crc16     CRC-16/CCITT-FALSE over bytes 0..13
//
// TELEMETRY / ACK packet (satellite -> remote, UDP port 5001), 18 bytes:
//    0   2  magic     0x50 0x54 ("PT")
//    2   1  version
//    3   1  mode      pp_mode_t currently running on the satellite
//    4   4  session   session that owns the satellite (0 = nobody)
//    8   4  ack_seq   sequence number of the command this answers
//   12   2  rate      int16 rate currently requested of the motor (centi-deg/s)
//   14   1  flags     PP_FLAG_*
//   15   1  result    pp_result_t for the command in ack_seq
//   16   2  crc16     over bytes 0..15
//
// "ACK" means the satellite received and accepted the command. It does NOT
// mean the motor physically moved.
#ifndef PATPAT_PROTOCOL_H
#define PATPAT_PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define PP_VERSION        1
#define PP_CMD_LEN        16
#define PP_TLM_LEN        18
#define PP_MAX_RATE_CDPS  3000   // 30.00 deg/s; raise only after Nina approves

typedef enum {
    CMD_STOP      = 0,  // cancel any motion (manual, dance, tracking)
    CMD_LEFT      = 1,  // bounded counter-clockwise nudge (gestures)
    CMD_RIGHT     = 2,  // bounded clockwise nudge (gestures)
    CMD_AUTO      = 3,  // switch to light tracking
    CMD_DANCE     = 4,  // one-shot dance routine
    CMD_SET_RATE  = 5,  // continuous manual rate, value = centi-deg/s
    CMD_HEARTBEAT = 6,  // link liveness only, never authorizes motion
    CMD__COUNT
} pp_cmd_t;

typedef enum {
    MODE_IDLE   = 0,
    MODE_MANUAL = 1,
    MODE_AUTO   = 2,
    MODE_DANCE  = 3,
    MODE_NUDGE  = 4,    // short bounded LEFT/RIGHT turn
    MODE_SAFE   = 5,    // fault: motion inhibited
} pp_mode_t;

typedef enum {
    RES_OK          = 0,
    RES_BAD_LEN     = 1,
    RES_BAD_MAGIC   = 2,
    RES_BAD_VERSION = 3,
    RES_BAD_CRC     = 4,
    RES_BAD_CMD     = 5,
    RES_BAD_VALUE   = 6,
    RES_STALE_SEQ   = 7,  // duplicate or older than last accepted
    RES_NOT_OWNER   = 8,  // another remote owns the satellite
    RES_SAFE_MODE   = 9,
} pp_result_t;

#define PP_FLAG_LINK_OK  0x01  // satellite currently hears its owner
#define PP_FLAG_FAULT    0x02  // hardware fault reported by motor code
#define PP_FLAG_PATTED   0x04  // satellite was touched in the last 0.6 s (face.c)

typedef struct {
    uint8_t  cmd;
    uint32_t session;
    uint32_t seq;
    int16_t  value;
} pp_cmd_msg_t;

typedef struct {
    uint8_t  mode;
    uint32_t session;
    uint32_t ack_seq;
    int16_t  rate;
    uint8_t  flags;
    uint8_t  result;
} pp_tlm_msg_t;

uint16_t    pp_crc16(const uint8_t *data, size_t len);
void        pp_encode_cmd(const pp_cmd_msg_t *m, uint8_t out[PP_CMD_LEN]);
pp_result_t pp_decode_cmd(const uint8_t *buf, size_t len, pp_cmd_msg_t *m);
void        pp_encode_tlm(const pp_tlm_msg_t *m, uint8_t out[PP_TLM_LEN]);
pp_result_t pp_decode_tlm(const uint8_t *buf, size_t len, pp_tlm_msg_t *m);

const char *pp_cmd_name(uint8_t cmd);
const char *pp_mode_name(uint8_t mode);
const char *pp_result_name(uint8_t res);

// true if sequence a is newer than b (handles 32-bit wraparound)
static inline bool pp_seq_newer(uint32_t a, uint32_t b) { return (int32_t)(a - b) > 0; }

#endif
