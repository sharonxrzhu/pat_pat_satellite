// protocol.c - encoder/decoder for the Pat Pat wire format (see protocol.h)
#include "protocol.h"

static void put16(uint8_t *b, uint16_t v) { b[0] = v >> 8; b[1] = v & 0xFF; }
static void put32(uint8_t *b, uint32_t v) {
    b[0] = v >> 24; b[1] = (v >> 16) & 0xFF; b[2] = (v >> 8) & 0xFF; b[3] = v & 0xFF;
}
static uint16_t get16(const uint8_t *b) { return (uint16_t)((b[0] << 8) | b[1]); }
static uint32_t get32(const uint8_t *b) {
    return ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3];
}

// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no xorout.
// Check value: pp_crc16("123456789") == 0x29B1
uint16_t pp_crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

void pp_encode_cmd(const pp_cmd_msg_t *m, uint8_t out[PP_CMD_LEN]) {
    out[0] = 0x50; out[1] = 0x50;
    out[2] = PP_VERSION;
    out[3] = m->cmd;
    put32(out + 4, m->session);
    put32(out + 8, m->seq);
    put16(out + 12, (uint16_t)m->value);
    put16(out + 14, pp_crc16(out, 14));
}

pp_result_t pp_decode_cmd(const uint8_t *b, size_t len, pp_cmd_msg_t *m) {
    if (len != PP_CMD_LEN)                     return RES_BAD_LEN;
    if (b[0] != 0x50 || b[1] != 0x50)         return RES_BAD_MAGIC;
    if (b[2] != PP_VERSION)                    return RES_BAD_VERSION;
    if (get16(b + 14) != pp_crc16(b, 14))      return RES_BAD_CRC;
    if (b[3] >= CMD__COUNT)                    return RES_BAD_CMD;
    m->cmd     = b[3];
    m->session = get32(b + 4);
    m->seq     = get32(b + 8);
    m->value   = (int16_t)get16(b + 12);
    if (m->session == 0)                       return RES_BAD_VALUE;
    if (m->cmd == CMD_SET_RATE &&
        (m->value > PP_MAX_RATE_CDPS || m->value < -PP_MAX_RATE_CDPS))
                                               return RES_BAD_VALUE;
    return RES_OK;
}

void pp_encode_tlm(const pp_tlm_msg_t *m, uint8_t out[PP_TLM_LEN]) {
    out[0] = 0x50; out[1] = 0x54;
    out[2] = PP_VERSION;
    out[3] = m->mode;
    put32(out + 4, m->session);
    put32(out + 8, m->ack_seq);
    put16(out + 12, (uint16_t)m->rate);
    out[14] = m->flags;
    out[15] = m->result;
    put16(out + 16, pp_crc16(out, 16));
}

pp_result_t pp_decode_tlm(const uint8_t *b, size_t len, pp_tlm_msg_t *m) {
    if (len != PP_TLM_LEN)                     return RES_BAD_LEN;
    if (b[0] != 0x50 || b[1] != 0x54)         return RES_BAD_MAGIC;
    if (b[2] != PP_VERSION)                    return RES_BAD_VERSION;
    if (get16(b + 16) != pp_crc16(b, 16))      return RES_BAD_CRC;
    m->mode    = b[3];
    m->session = get32(b + 4);
    m->ack_seq = get32(b + 8);
    m->rate    = (int16_t)get16(b + 12);
    m->flags   = b[14];
    m->result  = b[15];
    return RES_OK;
}

const char *pp_cmd_name(uint8_t c) {
    static const char *n[] = {"STOP", "LEFT", "RIGHT", "AUTO", "DANCE", "SET_RATE", "HEARTBEAT"};
    return c < CMD__COUNT ? n[c] : "?";
}
const char *pp_mode_name(uint8_t m) {
    static const char *n[] = {"IDLE", "MANUAL", "AUTO", "DANCE", "NUDGE", "SAFE"};
    return m <= MODE_SAFE ? n[m] : "?";
}
const char *pp_result_name(uint8_t r) {
    static const char *n[] = {"OK", "BAD_LEN", "BAD_MAGIC", "BAD_VERSION", "BAD_CRC",
                              "BAD_CMD", "BAD_VALUE", "STALE_SEQ", "NOT_OWNER", "SAFE_MODE"};
    return r <= RES_SAFE_MODE ? n[r] : "?";
}
