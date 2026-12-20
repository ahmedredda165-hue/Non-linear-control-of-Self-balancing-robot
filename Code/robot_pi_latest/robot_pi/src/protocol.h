/*
 * protocol.h - Pi <-> Uno serial protocol (Team 11 self-balancing robot)
 *
 * This file is shared by the Raspberry Pi (C) and the Arduino Uno (C++).
 * The Uno sketch folder has an identical copy: keep both the same.
 *
 * Frame layout (all multi-byte fields little-endian; both AVR and ARM are little-endian):
 *
 *   [0xAA] [0x55] [type] [len] [payload: len bytes] [crc8]
 *
 *   crc8 = CRC-8 (poly 0x07, init 0x00) over type, len and payload.
 *
 * Message flow, every Ts = 5 ms (the Uno is the only clock):
 *   Uno -> Pi : MSG_STATE  (sensor data for sample k)
 *   Pi  -> Uno: MSG_CMD    (duty computed from sample k, echoes seq k)
 *   The Uno applies that duty at sample k+1 (one-sample delay by design).
 */
#ifndef ROBOT_PROTOCOL_H
#define ROBOT_PROTOCOL_H

#include <stdint.h>
#include <string.h>

#define PROTO_SYNC1 0xAA
#define PROTO_SYNC2 0x55
#define PROTO_MAX_PAYLOAD 32
#define PROTO_OVERHEAD 5 /* sync1, sync2, type, len, crc */

#define MSG_STATE 0x01 /* Uno -> Pi */
#define MSG_CMD 0x02   /* Pi  -> Uno */

/* StatePacket.flags */
#define FLAG_ARMED 0x01      /* motors enabled on the Uno            */
#define FLAG_FAULT_TILT 0x02 /* |theta| exceeded the cut-off angle   */
#define FLAG_FAULT_COMM 0x04 /* too many missed replies from the Pi  */
#define FLAG_IMU_OK 0x08     /* last IMU read succeeded              */
#define FLAG_BUTTON 0x10     /* local stop button is pressed         */
#define FLAG_FAULT_IMU 0x20  /* IMU failed several reads in a row    */

/* CmdPacket.cmd */
#define CMD_NONE 0
#define CMD_ARM 1    /* Uno arms only if |theta| < arm window and no IMU fault */
#define CMD_DISARM 2 /* also clears latched faults */

#if defined(__GNUC__)
#define PROTO_PACKED __attribute__((packed))
#else
#define PROTO_PACKED
#endif

/* Uno -> Pi, 22 bytes */
typedef struct PROTO_PACKED {
    uint16_t seq;       /* sample counter                                    */
    uint32_t t_us;      /* Uno micros() at the sample                        */
    float theta;        /* body tilt [rad], complementary filter, + toward +x */
    float theta_dot;    /* body rate [rad/s], bias-corrected gyro            */
    uint16_t vbat_mv;   /* battery voltage [mV], 0 = not measured            */
    uint16_t rtt_us;    /* last measured round trip Uno->Pi->Uno [us]        */
    uint16_t loop_us;   /* Uno time spent in the previous control tick [us]  */
    uint8_t flags;      /* FLAG_*                                            */
    uint8_t missed;     /* consecutive ticks without a fresh reply           */
} StatePacket;

/* Pi -> Uno, 5 bytes */
typedef struct PROTO_PACKED {
    uint16_t seq; /* seq of the StatePacket this reply answers        */
    int16_t duty; /* -1000..+1000 = -100%..+100%, same for both motors */
    uint8_t cmd;  /* CMD_*                                            */
} CmdPacket;

static inline uint8_t proto_crc8_update(uint8_t crc, uint8_t byte)
{
    uint8_t i;
    crc ^= byte;
    for (i = 0; i < 8; i++)
        crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    return crc;
}

/* Builds a frame into out (needs len + PROTO_OVERHEAD bytes). Returns the frame length. */
static inline uint8_t proto_encode(uint8_t type, const void *payload, uint8_t len, uint8_t *out)
{
    const uint8_t *p = (const uint8_t *)payload;
    uint8_t crc, i;
    out[0] = PROTO_SYNC1;
    out[1] = PROTO_SYNC2;
    out[2] = type;
    out[3] = len;
    crc = proto_crc8_update(0, type);
    crc = proto_crc8_update(crc, len);
    for (i = 0; i < len; i++) {
        out[4 + i] = p[i];
        crc = proto_crc8_update(crc, p[i]);
    }
    out[4 + len] = crc;
    return (uint8_t)(len + PROTO_OVERHEAD);
}

typedef struct {
    uint8_t state;
    uint8_t type;
    uint8_t len;
    uint8_t idx;
    uint8_t crc;
    uint16_t crc_errors;
    uint8_t buf[PROTO_MAX_PAYLOAD];
} ProtoParser;

static inline void proto_parser_init(ProtoParser *p) { memset(p, 0, sizeof(*p)); }

/* Feed one received byte. Returns 1 when a complete, CRC-valid frame is in
 * p->buf (message type p->type, payload length p->len), otherwise 0. */
static inline int proto_parse_byte(ProtoParser *p, uint8_t b)
{
    switch (p->state) {
    case 0: /* wait for sync 1 */
        if (b == PROTO_SYNC1) p->state = 1;
        break;
    case 1: /* wait for sync 2 */
        if (b == PROTO_SYNC2) p->state = 2;
        else if (b != PROTO_SYNC1) p->state = 0;
        break;
    case 2: /* type */
        p->type = b;
        p->crc = proto_crc8_update(0, b);
        p->state = 3;
        break;
    case 3: /* length */
        if (b > PROTO_MAX_PAYLOAD) { p->state = 0; break; }
        p->len = b;
        p->idx = 0;
        p->crc = proto_crc8_update(p->crc, b);
        p->state = (b == 0) ? 5 : 4;
        break;
    case 4: /* payload */
        p->buf[p->idx++] = b;
        p->crc = proto_crc8_update(p->crc, b);
        if (p->idx >= p->len) p->state = 5;
        break;
    case 5: /* crc */
        p->state = 0;
        if (b == p->crc) return 1;
        p->crc_errors++;
        break;
    default:
        p->state = 0;
        break;
    }
    return 0;
}

#endif /* ROBOT_PROTOCOL_H */
