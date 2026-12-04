/**
 * protocol.c - 协议实现（纯 C, 不依赖任何 HAL）
 */
#include "protocol.h"

#include <string.h>

/* 解析状态机 */
enum {
    RX_SOF0 = 0,
    RX_SOF1,
    RX_CMD,
    RX_LEN,
    RX_DATA,
    RX_CRC
};

uint8_t proto_crc8(const uint8_t *buf, uint32_t len)
{
    uint8_t crc = 0x00u;
    uint32_t i;
    uint8_t  bit;

    for (i = 0; i < len; i++) {
        crc ^= buf[i];
        for (bit = 0; bit < 8u; bit++) {
            if (crc & 0x80u) {
                crc = (uint8_t)((crc << 1) ^ 0x07u);
            } else {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

uint16_t proto_encode(uint8_t cmd, const uint8_t *data, uint8_t len,
                      uint8_t *out, uint16_t cap)
{
    uint16_t i;

    if (out == 0) {
        return 0u;
    }
    if (len > PROTO_MAX_DATA) {
        return 0u;
    }
    if (cap < (uint16_t)(5u + len)) {
        return 0u;
    }

    out[0] = PROTO_SOF0;
    out[1] = PROTO_SOF1;
    out[2] = cmd;
    out[3] = len;

    for (i = 0u; i < len; i++) {
        out[4u + i] = (data != 0) ? data[i] : 0u;
    }

    /* CRC 覆盖 CMD, LEN, DATA */
    out[4u + len] = proto_crc8(&out[2], (uint32_t)(2u + len));

    return (uint16_t)(5u + len);
}

void proto_parser_init(proto_parser_t *p)
{
    if (p == 0) {
        return;
    }
    p->state = RX_SOF0;
    p->cmd   = 0u;
    p->len   = 0u;
    p->idx   = 0u;
}

static void parser_reset(proto_parser_t *p)
{
    p->state = RX_SOF0;
    p->cmd   = 0u;
    p->len   = 0u;
    p->idx   = 0u;
}

int proto_parser_feed(proto_parser_t *p, uint8_t b, proto_frame_t *f)
{
    if (p == 0 || f == 0) {
        return 0;
    }

    switch (p->state) {
    case RX_SOF0:
        if (b == PROTO_SOF0) {
            p->state = RX_SOF1;
        }
        break;

    case RX_SOF1:
        if (b == PROTO_SOF1) {
            p->state = RX_CMD;
        } else if (b == PROTO_SOF0) {
            /* 连两个 AA, 继续等 55 */
            p->state = RX_SOF1;
        } else {
            p->state = RX_SOF0;
        }
        break;

    case RX_CMD:
        p->cmd   = b;
        p->state = RX_LEN;
        break;

    case RX_LEN:
        if (b > PROTO_MAX_DATA) {
            /* 超长帧, 丢弃; 若这一字节正好是 AA 则保留作为新帧起点 */
            parser_reset(p);
            if (b == PROTO_SOF0) {
                p->state = RX_SOF1;
            }
        } else {
            p->len   = b;
            p->idx   = 0u;
            p->state = (b == 0u) ? RX_CRC : RX_DATA;
        }
        break;

    case RX_DATA:
        p->data[p->idx++] = b;
        if (p->idx >= p->len) {
            p->state = RX_CRC;
        }
        break;

    case RX_CRC:
    {
        uint8_t buf[2u + PROTO_MAX_DATA];
        uint8_t crc;

        buf[0] = p->cmd;
        buf[1] = p->len;
        if (p->len > 0u) {
            memcpy(&buf[2], p->data, p->len);
        }
        crc = proto_crc8(buf, (uint32_t)(2u + p->len));

        if (crc == b) {
            f->cmd = p->cmd;
            f->len = p->len;
            if (p->len > 0u) {
                memcpy(f->data, p->data, p->len);
            }
            parser_reset(p);
            return 1;
        }

        /* CRC 错, 整帧丢弃 */
        parser_reset(p);
        if (b == PROTO_SOF0) {
            p->state = RX_SOF1;
        }
        break;
    }

    default:
        parser_reset(p);
        break;
    }

    return 0;
}

void status_serialize(const status_t *s, uint8_t out[STATUS_PAYLOAD_LEN])
{
    uint16_t i;

    if (s == 0 || out == 0) {
        return;
    }

    for (i = 0u; i < STATUS_PAYLOAD_LEN; i++) {
        out[i] = 0u;
    }

    out[0]  = s->mode;
    out[1]  = s->flags;
    proto_put_u16(&out[2], s->dist_mm);
    out[4]  = s->ir_bits;
    proto_put_u16(&out[5], s->light_adc);
    proto_put_u16(&out[7], s->temp_adc);
    proto_put_u16(&out[9], s->batt_mv);
    proto_put_s16(&out[11], s->v_left);
    proto_put_s16(&out[13], s->v_right);
    out[15] = s->seq;
    /* out[16..17] 预留, 保持 0 */
}

int16_t proto_get_s16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

uint16_t proto_get_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

void proto_put_s16(uint8_t *p, int16_t v)
{
    uint16_t u = (uint16_t)v;
    p[0] = (uint8_t)(u & 0xFFu);
    p[1] = (uint8_t)((u >> 8) & 0xFFu);
}

void proto_put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

void proto_put_f32(uint8_t *p, float v)
{
    union {
        float    f;
        uint32_t u;
    } cvt;
    cvt.f = v;
    p[0] = (uint8_t)(cvt.u & 0xFFu);
    p[1] = (uint8_t)((cvt.u >> 8) & 0xFFu);
    p[2] = (uint8_t)((cvt.u >> 16) & 0xFFu);
    p[3] = (uint8_t)((cvt.u >> 24) & 0xFFu);
}

float proto_get_f32(const uint8_t *p)
{
    union {
        float    f;
        uint32_t u;
    } cvt;
    cvt.u = ((uint32_t)p[0])
          | ((uint32_t)p[1] << 8)
          | ((uint32_t)p[2] << 16)
          | ((uint32_t)p[3] << 24);
    return cvt.f;
}
