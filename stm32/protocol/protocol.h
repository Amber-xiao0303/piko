/**
 * protocol.h - 小跑 STM32 <-> ESP32 通信协议
 *
 * 帧格式:
 *   AA 55 | CMD | LEN | DATA[LEN] | CRC8(CMD, LEN, DATA...)
 *
 * CRC8: 多项式 0x07, 初值 0x00, 不反转, 不异或
 * 超长帧 (LEN > PROTO_MAX_DATA) 直接丢弃
 *
 * 这个文件 STM32 和 ESP32 两边共用，改动必须同步。
 */
#ifndef XIAOPAO_PROTOCOL_H
#define XIAOPAO_PROTOCOL_H

#include <stdint.h>

#define PROTO_SOF0            0xAAu
#define PROTO_SOF1            0x55u
#define PROTO_MAX_DATA        32u
#define PROTO_MAX_FRAME       (5u + PROTO_MAX_DATA)

/* ================= 命令字: ESP32 -> STM32 ================= */
#define CMD_MOVE              0x01u   /* 4 B : int16 v(mm/s), int16 w(0.1 deg/s) */
#define CMD_HEAD              0x02u   /* 2 B : uint16 角度 (0.1 deg), 300..1500 */
#define CMD_MODE              0x04u   /* 1 B : 模式编号                       */
#define CMD_PID               0x05u   /* 13 B: u8 sel, float kp, ki, kd       */
#define CMD_HEARTBEAT         0x10u   /* 0 B : 心跳                           */

/* ================= 上报帧: STM32 -> ESP32 ================= */
#define CMD_STATUS            0x81u   /* 18 B */
#define CMD_EVENT             0x82u   /* 2 B : u8 event, u8 arg */

#define STATUS_PAYLOAD_LEN    18u

/* ================= 运动模式 ================= */
#define MODE_IDLE             0u   /* 待机   */
#define MODE_REMOTE           1u   /* 遥控   */
#define MODE_FOLLOW           2u   /* 跟随   */
#define MODE_TRACK            3u   /* 循迹   */
#define MODE_PATROL           4u   /* 巡逻   */

/* ================= STATUS.flags 位定义 ================= */
#define FLAG_FALL             0x01u   /* bit0 跌落     */
#define FLAG_OBSTACLE         0x02u   /* bit1 障碍     */
#define FLAG_ESTOP            0x04u   /* bit2 急停     */
#define FLAG_LOW_BATT         0x08u   /* bit3 低压     */
#define FLAG_LOST_LINE        0x10u   /* bit4 丢线     */
#define FLAG_HEAD_FRONT       0x20u   /* bit5 头朝前   */
#define FLAG_PICKED_UP        0x40u   /* bit6 被拿起   */
#define FLAG_LOST_TARGET      0x80u   /* bit7 跟随丢目标 */

/* ================= EVENT 事件号 ================= */
#define EVENT_ESTOP           0x01u
#define EVENT_FALL            0x02u
#define EVENT_PICKED_UP       0x03u
#define EVENT_LINK_TIMEOUT    0x04u
#define EVENT_LOW_BATT        0x05u

/* CMD_PID 的 sel 字段 */
#define PID_SEL_BOTH          0u
#define PID_SEL_LEFT          1u
#define PID_SEL_RIGHT         2u

/* ================= 数据结构 ================= */

/* STATUS 上报内容（序列化后才发出去，结构体本身不做 packed） */
typedef struct {
    uint8_t  mode;
    uint8_t  flags;
    uint16_t dist_mm;
    uint8_t  ir_bits;
    uint16_t light_adc;
    uint16_t temp_adc;
    uint16_t batt_mv;
    int16_t  v_left;
    int16_t  v_right;
    uint8_t  seq;
} status_t;

/* 接收解析器（逐字节喂） */
typedef struct {
    uint8_t state;
    uint8_t cmd;
    uint8_t len;
    uint8_t idx;
    uint8_t data[PROTO_MAX_DATA];
} proto_parser_t;

/* 一帧解析结果 */
typedef struct {
    uint8_t cmd;
    uint8_t len;
    uint8_t data[PROTO_MAX_DATA];
} proto_frame_t;

/* ================= 接口 ================= */

uint8_t  proto_crc8(const uint8_t *buf, uint32_t len);

/* 组帧, 返回写入 out 的字节数, 0 表示参数错误或缓冲不足 */
uint16_t proto_encode(uint8_t cmd, const uint8_t *data, uint8_t len,
                      uint8_t *out, uint16_t cap);

void     proto_parser_init(proto_parser_t *p);

/* 喂一个字节; 返回 1 表示解析出一帧完整合法帧(写入 *f), 0 表示还没完 */
int      proto_parser_feed(proto_parser_t *p, uint8_t b, proto_frame_t *f);

/* STATUS 序列化成 18 字节小端 */
void     status_serialize(const status_t *s, uint8_t out[STATUS_PAYLOAD_LEN]);

/* 小端读写小工具 */
int16_t  proto_get_s16(const uint8_t *p);
uint16_t proto_get_u16(const uint8_t *p);
void     proto_put_s16(uint8_t *p, int16_t v);
void     proto_put_u16(uint8_t *p, uint16_t v);
void     proto_put_f32(uint8_t *p, float v);
float    proto_get_f32(const uint8_t *p);

#endif /* XIAOPAO_PROTOCOL_H */
