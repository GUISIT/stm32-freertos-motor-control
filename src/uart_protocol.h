#ifndef MOTORCONTROLLAB_UART_PROTOCOL_H
#define MOTORCONTROLLAB_UART_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>


#define UART_PROTOCOL_SOF_0 0xAAu
#define UART_PROTOCOL_SOF_1 0x55u
#define UART_PROTOCOL_VERSION 0x01u
#define UART_PROTOCOL_MAX_PAYLOAD 32u
#define UART_PROTOCOL_OVERHEAD 8u
#define UART_PROTOCOL_MAX_FRAME (UART_PROTOCOL_OVERHEAD + UART_PROTOCOL_MAX_PAYLOAD)

/* UART/CAN 后续共用命令含义；这里暂不执行命令或刷新通信计时。 */
typedef enum {
    UART_COMMAND_START = 0x01,
    UART_COMMAND_STOP = 0x02,
    UART_COMMAND_SET_POSITION = 0x03,
    UART_COMMAND_CLEAR_FAULT = 0x04,
    UART_COMMAND_HEARTBEAT = 0x05,
    UART_COMMAND_GET_STATUS = 0x06
} UartCommandId;

/* 解码后的普通 C 对象；它的内存布局不是线上的字节布局。 */
typedef struct {
    uint8_t sequence;
    uint8_t command;
    uint8_t payload_length;
    uint8_t payload[UART_PROTOCOL_MAX_PAYLOAD];
} UartFrame;

/* 已提供的校验辅助：多项式 0x1021，初值 0xFFFF，先处理最高位，
 * 不反射、不做最终异或。成功写 out_crc；参数非法时 false 且不写输出。
 * length=0 时允许 data=NULL，结果为 0xFFFF。
 */
bool uart_protocol_crc16(const uint8_t *data, size_t length, uint16_t *out_crc);

/* 完整帧解码：输入必须恰好是一整帧，长度为 payload_length+8。
 * AA 55 | VERSION | PAYLOAD_LENGTH | SEQUENCE | COMMAND | PAYLOAD | CRC_LO CRC_HI
 * CRC 覆盖 VERSION 到 PAYLOAD 末尾，不含 AA 55 或 CRC 自身。
 * 校验成功才保存完整 frame；失败 false，保持旧 frame 和输入数据。
 * 只检查帧结构，不判断命令是否合法，也不调用 motion_app。
 */
bool uart_protocol_decode_frame(const uint8_t *data, size_t length, UartFrame *frame);

/* 每个字节流单独持有缓存；used 是已经保存的候选帧字节数。 */
typedef struct {
    uint8_t data[UART_PROTOCOL_MAX_FRAME];
    size_t used;
} UartStreamParser;

/* 已提供的机械复位：丢弃未完成候选，不需要清空整个数组；NULL 安全。 */
void uart_protocol_stream_reset(UartStreamParser *parser);

/* 逐字节分帧；parser 须先 reset，只由同一执行路径顺序调用。
 * 每次输入一个字节；恰好收齐且完整帧校验通过时返回 true 并写 frame。
 * 未收齐或坏候选返回 false、保留旧 frame；NULL 参数不消费字节。
 * 成功或候选错误后 used 归零；找帧头时 AA AA 55 须保留后一个 AA。
 * 本节不计时；错误候选内已吞入的其他帧不回扫，后续再增强恢复。
 */
bool uart_protocol_stream_feed(UartStreamParser *parser, uint8_t byte, UartFrame *frame);


/* 只检查命令编号受支持且载荷长度符合命令表，NULL 返回 false。
 * 输入只读；不读取/转换位置值、不执行命令、不刷新通信时间。
 * true 尚不代表参数范围合法或命令已执行。
 */
bool uart_protocol_command_length_valid(const UartFrame *frame);


/* SET_POSITION 专用：4 字节小端二进制补码，单位 mrad，成功转换为 rad。
 * max_abs_position_mrad 必须为正，允许区间为 [-上限,+上限]（含端点）。
 * 先在整数域判断范围，再转换 float；输出存在 float 舍入误差。
 * NULL、命令/长度错误、非法上限或超限返回 false，保留旧输出和输入。
 * 输入为已解出的帧；本函数不复核 CRC、不执行命令或刷新通信时间。
 */
bool uart_protocol_decode_position(
    const UartFrame *frame,
    int32_t max_abs_position_mrad,
    float *target_position_rad);


/* 普通帧编码，不判断命令业务含义；输入对象与两个输出区域须互不重叠。
 * 成功仅写 N+8 个字节并设置 written；其余缓冲区保持。
 * NULL、N>32 或容量不足返回 false，data/written 与 frame 保持。
 */
bool uart_protocol_encode_frame(
    const UartFrame *frame,
    uint8_t *data,
    size_t capacity,
    size_t *written);

#endif
