#ifndef MOTORCONTROLLAB_CAN_PROTOCOL_H
#define MOTORCONTROLLAB_CAN_PROTOCOL_H

#include "motion_app.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 经典 CAN 2.0A 软件协议定义（方案 B：1 字节位掩码 + 2 帧状态短报文）。
 * 本模块仅负责协议帧结构、定点数缩放、位域打包及合法性校验，
 * 不依赖 HAL_CAN、物理总线或特定芯片寄存器。
 */

#define CAN_PROTOCOL_MAX_DLC 8u
#define CAN_PROTOCOL_STD_ID_MAX 0x7FFu
#define CAN_PROTOCOL_MIN_NODE_ID 1u
#define CAN_PROTOCOL_MAX_NODE_ID 15u

/* 标准 11 位 CAN ID = 基址 + node_id（1..15）；ID 越小仲裁优先级越高。 */
#define CAN_ID_BASE_STOP 0x100u
#define CAN_ID_BASE_SET_POSITION 0x110u
#define CAN_ID_BASE_START 0x120u
#define CAN_ID_BASE_CLEAR_FAULT 0x130u
#define CAN_ID_BASE_HEARTBEAT 0x140u
#define CAN_ID_BASE_GET_STATUS 0x150u
#define CAN_ID_BASE_ACK 0x180u
#define CAN_ID_BASE_STATUS_1 0x190u
#define CAN_ID_BASE_STATUS_2 0x1A0u

/* 各报文精确载荷长度（DLC）。 */
#define CAN_DLC_SIMPLE_CMD 1u
#define CAN_DLC_SET_POSITION 5u
#define CAN_DLC_ACK 3u
#define CAN_DLC_STATUS_1 8u
#define CAN_DLC_STATUS_2 8u

/* 方案 B：STATUS_1[1] 的 1 字节位掩码布局：
 * bit 7..6 : 保留位（必须为 0）
 * bit 5    : feedback_valid（1=有效，0=无效）
 * bit 4..2 : MotionFault（3 bit，取值 0..3）
 * bit 1..0 : MotionState（2 bit，取值 0..2）
 */
#define CAN_STATUS_STATE_MASK 0x03u
#define CAN_STATUS_STATE_SHIFT 0u
#define CAN_STATUS_FAULT_MASK 0x07u
#define CAN_STATUS_FAULT_SHIFT 2u
#define CAN_STATUS_FEEDBACK_VALID_BIT 0x20u
#define CAN_STATUS_RESERVED_MASK 0xC0u

/* 定点数缩放因子：位置 mrad、速度 mrad/s、电压 mV。 */
#define CAN_SCALE_PER_UNIT 1000.0f

/* 经典 CAN 报文抽象；物理收发器适配层只需与该结构体对接。 */
typedef struct {
    uint16_t std_id;
    uint8_t dlc;
    uint8_t data[CAN_PROTOCOL_MAX_DLC];
    bool is_extended;
    bool is_rtr;
} CanFrame;

/* 复用与 UART 一致的六条控制语义。 */
typedef enum {
    CAN_COMMAND_START = 0x01,
    CAN_COMMAND_STOP = 0x02,
    CAN_COMMAND_SET_POSITION = 0x03,
    CAN_COMMAND_CLEAR_FAULT = 0x04,
    CAN_COMMAND_HEARTBEAT = 0x05,
    CAN_COMMAND_GET_STATUS = 0x06
} CanCommandId;

/* 与 UART ACK 结果码保持一致。 */
typedef enum {
    CAN_ACK_STATUS_OK = 0x00,
    CAN_ACK_STATUS_INVALID = 0x01,
    CAN_ACK_STATUS_REJECTED = 0x02
} CanAckStatus;

/* 解码后的标准命令对象。 */
typedef struct {
    CanCommandId command;
    uint8_t sequence;
    int32_t target_position_mrad;
    float target_position_rad;
} CanCommand;

/* ---------------- 已提供的辅助工具函数 ---------------- */

/* 节点编号必须在 [1, 15]。 */
bool can_protocol_node_id_valid(uint8_t node_id);

/* 浮点量乘 1000 四舍五入为有符号定点数；非有限数或超范围返回 false 且不改输出。 */
bool can_protocol_float_to_i32_milli(float value, int32_t *out_milli);
bool can_protocol_float_to_i16_milli(float value, int16_t *out_milli);

/* 小端字节序读写辅助；调用方负责保证指针至少指向 4 或 2 字节有效空间。 */
void can_protocol_write_i32_le(uint8_t *dst, int32_t value);
void can_protocol_write_i16_le(uint8_t *dst, int16_t value);
int32_t can_protocol_read_i32_le(const uint8_t *src);
int16_t can_protocol_read_i16_le(const uint8_t *src);

/* 已提供的 ACK 组帧函数：std_id = 0x180 + node_id, dlc = 3, data = [seq, cmd, status]。 */
bool can_protocol_encode_ack(uint8_t node_id, uint8_t seq, CanCommandId command, CanAckStatus status, CanFrame *out_frame);

/* 已提供的上位机侧双帧状态解包验证函数（内部会调用你实现的 unpack_status_bits）。 */
bool can_protocol_decode_status(uint8_t node_id, const CanFrame *status1, const CanFrame *status2, uint8_t *out_seq, MotionStatus *out_status);

/* ---------------- 本节由你实现的核心函数（共 4 个） ---------------- */

/* 1. 打包状态位掩码：
 * 检查 out_bits 非空、state/fault 合法及状态-故障配对规则（FAULT<->非NONE）；
 * 按 bit1..0=state、bit4..2=fault、bit5=feedback_valid、bit7..6=0 写入 *out_bits。
 * 失败返回 false 且不修改 *out_bits。
 */
bool can_protocol_pack_status_bits(MotionState state, MotionFault fault, bool feedback_valid, uint8_t *out_bits);

/* 2. 解包状态位掩码：
 * 检查三个输出指针均非空且互不重叠（或无需重叠，各自类型不同）；
 * 若 bits 的保留位 bit7..6 非零、state>=3、fault>=4 或 state/fault 配对非法，返回 false 并保持三个输出不变。
 */
bool can_protocol_unpack_status_bits(uint8_t bits, MotionState *out_state, MotionFault *out_fault, bool *out_feedback_valid);

/* 3. 解码命令帧：
 * 检查 frame/out_cmd 非空、node_id 合法、max_abs_position_mrad > 0、!is_extended、!is_rtr、std_id <= 0x7FF；
 * 按 (std_id - node_id) 识别六条命令并核对精确 dlc（SET_POSITION 为 5，其余为 1）；
 * SET_POSITION 读取小端 int32_t mrad 并校验绝对值 <= max_abs_position_mrad，再换算 rad；其余命令位置填 0。
 * 全部成功后再提交 *out_cmd；失败返回 false 并保持 *out_cmd 不变。
 */
bool can_protocol_decode_command(uint8_t node_id, const CanFrame *frame, int32_t max_abs_position_mrad, CanCommand *out_cmd);

/* 4. 编码双帧状态报文（STATUS_1 + STATUS_2）：
 * 检查 node_id 合法、指针均非空、out_status1 != out_status2；
 * 检查五个浮点均为有限数、非 RUNNING 时请求与实际电压均为 0、状态位打包成功、各定点数不超 int32/int16 范围；
 * 分别在局部构造 STATUS_1 (0x190+node_id, dlc=8) 与 STATUS_2 (0x1A0+node_id, dlc=8)，
 * 全部成功后提交两个输出；任一步失败返回 false 并保持两帧原值不变。
 */
bool can_protocol_encode_status(uint8_t node_id, uint8_t seq, const MotionStatus *status, CanFrame *out_status1, CanFrame *out_status2);

#endif
