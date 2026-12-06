#ifndef MOTORCONTROLLAB_CAN_COMMAND_H
#define MOTORCONTROLLAB_CAN_COMMAND_H

#include "can_protocol.h"
#include "motion_app.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* CAN 单次请求最多输出 2 帧应答：GET_STATUS 输出 STATUS_1 + STATUS_2，其余命令输出 1 帧 ACK。 */
#define CAN_COMMAND_MAX_REPLIES 2u

/* 与 UartCommandContext 保持一致的只读上下文快照；本模块不计时、不调用周期 step。 */
typedef struct {
    float measured_position_rad;
    float measured_speed_rad_s;
    bool communication_ok;
    int32_t max_abs_position_mrad;
} CanCommandContext;

/* 处理一帧收到的 CAN 请求并生成 1~2 帧应答：
 * - 非法入口、别名、发给其他节点的帧、非法帧格式/DLC/位置超限：返回 false，不改 app 和输出；
 * - GET_STATUS：只读获取 MotionStatus，编码 STATUS_1 + STATUS_2（*out_reply_count = 2）；
 * - 其余五条命令：调用对应 MotionApp 接口，按 OK/REJECTED 编码 1 帧 ACK（*out_reply_count = 1）。
 */
bool can_command_process_frame(
    uint8_t node_id,
    MotionApp *app,
    const CanFrame *request,
    const CanCommandContext *context,
    CanFrame out_replies[CAN_COMMAND_MAX_REPLIES],
    size_t *out_reply_count);

#endif
