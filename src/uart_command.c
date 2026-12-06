#include "uart_command.h"

#include <float.h>
#include <math.h>
#include <string.h>

_Static_assert(sizeof(float) == sizeof(uint32_t) && FLT_RADIX == 2 &&
               FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128,
               "STATUS wire format requires binary32 float.");

/* 文件内辅助函数，声明放在本实现文件供前面的调用使用。 */
static void write_f32_le(uint8_t *destination, float value);

UartCommandResult uart_command_execute(
    MotionApp *app,
    const UartFrame *frame,
    const UartCommandContext *context)
{
    /* 先拒绝空指针、未知命令及错误载荷长度。 */
    if (app == NULL || frame == NULL || context == NULL)
    {
        return UART_COMMAND_RESULT_INVALID;
    }
    if (!uart_protocol_command_length_valid(frame))
    {
        return UART_COMMAND_RESULT_INVALID;
    }
    /* 调用应用接口处理命令；周期控制仍由 step 执行。 */
    if (frame->command == UART_COMMAND_START)
    {
        if (!motion_app_start(app, context->measured_position_rad, context->measured_speed_rad_s, context->communication_ok))
        {
            return UART_COMMAND_RESULT_REJECTED;
        }
        return UART_COMMAND_RESULT_OK;
    }
    if (frame->command == UART_COMMAND_STOP)
    {
        motion_app_stop(app);
        return UART_COMMAND_RESULT_OK;
    }
    if (frame->command == UART_COMMAND_SET_POSITION)
    {
        /* 解包只写局部值；应用允许后再提交，拒绝时保留旧目标。 */
        float target_position_rad = 0.0f;
        if (!uart_protocol_decode_position(frame, context->max_abs_position_mrad, &target_position_rad))
        {
            return UART_COMMAND_RESULT_INVALID;
        }
        if (!motion_app_set_target(app, target_position_rad))
        {
            return UART_COMMAND_RESULT_REJECTED;
        }
        return UART_COMMAND_RESULT_OK;
    }
    if (frame->command == UART_COMMAND_CLEAR_FAULT)
    {
        if (!motion_app_clear_fault(app, context->measured_position_rad, context->measured_speed_rad_s, context->communication_ok))
        {
            return UART_COMMAND_RESULT_REJECTED;
        }
        return UART_COMMAND_RESULT_OK;
    }
    if (frame->command == UART_COMMAND_HEARTBEAT)
    {
        return UART_COMMAND_RESULT_OK;
    }
    if (frame->command == UART_COMMAND_GET_STATUS)
    {
        return UART_COMMAND_RESULT_OK;
    }
    return UART_COMMAND_RESULT_INVALID;
}

/* 将已处理的命令结果构造成 ACK；不再次执行命令。 */
bool uart_command_build_ack(
    const UartFrame *request,
    UartCommandResult result,
    UartFrame *reply)
{
    if (request == NULL || reply == NULL || request == reply ||
        request->payload_length > UART_PROTOCOL_MAX_PAYLOAD ||
        request->command == UART_RESPONSE_ACK || request->command == UART_RESPONSE_STATUS)
    {
        return false;
    }
    /* 使用局部对象；未知结果不提交，保留原应答。
     * C 结果与线上结果码分别映射，避免枚举顺序影响报文。
     */
    UartFrame next = {0};
    next.sequence = request->sequence;
    next.command = UART_RESPONSE_ACK;
    next.payload_length = UART_ACK_PAYLOAD_LENGTH;
    next.payload[0] = request->command;
    switch (result)
    {
    case UART_COMMAND_RESULT_OK:
        next.payload[1] = UART_ACK_STATUS_OK;
        break;
    case UART_COMMAND_RESULT_INVALID:
        next.payload[1] = UART_ACK_STATUS_INVALID;
        break;
    case UART_COMMAND_RESULT_REJECTED:
        next.payload[1] = UART_ACK_STATUS_REJECTED;
        break;
    default:
        return false;
    }

    *reply = next;
    return true;
}

/* 将只读快照转换为STATUS对象；帧头和CRC由通用编码层添加。 */
bool uart_command_build_status(
    const UartFrame *request,
    const MotionStatus *snapshot,
    UartFrame *reply)
{
    /* 重复入口与字段检查已提供，核心任务是明确映射和浮点字节排列。 */
    if (request == NULL || snapshot == NULL || reply == NULL || request == reply ||
        request->command != UART_COMMAND_GET_STATUS ||
        !uart_protocol_command_length_valid(request))
    {
        return false;
    }
    if (!isfinite(snapshot->target_position_rad) ||
        !isfinite(snapshot->measured_position_rad) ||
        !isfinite(snapshot->measured_speed_rad_s) ||
        !isfinite(snapshot->voltage_requested_v) ||
        !isfinite(snapshot->voltage_applied_v))
    {
        return false;
    }
    if ((snapshot->state != MOTION_STOPPED && snapshot->state != MOTION_RUNNING &&
         snapshot->state != MOTION_FAULT) ||
        (snapshot->fault != MOTION_FAULT_NONE && snapshot->fault != MOTION_FAULT_COMM_TIMEOUT &&
         snapshot->fault != MOTION_FAULT_FEEDBACK_INVALID && snapshot->fault != MOTION_FAULT_CONTROL_FAILED))
    {
        return false;
    }
    if ((snapshot->state == MOTION_FAULT && snapshot->fault == MOTION_FAULT_NONE) ||
        (snapshot->state != MOTION_FAULT && snapshot->fault != MOTION_FAULT_NONE) ||
        (snapshot->state != MOTION_RUNNING &&
         (snapshot->voltage_requested_v != 0.0f || snapshot->voltage_applied_v != 0.0f)))
    {
        return false;
    }
    /* 局部组帧，所有字段完成后再提交；协议编码独立于C枚举顺序。 */
    UartFrame next = {0};
    next.sequence = request->sequence;
    next.command = UART_RESPONSE_STATUS;
    next.payload_length = UART_STATUS_PAYLOAD_LENGTH;
    switch (snapshot->state)
    {
    case MOTION_STOPPED:
        next.payload[0] = UART_STATUS_STATE_STOPPED;
        break;
    case MOTION_RUNNING:
        next.payload[0] = UART_STATUS_STATE_RUNNING;
        break;
    case MOTION_FAULT:
        next.payload[0] = UART_STATUS_STATE_FAULT;
        break;
    default:
        return false;
    }
    switch (snapshot->fault)
    {
    case MOTION_FAULT_NONE:
        next.payload[1] = UART_STATUS_FAULT_NONE;
        break;
    case MOTION_FAULT_COMM_TIMEOUT:
        next.payload[1] = UART_STATUS_FAULT_COMM_TIMEOUT;
        break;
    case MOTION_FAULT_FEEDBACK_INVALID:
        next.payload[1] = UART_STATUS_FAULT_FEEDBACK_INVALID;
        break;
    case MOTION_FAULT_CONTROL_FAILED:
        next.payload[1] = UART_STATUS_FAULT_CONTROL_FAILED;
        break;
    default:
        return false;
    }
    next.payload[2] = snapshot->feedback_valid ? UART_STATUS_FLAG_FEEDBACK_VALID : 0;
    write_f32_le(next.payload + 3, snapshot->target_position_rad);
    write_f32_le(next.payload + 7, snapshot->measured_position_rad);
    write_f32_le(next.payload + 11, snapshot->measured_speed_rad_s);
    write_f32_le(next.payload + 15, snapshot->voltage_requested_v);
    write_f32_le(next.payload + 19, snapshot->voltage_applied_v);
    *reply = next;
    return true;
}

/* 统一请求入口：命令执行一次，再根据结果选择STATUS或ACK。 */
bool uart_command_process_request(
    MotionApp *app,
    const UartFrame *request,
    const UartCommandContext *context,
    UartFrame *reply)
{
    if (app == NULL || request == NULL || context == NULL || reply == NULL ||
        request == reply || request->payload_length > UART_PROTOCOL_MAX_PAYLOAD ||
        request->command == UART_RESPONSE_ACK || request->command == UART_RESPONSE_STATUS)
    {
        return false;
    }
    /* 非法/拒绝结果也可成功构造ACK；查询只读缓存，不推进控制。 */
    UartCommandResult result = uart_command_execute(app, request, context);
    UartFrame next = {0};
    if (request->command == UART_COMMAND_GET_STATUS && result == UART_COMMAND_RESULT_OK)
    {
        MotionStatus snapshot = {0};
        if (!motion_app_get_status(app, &snapshot))
        {
            return false;
        }
        if (!uart_command_build_status(request, &snapshot, &next))
        {
            return false;
        }
        *reply = next;
        return true;
    }
    if (!uart_command_build_ack(request, result, &next))
    {
        return false;
    }
    *reply = next;
    return true;
}

static void write_f32_le(uint8_t *destination, float value)
{
    uint32_t bits = 0;
    memcpy(&bits, &value, sizeof bits);
    destination[0] = (uint8_t)(bits & 0xFF);
    destination[1] = (uint8_t)((bits >> 8) & 0xFF);
    destination[2] = (uint8_t)((bits >> 16) & 0xFF);
    destination[3] = (uint8_t)((bits >> 24) & 0xFF);
}
