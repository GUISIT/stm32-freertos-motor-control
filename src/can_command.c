#include "can_command.h"

bool can_command_process_frame(
    uint8_t node_id,
    MotionApp *app,
    const CanFrame *request,
    const CanCommandContext *context,
    CanFrame out_replies[CAN_COMMAND_MAX_REPLIES],
    size_t *out_reply_count)
{
    /* 已提供的入口与别名保护。 */
    if (!can_protocol_node_id_valid(node_id) ||
        app == NULL || request == NULL || context == NULL ||
        out_replies == NULL || out_reply_count == NULL ||
        context->max_abs_position_mrad <= 0 ||
        request == &out_replies[0] || request == &out_replies[1])
    {
        return false;
    }

    /* 解码本节点命令帧；发给其他节点或非法帧静默拒收，不改 app 也不发应答。 */
    CanCommand cmd = {0};
    if (!can_protocol_decode_command(node_id, request, context->max_abs_position_mrad, &cmd))
    {
        return false;
    }
    CanFrame local_replies[CAN_COMMAND_MAX_REPLIES] = {0};
    if (cmd.command == CAN_COMMAND_GET_STATUS)
    {
        MotionStatus snapshot = {0};
        if (!motion_app_get_status(app, &snapshot))
        {
            return false;
        }
        if (!can_protocol_encode_status(node_id, cmd.sequence, &snapshot, &local_replies[0], &local_replies[1]))
        {
            return false;
        }
        out_replies[0] = local_replies[0];
        out_replies[1] = local_replies[1];
        *out_reply_count = 2u;
        return true;
    }
    CanAckStatus ack_status;
    switch (cmd.command)
    {
        case CAN_COMMAND_STOP:
            motion_app_stop(app);
            ack_status = CAN_ACK_STATUS_OK;
            break;
        case CAN_COMMAND_START:
            ack_status = motion_app_start(app, context->measured_position_rad, context->measured_speed_rad_s, context->communication_ok) ? CAN_ACK_STATUS_OK : CAN_ACK_STATUS_REJECTED;
            break;
        case CAN_COMMAND_SET_POSITION:
            ack_status = motion_app_set_target(app, cmd.target_position_rad) ? CAN_ACK_STATUS_OK : CAN_ACK_STATUS_REJECTED;
            break;
        case CAN_COMMAND_CLEAR_FAULT:
            ack_status = motion_app_clear_fault(app, context->measured_position_rad, context->measured_speed_rad_s, context->communication_ok) ? CAN_ACK_STATUS_OK : CAN_ACK_STATUS_REJECTED;
            break;
        case CAN_COMMAND_HEARTBEAT:
            /* 心跳命令不修改 app 状态，只返回 ACK。 */
            ack_status = CAN_ACK_STATUS_OK;
            break;
        default:
            return false; /* 不应到达此处，已在解码时过滤。 */
    }
    if (!can_protocol_encode_ack(node_id, cmd.sequence, cmd.command, ack_status, &local_replies[0]))
    {
        return false;
    }
    out_replies[0] = local_replies[0];
    *out_reply_count = 1u;
    return true;
}
