#include "can_protocol.h"
#include <limits.h>
#include <math.h>
#include <string.h>

static bool can_state_fault_consistent(MotionState state, MotionFault fault)
{
    if (state != MOTION_STOPPED && state != MOTION_RUNNING && state != MOTION_FAULT)
    {
        return false;
    }
    if (fault != MOTION_FAULT_NONE && fault != MOTION_FAULT_COMM_TIMEOUT &&
        fault != MOTION_FAULT_FEEDBACK_INVALID && fault != MOTION_FAULT_CONTROL_FAILED)
    {
        return false;
    }
    if (state == MOTION_FAULT && fault == MOTION_FAULT_NONE)
    {
        return false;
    }
    if (state != MOTION_FAULT && fault != MOTION_FAULT_NONE)
    {
        return false;
    }
    return true;
}

static bool can_command_id_valid(CanCommandId command)
{
    switch (command)
    {
    case CAN_COMMAND_START:
    case CAN_COMMAND_STOP:
    case CAN_COMMAND_SET_POSITION:
    case CAN_COMMAND_CLEAR_FAULT:
    case CAN_COMMAND_HEARTBEAT:
    case CAN_COMMAND_GET_STATUS:
        return true;
    default:
        return false;
    }
}

static bool can_ack_status_valid(CanAckStatus status)
{
    switch (status)
    {
    case CAN_ACK_STATUS_OK:
    case CAN_ACK_STATUS_INVALID:
    case CAN_ACK_STATUS_REJECTED:
        return true;
    default:
        return false;
    }
}

bool can_protocol_node_id_valid(uint8_t node_id)
{
    return node_id >= CAN_PROTOCOL_MIN_NODE_ID && node_id <= CAN_PROTOCOL_MAX_NODE_ID;
}

bool can_protocol_float_to_i32_milli(float value, int32_t *out_milli)
{
    if (out_milli == NULL || !isfinite(value))
    {
        return false;
    }
    double exact = (double)value * (double)CAN_SCALE_PER_UNIT;
    if (!isfinite(exact) || exact < ((double)INT32_MIN - 0.5) || exact > ((double)INT32_MAX + 0.5))
    {
        return false;
    }
    long long rounded = llround(exact);
    if (rounded < (long long)INT32_MIN || rounded > (long long)INT32_MAX)
    {
        return false;
    }
    *out_milli = (int32_t)rounded;
    return true;
}

bool can_protocol_float_to_i16_milli(float value, int16_t *out_milli)
{
    if (out_milli == NULL || !isfinite(value))
    {
        return false;
    }
    double exact = (double)value * (double)CAN_SCALE_PER_UNIT;
    if (!isfinite(exact) || exact < ((double)INT16_MIN - 0.5) || exact > ((double)INT16_MAX + 0.5))
    {
        return false;
    }
    long long rounded = llround(exact);
    if (rounded < (long long)INT16_MIN || rounded > (long long)INT16_MAX)
    {
        return false;
    }
    *out_milli = (int16_t)rounded;
    return true;
}

void can_protocol_write_i32_le(uint8_t *dst, int32_t value)
{
    if (dst == NULL)
    {
        return;
    }
    uint32_t bits = (uint32_t)value;
    dst[0] = (uint8_t)(bits & 0xFFu);
    dst[1] = (uint8_t)((bits >> 8) & 0xFFu);
    dst[2] = (uint8_t)((bits >> 16) & 0xFFu);
    dst[3] = (uint8_t)((bits >> 24) & 0xFFu);
}

void can_protocol_write_i16_le(uint8_t *dst, int16_t value)
{
    if (dst == NULL)
    {
        return;
    }
    uint16_t bits = (uint16_t)value;
    dst[0] = (uint8_t)(bits & 0xFFu);
    dst[1] = (uint8_t)((bits >> 8) & 0xFFu);
}

int32_t can_protocol_read_i32_le(const uint8_t *src)
{
    if (src == NULL)
    {
        return 0;
    }
    uint32_t bits = ((uint32_t)src[0]) |
                    ((uint32_t)src[1] << 8) |
                    ((uint32_t)src[2] << 16) |
                    ((uint32_t)src[3] << 24);
    int32_t value = 0;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

int16_t can_protocol_read_i16_le(const uint8_t *src)
{
    if (src == NULL)
    {
        return 0;
    }
    uint16_t bits = (uint16_t)(((uint16_t)src[0]) | ((uint16_t)src[1] << 8));
    int16_t value = 0;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

bool can_protocol_encode_ack(uint8_t node_id, uint8_t seq, CanCommandId command, CanAckStatus status, CanFrame *out_frame)
{
    if (!can_protocol_node_id_valid(node_id) || out_frame == NULL ||
        !can_command_id_valid(command) || !can_ack_status_valid(status))
    {
        return false;
    }
    CanFrame next = {0};
    next.std_id = (uint16_t)(CAN_ID_BASE_ACK + node_id);
    next.dlc = CAN_DLC_ACK;
    next.is_extended = false;
    next.is_rtr = false;
    next.data[0] = seq;
    next.data[1] = (uint8_t)command;
    next.data[2] = (uint8_t)status;
    *out_frame = next;
    return true;
}

bool can_protocol_decode_status(uint8_t node_id, const CanFrame *status1, const CanFrame *status2, uint8_t *out_seq, MotionStatus *out_status)
{
    if (!can_protocol_node_id_valid(node_id) ||
        status1 == NULL || status2 == NULL || out_seq == NULL || out_status == NULL ||
        status1 == status2)
    {
        return false;
    }
    if (status1->is_extended || status1->is_rtr || status2->is_extended || status2->is_rtr)
    {
        return false;
    }
    if (status1->std_id != (uint16_t)(CAN_ID_BASE_STATUS_1 + node_id) ||
        status1->dlc != CAN_DLC_STATUS_1 ||
        status2->std_id != (uint16_t)(CAN_ID_BASE_STATUS_2 + node_id) ||
        status2->dlc != CAN_DLC_STATUS_2)
    {
        return false;
    }

    MotionState state = MOTION_STOPPED;
    MotionFault fault = MOTION_FAULT_NONE;
    bool feedback_valid = false;
    if (!can_protocol_unpack_status_bits(status1->data[1], &state, &fault, &feedback_valid) ||
        !can_state_fault_consistent(state, fault))
    {
        return false;
    }

    int32_t pos_mrad = can_protocol_read_i32_le(&status1->data[2]);
    int16_t speed_mrad_s = can_protocol_read_i16_le(&status1->data[6]);
    int32_t target_mrad = can_protocol_read_i32_le(&status2->data[0]);
    int16_t v_req_mv = can_protocol_read_i16_le(&status2->data[4]);
    int16_t v_app_mv = can_protocol_read_i16_le(&status2->data[6]);

    if (state != MOTION_RUNNING && (v_req_mv != 0 || v_app_mv != 0))
    {
        return false;
    }

    MotionStatus next = {0};
    next.state = state;
    next.fault = fault;
    next.feedback_valid = feedback_valid;
    next.measured_position_rad = (float)pos_mrad / CAN_SCALE_PER_UNIT;
    next.measured_speed_rad_s = (float)speed_mrad_s / CAN_SCALE_PER_UNIT;
    next.target_position_rad = (float)target_mrad / CAN_SCALE_PER_UNIT;
    next.voltage_requested_v = (float)v_req_mv / CAN_SCALE_PER_UNIT;
    next.voltage_applied_v = (float)v_app_mv / CAN_SCALE_PER_UNIT;

    *out_seq = status1->data[0];
    *out_status = next;
    return true;
}

/* ---------------- 本节由你实现的核心函数 ---------------- */

bool can_protocol_pack_status_bits(MotionState state, MotionFault fault, bool feedback_valid, uint8_t *out_bits)
{
    /* 校验合法状态-故障配对后，按 bit1..0=state、bit4..2=fault、bit5=feedback_valid、bit7..6=0 打包。 */
    if (out_bits == NULL || !can_state_fault_consistent(state, fault))
    {
        return false;
    }
    uint8_t packed = 0;
    packed |= (uint8_t)(((uint8_t)state & CAN_STATUS_STATE_MASK) << CAN_STATUS_STATE_SHIFT);
    packed |= (uint8_t)(((uint8_t)fault & CAN_STATUS_FAULT_MASK) << CAN_STATUS_FAULT_SHIFT);
    if (feedback_valid)
    {
        packed |= CAN_STATUS_FEEDBACK_VALID_BIT;
    }
    *out_bits = packed;
    return true;
}

bool can_protocol_unpack_status_bits(uint8_t bits, MotionState *out_state, MotionFault *out_fault, bool *out_feedback_valid)
{
    /* 校验保留位、字段枚举与状态-故障配对后，将 1 字节位掩码还原为三个输出。 */
    if (out_fault == NULL || out_state == NULL || out_feedback_valid == NULL)
    {
        return false;
    }
    if ((bits & CAN_STATUS_RESERVED_MASK) != 0u)
    {
        return false;
    }
    MotionState state_raw = (MotionState)((bits >> CAN_STATUS_STATE_SHIFT) & CAN_STATUS_STATE_MASK);
    MotionFault fault_raw = (MotionFault)((bits >> CAN_STATUS_FAULT_SHIFT) & CAN_STATUS_FAULT_MASK);
    bool fb_valid = (bits & CAN_STATUS_FEEDBACK_VALID_BIT) != 0u;

    if (!can_state_fault_consistent(state_raw, fault_raw))
    {
        return false;
    }

    *out_state = state_raw;
    *out_fault = fault_raw;
    *out_feedback_valid = fb_valid;
    return true;
}

bool can_protocol_decode_command(uint8_t node_id, const CanFrame *frame, int32_t max_abs_position_mrad, CanCommand *out_cmd)
{
    /* 校验标准数据帧、节点号与精确 DLC，并按小端解出目标位置与范围校验。 */
    if (!can_protocol_node_id_valid(node_id) || frame == NULL || out_cmd == NULL ||
        max_abs_position_mrad <= 0 || frame->is_extended || frame->is_rtr ||
        frame->std_id > CAN_PROTOCOL_STD_ID_MAX || frame->std_id < node_id)
    {
        return false;
    }
    uint16_t base_id = (uint16_t)(frame->std_id - node_id);
    CanCommandId cmd_id;
    uint8_t expected_dlc;
    switch (base_id)
    {
    case CAN_ID_BASE_STOP:
        cmd_id = CAN_COMMAND_STOP;
        expected_dlc = CAN_DLC_SIMPLE_CMD;
        break;
    case CAN_ID_BASE_SET_POSITION:
        cmd_id = CAN_COMMAND_SET_POSITION;
        expected_dlc = CAN_DLC_SET_POSITION;
        break;
    case CAN_ID_BASE_START:
        cmd_id = CAN_COMMAND_START;
        expected_dlc = CAN_DLC_SIMPLE_CMD;
        break;
    case CAN_ID_BASE_CLEAR_FAULT:
        cmd_id = CAN_COMMAND_CLEAR_FAULT;
        expected_dlc = CAN_DLC_SIMPLE_CMD;
        break;
    case CAN_ID_BASE_HEARTBEAT:
        cmd_id = CAN_COMMAND_HEARTBEAT;
        expected_dlc = CAN_DLC_SIMPLE_CMD;
        break;
    case CAN_ID_BASE_GET_STATUS:
        cmd_id = CAN_COMMAND_GET_STATUS;
        expected_dlc = CAN_DLC_SIMPLE_CMD;
        break;
    default:
        return false;
    }
    if (frame->dlc != expected_dlc)
    {
        return false;
    }
    CanCommand next = {0};
    next.command = cmd_id;
    next.sequence = frame->data[0];
    if (cmd_id == CAN_COMMAND_SET_POSITION)
    {
        int32_t mrad = can_protocol_read_i32_le(&frame->data[1]);
        if (mrad < -max_abs_position_mrad || mrad > max_abs_position_mrad)
        {
            return false;
        }
        next.target_position_mrad = mrad;
        next.target_position_rad = (float)mrad / CAN_SCALE_PER_UNIT;
    }
    *out_cmd = next;
    return true;
}

bool can_protocol_encode_status(uint8_t node_id, uint8_t seq, const MotionStatus *status, CanFrame *out_status1, CanFrame *out_status2)
{
    /* 校验入口、状态一致性与定点数范围，按方案 B 局部组装 STATUS_1/STATUS_2 两帧后提交。 */
    if (!can_protocol_node_id_valid(node_id) || status == NULL || out_status1 == NULL || out_status2 == NULL || out_status1 == out_status2)
    {
        return false;
    }
    if (status->state != MOTION_RUNNING)
    {
        if (status->voltage_requested_v != 0.0f || status->voltage_applied_v != 0.0f)
        {
            return false;
        }
    }
    uint8_t status_bits = 0u;
    if (!can_protocol_pack_status_bits(status->state, status->fault, status->feedback_valid, &status_bits))
    {
        return false;
    }
    int32_t pos_mrad = 0;
    int16_t speed_mrad_s = 0;
    int32_t target_mrad = 0;
    int16_t v_req_mv = 0;
    int16_t v_app_mv = 0;
    if (!can_protocol_float_to_i32_milli(status->measured_position_rad, &pos_mrad) ||
        !can_protocol_float_to_i16_milli(status->measured_speed_rad_s, &speed_mrad_s) ||
        !can_protocol_float_to_i32_milli(status->target_position_rad, &target_mrad) ||
        !can_protocol_float_to_i16_milli(status->voltage_requested_v, &v_req_mv) ||
        !can_protocol_float_to_i16_milli(status->voltage_applied_v, &v_app_mv))
    {
        return false;
    }
    CanFrame f1 = {0};
    CanFrame f2 = {0};
    f1.std_id = (uint16_t)(CAN_ID_BASE_STATUS_1 + node_id);
    f1.dlc = CAN_DLC_STATUS_1;
    f1.data[0] = seq;
    f1.data[1] = status_bits;
    can_protocol_write_i32_le(&f1.data[2], pos_mrad);
    can_protocol_write_i16_le(&f1.data[6], speed_mrad_s);
    f2.std_id = (uint16_t)(CAN_ID_BASE_STATUS_2 + node_id);
    f2.dlc = CAN_DLC_STATUS_2;
    can_protocol_write_i32_le(&f2.data[0], target_mrad);
    can_protocol_write_i16_le(&f2.data[4], v_req_mv);
    can_protocol_write_i16_le(&f2.data[6], v_app_mv);
    *out_status1 = f1;
    *out_status2 = f2;
    return true;
}
