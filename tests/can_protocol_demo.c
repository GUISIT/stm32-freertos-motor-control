#include "can_protocol.h"
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static unsigned checks = 0;
static unsigned failures = 0;

static void check(const char *name, bool ok)
{
    ++checks;
    if (!ok)
    {
        ++failures;
    }
    printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
}

static bool float_near(float actual, float expected, float eps)
{
    return isfinite(actual) && fabsf(actual - expected) <= eps;
}

static void check_helpers(void)
{
    check("helper node_id bounds [1..15]",
          !can_protocol_node_id_valid(0) &&
              can_protocol_node_id_valid(1) &&
              can_protocol_node_id_valid(15) &&
              !can_protocol_node_id_valid(16));

    int32_t i32 = 0;
    int16_t i16 = 0;
    check("helper float_to_i32_milli normal and rejection",
          can_protocol_float_to_i32_milli(1.234f, &i32) && i32 == 1234 &&
              can_protocol_float_to_i32_milli(-2.5f, &i32) && i32 == -2500 &&
              !can_protocol_float_to_i32_milli(NAN, &i32) && i32 == -2500 &&
              !can_protocol_float_to_i32_milli(INFINITY, &i32) &&
              !can_protocol_float_to_i32_milli(3.0e6f, &i32));

    check("helper float_to_i16_milli bounds and rejection",
          can_protocol_float_to_i16_milli(-0.8f, &i16) && i16 == -800 &&
              can_protocol_float_to_i16_milli(32.767f, &i16) && i16 == 32767 &&
              can_protocol_float_to_i16_milli(-32.768f, &i16) && i16 == -32768 &&
              !can_protocol_float_to_i16_milli(32.769f, &i16) && i16 == -32768 &&
              !can_protocol_float_to_i16_milli(NAN, &i16));

    uint8_t buf[4] = {0};
    can_protocol_write_i32_le(buf, -1000);
    check("helper i32 little-endian roundtrip",
          buf[0] == 0x18u && buf[1] == 0xFCu && buf[2] == 0xFFu && buf[3] == 0xFFu &&
              can_protocol_read_i32_le(buf) == -1000);

    can_protocol_write_i16_le(buf, -6000);
    check("helper i16 little-endian roundtrip",
          buf[0] == 0x90u && buf[1] == 0xE8u &&
              can_protocol_read_i16_le(buf) == -6000);

    CanFrame ack;
    memset(&ack, 0xA5, sizeof(ack));
    check("helper encode_ack normal",
          can_protocol_encode_ack(1, 0x2A, CAN_COMMAND_SET_POSITION, CAN_ACK_STATUS_OK, &ack) &&
              ack.std_id == 0x181u && ack.dlc == 3u && !ack.is_extended && !ack.is_rtr &&
              ack.data[0] == 0x2Au && ack.data[1] == 0x03u && ack.data[2] == 0x00u &&
              ack.data[3] == 0u && ack.data[7] == 0u);
}

static bool probe_pending_functions(void)
{
    bool pending_pack = false;
    bool pending_unpack = false;
    bool pending_decode = false;
    bool pending_encode = false;

    uint8_t bits = 0xA5u;
    if (!can_protocol_pack_status_bits(MOTION_RUNNING, MOTION_FAULT_NONE, true, &bits) &&
        bits == 0xA5u)
    {
        pending_pack = true;
    }

    MotionState st = MOTION_FAULT;
    MotionFault flt = MOTION_FAULT_CONTROL_FAILED;
    bool fb = true;
    if (!can_protocol_unpack_status_bits(0x21u, &st, &flt, &fb) &&
        st == MOTION_FAULT && flt == MOTION_FAULT_CONTROL_FAILED && fb == true)
    {
        pending_unpack = true;
    }

    CanFrame cmd_frame = {
        .std_id = (uint16_t)(CAN_ID_BASE_START + 1u),
        .dlc = CAN_DLC_SIMPLE_CMD,
        .data = {0x07u},
        .is_extended = false,
        .is_rtr = false
    };
    CanCommand cmd;
    memset(&cmd, 0xA5, sizeof(cmd));
    CanCommand cmd_before = cmd;
    if (!can_protocol_decode_command(1, &cmd_frame, 10000, &cmd) &&
        memcmp(&cmd, &cmd_before, sizeof(cmd)) == 0)
    {
        pending_decode = true;
    }

    MotionStatus status = {
        .state = MOTION_STOPPED,
        .fault = MOTION_FAULT_NONE,
        .target_position_rad = 1.0f,
        .measured_position_rad = 0.0f,
        .measured_speed_rad_s = 0.0f,
        .voltage_requested_v = 0.0f,
        .voltage_applied_v = 0.0f,
        .feedback_valid = false
    };
    CanFrame f1, f2;
    memset(&f1, 0xA5, sizeof(f1));
    memset(&f2, 0xA5, sizeof(f2));
    CanFrame f1_before = f1;
    CanFrame f2_before = f2;
    if (!can_protocol_encode_status(1, 0x01u, &status, &f1, &f2) &&
        memcmp(&f1, &f1_before, sizeof(f1)) == 0 &&
        memcmp(&f2, &f2_before, sizeof(f2)) == 0)
    {
        pending_encode = true;
    }

    if (pending_pack || pending_unpack || pending_decode || pending_encode)
    {
        printf("[PENDING] CAN 方案 B 练习尚未完成，待实现函数:\n");
        if (pending_pack)
        {
            printf("  - can_protocol_pack_status_bits\n");
        }
        if (pending_unpack)
        {
            printf("  - can_protocol_unpack_status_bits\n");
        }
        if (pending_decode)
        {
            printf("  - can_protocol_decode_command\n");
        }
        if (pending_encode)
        {
            printf("  - can_protocol_encode_status\n");
        }
        printf("Helpers passed: %u, failed: %u (exit 2 = PENDING)\n", checks, failures);
        return true;
    }
    return false;
}

static void check_status_bitmask(void)
{
    uint8_t bits = 0xA5u;
    check("pack RUNNING/NONE/fb_valid=true -> 0x21",
          can_protocol_pack_status_bits(MOTION_RUNNING, MOTION_FAULT_NONE, true, &bits) &&
              bits == 0x21u);

    check("pack STOPPED/NONE/fb_valid=false -> 0x00",
          can_protocol_pack_status_bits(MOTION_STOPPED, MOTION_FAULT_NONE, false, &bits) &&
              bits == 0x00u);

    check("pack FAULT/FEEDBACK_INVALID/fb_valid=false -> 0x0A",
          can_protocol_pack_status_bits(MOTION_FAULT, MOTION_FAULT_FEEDBACK_INVALID, false, &bits) &&
              bits == 0x0Au);

    check("pack FAULT/CONTROL_FAILED/fb_valid=true -> 0x2E",
          can_protocol_pack_status_bits(MOTION_FAULT, MOTION_FAULT_CONTROL_FAILED, true, &bits) &&
              bits == 0x2Eu);

    uint8_t sentinel = 0x5Au;
    check("pack rejects invalid pairs/enums/NULL unchanged",
          !can_protocol_pack_status_bits(MOTION_STOPPED, MOTION_FAULT_NONE, true, NULL) &&
              !can_protocol_pack_status_bits(MOTION_FAULT, MOTION_FAULT_NONE, false, &sentinel) &&
              !can_protocol_pack_status_bits(MOTION_RUNNING, MOTION_FAULT_COMM_TIMEOUT, true, &sentinel) &&
              !can_protocol_pack_status_bits((MotionState)3, MOTION_FAULT_NONE, false, &sentinel) &&
              !can_protocol_pack_status_bits(MOTION_FAULT, (MotionFault)4, false, &sentinel) &&
              sentinel == 0x5Au);

    const MotionState states[] = {
        MOTION_STOPPED, MOTION_RUNNING,
        MOTION_FAULT, MOTION_FAULT, MOTION_FAULT
    };
    const MotionFault faults[] = {
        MOTION_FAULT_NONE, MOTION_FAULT_NONE,
        MOTION_FAULT_COMM_TIMEOUT, MOTION_FAULT_FEEDBACK_INVALID, MOTION_FAULT_CONTROL_FAILED
    };
    bool roundtrip_ok = true;
    for (size_t i = 0; i < sizeof(states) / sizeof(states[0]); ++i)
    {
        for (int fb_i = 0; fb_i <= 1; ++fb_i)
        {
            uint8_t packed = 0u;
            MotionState out_st = MOTION_STOPPED;
            MotionFault out_flt = MOTION_FAULT_NONE;
            bool out_fb = false;
            roundtrip_ok &= can_protocol_pack_status_bits(states[i], faults[i], fb_i != 0, &packed);
            roundtrip_ok &= (packed & CAN_STATUS_RESERVED_MASK) == 0u;
            roundtrip_ok &= can_protocol_unpack_status_bits(packed, &out_st, &out_flt, &out_fb);
            roundtrip_ok &= (out_st == states[i] && out_flt == faults[i] && out_fb == (fb_i != 0));
        }
    }
    check("pack/unpack roundtrip covers all valid state-fault-flag combos", roundtrip_ok);

    MotionState s0 = MOTION_RUNNING;
    MotionFault f0 = MOTION_FAULT_NONE;
    bool b0 = true;
    bool bad_unpack = true;
    bad_unpack &= !can_protocol_unpack_status_bits(0x40u, &s0, &f0, &b0);
    bad_unpack &= !can_protocol_unpack_status_bits(0x81u, &s0, &f0, &b0);
    bad_unpack &= !can_protocol_unpack_status_bits(0x03u, &s0, &f0, &b0);
    bad_unpack &= !can_protocol_unpack_status_bits(0x12u, &s0, &f0, &b0);
    bad_unpack &= !can_protocol_unpack_status_bits(0x02u, &s0, &f0, &b0);
    bad_unpack &= !can_protocol_unpack_status_bits(0x05u, &s0, &f0, &b0);
    bad_unpack &= !can_protocol_unpack_status_bits(0x00u, NULL, &f0, &b0);
    bad_unpack &= !can_protocol_unpack_status_bits(0x00u, &s0, NULL, &b0);
    bad_unpack &= !can_protocol_unpack_status_bits(0x00u, &s0, &f0, NULL);
    check("unpack rejects reserved bits, invalid enums, mismatched pairs and NULL unchanged",
          bad_unpack && s0 == MOTION_RUNNING && f0 == MOTION_FAULT_NONE && b0 == true);
}

static void check_decode_command(void)
{
    struct {
        uint16_t base_id;
        CanCommandId expected;
        uint8_t seq;
    } simple_cmds[] = {
        {CAN_ID_BASE_STOP, CAN_COMMAND_STOP, 0x11u},
        {CAN_ID_BASE_START, CAN_COMMAND_START, 0x22u},
        {CAN_ID_BASE_CLEAR_FAULT, CAN_COMMAND_CLEAR_FAULT, 0x33u},
        {CAN_ID_BASE_HEARTBEAT, CAN_COMMAND_HEARTBEAT, 0x44u},
        {CAN_ID_BASE_GET_STATUS, CAN_COMMAND_GET_STATUS, 0x2Au}
    };

    bool simple_ok = true;
    for (size_t i = 0; i < sizeof(simple_cmds) / sizeof(simple_cmds[0]); ++i)
    {
        CanFrame frame = {
            .std_id = (uint16_t)(simple_cmds[i].base_id + 1u),
            .dlc = CAN_DLC_SIMPLE_CMD,
            .data = {simple_cmds[i].seq},
            .is_extended = false,
            .is_rtr = false
        };
        CanCommand out;
        memset(&out, 0xA5, sizeof(out));
        simple_ok &= can_protocol_decode_command(1u, &frame, 10000, &out);
        simple_ok &= (out.command == simple_cmds[i].expected &&
                      out.sequence == simple_cmds[i].seq &&
                      out.target_position_mrad == 0 &&
                      out.target_position_rad == 0.0f);
    }
    check("decode all 5 simple commands for node 1", simple_ok);

    CanFrame pos_frame = {
        .std_id = (uint16_t)(CAN_ID_BASE_SET_POSITION + 15u),
        .dlc = CAN_DLC_SET_POSITION,
        .data = {0x99u, 0xF0u, 0xD8u, 0xFFu, 0xFFu}, /* -10000 mrad */
        .is_extended = false,
        .is_rtr = false
    };
    CanCommand pos_cmd = {0};
    check("decode SET_POSITION -10000 mrad boundary for node 15",
          can_protocol_decode_command(15u, &pos_frame, 10000, &pos_cmd) &&
              pos_cmd.command == CAN_COMMAND_SET_POSITION &&
              pos_cmd.sequence == 0x99u &&
              pos_cmd.target_position_mrad == -10000 &&
              float_near(pos_cmd.target_position_rad, -10.0f, 1e-6f));

    can_protocol_write_i32_le(&pos_frame.data[1], 1000);
    check("decode SET_POSITION +1000 mrad -> +1.0 rad",
          can_protocol_decode_command(15u, &pos_frame, 10000, &pos_cmd) &&
              pos_cmd.target_position_mrad == 1000 &&
              float_near(pos_cmd.target_position_rad, 1.0f, 1e-6f));

    CanCommand kept = {.command = CAN_COMMAND_HEARTBEAT, .sequence = 0x55u, .target_position_mrad = 123, .target_position_rad = 0.123f};
    CanCommand before = kept;

    CanFrame bad_over = pos_frame;
    can_protocol_write_i32_le(&bad_over.data[1], 10001);
    CanFrame bad_intmin = pos_frame;
    can_protocol_write_i32_le(&bad_intmin.data[1], INT32_MIN);
    CanFrame bad_node = pos_frame;
    bad_node.std_id = (uint16_t)(CAN_ID_BASE_SET_POSITION + 14u);
    CanFrame bad_ext = pos_frame;
    bad_ext.is_extended = true;
    CanFrame bad_rtr = pos_frame;
    bad_rtr.is_rtr = true;
    CanFrame bad_dlc = pos_frame;
    bad_dlc.dlc = 4u;
    CanFrame bad_simple_dlc = {
        .std_id = (uint16_t)(CAN_ID_BASE_STOP + 1u),
        .dlc = 2u,
        .data = {0x01u, 0x00u}
    };
    CanFrame unknown_id = {
        .std_id = 0x201u,
        .dlc = 1u,
        .data = {0x01u}
    };

    bool rejected_all = true;
    rejected_all &= !can_protocol_decode_command(15u, &bad_over, 10000, &kept);
    rejected_all &= !can_protocol_decode_command(15u, &bad_intmin, 10000, &kept);
    rejected_all &= !can_protocol_decode_command(15u, &bad_node, 10000, &kept);
    rejected_all &= !can_protocol_decode_command(15u, &bad_ext, 10000, &kept);
    rejected_all &= !can_protocol_decode_command(15u, &bad_rtr, 10000, &kept);
    rejected_all &= !can_protocol_decode_command(15u, &bad_dlc, 10000, &kept);
    rejected_all &= !can_protocol_decode_command(1u, &bad_simple_dlc, 10000, &kept);
    rejected_all &= !can_protocol_decode_command(1u, &unknown_id, 10000, &kept);
    rejected_all &= !can_protocol_decode_command(0u, &pos_frame, 10000, &kept);
    rejected_all &= !can_protocol_decode_command(15u, &pos_frame, 0, &kept);
    rejected_all &= !can_protocol_decode_command(15u, NULL, 10000, &kept);
    rejected_all &= !can_protocol_decode_command(15u, &pos_frame, 10000, NULL);
    check("decode_command rejects out-of-range, INT32_MIN, wrong node/ID/DLC/flags and preserves out_cmd",
          rejected_all && memcmp(&kept, &before, sizeof(kept)) == 0);
}

static void check_status_encode_decode(void)
{
    MotionStatus running = {
        .state = MOTION_RUNNING,
        .fault = MOTION_FAULT_NONE,
        .target_position_rad = -1.25f,
        .measured_position_rad = 0.995f,
        .measured_speed_rad_s = -0.738f,
        .voltage_requested_v = 6.500f,
        .voltage_applied_v = 6.000f,
        .feedback_valid = true
    };
    CanFrame s1 = {0}, s2 = {0};
    check("encode_status RUNNING layout exact",
          can_protocol_encode_status(3u, 0x2Au, &running, &s1, &s2) &&
              s1.std_id == 0x193u && s1.dlc == 8u && !s1.is_extended && !s1.is_rtr &&
              s1.data[0] == 0x2Au && s1.data[1] == 0x21u &&
              can_protocol_read_i32_le(&s1.data[2]) == 995 &&
              can_protocol_read_i16_le(&s1.data[6]) == -738 &&
              s2.std_id == 0x1A3u && s2.dlc == 8u && !s2.is_extended && !s2.is_rtr &&
              can_protocol_read_i32_le(&s2.data[0]) == -1250 &&
              can_protocol_read_i16_le(&s2.data[4]) == 6500 &&
              can_protocol_read_i16_le(&s2.data[6]) == 6000);

    uint8_t out_seq = 0u;
    MotionStatus decoded = {0};
    check("decode_status roundtrip matches quantized values",
          can_protocol_decode_status(3u, &s1, &s2, &out_seq, &decoded) &&
              out_seq == 0x2Au &&
              decoded.state == MOTION_RUNNING &&
              decoded.fault == MOTION_FAULT_NONE &&
              decoded.feedback_valid == true &&
              float_near(decoded.target_position_rad, -1.25f, 1e-4f) &&
              float_near(decoded.measured_position_rad, 0.995f, 1e-4f) &&
              float_near(decoded.measured_speed_rad_s, -0.738f, 1e-4f) &&
              float_near(decoded.voltage_requested_v, 6.500f, 1e-4f) &&
              float_near(decoded.voltage_applied_v, 6.000f, 1e-4f));

    MotionStatus faulted = {
        .state = MOTION_FAULT,
        .fault = MOTION_FAULT_COMM_TIMEOUT,
        .target_position_rad = 1.0f,
        .measured_position_rad = 0.5f,
        .measured_speed_rad_s = 0.25f,
        .voltage_requested_v = 0.0f,
        .voltage_applied_v = 0.0f,
        .feedback_valid = false
    };
    check("encode/decode FAULT COMM_TIMEOUT roundtrip",
          can_protocol_encode_status(1u, 0xFFu, &faulted, &s1, &s2) &&
              can_protocol_decode_status(1u, &s1, &s2, &out_seq, &decoded) &&
              out_seq == 0xFFu &&
              decoded.state == MOTION_FAULT &&
              decoded.fault == MOTION_FAULT_COMM_TIMEOUT &&
              decoded.feedback_valid == false &&
              decoded.voltage_requested_v == 0.0f &&
              decoded.voltage_applied_v == 0.0f);

    CanFrame kept1, kept2;
    memset(&kept1, 0xA5, sizeof(kept1));
    memset(&kept2, 0x5A, sizeof(kept2));
    CanFrame k1_before = kept1, k2_before = kept2;

    MotionStatus bad_nan = running;
    bad_nan.measured_position_rad = NAN;
    MotionStatus bad_i16 = running;
    bad_i16.voltage_requested_v = 40.0f;
    MotionStatus bad_stopped_v = faulted;
    bad_stopped_v.state = MOTION_STOPPED;
    bad_stopped_v.fault = MOTION_FAULT_NONE;
    bad_stopped_v.voltage_applied_v = 0.5f;
    MotionStatus bad_pair = running;
    bad_pair.fault = MOTION_FAULT_COMM_TIMEOUT;

    bool rej = true;
    rej &= !can_protocol_encode_status(0u, 1u, &running, &kept1, &kept2);
    rej &= !can_protocol_encode_status(16u, 1u, &running, &kept1, &kept2);
    rej &= !can_protocol_encode_status(1u, 1u, NULL, &kept1, &kept2);
    rej &= !can_protocol_encode_status(1u, 1u, &running, NULL, &kept2);
    rej &= !can_protocol_encode_status(1u, 1u, &running, &kept1, NULL);
    rej &= !can_protocol_encode_status(1u, 1u, &running, &kept1, &kept1);
    rej &= !can_protocol_encode_status(1u, 1u, &bad_nan, &kept1, &kept2);
    rej &= !can_protocol_encode_status(1u, 1u, &bad_i16, &kept1, &kept2);
    rej &= !can_protocol_encode_status(1u, 1u, &bad_stopped_v, &kept1, &kept2);
    rej &= !can_protocol_encode_status(1u, 1u, &bad_pair, &kept1, &kept2);
    check("encode_status rejects invalid inputs/ranges/aliasing and preserves both outputs",
          rej && memcmp(&kept1, &k1_before, sizeof(kept1)) == 0 &&
              memcmp(&kept2, &k2_before, sizeof(kept2)) == 0);
}

int main(void)
{
    check_helpers();
    if (failures > 0)
    {
        printf("Helper checks failed: %u/%u\n", failures, checks);
        return 1;
    }

    if (probe_pending_functions())
    {
        return 2;
    }

    check_status_bitmask();
    check_decode_command();
    check_status_encode_decode();

    printf("Checks: %u, failed: %u\n", checks, failures);
    return failures ? 1 : 0;
}
