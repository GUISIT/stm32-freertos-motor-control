#include "can_command.h"
#include "uart_command.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static unsigned checks = 0;
static unsigned failures = 0;

static const PositionControllerConfig kConfig = {
    .kp_position_per_s = 0.5f,
    .kp_speed = 2.0f,
    .ki_speed = 8.0f,
    .speeed_limit_rad_s = 0.8f,
    .voltage_limit_v = 6.0f,
    .dt_s = 0.01f
};

static void check(const char *name, bool ok)
{
    ++checks;
    if (!ok)
    {
        ++failures;
    }
    printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
}

static bool float_near(float a, float b, float eps)
{
    return isfinite(a) && isfinite(b) && fabsf(a - b) <= eps;
}

static CanFrame make_simple_frame(uint16_t base_id, uint8_t node_id, uint8_t seq)
{
    CanFrame frame = {0};
    frame.std_id = (uint16_t)(base_id + node_id);
    frame.dlc = CAN_DLC_SIMPLE_CMD;
    frame.data[0] = seq;
    return frame;
}

static CanFrame make_pos_frame(uint8_t node_id, uint8_t seq, int32_t mrad)
{
    CanFrame frame = {0};
    frame.std_id = (uint16_t)(CAN_ID_BASE_SET_POSITION + node_id);
    frame.dlc = CAN_DLC_SET_POSITION;
    frame.data[0] = seq;
    can_protocol_write_i32_le(&frame.data[1], mrad);
    return frame;
}

static UartFrame make_uart_simple(uint8_t cmd, uint8_t seq)
{
    UartFrame frame = {0};
    frame.sequence = seq;
    frame.command = cmd;
    frame.payload_length = 0u;
    return frame;
}

static UartFrame make_uart_pos(uint8_t seq, int32_t mrad)
{
    UartFrame frame = {0};
    frame.sequence = seq;
    frame.command = UART_COMMAND_SET_POSITION;
    frame.payload_length = 4u;
    can_protocol_write_i32_le(&frame.payload[0], mrad);
    return frame;
}

static bool probe_pending(void)
{
    MotionApp app = {0};
    if (!motion_app_init(&app, &kConfig))
    {
        return false;
    }
    CanCommandContext ctx = {
        .measured_position_rad = 0.0f,
        .measured_speed_rad_s = 0.0f,
        .communication_ok = true,
        .max_abs_position_mrad = 10000
    };
    CanFrame req = make_simple_frame(CAN_ID_BASE_HEARTBEAT, 1u, 0x01u);
    CanFrame replies[CAN_COMMAND_MAX_REPLIES];
    memset(replies, 0xA5, sizeof(replies));
    CanFrame before[CAN_COMMAND_MAX_REPLIES];
    memcpy(before, replies, sizeof(replies));
    size_t count = 99u;
    if (!can_command_process_frame(1u, &app, &req, &ctx, replies, &count) &&
        count == 99u && memcmp(replies, before, sizeof(replies)) == 0)
    {
        printf("[PENDING] can_command_process_frame 尚未实现 (exit 2 = PENDING)\n");
        return true;
    }
    return false;
}

static bool apps_match(const MotionApp *a, const MotionApp *b)
{
    return a->state == b->state &&
           a->fault == b->fault &&
           float_near(a->target_position_rad, b->target_position_rad, 1e-6f) &&
           float_near(a->voltage_applied_v, b->voltage_applied_v, 1e-6f) &&
           float_near(a->controller.speed_integrator.integral_v, b->controller.speed_integrator.integral_v, 1e-6f) &&
           a->sample.feedback_valid == b->sample.feedback_valid;
}

static void check_can_commands_and_guardrails(void)
{
    const uint8_t node = 2u;
    MotionApp app = {0};
    if (!motion_app_init(&app, &kConfig))
    {
        check("init MotionApp for CAN tests", false);
        return;
    }
    CanCommandContext ctx = {
        .measured_position_rad = 0.25f,
        .measured_speed_rad_s = -0.10f,
        .communication_ok = true,
        .max_abs_position_mrad = 10000
    };
    CanFrame replies[CAN_COMMAND_MAX_REPLIES];
    size_t count = 0u;

    /* 1. SET_POSITION +1.5 rad */
    CanFrame req = make_pos_frame(node, 0x10u, 1500);
    bool ok = can_command_process_frame(node, &app, &req, &ctx, replies, &count);
    check("SET_POSITION returns 1 OK ACK and updates target",
          ok && count == 1u &&
              replies[0].std_id == (uint16_t)(CAN_ID_BASE_ACK + node) &&
              replies[0].dlc == CAN_DLC_ACK &&
              replies[0].data[0] == 0x10u &&
              replies[0].data[1] == (uint8_t)CAN_COMMAND_SET_POSITION &&
              replies[0].data[2] == (uint8_t)CAN_ACK_STATUS_OK &&
              float_near(app.target_position_rad, 1.5f, 1e-6f));

    /* 2. START */
    req = make_simple_frame(CAN_ID_BASE_START, node, 0x11u);
    ok = can_command_process_frame(node, &app, &req, &ctx, replies, &count);
    check("START returns 1 OK ACK and enters RUNNING",
          ok && count == 1u &&
              replies[0].data[0] == 0x11u &&
              replies[0].data[1] == (uint8_t)CAN_COMMAND_START &&
              replies[0].data[2] == (uint8_t)CAN_ACK_STATUS_OK &&
              app.state == MOTION_RUNNING);

    /* 3. Duplicate START -> REJECTED without changing app */
    MotionApp before_app = app;
    req = make_simple_frame(CAN_ID_BASE_START, node, 0x12u);
    ok = can_command_process_frame(node, &app, &req, &ctx, replies, &count);
    check("duplicate START returns REJECTED ACK unchanged",
          ok && count == 1u &&
              replies[0].data[2] == (uint8_t)CAN_ACK_STATUS_REJECTED &&
              memcmp(&app, &before_app, sizeof(app)) == 0);

    /* 4. Step once then GET_STATUS returns 2 frames (STATUS_1 + STATUS_2) */
    check("step advances RUNNING app", motion_app_step(&app, 0.25f, -0.10f, true));
    before_app = app;
    req = make_simple_frame(CAN_ID_BASE_GET_STATUS, node, 0x2Au);
    ok = can_command_process_frame(node, &app, &req, &ctx, replies, &count);
    uint8_t out_seq = 0u;
    MotionStatus decoded = {0};
    check("GET_STATUS returns 2 valid STATUS frames without modifying app",
          ok && count == 2u &&
              memcmp(&app, &before_app, sizeof(app)) == 0 &&
              can_protocol_decode_status(node, &replies[0], &replies[1], &out_seq, &decoded) &&
              out_seq == 0x2Au &&
              decoded.state == MOTION_RUNNING &&
              decoded.fault == MOTION_FAULT_NONE &&
              decoded.feedback_valid == true &&
              float_near(decoded.target_position_rad, 1.5f, 1e-3f) &&
              float_near(decoded.measured_position_rad, 0.25f, 1e-3f) &&
              float_near(decoded.measured_speed_rad_s, -0.10f, 1e-3f) &&
              float_near(decoded.voltage_applied_v, app.voltage_applied_v, 2e-3f));

    /* 5. HEARTBEAT does not alter app */
    req = make_simple_frame(CAN_ID_BASE_HEARTBEAT, node, 0x33u);
    ok = can_command_process_frame(node, &app, &req, &ctx, replies, &count);
    check("HEARTBEAT returns OK ACK and preserves app",
          ok && count == 1u &&
              replies[0].data[1] == (uint8_t)CAN_COMMAND_HEARTBEAT &&
              replies[0].data[2] == (uint8_t)CAN_ACK_STATUS_OK &&
              memcmp(&app, &before_app, sizeof(app)) == 0);

    /* 6. Invalid frames (wrong node, extended, bad DLC, out-of-range) have zero side effects */
    CanFrame kept_replies[CAN_COMMAND_MAX_REPLIES];
    memset(kept_replies, 0xA5, sizeof(kept_replies));
    CanFrame before_replies[CAN_COMMAND_MAX_REPLIES];
    memcpy(before_replies, kept_replies, sizeof(kept_replies));
    size_t kept_count = 77u;

    CanFrame wrong_node = make_simple_frame(CAN_ID_BASE_STOP, 3u, 0x40u);
    CanFrame ext_frame = make_simple_frame(CAN_ID_BASE_STOP, node, 0x41u);
    ext_frame.is_extended = true;
    CanFrame bad_dlc = make_simple_frame(CAN_ID_BASE_STOP, node, 0x42u);
    bad_dlc.dlc = 2u;
    CanFrame out_of_range = make_pos_frame(node, 0x43u, 10001);

    bool rejected_all = true;
    rejected_all &= !can_command_process_frame(node, &app, &wrong_node, &ctx, kept_replies, &kept_count);
    rejected_all &= !can_command_process_frame(node, &app, &ext_frame, &ctx, kept_replies, &kept_count);
    rejected_all &= !can_command_process_frame(node, &app, &bad_dlc, &ctx, kept_replies, &kept_count);
    rejected_all &= !can_command_process_frame(node, &app, &out_of_range, &ctx, kept_replies, &kept_count);
    rejected_all &= !can_command_process_frame(node, &app, &kept_replies[0], &ctx, kept_replies, &kept_count);
    rejected_all &= !can_command_process_frame(node, NULL, &req, &ctx, kept_replies, &kept_count);
    rejected_all &= !can_command_process_frame(node, &app, NULL, &ctx, kept_replies, &kept_count);
    rejected_all &= !can_command_process_frame(node, &app, &req, NULL, kept_replies, &kept_count);
    rejected_all &= !can_command_process_frame(node, &app, &req, &ctx, NULL, &kept_count);
    rejected_all &= !can_command_process_frame(node, &app, &req, &ctx, kept_replies, NULL);
    check("invalid/foreign frames & bad args rejected with zero app/output side effects",
          rejected_all &&
              kept_count == 77u &&
              memcmp(kept_replies, before_replies, sizeof(kept_replies)) == 0 &&
              memcmp(&app, &before_app, sizeof(app)) == 0);

    /* 7. STOP clears output & integral, enters STOPPED */
    req = make_simple_frame(CAN_ID_BASE_STOP, node, 0x50u);
    ok = can_command_process_frame(node, &app, &req, &ctx, replies, &count);
    check("STOP returns OK ACK and zeroes voltage/integral",
          ok && count == 1u &&
              replies[0].data[1] == (uint8_t)CAN_COMMAND_STOP &&
              replies[0].data[2] == (uint8_t)CAN_ACK_STATUS_OK &&
              app.state == MOTION_STOPPED &&
              app.voltage_applied_v == 0.0f &&
              app.controller.speed_integrator.integral_v == 0.0f);
}

static void check_uart_can_semantic_parity(void)
{
    const uint8_t node = 1u;
    MotionApp uart_app = {0};
    MotionApp can_app = {0};
    if (!motion_app_init(&uart_app, &kConfig) || !motion_app_init(&can_app, &kConfig))
    {
        check("init paired apps for UART/CAN parity", false);
        return;
    }

    UartCommandContext u_ctx = {
        .measured_position_rad = 0.0f,
        .measured_speed_rad_s = 0.0f,
        .communication_ok = true,
        .max_abs_position_mrad = 10000
    };
    CanCommandContext c_ctx = {
        .measured_position_rad = 0.0f,
        .measured_speed_rad_s = 0.0f,
        .communication_ok = true,
        .max_abs_position_mrad = 10000
    };
    UartFrame u_req, u_rep;
    CanFrame c_req, c_reps[CAN_COMMAND_MAX_REPLIES];
    size_t c_cnt = 0u;

    /* Step 1: SET_POSITION(+1.0 rad) */
    u_req = make_uart_pos(1u, 1000);
    c_req = make_pos_frame(node, 1u, 1000);
    bool ok = uart_command_process_request(&uart_app, &u_req, &u_ctx, &u_rep) &&
              can_command_process_frame(node, &can_app, &c_req, &c_ctx, c_reps, &c_cnt);
    check("parity: SET_POSITION(+1.0 rad) matches across UART and CAN",
          ok && u_rep.payload[1] == UART_ACK_STATUS_OK &&
              c_cnt == 1u && c_reps[0].data[2] == (uint8_t)CAN_ACK_STATUS_OK &&
              apps_match(&uart_app, &can_app));

    /* Step 2: START + 2 control steps */
    u_req = make_uart_simple(UART_COMMAND_START, 2u);
    c_req = make_simple_frame(CAN_ID_BASE_START, node, 2u);
    ok = uart_command_process_request(&uart_app, &u_req, &u_ctx, &u_rep) &&
         can_command_process_frame(node, &can_app, &c_req, &c_ctx, c_reps, &c_cnt) &&
         motion_app_step(&uart_app, 0.1f, 0.2f, true) &&
         motion_app_step(&can_app, 0.1f, 0.2f, true) &&
         motion_app_step(&uart_app, 0.2f, 0.3f, true) &&
         motion_app_step(&can_app, 0.2f, 0.3f, true);
    check("parity: START + two steps keep identical MotionApp state",
          ok && u_rep.payload[1] == UART_ACK_STATUS_OK &&
              c_cnt == 1u && c_reps[0].data[2] == (uint8_t)CAN_ACK_STATUS_OK &&
              apps_match(&uart_app, &can_app));

    /* Step 3: GET_STATUS comparison (within CAN 1 mrad / 1 mV quantization) */
    u_req = make_uart_simple(UART_COMMAND_GET_STATUS, 3u);
    c_req = make_simple_frame(CAN_ID_BASE_GET_STATUS, node, 3u);
    ok = uart_command_process_request(&uart_app, &u_req, &u_ctx, &u_rep) &&
         can_command_process_frame(node, &can_app, &c_req, &c_ctx, c_reps, &c_cnt);
    uint8_t c_seq = 0u;
    MotionStatus c_status = {0};
    MotionStatus u_status = {0};
    ok = ok && c_cnt == 2u &&
         motion_app_get_status(&uart_app, &u_status) &&
         can_protocol_decode_status(node, &c_reps[0], &c_reps[1], &c_seq, &c_status);
    check("parity: GET_STATUS telemetry agrees within 1 mrad / 1 mV quantization",
          ok && c_seq == 3u &&
              c_status.state == u_status.state &&
              c_status.fault == u_status.fault &&
              c_status.feedback_valid == u_status.feedback_valid &&
              float_near(c_status.target_position_rad, u_status.target_position_rad, 1e-3f) &&
              float_near(c_status.measured_position_rad, u_status.measured_position_rad, 1e-3f) &&
              float_near(c_status.measured_speed_rad_s, u_status.measured_speed_rad_s, 1e-3f) &&
              float_near(c_status.voltage_requested_v, u_status.voltage_requested_v, 1e-3f) &&
              float_near(c_status.voltage_applied_v, u_status.voltage_applied_v, 1e-3f));

    /* Step 4: Inject COMM_TIMEOUT fault, verify START & SET_POSITION rejected on both */
    ok = !motion_app_step(&uart_app, 0.2f, 0.3f, false) &&
         !motion_app_step(&can_app, 0.2f, 0.3f, false);
    u_req = make_uart_simple(UART_COMMAND_START, 4u);
    c_req = make_simple_frame(CAN_ID_BASE_START, node, 4u);
    ok = ok &&
         uart_command_process_request(&uart_app, &u_req, &u_ctx, &u_rep) &&
         can_command_process_frame(node, &can_app, &c_req, &c_ctx, c_reps, &c_cnt) &&
         u_rep.payload[1] == UART_ACK_STATUS_REJECTED &&
         c_cnt == 1u && c_reps[0].data[2] == (uint8_t)CAN_ACK_STATUS_REJECTED;

    u_req = make_uart_pos(5u, -1000);
    c_req = make_pos_frame(node, 5u, -1000);
    ok = ok &&
         uart_command_process_request(&uart_app, &u_req, &u_ctx, &u_rep) &&
         can_command_process_frame(node, &can_app, &c_req, &c_ctx, c_reps, &c_cnt) &&
         u_rep.payload[1] == UART_ACK_STATUS_REJECTED &&
         c_cnt == 1u && c_reps[0].data[2] == (uint8_t)CAN_ACK_STATUS_REJECTED;
    check("parity: fault latch rejects START and SET_POSITION equally on UART and CAN",
          ok && apps_match(&uart_app, &can_app) &&
              uart_app.state == MOTION_FAULT &&
              uart_app.fault == MOTION_FAULT_COMM_TIMEOUT &&
              float_near(uart_app.target_position_rad, 1.0f, 1e-6f));

    /* Step 5: CLEAR_FAULT -> STOPPED -> START -> STOP */
    u_req = make_uart_simple(UART_COMMAND_CLEAR_FAULT, 6u);
    c_req = make_simple_frame(CAN_ID_BASE_CLEAR_FAULT, node, 6u);
    ok = uart_command_process_request(&uart_app, &u_req, &u_ctx, &u_rep) &&
         can_command_process_frame(node, &can_app, &c_req, &c_ctx, c_reps, &c_cnt) &&
         u_rep.payload[1] == UART_ACK_STATUS_OK &&
         c_reps[0].data[2] == (uint8_t)CAN_ACK_STATUS_OK &&
         apps_match(&uart_app, &can_app) &&
         uart_app.state == MOTION_STOPPED;

    u_req = make_uart_simple(UART_COMMAND_START, 7u);
    c_req = make_simple_frame(CAN_ID_BASE_START, node, 7u);
    ok = ok &&
         uart_command_process_request(&uart_app, &u_req, &u_ctx, &u_rep) &&
         can_command_process_frame(node, &can_app, &c_req, &c_ctx, c_reps, &c_cnt) &&
         u_rep.payload[1] == UART_ACK_STATUS_OK &&
         c_reps[0].data[2] == (uint8_t)CAN_ACK_STATUS_OK &&
         apps_match(&uart_app, &can_app) &&
         uart_app.state == MOTION_RUNNING;

    u_req = make_uart_simple(UART_COMMAND_STOP, 8u);
    c_req = make_simple_frame(CAN_ID_BASE_STOP, node, 8u);
    ok = ok &&
         uart_command_process_request(&uart_app, &u_req, &u_ctx, &u_rep) &&
         can_command_process_frame(node, &can_app, &c_req, &c_ctx, c_reps, &c_cnt) &&
         u_rep.payload[1] == UART_ACK_STATUS_OK &&
         c_reps[0].data[2] == (uint8_t)CAN_ACK_STATUS_OK &&
         apps_match(&uart_app, &can_app) &&
         uart_app.state == MOTION_STOPPED;
    check("parity: CLEAR_FAULT -> START -> STOP recovery identical on UART and CAN", ok);
}

int main(void)
{
    if (probe_pending())
    {
        return 2;
    }

    check_can_commands_and_guardrails();
    check_uart_can_semantic_parity();

    printf("Checks: %u, failed: %u\n", checks, failures);
    return failures ? 1 : 0;
}
