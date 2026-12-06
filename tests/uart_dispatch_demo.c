#include "uart_command.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks, failures;
static bool inputs_unchanged = true;
static const PositionControllerConfig config = {
    .kp_position_per_s=0.5f, .kp_speed=2.0f, .ki_speed=8.0f,
    .speeed_limit_rad_s=0.8f, .voltage_limit_v=6.0f, .dt_s=0.01f
};

static bool near(float a, float b) { return fabsf(a-b) < 0.000001f; }
static void check(const char *name, bool pass)
{
    ++checks;
    failures += !pass;
    printf("[%s] %s\n", pass ? "PASS" : "FAIL", name);
}
static MotionApp fresh(void)
{
    MotionApp app={0};
    if (!motion_app_init(&app,&config)) exit(3);
    return app;
}
static MotionApp faulted(void)
{
    MotionApp app=fresh();
    if (!motion_app_set_target(&app,1.0f) ||
        !motion_app_start(&app,0.0f,0.0f,true) ||
        !motion_app_step(&app,0.0f,0.0f,true)) exit(3);
    if (motion_app_step(&app,0.0f,0.0f,false)) exit(3);
    return app;
}
static UartCommandContext healthy(void)
{
    UartCommandContext context = {
        .measured_position_rad=0.0f, .measured_speed_rad_s=0.0f,
        .communication_ok=true, .max_abs_position_mrad=10000
    };
    return context;
}
static UartFrame request(uint8_t command)
{
    UartFrame frame={.command=command};
    return frame;
}
static UartFrame position(const uint8_t bytes[4])
{
    UartFrame frame={.command=UART_COMMAND_SET_POSITION,.payload_length=4};
    memcpy(frame.payload,bytes,4);
    return frame;
}
static UartCommandResult execute(MotionApp *app, const UartFrame *frame,
                                 const UartCommandContext *context)
{
    unsigned char before_frame[sizeof(UartFrame)];
    unsigned char before_context[sizeof(UartCommandContext)];
    if (frame) memcpy(before_frame,frame,sizeof *frame);
    if (context) memcpy(before_context,context,sizeof *context);
    UartCommandResult result=uart_command_execute(app,frame,context);
    if (frame && memcmp(before_frame,frame,sizeof *frame)!=0) inputs_unchanged=false;
    if (context && memcmp(before_context,context,sizeof *context)!=0) inputs_unchanged=false;
    return result;
}

int main(void)
{
    MotionApp app=fresh();
    UartCommandContext context=healthy();
    UartFrame frame=request(UART_COMMAND_STOP);
    /* 全拒绝占位不进入正式验收，避免负向案例制造虚假通过。 */
    if (execute(&app,&frame,&context)!=UART_COMMAND_RESULT_OK) {
        puts("[PENDING] Implement all six branches of uart_command_execute.");
        puts("30 integration checks await implementation.");
        return 2;
    }
    unsigned char before[sizeof app];
    UartCommandResult result;
    const uint8_t positive[]={0xE8,0x03,0x00,0x00};
    const uint8_t negative[]={0x18,0xFC,0xFF,0xFF};
    const uint8_t outside[]={0x11,0x27,0x00,0x00};

    app=fresh();
    frame=position(positive);
    result=execute(&app,&frame,&context);
    check("SET_POSITION saves rad while stopped",
          result==UART_COMMAND_RESULT_OK && app.state==MOTION_STOPPED &&
          near(app.target_position_rad,1.0f) && app.voltage_applied_v==0 &&
          app.controller.speed_integrator.integral_v==0);

    frame=request(UART_COMMAND_START);
    result=execute(&app,&frame,&context);
    check("START enables without running a control tick",
          result==UART_COMMAND_RESULT_OK && app.state==MOTION_RUNNING &&
          near(app.target_position_rad,1.0f) && app.voltage_applied_v==0 &&
          app.controller.speed_integrator.integral_v==0);

    const bool stepped=motion_app_step(&app,0,0,true);
    check("next periodic tick uses the received target",
          stepped && near(app.controller.speed_integrator.integral_v,0.04f) &&
          near(app.voltage_applied_v,1.04f));

    memcpy(before,&app,sizeof app);
    result=execute(&app,&frame,&context);
    check("duplicate START rejected without state change",
          result==UART_COMMAND_RESULT_REJECTED && memcmp(before,&app,sizeof app)==0);

    frame=position(negative);
    result=execute(&app,&frame,&context);
    check("online target change preserves current integral and voltage",
          result==UART_COMMAND_RESULT_OK && app.state==MOTION_RUNNING &&
          near(app.target_position_rad,-1.0f) &&
          near(app.controller.speed_integrator.integral_v,0.04f) &&
          near(app.voltage_applied_v,1.04f));

    frame=request(UART_COMMAND_STOP);
    result=execute(&app,&frame,&context);
    check("STOP clears output and integral while retaining target",
          result==UART_COMMAND_RESULT_OK && app.state==MOTION_STOPPED &&
          app.voltage_applied_v==0 && app.controller.speed_integrator.integral_v==0 &&
          near(app.target_position_rad,-1.0f));

    memcpy(before,&app,sizeof app);
    result=execute(&app,&frame,&context);
    check("repeated STOP accepted", result==UART_COMMAND_RESULT_OK && memcmp(before,&app,sizeof app)==0);

    frame=request(UART_COMMAND_HEARTBEAT);
    result=execute(&app,&frame,&context);
    check("HEARTBEAT accepted without app mutation", result==UART_COMMAND_RESULT_OK && memcmp(before,&app,sizeof app)==0);

    frame=request(UART_COMMAND_GET_STATUS);
    result=execute(&app,&frame,&context);
    check("GET_STATUS accepted without app mutation", result==UART_COMMAND_RESULT_OK && memcmp(before,&app,sizeof app)==0);

    frame=request(0xFF);
    result=execute(&app,&frame,&context);
    check("unknown command invalid without app mutation", result==UART_COMMAND_RESULT_INVALID && memcmp(before,&app,sizeof app)==0);

    frame=request(UART_COMMAND_START);
    frame.payload_length=1;
    result=execute(&app,&frame,&context);
    check("START with payload invalid", result==UART_COMMAND_RESULT_INVALID && memcmp(before,&app,sizeof app)==0);

    frame=position(positive);
    frame.payload_length=3;
    result=execute(&app,&frame,&context);
    check("short position payload invalid", result==UART_COMMAND_RESULT_INVALID && memcmp(before,&app,sizeof app)==0);

    frame=position(outside);
    result=execute(&app,&frame,&context);
    check("out-of-range position invalid", result==UART_COMMAND_RESULT_INVALID && memcmp(before,&app,sizeof app)==0);

    frame=position(positive);
    context.max_abs_position_mrad=0;
    result=execute(&app,&frame,&context);
    check("zero position limit invalid for SET_POSITION", result==UART_COMMAND_RESULT_INVALID && memcmp(before,&app,sizeof app)==0);

    context.max_abs_position_mrad=-10000;
    result=execute(&app,&frame,&context);
    check("negative position limit invalid for SET_POSITION", result==UART_COMMAND_RESULT_INVALID && memcmp(before,&app,sizeof app)==0);

    context=healthy();
    context.communication_ok=false;
    frame=request(UART_COMMAND_START);
    result=execute(&app,&frame,&context);
    check("unhealthy START is rejected, not an invalid request",
          result==UART_COMMAND_RESULT_REJECTED && memcmp(before,&app,sizeof app)==0);

    context=healthy();
    context.measured_position_rad=NAN;
    result=execute(&app,&frame,&context);
    check("START with bad feedback rejected unchanged",
          result==UART_COMMAND_RESULT_REJECTED && memcmp(before,&app,sizeof app)==0);

    app=faulted();
    context=healthy();
    memcpy(before,&app,sizeof app);
    result=execute(&app,&frame,&context);
    check("START cannot bypass latched fault",
          result==UART_COMMAND_RESULT_REJECTED && memcmp(before,&app,sizeof app)==0);

    frame=position(negative);
    result=execute(&app,&frame,&context);
    check("SET_POSITION in fault rejects a different target unchanged",
          result==UART_COMMAND_RESULT_REJECTED && memcmp(before,&app,sizeof app)==0);

    /* 每个故障案例从已知对象开始，避免前项失败影响后面的恢复验证。 */
    app=faulted();
    frame=request(UART_COMMAND_STOP);
    result=execute(&app,&frame,&context);
    check("STOP preserves fault and reason",
          result==UART_COMMAND_RESULT_OK && app.state==MOTION_FAULT &&
          app.fault==MOTION_FAULT_COMM_TIMEOUT && app.voltage_applied_v==0 &&
          app.controller.speed_integrator.integral_v==0);

    frame=request(UART_COMMAND_CLEAR_FAULT);
    context.communication_ok=false;
    memcpy(before,&app,sizeof app);
    result=execute(&app,&frame,&context);
    check("unhealthy CLEAR_FAULT rejected unchanged",
          result==UART_COMMAND_RESULT_REJECTED && memcmp(before,&app,sizeof app)==0);

    context=healthy();
    result=execute(&app,&frame,&context);
    check("healthy CLEAR_FAULT returns stopped without auto-start",
          result==UART_COMMAND_RESULT_OK && app.state==MOTION_STOPPED &&
          app.fault==MOTION_FAULT_NONE && near(app.target_position_rad,1.0f) &&
          app.voltage_applied_v==0 && app.controller.speed_integrator.integral_v==0);

    memcpy(before,&app,sizeof app);
    result=execute(&app,&frame,&context);
    check("CLEAR_FAULT while stopped rejected unchanged",
          result==UART_COMMAND_RESULT_REJECTED && memcmp(before,&app,sizeof app)==0);

    frame=request(UART_COMMAND_START);
    result=execute(&app,&frame,&context);
    check("new START after clear enters running",
          result==UART_COMMAND_RESULT_OK && app.state==MOTION_RUNNING &&
          app.voltage_applied_v==0 && app.controller.speed_integrator.integral_v==0);

    context.communication_ok=false;
    context.measured_position_rad=NAN;
    context.measured_speed_rad_s=INFINITY;
    context.max_abs_position_mrad=0;
    frame=request(UART_COMMAND_STOP);
    result=execute(&app,&frame,&context);
    check("STOP independent of feedback health and position limit",
          result==UART_COMMAND_RESULT_OK && app.state==MOTION_STOPPED &&
          app.voltage_applied_v==0 && app.controller.speed_integrator.integral_v==0);

    context=healthy();
    result=execute(NULL,&frame,&context);
    check("null app invalid",result==UART_COMMAND_RESULT_INVALID);

    memcpy(before,&app,sizeof app);
    result=execute(&app,NULL,&context);
    check("null frame invalid without app mutation", result==UART_COMMAND_RESULT_INVALID && memcmp(before,&app,sizeof app)==0);

    result=execute(&app,&frame,NULL);
    check("null context invalid without app mutation", result==UART_COMMAND_RESULT_INVALID && memcmp(before,&app,sizeof app)==0);

    /* 字节流 -> 分帧 -> 命令分发；没有真实 UART 或周期反馈传输。 */
    const uint8_t wire[]={
        0xAA,0x55,0x01,0x04,0x02,0x03,0xE8,0x03,0x00,0x00,0xC0,0x8A,
        0xAA,0x55,0x01,0x00,0x01,0x01,0x64,0xD1
    };
    UartStreamParser parser={0};
    app=fresh();
    unsigned frames=0;
    bool pipeline_ok=true;
    for (size_t i=0;i<sizeof wire;++i) {
        if (uart_protocol_stream_feed(&parser,wire[i],&frame)) {
            ++frames;
            pipeline_ok &= execute(&app,&frame,&context)==UART_COMMAND_RESULT_OK;
        }
    }
    check("wire position then START reaches running at received target",
          pipeline_ok && frames==2 && app.state==MOTION_RUNNING &&
          near(app.target_position_rad,1.0f) && app.voltage_applied_v==0 &&
          app.controller.speed_integrator.integral_v==0);

    check("all frame/context inputs remain unchanged", inputs_unchanged);
    printf("Checks: %u, failed: %u\n",checks,failures);
    return failures ? 1 : 0;
}

