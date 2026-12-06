#include "comm_watchdog.h"
#include "uart_command.h"
#include <stdio.h>
#include <string.h>

static const uint8_t wire_query[]={0xAA,0x55,0x01,0x00,0x2A,0x06,0x9F,0x7B};
static const uint8_t wire_start[]={0xAA,0x55,0x01,0x00,0x01,0x01,0x64,0xD1};
static const uint8_t wire_heartbeat[]={0xAA,0x55,0x01,0x00,0x03,0x05,0x82,0xF7};
static const uint8_t wire_unknown[]={0xAA,0x55,0x01,0x00,0x2A,0xFF,0xA9,0x05};

static unsigned checks,failures;
static void check(const char *name,bool ok)
{
    ++checks;
    failures+=!ok;
    printf("[%s] %s\n",ok ? "PASS" : "FAIL",name);
}
/* 测试驱动约定：完整合法请求(OK/REJECTED)保活，INVALID/坏帧/响应不保活。
 * 只用于顺序主机测试；控制tick先检查到期，再处理之后到达的新消息。
 */
static bool deliver(CommWatchdog *watchdog,MotionApp *app,
                    const uint8_t *bytes,size_t length,uint32_t now)
{
    UartFrame request={0},reply={0};
    if(!uart_protocol_decode_frame(bytes,length,&request)) return false;
    UartCommandContext context={
        .measured_position_rad=0,.measured_speed_rad_s=0,
        .communication_ok=comm_watchdog_is_healthy(watchdog,now),
        .max_abs_position_mrad=10000
    };
    if(!uart_command_process_request(app,&request,&context,&reply)) return false;
    bool valid=reply.command==UART_RESPONSE_STATUS ||
               (reply.command==UART_RESPONSE_ACK && reply.payload_length==2 &&
                (reply.payload[1]==UART_ACK_STATUS_OK ||
                 reply.payload[1]==UART_ACK_STATUS_REJECTED));
    return valid && comm_watchdog_mark_valid(watchdog,now);
}
int main(void)
{
    CommWatchdog watchdog={0};
    if(!comm_watchdog_init(&watchdog,500) ||
       !comm_watchdog_mark_valid(&watchdog,1000) ||
       !comm_watchdog_is_healthy(&watchdog,1000)){
        puts("[PENDING] Implement all three comm_watchdog functions.");
        puts("26 checks prepared; 0 executed.");
        return 2;
    }
    bool ok=comm_watchdog_init(&watchdog,500);
    check("init has timeout but no valid message",ok && watchdog.timeout_ms==500 &&
          watchdog.last_valid_ms==0 && !watchdog.has_valid_message);
    check("no first packet is unhealthy independent of uptime",
          !comm_watchdog_is_healthy(&watchdog,0) && !comm_watchdog_is_healthy(&watchdog,123456));
    ok=comm_watchdog_mark_valid(&watchdog,1000);
    check("mark records time and preserves timeout",ok && watchdog.last_valid_ms==1000 &&
          watchdog.has_valid_message && watchdog.timeout_ms==500);
    check("same timestamp is healthy",comm_watchdog_is_healthy(&watchdog,1000));
    check("timeout minus one is healthy",comm_watchdog_is_healthy(&watchdog,1499));
    check("exact timeout is unhealthy",!comm_watchdog_is_healthy(&watchdog,1500));
    check("past timeout is unhealthy",!comm_watchdog_is_healthy(&watchdog,1600));

    unsigned char before[sizeof watchdog];
    memcpy(before,&watchdog,sizeof watchdog);
    for(unsigned i=0;i<20;++i) (void)comm_watchdog_is_healthy(&watchdog,1200+i);
    check("health queries are read only",memcmp(before,&watchdog,sizeof watchdog)==0);
    ok=comm_watchdog_mark_valid(&watchdog,1600);
    check("new valid message restores communication health",ok &&
          watchdog.last_valid_ms==1600 && comm_watchdog_is_healthy(&watchdog,1600));
    check("refreshed timeout minus one is healthy",comm_watchdog_is_healthy(&watchdog,2099));
    check("refreshed exact timeout is unhealthy",!comm_watchdog_is_healthy(&watchdog,2100));

    ok=comm_watchdog_init(&watchdog,500) &&
       comm_watchdog_mark_valid(&watchdog,UINT32_MAX-99u);
    check("uint32 wrap continues through zero",ok && comm_watchdog_is_healthy(&watchdog,0));
    check("wrapped elapsed 499 is healthy",comm_watchdog_is_healthy(&watchdog,399));
    check("wrapped elapsed 500 is unhealthy",!comm_watchdog_is_healthy(&watchdog,400));
    ok=comm_watchdog_init(&watchdog,500);
    check("reinit clears old history",ok && watchdog.last_valid_ms==0 &&
          !watchdog.has_valid_message && !comm_watchdog_is_healthy(&watchdog,0));

    memcpy(before,&watchdog,sizeof watchdog);
    ok=comm_watchdog_init(&watchdog,0);
    check("zero timeout rejected unchanged",!ok && memcmp(before,&watchdog,sizeof watchdog)==0);
    ok=comm_watchdog_init(&watchdog,COMM_WATCHDOG_MAX_TIMEOUT_MS+1u);
    check("timeout above max rejected unchanged",!ok && memcmp(before,&watchdog,sizeof watchdog)==0);
    ok=comm_watchdog_init(&watchdog,COMM_WATCHDOG_MAX_TIMEOUT_MS) &&
       comm_watchdog_mark_valid(&watchdog,0);
    check("maximum timeout endpoints",ok &&
          comm_watchdog_is_healthy(&watchdog,COMM_WATCHDOG_MAX_TIMEOUT_MS-1u) &&
          !comm_watchdog_is_healthy(&watchdog,COMM_WATCHDOG_MAX_TIMEOUT_MS));
    check("NULL arguments are safe",!comm_watchdog_init(NULL,500) &&
          !comm_watchdog_mark_valid(NULL,0) && !comm_watchdog_is_healthy(NULL,0));
    ok=comm_watchdog_init(&watchdog,1) && comm_watchdog_mark_valid(&watchdog,42);
    check("one millisecond timeout",ok && comm_watchdog_is_healthy(&watchdog,42) &&
          !comm_watchdog_is_healthy(&watchdog,43));

    CommWatchdog other={0};
    if(!comm_watchdog_init(&other,500)) return 3;
    unsigned char before_other[sizeof other];
    memcpy(before_other,&other,sizeof other);
    ok=comm_watchdog_mark_valid(&watchdog,50);
    check("sessions are independent",ok && memcmp(before_other,&other,sizeof other)==0);

    const PositionControllerConfig config={
        .kp_position_per_s=.5f,.kp_speed=2,.ki_speed=8,
        .speeed_limit_rad_s=.8f,.voltage_limit_v=6,.dt_s=.01f
    };
    MotionApp app={0};
    if(!motion_app_init(&app,&config) || !comm_watchdog_init(&watchdog,500)) return 3;
    ok=deliver(&watchdog,&app,wire_query,sizeof wire_query,1000);
    check("first valid query establishes health without starting motion",ok &&
          comm_watchdog_is_healthy(&watchdog,1000) && app.state==MOTION_STOPPED);

    uint8_t corrupt[sizeof wire_query];
    memcpy(corrupt,wire_query,sizeof corrupt);
    corrupt[sizeof corrupt-1]^=1u;
    bool bad_crc=deliver(&watchdog,&app,corrupt,sizeof corrupt,1400);
    bool unknown=deliver(&watchdog,&app,wire_unknown,sizeof wire_unknown,1400);
    check("bad CRC and INVALID command do not keep alive",!bad_crc && !unknown &&
          watchdog.last_valid_ms==1000 && !comm_watchdog_is_healthy(&watchdog,1500));

    if(!deliver(&watchdog,&app,wire_query,sizeof wire_query,1600) ||
       !motion_app_set_target(&app,1) ||
       !deliver(&watchdog,&app,wire_start,sizeof wire_start,1601) ||
       !motion_app_step(&app,0,0,true)) return 3;
    float integral=app.controller.speed_integrator.integral_v;
    ok=deliver(&watchdog,&app,wire_start,sizeof wire_start,1800);
    check("valid but REJECTED duplicate START refreshes time without resetting PI",ok &&
          watchdog.last_valid_ms==1800 && app.state==MOTION_RUNNING &&
          app.controller.speed_integrator.integral_v==integral);

    bool healthy=comm_watchdog_is_healthy(&watchdog,2300);
    ok=motion_app_step(&app,0,0,healthy);
    check("deadline drives existing fault and zero output",!healthy && !ok &&
          app.state==MOTION_FAULT && app.fault==MOTION_FAULT_COMM_TIMEOUT &&
          app.voltage_applied_v==0 && app.sample.voltage_requested_v==0 &&
          app.controller.speed_integrator.integral_v==0);

    ok=deliver(&watchdog,&app,wire_heartbeat,sizeof wire_heartbeat,2350);
    bool still_faulted=app.state==MOTION_FAULT && app.fault==MOTION_FAULT_COMM_TIMEOUT;
    bool healthy_again=comm_watchdog_is_healthy(&watchdog,2350);
    bool cleared=motion_app_clear_fault(&app,0,0,healthy_again);
    bool stopped=app.state==MOTION_STOPPED;
    bool restarted=deliver(&watchdog,&app,wire_start,sizeof wire_start,2351);
    check("new packet restores health but explicit clear and START are still required",
          ok && healthy_again && still_faulted && cleared && stopped &&
          restarted && app.state==MOTION_RUNNING && app.voltage_applied_v==0);

    printf("Checks: %u, failed: %u\n",checks,failures);
    return failures ? 1 : 0;
}
