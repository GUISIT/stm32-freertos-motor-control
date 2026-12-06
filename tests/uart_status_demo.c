#include "uart_command.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const uint8_t wire_stopped[]={0xAA,0x55,0x01,0x17,0x2A,0x81,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xF0,0xDB};
static const uint8_t wire_running[]={0xAA,0x55,0x01,0x17,0x2A,0x81,0x01,0x00,0x01,0x00,0x00,0x80,0x3F,0x00,0x00,0x00,0xBF,0x00,0x00,0x80,0x3E,0xCD,0xCC,0xCC,0x3F,0x00,0x00,0x80,0x3F,0x6B,0x0E};
static const uint8_t wire_comm[]={0xAA,0x55,0x01,0x17,0x2A,0x81,0x02,0x01,0x01,0x00,0x00,0x80,0x3F,0x00,0x00,0x00,0x3F,0x00,0x00,0x80,0xBE,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x17,0xBF};
static const uint8_t wire_feedback[]={0xAA,0x55,0x01,0x17,0x2A,0x81,0x02,0x02,0x00,0x00,0x00,0x00,0xC0,0x00,0x00,0x00,0xBF,0x00,0x00,0x80,0x3E,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x35,0x6E};
static const uint8_t wire_control[]={0xAA,0x55,0x01,0x17,0x2A,0x81,0x02,0x03,0x01,0x00,0x00,0x40,0x40,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xE3,0xF1};
static const uint8_t wire_negative_zero[]={0xAA,0x55,0x01,0x17,0x2A,0x81,0x00,0x00,0x01,0x00,0x00,0x00,0x80,0x00,0x00,0x00,0x80,0x00,0x00,0x00,0x80,0x00,0x00,0x00,0x80,0x00,0x00,0x00,0x80,0x44,0x47};
static const uint8_t wire_actual_tick[]={0xAA,0x55,0x01,0x17,0x2A,0x81,0x01,0x00,0x01,0x00,0x00,0x80,0x3F,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xB8,0x1E,0x85,0x3F,0xB8,0x1E,0x85,0x3F,0x4C,0x0A};
static const uint8_t wire_actual_fault[]={0xAA,0x55,0x01,0x17,0x2A,0x81,0x02,0x02,0x00,0x00,0x00,0x80,0x3F,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xF4,0xFA};
static const uint8_t wire_request_query[]={0xAA,0x55,0x01,0x00,0x2A,0x06,0x9F,0x7B};
static const uint8_t wire_request_position[]={0xAA,0x55,0x01,0x04,0x02,0x03,0xE8,0x03,0x00,0x00,0xC0,0x8A};
static const uint8_t wire_request_start[]={0xAA,0x55,0x01,0x00,0x01,0x01,0x64,0xD1};
static const uint8_t wire_request_bad_query[]={0xAA,0x55,0x01,0x01,0x2A,0x06,0x00,0x48,0x26};
static const uint8_t wire_request_unknown[]={0xAA,0x55,0x01,0x00,0x2A,0xFF,0xA9,0x05};
static const uint8_t wire_ack_position[]={0xAA,0x55,0x01,0x02,0x02,0x80,0x03,0x00,0x52,0x8C};
static const uint8_t wire_ack_start[]={0xAA,0x55,0x01,0x02,0x01,0x80,0x01,0x00,0xEC,0x71};
static const uint8_t wire_ack_bad_query[]={0xAA,0x55,0x01,0x02,0x2A,0x80,0x06,0x01,0x0B,0xD1};
static const uint8_t wire_ack_unknown[]={0xAA,0x55,0x01,0x02,0x2A,0x80,0xFF,0x01,0x52,0x78};
static const uint8_t wire_running_seq0[]={0xAA,0x55,0x01,0x17,0x00,0x81,0x01,0x00,0x01,0x00,0x00,0x80,0x3F,0x00,0x00,0x00,0xBF,0x00,0x00,0x80,0x3E,0xCD,0xCC,0xCC,0x3F,0x00,0x00,0x80,0x3F,0x69,0xBF};
static const uint8_t wire_running_seqff[]={0xAA,0x55,0x01,0x17,0xFF,0x81,0x01,0x00,0x01,0x00,0x00,0x80,0x3F,0x00,0x00,0x00,0xBF,0x00,0x00,0x80,0x3E,0xCD,0xCC,0xCC,0x3F,0x00,0x00,0x80,0x3F,0xDA,0xE7};

static unsigned checks,failures;
static const PositionControllerConfig config={
    .kp_position_per_s=.5f,.kp_speed=2,.ki_speed=8,
    .speeed_limit_rad_s=.8f,.voltage_limit_v=6,.dt_s=.01f
};
static void check(const char *name,bool ok)
{
    ++checks;
    failures+=!ok;
    printf("[%s] %s\n",ok ? "PASS" : "FAIL",name);
}
static UartFrame query(uint8_t sequence)
{
    UartFrame request={.sequence=sequence,.command=UART_COMMAND_GET_STATUS};
    return request;
}
static UartCommandContext healthy(void)
{
    UartCommandContext context={
        .measured_position_rad=0,.measured_speed_rad_s=0,
        .communication_ok=true,.max_abs_position_mrad=10000
    };
    return context;
}
static bool good_status(const UartFrame *request,const MotionStatus *snapshot,
                        const uint8_t *golden,size_t golden_size)
{
    unsigned char before_request[sizeof *request],before_status[sizeof *snapshot];
    memcpy(before_request,request,sizeof *request);
    memcpy(before_status,snapshot,sizeof *snapshot);
    UartFrame reply;
    memset(&reply,0xA5,sizeof reply);
    bool built=uart_command_build_status(request,snapshot,&reply);
    uint8_t data[UART_PROTOCOL_MAX_FRAME];
    memset(data,0xA5,sizeof data);
    size_t size=1234;
    bool encoded=built && uart_protocol_encode_frame(&reply,data,sizeof data,&size);
    bool unused_zero=true;
    for(size_t i=23;i<sizeof reply.payload;++i) unused_zero &= reply.payload[i]==0;
    UartFrame decoded={0};
    return encoded && size==golden_size && memcmp(data,golden,golden_size)==0 &&
           reply.sequence==request->sequence && reply.command==UART_RESPONSE_STATUS &&
           reply.payload_length==23 && unused_zero &&
           uart_protocol_decode_frame(data,size,&decoded) &&
           decoded.command==UART_RESPONSE_STATUS && decoded.sequence==request->sequence &&
           decoded.payload_length==23 && memcmp(decoded.payload,golden+6,23)==0 &&
           memcmp(before_request,request,sizeof *request)==0 &&
           memcmp(before_status,snapshot,sizeof *snapshot)==0;
}
static bool bad_status(const UartFrame *request,const MotionStatus *snapshot,bool null_reply)
{
    unsigned char before_request[sizeof(UartFrame)],before_status[sizeof(MotionStatus)];
    if(request) memcpy(before_request,request,sizeof *request);
    if(snapshot) memcpy(before_status,snapshot,sizeof *snapshot);
    UartFrame reply;
    unsigned char before_reply[sizeof reply];
    memset(&reply,0xA5,sizeof reply);
    memcpy(before_reply,&reply,sizeof reply);
    bool ok=uart_command_build_status(request,snapshot,null_reply ? NULL : &reply);
    return !ok && memcmp(before_reply,&reply,sizeof reply)==0 &&
           (!request || memcmp(before_request,request,sizeof *request)==0) &&
           (!snapshot || memcmp(before_status,snapshot,sizeof *snapshot)==0);
}
static bool process_wire(MotionApp *app,const uint8_t *bytes,size_t length,
                         const UartCommandContext *context,const uint8_t *golden,size_t golden_size)
{
    UartFrame request={0},reply={0};
    if(!uart_protocol_decode_frame(bytes,length,&request)) return false;
    unsigned char before_request[sizeof request],before_context[sizeof *context];
    memcpy(before_request,&request,sizeof request);
    memcpy(before_context,context,sizeof *context);
    uint8_t encoded[UART_PROTOCOL_MAX_FRAME]={0};
    size_t size=0;
    return uart_command_process_request(app,&request,context,&reply) &&
           uart_protocol_encode_frame(&reply,encoded,sizeof encoded,&size) &&
           size==golden_size && memcmp(encoded,golden,size)==0 &&
           memcmp(before_request,&request,sizeof request)==0 &&
           memcmp(before_context,context,sizeof *context)==0;
}
static bool bad_process(MotionApp *app,UartFrame *request,UartCommandContext *context,unsigned null_arg)
{
    unsigned char before_app[sizeof *app],before_request[sizeof *request],before_context[sizeof *context];
    memcpy(before_app,app,sizeof *app);
    memcpy(before_request,request,sizeof *request);
    memcpy(before_context,context,sizeof *context);
    UartFrame reply;
    unsigned char before_reply[sizeof reply];
    memset(&reply,0xA5,sizeof reply);
    memcpy(before_reply,&reply,sizeof reply);
    bool ok=uart_command_process_request(null_arg==1 ? NULL : app,
                                        null_arg==2 ? NULL : request,
                                        null_arg==3 ? NULL : context,
                                        null_arg==4 ? NULL : &reply);
    return !ok && memcmp(before_app,app,sizeof *app)==0 &&
           memcmp(before_request,request,sizeof *request)==0 &&
           memcmp(before_context,context,sizeof *context)==0 &&
           memcmp(before_reply,&reply,sizeof reply)==0;
}
int main(void)
{
    MotionStatus fixtures[]={
        {.state=MOTION_STOPPED,.fault=MOTION_FAULT_NONE},
        {.state=MOTION_RUNNING,.fault=MOTION_FAULT_NONE,.target_position_rad=1,
         .measured_position_rad=-.5f,.measured_speed_rad_s=.25f,
         .voltage_requested_v=1.6f,.voltage_applied_v=1,.feedback_valid=true},
        {.state=MOTION_FAULT,.fault=MOTION_FAULT_COMM_TIMEOUT,.target_position_rad=1,
         .measured_position_rad=.5f,.measured_speed_rad_s=-.25f,.feedback_valid=true},
        {.state=MOTION_FAULT,.fault=MOTION_FAULT_FEEDBACK_INVALID,.target_position_rad=-2,
         .measured_position_rad=-.5f,.measured_speed_rad_s=.25f,.feedback_valid=false},
        {.state=MOTION_FAULT,.fault=MOTION_FAULT_CONTROL_FAILED,.target_position_rad=3,.feedback_valid=true},
        {.state=MOTION_STOPPED,.fault=MOTION_FAULT_NONE,.target_position_rad=-0.0f,
         .measured_position_rad=-0.0f,.measured_speed_rad_s=-0.0f,
         .voltage_requested_v=-0.0f,.voltage_applied_v=-0.0f,.feedback_valid=true},
    };
    UartFrame request=query(0x2A),reply={0};
    MotionApp app={0};
    UartCommandContext context=healthy();
    if(!motion_app_init(&app,&config)) return 3;
    if(!uart_command_build_status(&request,&fixtures[0],&reply) ||
       !uart_command_process_request(&app,&request,&context,&reply)){
        puts("[PENDING] Complete build_status and process_request.");
        puts("40 checks prepared; 0 executed.");
        return 2;
    }

    const char *names[]={"stopped status with invalid initial feedback",
        "running status keeps requested/applied distinct","communication fault status",
        "invalid feedback status retains finite numeric pair","control failure status",
        "binary32 negative zero bits are preserved"};
    const uint8_t *golden[]={wire_stopped,wire_running,wire_comm,wire_feedback,wire_control,wire_negative_zero};
    for(size_t i=0;i<6;++i) check(names[i],good_status(&request,&fixtures[i],golden[i],31));
    request.sequence=0;
    check("sequence zero echoed",good_status(&request,&fixtures[1],wire_running_seq0,sizeof wire_running_seq0));
    request.sequence=0xFF;
    check("sequence FF echoed",good_status(&request,&fixtures[1],wire_running_seqff,sizeof wire_running_seqff));
    request=query(0x2A);

    const char *bad_names[]={"unknown state rejected","unknown fault rejected",
        "FAULT requires a fault reason","RUNNING cannot carry fault reason",
        "STOPPED cannot carry fault reason","STOPPED requested voltage must be zero",
        "FAULT applied voltage must be zero","NaN target rejected","NaN position rejected",
        "NaN speed rejected","NaN requested voltage rejected","NaN applied voltage rejected",
        "positive infinity rejected","negative infinity rejected"};
    for(unsigned kind=0;kind<14;++kind){
        MotionStatus bad=fixtures[1];
        switch(kind){
        case 0: bad.state=(MotionState)99; break;
        case 1: bad.fault=(MotionFault)99; break;
        case 2: bad.state=MOTION_FAULT; bad.voltage_requested_v=bad.voltage_applied_v=0; break;
        case 3: bad.fault=MOTION_FAULT_COMM_TIMEOUT; break;
        case 4: bad=fixtures[0]; bad.fault=MOTION_FAULT_FEEDBACK_INVALID; break;
        case 5: bad=fixtures[0]; bad.voltage_requested_v=1; break;
        case 6: bad=fixtures[2]; bad.voltage_applied_v=1; break;
        case 7: bad.target_position_rad=NAN; break;
        case 8: bad.measured_position_rad=NAN; break;
        case 9: bad.measured_speed_rad_s=NAN; break;
        case 10: bad.voltage_requested_v=NAN; break;
        case 11: bad.voltage_applied_v=NAN; break;
        case 12: bad.voltage_requested_v=INFINITY; break;
        case 13: bad.measured_position_rad=-INFINITY; break;
        }
        check(bad_names[kind],bad_status(&request,&bad,false));
    }
    request.command=UART_COMMAND_START;
    check("status builder accepts GET_STATUS only",bad_status(&request,&fixtures[1],false));
    request=query(0x2A); request.payload_length=1;
    check("status builder requires empty query payload",bad_status(&request,&fixtures[1],false));
    request=query(0x2A);
    check("NULL status request rejected",bad_status(NULL,&fixtures[1],false));
    check("NULL snapshot rejected",bad_status(&request,NULL,false));
    check("NULL status reply rejected",bad_status(&request,&fixtures[1],true));
    unsigned char before_request[sizeof request];
    memcpy(before_request,&request,sizeof request);
    bool ok=uart_command_build_status(&request,&fixtures[1],&request);
    check("status request/reply alias rejected",!ok && memcmp(before_request,&request,sizeof request)==0);

    request.command=UART_RESPONSE_STATUS;
    memset(&reply,0xA5,sizeof reply);
    unsigned char before_reply[sizeof reply];
    memcpy(before_reply,&reply,sizeof reply);
    ok=uart_command_build_ack(&request,UART_COMMAND_RESULT_INVALID,&reply);
    check("ACK builder never ACKs a STATUS response",!ok && memcmp(before_reply,&reply,sizeof reply)==0);

    unsigned char before_app[sizeof app];
    memcpy(before_app,&app,sizeof app);
    ok=process_wire(&app,wire_request_query,sizeof wire_request_query,&context,wire_stopped,sizeof wire_stopped);
    check("initial GET_STATUS emits STATUS and does not mutate app",ok && memcmp(before_app,&app,sizeof app)==0);

    ok=process_wire(&app,wire_request_position,sizeof wire_request_position,&context,wire_ack_position,sizeof wire_ack_position);
    check("SET_POSITION remains an ACK operation",ok && app.state==MOTION_STOPPED && app.target_position_rad==1);

    ok=process_wire(&app,wire_request_start,sizeof wire_request_start,&context,wire_ack_start,sizeof wire_ack_start);
    check("START executes once and emits ACK without a control tick",ok && app.state==MOTION_RUNNING &&
          app.voltage_applied_v==0 && app.controller.speed_integrator.integral_v==0);

    if(!motion_app_step(&app,0,0,true)) return 3;
    memcpy(before_app,&app,sizeof app);
    context.measured_position_rad=NAN;
    context.measured_speed_rad_s=INFINITY;
    context.communication_ok=false;
    context.max_abs_position_mrad=0;
    ok=process_wire(&app,wire_request_query,sizeof wire_request_query,&context,wire_actual_tick,sizeof wire_actual_tick);
    check("GET_STATUS reads stored feedback and output, not context",ok && memcmp(before_app,&app,sizeof app)==0);

    bool repeats=true;
    for(unsigned i=0;i<20;++i)
        repeats &= process_wire(&app,wire_request_query,sizeof wire_request_query,&context,wire_actual_tick,sizeof wire_actual_tick);
    check("twenty queries never advance PI",repeats && memcmp(before_app,&app,sizeof app)==0);

    ok=process_wire(&app,wire_request_bad_query,sizeof wire_request_bad_query,&context,wire_ack_bad_query,sizeof wire_ack_bad_query);
    check("invalid query length emits INVALID ACK",ok && memcmp(before_app,&app,sizeof app)==0);

    ok=process_wire(&app,wire_request_unknown,sizeof wire_request_unknown,&context,wire_ack_unknown,sizeof wire_ack_unknown);
    check("unknown command emits INVALID ACK",ok && memcmp(before_app,&app,sizeof app)==0);

    request=query(0x2A);
    request.command=UART_RESPONSE_ACK;
    bool filtered=bad_process(&app,&request,&context,0);
    request.command=UART_RESPONSE_STATUS;
    filtered &= bad_process(&app,&request,&context,0);
    check("process filters both response IDs without app/output writes",filtered);

    request=query(0x2A);
    bool nulls=true;
    for(unsigned arg=1;arg<=4;++arg) nulls &= bad_process(&app,&request,&context,arg);
    check("NULL process arguments rejected unchanged",nulls);

    memcpy(before_request,&request,sizeof request);
    ok=uart_command_process_request(&app,&request,&context,&request);
    check("process request/reply alias rejected",!ok && memcmp(before_request,&request,sizeof request)==0 &&
          memcmp(before_app,&app,sizeof app)==0);

    if(motion_app_step(&app,NAN,0,true)) return 3;
    memcpy(before_app,&app,sizeof app);
    ok=process_wire(&app,wire_request_query,sizeof wire_request_query,&context,wire_actual_fault,sizeof wire_actual_fault);
    check("faulted GET_STATUS emits held feedback with invalid flag",ok && memcmp(before_app,&app,sizeof app)==0);

    printf("Checks: %u, failed: %u\n",checks,failures);
    return failures ? 1 : 0;
}
