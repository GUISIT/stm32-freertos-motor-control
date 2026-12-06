#include "uart_command.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const uint8_t wire_start[]={0xAA,0x55,0x01,0x00,0x01,0x01,0x64,0xD1};
static const uint8_t wire_position[]={0xAA,0x55,0x01,0x04,0x02,0x03,0xE8,0x03,0x00,0x00,0xC0,0x8A};
static const uint8_t wire_negative[]={0xAA,0x55,0x01,0x04,0x02,0x03,0x18,0xFC,0xFF,0xFF,0xE1,0xC7};
static const uint8_t wire_opaque[]={0xAA,0x55,0x01,0x04,0x7F,0xFE,0xAA,0x55,0x00,0xFF,0x59,0xEE};
static const uint8_t wire_maximum[]={0xAA,0x55,0x01,0x20,0xFF,0xFE,0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x08,0x09,0x0A,0x0B,0x0C,0x0D,0x0E,0x0F,0x10,0x11,0x12,0x13,0x14,0x15,0x16,0x17,0x18,0x19,0x1A,0x1B,0x1C,0x1D,0x1E,0x1F,0xC3,0x79};
static const uint8_t wire_bad_start[]={0xAA,0x55,0x01,0x01,0x01,0x01,0x00,0xE8,0xC9};
static const uint8_t wire_ack_position[]={0xAA,0x55,0x01,0x02,0x02,0x80,0x03,0x00,0x52,0x8C};
static const uint8_t wire_ack_start[]={0xAA,0x55,0x01,0x02,0x01,0x80,0x01,0x00,0xEC,0x71};
static const uint8_t wire_ack_rejected[]={0xAA,0x55,0x01,0x02,0x01,0x80,0x01,0x02,0xAE,0x51};
static const uint8_t wire_ack_invalid[]={0xAA,0x55,0x01,0x02,0x01,0x80,0x01,0x01,0xCD,0x61};

static unsigned checks, failures;
static void check(const char *name, bool ok)
{
    ++checks;
    failures += !ok;
    printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
}
static UartFrame frame(uint8_t command, uint8_t sequence)
{
    UartFrame value={.command=command,.sequence=sequence};
    return value;
}
static void good_encode(const char *name, const UartFrame *value,
                        const uint8_t *expected, size_t size, size_t capacity)
{
    uint8_t data[UART_PROTOCOL_MAX_FRAME+4];
    unsigned char before[sizeof *value];
    memcpy(before,value,sizeof *value);
    memset(data,0xA5,sizeof data);
    size_t written=1234;
    bool ok=uart_protocol_encode_frame(value,data,capacity,&written);
    bool tail=true;
    for(size_t i=size;i<sizeof data;++i) tail &= data[i]==0xA5;
    check(name,ok && written==size && memcmp(data,expected,size)==0 &&
               tail && memcmp(before,value,sizeof *value)==0);
}
static void bad_encode(const char *name, const UartFrame *value,
                       size_t capacity, bool null_data, bool null_written)
{
    uint8_t data[UART_PROTOCOL_MAX_FRAME+4], before_data[sizeof data];
    unsigned char before_frame[sizeof(UartFrame)];
    memset(data,0xA5,sizeof data);
    memcpy(before_data,data,sizeof data);
    if(value) memcpy(before_frame,value,sizeof *value);
    size_t written=1234;
    bool ok=uart_protocol_encode_frame(value,null_data ? NULL : data,capacity,
                                      null_written ? NULL : &written);
    check(name,!ok && written==1234 && memcmp(before_data,data,sizeof data)==0 &&
               (!value || memcmp(before_frame,value,sizeof *value)==0));
}
static void good_ack(const char *name, const UartFrame *request,
                     UartCommandResult result, uint8_t expected_status)
{
    UartFrame reply;
    memset(&reply,0xA5,sizeof reply);
    unsigned char before[sizeof *request];
    memcpy(before,request,sizeof *request);
    bool ok=uart_command_build_ack(request,result,&reply);
    bool tail=true;
    for(size_t i=2;i<sizeof reply.payload;++i) tail &= reply.payload[i]==0;
    check(name,ok && reply.command==UART_RESPONSE_ACK &&
               reply.sequence==request->sequence && reply.payload_length==2 &&
               reply.payload[0]==request->command && reply.payload[1]==expected_status &&
               tail && memcmp(before,request,sizeof *request)==0);
}
static void bad_ack(const char *name, const UartFrame *request,
                    UartCommandResult result, bool null_reply)
{
    UartFrame reply;
    unsigned char before_reply[sizeof reply], before_request[sizeof(UartFrame)];
    memset(&reply,0xA5,sizeof reply);
    memcpy(before_reply,&reply,sizeof reply);
    if(request) memcpy(before_request,request,sizeof *request);
    bool ok=uart_command_build_ack(request,result,null_reply ? NULL : &reply);
    check(name,!ok && memcmp(before_reply,&reply,sizeof reply)==0 &&
               (!request || memcmp(before_request,request,sizeof *request)==0));
}
static bool transaction(MotionApp *app, const uint8_t *request_bytes, size_t request_size,
                        UartCommandResult expected_result,
                        const uint8_t *expected_ack, size_t expected_ack_size)
{
    UartFrame request={0}, reply={0}, decoded={0};
    UartCommandContext context={
        .measured_position_rad=0,.measured_speed_rad_s=0,
        .communication_ok=true,.max_abs_position_mrad=10000
    };
    if(!uart_protocol_decode_frame(request_bytes,request_size,&request)) return false;
    unsigned char before_request[sizeof request];
    memcpy(before_request,&request,sizeof request);
    UartCommandResult result=uart_command_execute(app,&request,&context);
    uint8_t bytes[UART_PROTOCOL_MAX_FRAME]={0};
    size_t size=0;
    return result==expected_result &&
           uart_command_build_ack(&request,result,&reply) &&
           uart_protocol_encode_frame(&reply,bytes,sizeof bytes,&size) &&
           size==expected_ack_size && memcmp(bytes,expected_ack,size)==0 &&
           uart_protocol_decode_frame(bytes,size,&decoded) &&
           decoded.command==UART_RESPONSE_ACK && decoded.sequence==request.sequence &&
           decoded.payload_length==2 && decoded.payload[0]==request.command &&
           decoded.payload[1]==expected_ack[7] &&
           memcmp(before_request,&request,sizeof request)==0;
}
int main(void)
{
    UartFrame value=frame(UART_COMMAND_START,1), gate_ack={0};
    uint8_t gate_bytes[UART_PROTOCOL_MAX_FRAME]={0};
    size_t gate_size=0;
    /* 两个完整函数均可接受正常输入后才进入正式断言。 */
    if(!uart_protocol_encode_frame(&value,gate_bytes,sizeof gate_bytes,&gate_size) ||
       !uart_command_build_ack(&value,UART_COMMAND_RESULT_OK,&gate_ack)) {
        puts("[PENDING] Complete uart_protocol_encode_frame and uart_command_build_ack.");
        puts("32 checks prepared; 0 executed.");
        return 2;
    }
    good_encode("START golden bytes",&value,wire_start,sizeof wire_start,sizeof gate_bytes);
    value=frame(UART_COMMAND_SET_POSITION,2);
    value.payload_length=4;
    const uint8_t positive[]={0xE8,0x03,0,0};
    const uint8_t negative[]={0x18,0xFC,0xFF,0xFF};
    memcpy(value.payload,positive,4);
    good_encode("positive position golden bytes",&value,wire_position,sizeof wire_position,sizeof gate_bytes);
    memcpy(value.payload,negative,4);
    good_encode("negative position golden bytes",&value,wire_negative,sizeof wire_negative,sizeof gate_bytes);
    value=frame(0xFE,0x7F);
    value.payload_length=4;
    const uint8_t opaque[]={0xAA,0x55,0,0xFF};
    memcpy(value.payload,opaque,4);
    good_encode("opaque command and embedded SOF",&value,wire_opaque,sizeof wire_opaque,sizeof gate_bytes);
    value=frame(0xFE,0xFF);
    value.payload_length=32;
    for(unsigned i=0;i<32;++i) value.payload[i]=(uint8_t)i;
    good_encode("maximum payload exact 40 byte capacity",&value,wire_maximum,sizeof wire_maximum,40);
    value=frame(UART_COMMAND_SET_POSITION,2);
    value.payload_length=4;
    memcpy(value.payload,positive,4);
    good_encode("exact normal frame capacity",&value,wire_position,sizeof wire_position,sizeof wire_position);
    value.payload_length=33;
    bad_encode("N above maximum preserves outputs",&value,40,false,false);
    value=frame(UART_COMMAND_START,1);
    bad_encode("capacity one short of minimal frame",&value,7,false,false);
    value=frame(UART_COMMAND_SET_POSITION,2);
    value.payload_length=4;
    memcpy(value.payload,positive,4);
    bad_encode("capacity one short of position frame",&value,11,false,false);
    bad_encode("NULL frame preserves outputs",NULL,40,false,false);
    bad_encode("NULL data preserves written",&value,40,true,false);
    bad_encode("NULL written preserves bytes",&value,40,false,true);
    bad_encode("zero capacity preserves outputs",&value,0,false,false);
    value=frame(UART_COMMAND_START,1);
    memset(value.payload,0xA5,sizeof value.payload);
    good_encode("N zero ignores unused payload",&value,wire_start,sizeof wire_start,40);

    good_ack("OK enum maps to wire 00",&value,UART_COMMAND_RESULT_OK,0x00);
    good_ack("INVALID enum maps to wire 01",&value,UART_COMMAND_RESULT_INVALID,0x01);
    good_ack("REJECTED enum maps to wire 02",&value,UART_COMMAND_RESULT_REJECTED,0x02);
    value=frame(0xFF,2);
    good_ack("unknown command can receive INVALID ACK",&value,UART_COMMAND_RESULT_INVALID,0x01);
    value=frame(UART_COMMAND_START,1);
    value.payload_length=1;
    good_ack("bad command length can receive INVALID ACK",&value,UART_COMMAND_RESULT_INVALID,0x01);
    value=frame(UART_COMMAND_STOP,0);
    good_ack("sequence zero echoed",&value,UART_COMMAND_RESULT_OK,0x00);
    value.sequence=0xFF;
    good_ack("sequence FF echoed",&value,UART_COMMAND_RESULT_OK,0x00);
    bad_ack("unknown positive result preserves reply",&value,(UartCommandResult)99,false);
    bad_ack("unknown negative result preserves reply",&value,(UartCommandResult)-1,false);
    value.payload_length=33;
    bad_ack("structurally impossible request length rejected",&value,UART_COMMAND_RESULT_INVALID,false);
    value=frame(UART_RESPONSE_ACK,1);
    bad_ack("never ACK another ACK",&value,UART_COMMAND_RESULT_INVALID,false);
    bad_ack("NULL request preserves reply",NULL,UART_COMMAND_RESULT_OK,false);
    value=frame(UART_COMMAND_START,1);
    bad_ack("NULL reply preserves request",&value,UART_COMMAND_RESULT_OK,true);
    unsigned char before_frame[sizeof value];
    memcpy(before_frame,&value,sizeof value);
    bool alias_ok=uart_command_build_ack(&value,UART_COMMAND_RESULT_OK,&value);
    check("request and reply must be distinct",!alias_ok && memcmp(before_frame,&value,sizeof value)==0);

    const PositionControllerConfig config={
        .kp_position_per_s=.5f,.kp_speed=2,.ki_speed=8,
        .speeed_limit_rad_s=.8f,.voltage_limit_v=6,.dt_s=.01f
    };
    MotionApp app={0};
    if(!motion_app_init(&app,&config)) return 3;
    bool ok=transaction(&app,wire_position,sizeof wire_position,UART_COMMAND_RESULT_OK,
                        wire_ack_position,sizeof wire_ack_position);
    check("position request executes and encodes ACK",ok && app.state==MOTION_STOPPED &&
          app.target_position_rad==1 && app.voltage_applied_v==0);
    ok=transaction(&app,wire_start,sizeof wire_start,UART_COMMAND_RESULT_OK,
                   wire_ack_start,sizeof wire_ack_start);
    check("START request executes and encodes ACK",ok && app.state==MOTION_RUNNING &&
          app.target_position_rad==1 && app.voltage_applied_v==0);
    unsigned char before_app[sizeof app];
    memcpy(before_app,&app,sizeof app);
    ok=transaction(&app,wire_start,sizeof wire_start,UART_COMMAND_RESULT_REJECTED,
                   wire_ack_rejected,sizeof wire_ack_rejected);
    check("duplicate START returns REJECTED ACK unchanged",ok && memcmp(before_app,&app,sizeof app)==0);
    ok=transaction(&app,wire_bad_start,sizeof wire_bad_start,UART_COMMAND_RESULT_INVALID,
                   wire_ack_invalid,sizeof wire_ack_invalid);
    check("wrong START length returns INVALID ACK unchanged",ok && memcmp(before_app,&app,sizeof app)==0);
    printf("Checks: %u, failed: %u\n",checks,failures);
    return failures ? 1 : 0;
}
