#ifndef MOTORCONTROLLAB_UART_COMMAND_H
#define MOTORCONTROLLAB_UART_COMMAND_H

#include "motion_app.h"
#include "uart_protocol.h"

/* C 层结果；与下面的线上 ACK 状态码分别定义，不能直接强转。 */
typedef enum {
    UART_COMMAND_RESULT_INVALID = 0, /* 编号、长度或位置参数非法。 */
    UART_COMMAND_RESULT_OK,          /* 命令已处理；HEARTBEAT/GET_STATUS 不改应用。 */
    UART_COMMAND_RESULT_REJECTED     /* 命令有效，但应用/健康条件拒绝操作。 */
} UartCommandResult;

/* 调用时的只读快照；本节 communication_ok 由测试注入，尚不计时。 */
typedef struct {
    float measured_position_rad;
    float measured_speed_rad_s;
    bool communication_ok;
    int32_t max_abs_position_mrad;
} UartCommandContext;

/* app 须已 init，由同一控制执行路径顺序调用；frame 为已通过帧校验的结果。
 * INVALID/REJECTED 保持 app；输入 frame/context 始终不变。
 * START/SET_POSITION/CLEAR_FAULT 的 bool 结果映射为 OK 或 REJECTED。
 * STOP 调现有 stop，保留故障锁存；位置上限只约束 SET_POSITION。
 * HEARTBEAT/GET_STATUS 返回 OK，不修改 app；回复由 process_request 选择ACK/STATUS构造。
 * 不调用周期 step，不发送 UART，不刷新通信时间；不是中断入口。
 */
UartCommandResult uart_command_execute(
    MotionApp *app,
    const UartFrame *frame,
    const UartCommandContext *context);


/* ACK 线上契约：payload = 原请求编号 | 结果码；sequence 回显请求。 */
#define UART_RESPONSE_ACK 0x80u
#define UART_ACK_PAYLOAD_LENGTH 2u
#define UART_ACK_STATUS_OK 0x00u
#define UART_ACK_STATUS_INVALID 0x01u
#define UART_ACK_STATUS_REJECTED 0x02u

/* 纯应答构造：请求已通过帧校验，允许未知命令及错误的命令载荷长度。
 * 不能用 command_length_valid 拦截这些请求，否则无法应答 INVALID。
 * 拒绝 NULL、request==reply、请求 N>32、请求本身是 ACK/STATUS 和未知 result。
 * 成功输出零初始化的 reply，payload 未使用区域为零；失败保持旧 reply。
 * 输入 request 始终只读；不执行命令，不读写 MotionApp，不发送 UART。
 */
bool uart_command_build_ack(
    const UartFrame *request,
    UartCommandResult result,
    UartFrame *reply);


/* STATUS 载荷：state | fault | flags | target | position | speed | requested | applied。
 * 五个数值为 IEEE754 binary32、小端，单位依次 rad/rad/rad_s/V/V；总长23。
 */
#define UART_RESPONSE_STATUS 0x81u
#define UART_STATUS_PAYLOAD_LENGTH 23u
#define UART_STATUS_FLAG_FEEDBACK_VALID 0x01u
#define UART_STATUS_STATE_STOPPED 0x00u
#define UART_STATUS_STATE_RUNNING 0x01u
#define UART_STATUS_STATE_FAULT 0x02u
#define UART_STATUS_FAULT_NONE 0x00u
#define UART_STATUS_FAULT_COMM_TIMEOUT 0x01u
#define UART_STATUS_FAULT_FEEDBACK_INVALID 0x02u
#define UART_STATUS_FAULT_CONTROL_FAILED 0x03u

/* 纯状态构造。request 必须为已通过帧检查的 GET_STATUS/0。
 * snapshot/reply/request 为独立且不重叠对象；成功输出其余载荷为零的reply。
 * 枚举、状态/故障组合、非运行状态零电压和五个有限数值均须合法。
 * 失败保留reply；不读写MotionApp，不推进控制，不发送字节。
 */
bool uart_command_build_status(
    const UartFrame *request,
    const MotionStatus *snapshot,
    UartFrame *reply);

/* 顺序命令入口：执行一次，GET_STATUS成功返回STATUS，其余返回ACK。
 * app须已init，request已通过帧结构/CRC；context为只读快照。
 * ACK/STATUS响应编号、NULL、request==reply、N>32：false且app/reply保持。
 * true表示生成了应答，命令仍可能INVALID/REJECTED，请读取应答结果。
 * 输入/输出对象互不重叠；只在同一控制执行路径调用，不在中断里调用。
 * 不调用step、不发送UART、不刷新计时；reply只在构造成功后提交。
 */
bool uart_command_process_request(
    MotionApp *app,
    const UartFrame *request,
    const UartCommandContext *context,
    UartFrame *reply);


#endif
