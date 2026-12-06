#ifndef MOTORCONTROLLAB_UART_SERVICE_H
#define MOTORCONTROLLAB_UART_SERVICE_H

#include "comm_watchdog.h"
#include "uart_command.h"

/* 一个服务持有一个字节流及对应保活记录；成功init后顺序调用。 */
typedef struct {
    UartStreamParser parser;
    CommWatchdog watchdog;
} UartService;

typedef enum {
    UART_SERVICE_ERROR = -1,
    UART_SERVICE_NO_REPLY = 0,
    UART_SERVICE_REPLY_READY = 1
} UartServiceResult;

/* 成功复位parser并初始化watchdog；非法间隔/NULL失败，保持旧对象。 */
bool uart_service_init(UartService *service, uint32_t timeout_ms);

/* 每次消费一个字节，不发送硬件UART、不运行控制step。
 * service/app须已init；所有指针区域互不重叠，只由同一执行路径调用。
 * context提供反馈与位置上限，只读；communication_ok由watchdog查询替换。
 * tx_capacity至少MAX_FRAME，防止命令执行后才发现常规发送容量不足。
 * NO_REPLY：不改tx_data，*written=0；半帧/坏帧/响应编号均如此。
 * REPLY_READY：只写真实帧长并设置written，缓冲区尾部保持。
 * ERROR：保持tx_data/written；入口拒绝不消费字节、不改变app/service。
 * 收齐后的内部处理错误可已消费帧/执行命令，不承诺回滚app。
 * 有效请求(OK/REJECTED)成功编码后保活；INVALID/坏帧/响应/错误不保活。
 */
UartServiceResult uart_service_receive_byte(
    UartService *service,
    MotionApp *app,
    uint8_t byte,
    uint32_t now_ms,
    const UartCommandContext *context,
    uint8_t *tx_data,
    size_t tx_capacity,
    size_t *written);

#endif
