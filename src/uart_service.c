#include "uart_service.h"

#include <string.h>

bool uart_service_init(UartService *service, uint32_t timeout_ms)
{
    if (service == NULL || timeout_ms == 0 || timeout_ms > COMM_WATCHDOG_MAX_TIMEOUT_MS)
    {
        return false;
    }
    /* 两个子对象均准备成功后提交，失败保持原服务状态。 */
    UartService next = {0};
    uart_protocol_stream_reset(&next.parser);
    if (!comm_watchdog_init(&next.watchdog, timeout_ms))
    {
        return false;
    }
    *service = next;
    return true;
}

UartServiceResult uart_service_receive_byte(
    UartService *service,
    MotionApp *app,
    uint8_t byte,
    uint32_t now_ms,
    const UartCommandContext *context,
    uint8_t *tx_data,
    size_t tx_capacity,
    size_t *written)
{
    /* 重复参数检查已提供：容量不足时不允许先执行命令。 */
    if (service == NULL || app == NULL || context == NULL || tx_data == NULL ||
        written == NULL || tx_capacity < UART_PROTOCOL_MAX_FRAME ||
        context->max_abs_position_mrad <= 0)
    {
        return UART_SERVICE_ERROR;
    }
    /* parser跨调用保存字节；只有完整有效帧才能进入命令处理。 */
    UartFrame request = {0};
    if (!uart_protocol_stream_feed(&service->parser, byte, &request))
    {
        *written = 0;
        return UART_SERVICE_NO_REPLY;
    }
    if (request.command == UART_RESPONSE_ACK || request.command == UART_RESPONSE_STATUS)
    {
        *written = 0;
        return UART_SERVICE_NO_REPLY;
    }
    /* 保留调用方提供的本次反馈，只替换由本服务计时得到的健康状态。 */
    UartCommandContext next_context = *context;
    next_context.communication_ok = comm_watchdog_is_healthy(&service->watchdog, now_ms);
    UartFrame reply = {0};
    if (!uart_command_process_request(app, &request, &next_context, &reply))
    {
        return UART_SERVICE_ERROR;
    }
    uint8_t next_data[UART_PROTOCOL_MAX_FRAME];
    size_t next_written = 0;
    /* 编码的是reply应答；编码失败时保留调用方输出且不刷新保活。 */
    if (!uart_protocol_encode_frame(&reply, next_data, sizeof next_data, &next_written))
    {
        return UART_SERVICE_ERROR;
    }
    bool is_status = reply.command == UART_RESPONSE_STATUS;
    bool is_valid_ack = reply.command == UART_RESPONSE_ACK &&
        reply.payload_length == UART_ACK_PAYLOAD_LENGTH &&
        (reply.payload[1] == UART_ACK_STATUS_OK ||
         reply.payload[1] == UART_ACK_STATUS_REJECTED);
    bool should_keep_alive = is_status || is_valid_ack;
    if (should_keep_alive && !comm_watchdog_mark_valid(&service->watchdog, now_ms))
    {
        return UART_SERVICE_ERROR;
    }
    /* INVALID ACK也正常输出，只是不保活；仅复制真实长度以保留尾部。 */
    memcpy(tx_data, next_data, next_written);
    *written = next_written;
    return UART_SERVICE_REPLY_READY;
}
