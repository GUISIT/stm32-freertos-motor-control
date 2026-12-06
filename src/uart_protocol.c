#include "uart_protocol.h"
#include <string.h>


bool uart_protocol_crc16(const uint8_t *data, size_t length, uint16_t *out_crc)
{
    /* 空输入合法；其他参数错误时保留调用方原来的 CRC。 */
    if (out_crc == NULL || (data == NULL && length != 0)) {
        return false;
    }
    uint16_t crc = 0xFFFFu;
    for (size_t index = 0; index < length; ++index) {
        /* 当前字节先进入高八位，再按约定的多项式逐位推进。 */
        crc ^= (uint16_t)((uint16_t)data[index] << 8);
        for (unsigned bit = 0; bit < 8; ++bit) {
            if ((crc & 0x8000u) != 0) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    *out_crc = crc;
    return true;
}

bool uart_protocol_decode_frame(const uint8_t *data, size_t length, UartFrame *frame)
{
    /* 先保证指针和最小帧长，后续读取头字段与 CRC 尾部才安全。 */
    if (data == NULL || frame == NULL || (length < 8 || length > 40))
    {
        return false;
    }
    /* CRC 正确也可能是其他版本，帧头和版本必须分别满足约定。 */
    if ((*data != 0xAA) || (*(data + 1) != 0x55) || data[2] != UART_PROTOCOL_VERSION)
    {
        return false;
    }
    uint8_t payload_length = data[3];
    /* 总长上限 40 与 N+8 同时成立，保证 N<=32，复制载荷不会越界。 */
    if (length != (size_t)payload_length + UART_PROTOCOL_OVERHEAD)
    {
        return false;
    }
    uint16_t calculated_crc = 0;
    /* 跳过两个帧头字节，只覆盖版本、长度、序号、命令和载荷。 */
    bool crc_ok = uart_protocol_crc16(data + 2, (size_t)payload_length + 4, &calculated_crc);
    if (!crc_ok)
    {
        return false;
    }
    /* 线上低字节在前，最后一个字节应放入高八位。 */
    uint16_t received_crc = (uint16_t)(data[length - 1] << 8) | (uint16_t)data[length - 2];
    if (received_crc != calculated_crc)
    {
        return false;
    }
    /* 先整理局部结果，失败路径不会留下半更新的真实输出。 */
    UartFrame next = {0};
    next.sequence = data[4];
    next.payload_length = data[3];
    next.command = data[5];
    for (int i = 0; i < payload_length; i++)
    {
        next.payload[i] = data[6 + i];
    }
    /* 完整校验成功后才提交；命令能否执行由后续命令层判断。 */
    *frame = next;
    return true;
}

void uart_protocol_stream_reset(UartStreamParser *parser)
{
    if (parser != NULL) {
        /* used 之外的数据不会读取，只清计数即可丢弃旧候选。 */
        parser->used = 0;
    }
}

bool uart_protocol_stream_feed(UartStreamParser *parser, uint8_t byte, UartFrame *frame)
{
    /* 参数错误时不消费字节，也不访问或修改调用方的输出。 */
    if (parser == NULL || frame == NULL)
    {
        return false;
    }
    /* 计数已达到容量时不能再写数组；丢弃异常候选，等待后续字节。 */
    if (parser->used >= UART_PROTOCOL_MAX_FRAME)
    {
        uart_protocol_stream_reset(parser);
        return false;
    }
    /* 按本次保存前的 used 判断接收阶段，每个字节只处理一次。 */
    if (parser->used == 0)
    {
        if (byte == UART_PROTOCOL_SOF_0)
        {
            parser->data[0] = byte;
            parser->used = 1;
        }
        return false;
    }
    if (parser->used == 1)
    {
        if (byte == UART_PROTOCOL_SOF_1)
        {
            parser->data[1] = byte;
            parser->used = 2;
            return false;
        }
        else if (byte == UART_PROTOCOL_SOF_0)
        {
            /* 新 AA 仍可作为帧头起点，继续等待 55。 */
            return false;
        }
        else
        {
            uart_protocol_stream_reset(parser);
            return false;
        }
    }
    if (parser->used == 2)
    {
        if (byte == UART_PROTOCOL_VERSION)
        {
            parser->data[2] = byte;
            parser->used = 3;
            return false;

        }
        else
        {
            uart_protocol_stream_reset(parser);
            return false;
        }
    }
    if (parser->used == 3)
    {
        if (byte <= UART_PROTOCOL_MAX_PAYLOAD)
        {
            parser->data[3] = byte;
            parser->used = 4;
            return false;

        }
        else
        {
            uart_protocol_stream_reset(parser);
            return false;
        }
    }

    /* 这里的后置 ++ 先使用原 used 下标，存入后再将计数加一。 */

    parser->data[parser->used++] = byte;
    size_t total_length = (size_t)parser->data[3] + UART_PROTOCOL_OVERHEAD;
    if (parser->used < total_length)
    {
        return false;
    }
    if (parser->used == total_length)
    {
        /* 收齐即结束本候选；坏 CRC 也要复位，供下一帧重新找头。 */
        if (!uart_protocol_decode_frame(parser->data, parser->used, frame))
        {
            uart_protocol_stream_reset(parser);
            return false;
        }
        else
        {
            parser->used = 0;
            return true;
        }
    }
    return false;
}


/* 帧结构有效仍可能携带未知命令或错误载荷，按命令表再检查长度。 */
bool uart_protocol_command_length_valid(const UartFrame *frame)
{
    if (frame == NULL)
    {
        return false;
    }
    switch (frame->command)
    {
    case UART_COMMAND_START:
    case UART_COMMAND_STOP:
    case UART_COMMAND_CLEAR_FAULT:
    case UART_COMMAND_HEARTBEAT:
    case UART_COMMAND_GET_STATUS:
        return frame->payload_length == 0;
    case UART_COMMAND_SET_POSITION:
        return frame->payload_length == 4;
    default:
        return false;
    }
}


/* 将位置载荷还原为 mrad，范围通过后才发布 rad 输出。 */
bool uart_protocol_decode_position(
    const UartFrame *frame,
    int32_t max_abs_position_mrad,
    float *target_position_rad)
{
    /* 参数错误时不解引用输入，也不改调用方原来的输出。 */
    if (frame == NULL || target_position_rad == NULL || max_abs_position_mrad <= 0)
    {
        return false;
    }
    /* 上一节规则可复用；这里还必须限定为设置位置命令。 */
    if (frame->command != UART_COMMAND_SET_POSITION ||
        !uart_protocol_command_length_valid(frame))
    {
        return false;
    }

    /* 显式处理字节序，不依赖主机内存布局或指针对齐。 */
    uint32_t raw = (uint32_t)frame->payload[0];
    raw |= (uint32_t)frame->payload[1] << 8;
    raw |= (uint32_t)frame->payload[2] << 16;
    raw |= (uint32_t)frame->payload[3] << 24;
    /* 用宽有符号整数解释补码，避免超范围的有符号窄化转换。 */
    int64_t position_mrad = (int64_t)raw;
    if ((raw & 0x80000000u) != 0)
    {
        position_mrad -= 4294967296LL;
    }
    /* 先按整数检查边界，避免浮点舍入放过超限值。 */
    if (position_mrad < -(int64_t)max_abs_position_mrad || position_mrad > (int64_t)max_abs_position_mrad)
    {
        return false;
    }
    float position_rad = (float)position_mrad / 1000.0f;
    *target_position_rad = position_rad;
    return true;
}

/* 将普通帧对象编码为字节序列；帧结构与命令业务分层。 */
bool uart_protocol_encode_frame(
    const UartFrame *frame,
    uint8_t *data,
    size_t capacity,
    size_t *written)
{
    /* 重复入口检查已提供；失败时不得改输出。 */
    if (frame == NULL || data == NULL || written == NULL ||
        frame->payload_length > UART_PROTOCOL_MAX_PAYLOAD)
    {
        return false;
    }
    size_t total_length = (size_t)frame->payload_length + UART_PROTOCOL_OVERHEAD;
    if (capacity < total_length)
    {
        return false;
    }
    /* 先在局部缓存完成组帧，全部通过后再提交真实输出。 */
    uint8_t next[UART_PROTOCOL_MAX_FRAME] = {0};
    next[0] = UART_PROTOCOL_SOF_0;
    next[1] = UART_PROTOCOL_SOF_1;
    next[2] = UART_PROTOCOL_VERSION;
    next[3] = frame->payload_length;
    next[4] = frame->sequence;
    next[5] = frame->command;
    for (int i = 0; i < frame->payload_length; i++)
    {
        next[6 + i] = frame->payload[i];
    }
    uint16_t crc = 0;
    /* CRC 从版本开始，覆盖四个固定字段和 N 字节载荷。 */
    if (!uart_protocol_crc16(next + 2, (size_t)frame->payload_length + 4u, &crc))
    {
        return false;
    }
    next[total_length - 2] = (uint8_t)(crc & 0xFF);
    next[total_length - 1] = (uint8_t)(crc >> 8);
    memcpy(data, next, total_length);
    *written = total_length;
    return true;
}
