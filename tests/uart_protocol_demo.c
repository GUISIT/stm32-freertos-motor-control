#include "uart_protocol.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks = 0;
static unsigned failures = 0;

static void check(const char *name, bool passed)
{
    ++checks;
    failures += !passed;
    printf("[%s] %s\n", passed ? "PASS" : "FAIL", name);
}

/* 固定字节独立于 C 组帧辅助，CRC 由 Python binascii.crc_hqx 交叉核对。 */
static const uint8_t golden_start[] = {0xAA, 0x55, 0x01, 0x00, 0x01, 0x01, 0x64, 0xD1};
static const uint8_t golden_position[] = {
    0xAA, 0x55, 0x01, 0x04, 0x02, 0x03, 0xE8, 0x03, 0x00, 0x00, 0xC0, 0x8A
};

/* 只用于构造不同长度/内容的测试输入，不负责替被测模块解码。 */
static size_t make_frame(uint8_t *bytes, uint8_t sequence, uint8_t command,
                         const uint8_t *payload, uint8_t payload_length)
{
    if (payload_length > UART_PROTOCOL_MAX_PAYLOAD) exit(2);
    bytes[0] = UART_PROTOCOL_SOF_0;
    bytes[1] = UART_PROTOCOL_SOF_1;
    bytes[2] = UART_PROTOCOL_VERSION;
    bytes[3] = payload_length;
    bytes[4] = sequence;
    bytes[5] = command;
    if (payload_length != 0) memcpy(bytes + 6, payload, payload_length);
    uint16_t crc = 0;
    if (!uart_protocol_crc16(bytes + 2, (size_t)payload_length + 4, &crc)) exit(2);
    bytes[6 + payload_length] = (uint8_t)(crc & 0xFFu);
    bytes[7 + payload_length] = (uint8_t)(crc >> 8);
    return (size_t)payload_length + UART_PROTOCOL_OVERHEAD;
}

static void check_valid(const char *name, const uint8_t *bytes, size_t length,
                        uint8_t sequence, uint8_t command, const uint8_t *payload, uint8_t payload_length)
{
    UartFrame frame;
    memset(&frame, 0xA5, sizeof frame);
    const bool ok = uart_protocol_decode_frame(bytes, length, &frame);
    check(name, ok && frame.sequence == sequence && frame.command == command &&
          frame.payload_length == payload_length &&
          (payload_length == 0 || memcmp(frame.payload, payload, payload_length) == 0));
}

static void check_rejected(const char *name, const uint8_t *bytes, size_t length)
{
    UartFrame frame;
    unsigned char before[sizeof frame];
    memset(&frame, 0xA5, sizeof frame);
    memcpy(before, &frame, sizeof frame);
    const bool ok = uart_protocol_decode_frame(bytes, length, &frame);
    check(name, !ok && memcmp(before, &frame, sizeof frame) == 0);
}

/* 辅助函数已实现；这些 PASS 不表示完整帧解码已完成。 */
static void check_crc_helper(void)
{
    const uint8_t text[] = "123456789";
    const uint8_t binary[] = {0x00, 0xFF, 0xAA, 0x55};
    uint16_t crc = 0;
    check("CRC fixed text -> 0x29B1", uart_protocol_crc16(text, sizeof text - 1, &crc) && crc == 0x29B1u);
    check("CRC empty input -> 0xFFFF", uart_protocol_crc16(NULL, 0, &crc) && crc == 0xFFFFu);
    check("CRC binary input -> 0xB346", uart_protocol_crc16(binary, sizeof binary, &crc) && crc == 0xB346u);
    crc = 0x1234u;
    check("CRC null data rejected unchanged", !uart_protocol_crc16(NULL, 1, &crc) && crc == 0x1234u);
    check("CRC null output rejected", !uart_protocol_crc16(text, sizeof text - 1, NULL));
}

static void check_frame_decoder(void)
{
    uint8_t bytes[UART_PROTOCOL_MAX_FRAME + 1] = {0};
    const uint8_t positive[] = {0xE8, 0x03, 0x00, 0x00};  /* +1000 mrad，暂只检查原始字节。 */
    const uint8_t negative[] = {0x18, 0xFC, 0xFF, 0xFF};  /* -1000 mrad。 */
    const uint8_t embedded_header[] = {0xAA, 0x55};
    uint8_t maximum[UART_PROTOCOL_MAX_PAYLOAD];
    for (size_t i = 0; i < sizeof maximum; ++i) maximum[i] = (uint8_t)i;

    check_valid("START frame", golden_start, sizeof golden_start, 1, UART_COMMAND_START, NULL, 0);
    check_valid("positive position bytes", golden_position, sizeof golden_position, 2,
                UART_COMMAND_SET_POSITION, positive, sizeof positive);
    size_t length = make_frame(bytes, 3, UART_COMMAND_SET_POSITION, negative, sizeof negative);
    check_valid("negative position bytes", bytes, length, 3, UART_COMMAND_SET_POSITION, negative, sizeof negative);
    length = make_frame(bytes, 4, 0x7Fu, NULL, 0);
    check_valid("unknown command stays opaque at frame layer", bytes, length, 4, 0x7Fu, NULL, 0);
    length = make_frame(bytes, 5, 0x7Fu, embedded_header, sizeof embedded_header);
    check_valid("header bytes inside payload", bytes, length, 5, 0x7Fu, embedded_header, sizeof embedded_header);
    length = make_frame(bytes, 255, 0x7Fu, maximum, sizeof maximum);
    check_valid("maximum 32-byte payload", bytes, length, 255, 0x7Fu, maximum, sizeof maximum);

    check_rejected("null frame data", NULL, sizeof golden_start);
    check("null frame output", !uart_protocol_decode_frame(golden_start, sizeof golden_start, NULL));
    for (size_t size = 0; size < UART_PROTOCOL_OVERHEAD; ++size) {
        char name[64];
        snprintf(name, sizeof name, "too short (%zu bytes), output unchanged", size);
        check_rejected(name, golden_start, size);
    }
    memcpy(bytes, golden_start, sizeof golden_start);
    bytes[0] ^= 1u;
    check_rejected("wrong first header byte", bytes, sizeof golden_start);
    memcpy(bytes, golden_start, sizeof golden_start);
    bytes[1] ^= 1u;
    check_rejected("wrong second header byte", bytes, sizeof golden_start);
    memcpy(bytes, golden_start, sizeof golden_start);
    bytes[2] = 2;
    uint16_t version_crc = 0;
    if (!uart_protocol_crc16(bytes + 2, sizeof golden_start - 4, &version_crc)) exit(2);
    bytes[6] = (uint8_t)(version_crc & 0xFFu);
    bytes[7] = (uint8_t)(version_crc >> 8);
    check_rejected("unsupported version", bytes, sizeof golden_start);
    memset(bytes, 0, sizeof bytes);
    memcpy(bytes, golden_start, sizeof golden_start);
    bytes[3] = 33;
    check_rejected("payload length 33 exceeds buffer", bytes, sizeof bytes);
    bytes[3] = 255;
    check_rejected("payload length 255 rejected before indexing", bytes, sizeof golden_start);
    memcpy(bytes, golden_start, sizeof golden_start);
    bytes[3] = 1;
    check_rejected("declared length differs from supplied bytes", bytes, sizeof golden_start);
    check_rejected("truncated payload frame", golden_position, sizeof golden_position - 1);
    memcpy(bytes, golden_start, sizeof golden_start);
    bytes[sizeof golden_start] = 0;
    check_rejected("trailing byte is not part of one frame", bytes, sizeof golden_start + 1);
    memcpy(bytes, golden_start, sizeof golden_start);
    bytes[6] ^= 1u;
    check_rejected("wrong CRC", bytes, sizeof golden_start);
    memcpy(bytes, golden_position, sizeof golden_position);
    bytes[6] ^= 1u;
    check_rejected("payload changed without updating CRC", bytes, sizeof golden_position);
    memcpy(bytes, golden_start, sizeof golden_start);
    bytes[6] = golden_start[7];
    bytes[7] = golden_start[6];
    check_rejected("CRC byte order reversed", bytes, sizeof golden_start);
}

int main(void)
{
    check_crc_helper();
    if (failures != 0) return 1;

    /* 防止占位体总返回 false，却让大量“应拒绝”的检查产生假完成感。 */
    UartFrame gate = {0};
    if (!uart_protocol_decode_frame(golden_start, sizeof golden_start, &gate)) {
        puts("[PENDING] Complete-frame decoder has not passed the valid-frame gate.");
        puts("CRC helper only: 5 checks passed. Implement uart_protocol_decode_frame.");
        return 2;
    }
    check_frame_decoder();
    printf("Checks: %u, failed: %u\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
