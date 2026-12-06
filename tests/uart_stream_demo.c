#include "uart_protocol.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks = 0;
static unsigned failures = 0;
static const uint8_t start_bytes[] = {0xAA, 0x55, 0x01, 0x00, 0x01, 0x01, 0x64, 0xD1};
static const uint8_t position_bytes[] = {
    0xAA, 0x55, 0x01, 0x04, 0x02, 0x03, 0xE8, 0x03, 0x00, 0x00, 0xC0, 0x8A
};

static void check(const char *name, bool passed)
{
    ++checks;
    failures += !passed;
    printf("[%s] %s\n", passed ? "PASS" : "FAIL", name);
}

typedef struct {
    UartFrame frames[4];
    unsigned count;
    bool unchanged_on_false;
    bool bounded;
} StreamRun;

/* 每次只喂一个字节；false 时比较整个旧输出，检查器不替解析器缓存。 */
static StreamRun consume(UartStreamParser *parser, const uint8_t *bytes, size_t length)
{
    StreamRun run = {.unchanged_on_false = true, .bounded = true};
    for (size_t index = 0; index < length; ++index) {
        UartFrame frame;
        unsigned char before[sizeof frame];
        memset(&frame, 0xA5, sizeof frame);
        memcpy(before, &frame, sizeof frame);
        if (uart_protocol_stream_feed(parser, bytes[index], &frame)) {
            if (run.count < 4) run.frames[run.count] = frame;
            else run.bounded = false;
            ++run.count;
        } else if (memcmp(before, &frame, sizeof frame) != 0) {
            run.unchanged_on_false = false;
        }
        if (parser->used >= UART_PROTOCOL_MAX_FRAME) run.bounded = false;
    }
    return run;
}

static bool sound(const StreamRun *run)
{
    return run->unchanged_on_false && run->bounded;
}

static bool start_frame(const UartFrame *frame)
{
    return frame->sequence == 1 && frame->command == UART_COMMAND_START && frame->payload_length == 0;
}

static bool position_frame(const UartFrame *frame)
{
    return frame->sequence == 2 && frame->command == UART_COMMAND_SET_POSITION &&
           frame->payload_length == 4 && memcmp(frame->payload, position_bytes + 6, 4) == 0;
}

static void check_stream(void)
{
    UartStreamParser parser = {0};
    StreamRun run;
    uint8_t bytes[UART_PROTOCOL_MAX_FRAME + 16] = {0};

    uart_protocol_stream_reset(&parser);
    run = consume(&parser, start_bytes, sizeof start_bytes - 1);
    check("no output before final byte", sound(&run) && run.count == 0 && parser.used == sizeof start_bytes - 1);
    run = consume(&parser, start_bytes + sizeof start_bytes - 1, 1);
    check("final byte produces START then empties candidate",
          sound(&run) && run.count == 1 && start_frame(&run.frames[0]) && parser.used == 0);

    uart_protocol_stream_reset(&parser);
    run = consume(&parser, position_bytes, 3);
    const bool partial = sound(&run) && run.count == 0 && parser.used == 3;
    run = consume(&parser, position_bytes + 3, sizeof position_bytes - 3);
    check("one frame split across two input chunks", partial && sound(&run) &&
          run.count == 1 && position_frame(&run.frames[0]) && parser.used == 0);

    uart_protocol_stream_reset(&parser);
    memcpy(bytes, start_bytes, sizeof start_bytes);
    memcpy(bytes + sizeof start_bytes, position_bytes, sizeof position_bytes);
    run = consume(&parser, bytes, sizeof start_bytes + sizeof position_bytes);
    check("two frames back to back", sound(&run) && run.count == 2 &&
          start_frame(&run.frames[0]) && position_frame(&run.frames[1]) && parser.used == 0);

    const uint8_t noise[] = {0x00, 0xFF, 0x55, 0x99};
    uart_protocol_stream_reset(&parser);
    memcpy(bytes, noise, sizeof noise);
    memcpy(bytes + sizeof noise, start_bytes, sizeof start_bytes);
    run = consume(&parser, bytes, sizeof noise + sizeof start_bytes);
    check("noise before header ignored", sound(&run) && run.count == 1 && start_frame(&run.frames[0]));

    uart_protocol_stream_reset(&parser);
    bytes[0] = 0xAA;
    memcpy(bytes + 1, start_bytes, sizeof start_bytes);
    run = consume(&parser, bytes, sizeof start_bytes + 1);
    check("AA AA 55 keeps second AA", sound(&run) && run.count == 1 && start_frame(&run.frames[0]));

    const uint8_t bad_version[] = {0xAA, 0x55, 0x02};
    uart_protocol_stream_reset(&parser);
    memcpy(bytes, bad_version, sizeof bad_version);
    memcpy(bytes + sizeof bad_version, start_bytes, sizeof start_bytes);
    run = consume(&parser, bytes, sizeof bad_version + sizeof start_bytes);
    check("bad version discarded before next frame", sound(&run) && run.count == 1 && start_frame(&run.frames[0]));

    const uint8_t bad_length[] = {0xAA, 0x55, 0x01, 33};
    uart_protocol_stream_reset(&parser);
    memcpy(bytes, bad_length, sizeof bad_length);
    memcpy(bytes + sizeof bad_length, start_bytes, sizeof start_bytes);
    run = consume(&parser, bytes, sizeof bad_length + sizeof start_bytes);
    check("oversize length discarded before next frame",
          sound(&run) && run.count == 1 && start_frame(&run.frames[0]));

    uart_protocol_stream_reset(&parser);
    memcpy(bytes, start_bytes, sizeof start_bytes);
    bytes[6] ^= 1u;
    memcpy(bytes + sizeof start_bytes, position_bytes, sizeof position_bytes);
    run = consume(&parser, bytes, sizeof start_bytes + sizeof position_bytes);
    check("bad CRC candidate followed by valid frame",
          sound(&run) && run.count == 1 && position_frame(&run.frames[0]));

    uart_protocol_stream_reset(&parser);
    bytes[0] = 0xAA; bytes[1] = 0x55; bytes[2] = 1; bytes[3] = 2;
    bytes[4] = 9; bytes[5] = 0x7F; bytes[6] = 0xAA; bytes[7] = 0x55;
    uint16_t crc = 0;
    if (!uart_protocol_crc16(bytes + 2, 6, &crc)) exit(2);
    bytes[8] = (uint8_t)crc; bytes[9] = (uint8_t)(crc >> 8);
    run = consume(&parser, bytes, 10);
    check("header inside payload stays payload", sound(&run) && run.count == 1 &&
          run.frames[0].sequence == 9 && run.frames[0].command == 0x7F &&
          run.frames[0].payload_length == 2 &&
          run.frames[0].payload[0] == 0xAA && run.frames[0].payload[1] == 0x55);

    uart_protocol_stream_reset(&parser);
    bytes[0] = 0xAA; bytes[1] = 0x55; bytes[2] = 1; bytes[3] = 32;
    bytes[4] = 10; bytes[5] = 0x7F;
    for (size_t i = 0; i < UART_PROTOCOL_MAX_PAYLOAD; ++i) bytes[6 + i] = (uint8_t)i;
    if (!uart_protocol_crc16(bytes + 2, 36, &crc)) exit(2);
    bytes[38] = (uint8_t)crc; bytes[39] = (uint8_t)(crc >> 8);
    run = consume(&parser, bytes, UART_PROTOCOL_MAX_FRAME);
    check("maximum frame fits fixed buffer", sound(&run) && run.count == 1 &&
          run.frames[0].payload_length == 32 && memcmp(run.frames[0].payload, bytes + 6, 32) == 0 && parser.used == 0);

    uart_protocol_stream_reset(&parser);
    run = consume(&parser, position_bytes, 5);
    const bool had_partial = sound(&run) && run.count == 0 && parser.used == 5;
    uart_protocol_stream_reset(&parser);
    run = consume(&parser, start_bytes, sizeof start_bytes);
    check("reset discards unfinished candidate", had_partial && sound(&run) &&
          run.count == 1 && start_frame(&run.frames[0]));

    UartFrame output;
    unsigned char before_output[sizeof output];
    memset(&output, 0xA5, sizeof output);
    memcpy(before_output, &output, sizeof output);
    check("null parser rejected without output write",
          !uart_protocol_stream_feed(NULL, 0xAA, &output) && memcmp(before_output, &output, sizeof output) == 0);
    UartStreamParser before_parser;
    memcpy(&before_parser, &parser, sizeof parser);
    check("null output rejected without consuming byte",
          !uart_protocol_stream_feed(&parser, 0xAA, NULL) && memcmp(&before_parser, &parser, sizeof parser) == 0);

    UartStreamParser another = {0};
    uart_protocol_stream_reset(&parser);
    uart_protocol_stream_reset(&another);
    run = consume(&parser, start_bytes, 4);
    const bool first_partial = sound(&run) && run.count == 0 && parser.used == 4;
    StreamRun other = consume(&another, position_bytes, sizeof position_bytes);
    run = consume(&parser, start_bytes + 4, sizeof start_bytes - 4);
    check("two parser instances retain independent candidates", first_partial && sound(&other) &&
          other.count == 1 && position_frame(&other.frames[0]) && sound(&run) &&
          run.count == 1 && start_frame(&run.frames[0]));
}


/* 单独检查错误当字节就复位，防止仅检查最终帧造成遗漏。 */
static void check_rejection_boundaries(void)
{
    UartStreamParser parser;
    memset(&parser, 0xA5, sizeof parser);
    uart_protocol_stream_reset(&parser);
    StreamRun run = consume(&parser, start_bytes, sizeof start_bytes);
    check("reset makes valid START independent of old buffer contents",
          sound(&run) && run.count == 1 && start_frame(&run.frames[0]) && parser.used == 0);

    const struct {
        const char *name;
        uint8_t bytes[8];
        size_t length;
    } cases[] = {
        {"invalid second header byte resets immediately", {0xAA, 0x99}, 2},
        {"invalid version resets immediately", {0xAA, 0x55, 0x02}, 3},
        {"oversize length resets immediately", {0xAA, 0x55, 0x01, 33}, 4},
        {"complete bad CRC candidate resets immediately",
         {0xAA, 0x55, 0x01, 0x00, 0x01, 0x01, 0x65, 0xD1}, 8}
    };
    for (size_t index = 0; index < sizeof cases / sizeof cases[0]; ++index) {
        parser = (UartStreamParser){0};
        run = consume(&parser, cases[index].bytes, cases[index].length);
        check(cases[index].name, sound(&run) && run.count == 0 && parser.used == 0);
    }
}

int main(void)
{
    UartStreamParser parser = {0};
    parser.used = 17;
    uart_protocol_stream_reset(&parser);
    uart_protocol_stream_reset(NULL);
    check("reset clears candidate count", parser.used == 0);
    if (failures != 0) return 1;

    /* 未实现的 feed 不得凭借大量 false 返回获得通过结论。 */
    StreamRun gate = consume(&parser, start_bytes, sizeof start_bytes);
    if (!sound(&gate) || gate.count != 1 || !start_frame(&gate.frames[0])) {
        puts("[PENDING] Stream parser has not passed the valid-frame gate.");
        puts("Reset helper only: 1 check passed. Implement uart_protocol_stream_feed.");
        return 2;
    }
    check_stream();
    check_rejection_boundaries();
    printf("Checks: %u, failed: %u\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
