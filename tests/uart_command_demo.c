#include "uart_protocol.h"
#include <stdio.h>
#include <string.h>

int main(void)
{
    /* 核心函数未完成时明确 PENDING，不能靠全部拒绝获得通过。 */
    UartFrame gate = {.command = UART_COMMAND_START, .payload_length = 0};
    if (!uart_protocol_command_length_valid(&gate)) {
        puts("[PENDING] Implement uart_protocol_command_length_valid.");
        puts("18 checks await implementation; no command execution is involved.");
        return 2;
    }

    const struct {
        const char *name;
        uint8_t command;
        uint8_t length;
        bool expected;
    } cases[] = {
        {"START has no payload", UART_COMMAND_START, 0, true},
        {"STOP has no payload", UART_COMMAND_STOP, 0, true},
        {"SET_POSITION has four payload bytes", UART_COMMAND_SET_POSITION, 4, true},
        {"CLEAR_FAULT has no payload", UART_COMMAND_CLEAR_FAULT, 0, true},
        {"HEARTBEAT has no payload", UART_COMMAND_HEARTBEAT, 0, true},
        {"GET_STATUS has no payload", UART_COMMAND_GET_STATUS, 0, true},
        {"START rejects payload", UART_COMMAND_START, 1, false},
        {"STOP rejects payload", UART_COMMAND_STOP, 4, false},
        {"SET_POSITION rejects zero bytes", UART_COMMAND_SET_POSITION, 0, false},
        {"SET_POSITION rejects three bytes", UART_COMMAND_SET_POSITION, 3, false},
        {"SET_POSITION rejects five bytes", UART_COMMAND_SET_POSITION, 5, false},
        {"CLEAR_FAULT rejects payload", UART_COMMAND_CLEAR_FAULT, 1, false},
        {"HEARTBEAT rejects payload", UART_COMMAND_HEARTBEAT, 1, false},
        {"GET_STATUS rejects payload", UART_COMMAND_GET_STATUS, 1, false},
        {"unknown command 00 rejected", 0x00, 0, false},
        {"unknown command FF rejected", 0xFF, 0, false},
        {"oversize payload length rejected", UART_COMMAND_START, 33, false}
    };
    unsigned failures = 0;
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        UartFrame frame;
        unsigned char before[sizeof frame];
        memset(&frame, 0xA5, sizeof frame);
        frame.command = cases[i].command;
        frame.payload_length = cases[i].length;
        memcpy(before, &frame, sizeof frame);
        const bool actual = uart_protocol_command_length_valid(&frame);
        const bool pass = actual == cases[i].expected &&
                          memcmp(before, &frame, sizeof frame) == 0;
        failures += !pass;
        printf("[%s] %s\n", pass ? "PASS" : "FAIL", cases[i].name);
    }
    const bool null_rejected = !uart_protocol_command_length_valid(NULL);
    failures += !null_rejected;
    printf("[%s] null frame rejected\n", null_rejected ? "PASS" : "FAIL");
    printf("Checks: 18, failed: %u\n", failures);
    return failures == 0 ? 0 : 1;
}
