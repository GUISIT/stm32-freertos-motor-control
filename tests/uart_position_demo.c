#include "uart_protocol.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    UartFrame gate = {.command = UART_COMMAND_SET_POSITION, .payload_length = 4,
                      .payload = {0xE8, 0x03, 0x00, 0x00}};
    float gate_position = 123.25f;
    if (!uart_protocol_decode_position(&gate, 10000, &gate_position)) {
        puts("[PENDING] Implement uart_protocol_decode_position.");
        puts("25 checks await implementation; no application command is executed.");
        return 2;
    }
    const struct {
        const char *name;
        uint8_t command;
        uint8_t length;
        uint8_t payload[4];
        int32_t limit_mrad;
        bool expected_valid;
        float expected_rad;
    } cases[] = {
        {"positive 1000 mrad", 3, 4, {0xE8, 0x03, 0x00, 0x00}, 10000, true, 1.0f},
        {"negative 1000 mrad", 3, 4, {0x18, 0xFC, 0xFF, 0xFF}, 10000, true, -1.0f},
        {"zero position", 3, 4, {0x00, 0x00, 0x00, 0x00}, 10000, true, 0.0f},
        {"positive one mrad", 3, 4, {0x01, 0x00, 0x00, 0x00}, 10000, true, 0.001f},
        {"negative one mrad", 3, 4, {0xFF, 0xFF, 0xFF, 0xFF}, 10000, true, -0.001f},
        {"positive boundary inclusive", 3, 4, {0x10, 0x27, 0x00, 0x00}, 10000, true, 10.0f},
        {"negative boundary inclusive", 3, 4, {0xF0, 0xD8, 0xFF, 0xFF}, 10000, true, -10.0f},
        {"positive one mrad outside", 3, 4, {0x11, 0x27, 0x00, 0x00}, 10000, false, 0.0f},
        {"negative one mrad outside", 3, 4, {0xEF, 0xD8, 0xFF, 0xFF}, 10000, false, 0.0f},
        {"third byte contributes to value", 3, 4, {0x00, 0x00, 0x01, 0x00}, 100000, true, 65.536f},
        {"fourth byte contributes to value", 3, 4, {0x00, 0x00, 0x00, 0x01}, 20000000, true, 16777.216f},
        {"negative value across upper bytes", 3, 4, {0x00, 0x00, 0xFF, 0xFF}, 100000, true, -65.536f},
        {"INT32_MAX within matching limit", 3, 4, {0xFF, 0xFF, 0xFF, 0x7F}, 2147483647, true, 2147483.647f},
        {"INT32_MIN outside symmetric INT32_MAX limit", 3, 4, {0x00, 0x00, 0x00, 0x80}, 2147483647, false, 0.0f},
        {"negative INT32_MAX within matching limit", 3, 4, {0x01, 0x00, 0x00, 0x80}, 2147483647, true, -2147483.647f},
        {"range checked before float rounding", 3, 4, {0xFF, 0xFF, 0xFF, 0x7F}, 2147483646, false, 0.0f},
        {"START cannot be decoded as position", 1, 4, {0xE8, 0x03, 0x00, 0x00}, 10000, false, 0.0f},
        {"unknown command rejected", 255, 4, {0xE8, 0x03, 0x00, 0x00}, 10000, false, 0.0f},
        {"three payload bytes rejected", 3, 3, {0xE8, 0x03, 0x00, 0x00}, 10000, false, 0.0f},
        {"five payload bytes rejected", 3, 5, {0xE8, 0x03, 0x00, 0x00}, 10000, false, 0.0f},
        {"empty payload rejected", 3, 0, {0xE8, 0x03, 0x00, 0x00}, 10000, false, 0.0f},
        {"zero limit rejected", 3, 4, {0x00, 0x00, 0x00, 0x00}, 0, false, 0.0f},
        {"negative limit rejected", 3, 4, {0x00, 0x00, 0x00, 0x00}, -10000, false, 0.0f}
    };
    unsigned failures = 0;
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        UartFrame frame;
        unsigned char before[sizeof frame];
        memset(&frame, 0xA5, sizeof frame);
        frame.command = cases[i].command;
        frame.payload_length = cases[i].length;
        memcpy(frame.payload, cases[i].payload, 4);
        memcpy(before, &frame, sizeof frame);
        float actual_rad = 123.25f;
        unsigned char before_output[sizeof actual_rad];
        memcpy(before_output, &actual_rad, sizeof actual_rad);
        const bool valid = uart_protocol_decode_position(&frame, cases[i].limit_mrad, &actual_rad);
        const bool value_ok = cases[i].expected_valid ?
            isfinite(actual_rad) && fabsf(actual_rad - cases[i].expected_rad) <= 0.00001f :
            memcmp(before_output, &actual_rad, sizeof actual_rad) == 0;
        const bool pass = valid == cases[i].expected_valid && value_ok &&
                          memcmp(before, &frame, sizeof frame) == 0;
        failures += !pass;
        printf("[%s] %s: valid=%d, output=%.9g rad\n",
               pass ? "PASS" : "FAIL", cases[i].name, (int)valid, (double)actual_rad);
    }
    float output = 123.25f;
    const bool null_frame_ok = !uart_protocol_decode_position(NULL, 10000, &output) && output == 123.25f;
    failures += !null_frame_ok;
    printf("[%s] null frame rejected without output change\n", null_frame_ok ? "PASS" : "FAIL");

    UartFrame before_gate = gate;
    const bool null_output_ok = !uart_protocol_decode_position(&gate, 10000, NULL) &&
                               memcmp(&before_gate, &gate, sizeof gate) == 0;
    failures += !null_output_ok;
    printf("[%s] null output rejected without input change\n", null_output_ok ? "PASS" : "FAIL");
    printf("Checks: 25, failed: %u\n", failures);
    return failures == 0 ? 0 : 1;
}
