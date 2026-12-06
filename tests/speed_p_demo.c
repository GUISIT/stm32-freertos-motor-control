#include "speed_controller.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

int main(void)
{
    const struct {
        const char *name;
        float target_rad_s;
        float measured_rad_s;
        float kp;
        float expected_voltage_v;
    } cases[] = {
        {"too slow", 1.0f, 0.73f, 2.0f, 0.54f},
        {"too fast", 1.0f, 1.20f, 2.0f, -0.40f},
        {"on target", 1.0f, 1.0f, 2.0f, 0.0f},
    };
    unsigned failures = 0;

    puts("Host C program started. Checking the P term only.");
    for (unsigned index = 0; index < sizeof(cases) / sizeof(cases[0]); ++index) {
        const float actual = speed_p_output(cases[index].target_rad_s,
                                            cases[index].measured_rad_s,
                                            cases[index].kp);
        if (!isfinite(actual)) {
            puts("NOT IMPLEMENTED or non-finite output: edit speed_p_output in src/speed_p.c.");
            puts("Exit code 2 means the exercise is unfinished; the program did compile and run.");
            return 2;
        }

        const int passed = fabsf(actual - cases[index].expected_voltage_v) <= 0.00001f;
        printf("[%s] %-9s target=%.2f measured=%.2f kp=%.2f P=%.5f V expected=%.5f V\n",
               passed ? "PASS" : "FAIL", cases[index].name,
               cases[index].target_rad_s, cases[index].measured_rad_s,
               cases[index].kp, actual, cases[index].expected_voltage_v);
        if (!passed) {
            ++failures;
        }
    }

    if (failures != 0) {
        puts("P-term checks failed. Check the error sign and the return value.");
        return EXIT_FAILURE;
    }
    puts("All 3 P-term checks passed. Motor closed-loop integration is a later step.");
    return EXIT_SUCCESS;
}
