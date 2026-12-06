#include "position_controller.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

int main(void)
{
    const struct {
        const char *name;
        float target_rad;
        float measured_rad;
        float kp_per_s;
        float expected_rad_s;
    } cases[] = {
        {"target ahead", 1.0f, 0.2f, 2.0f, 1.6f},
        {"past target", 1.0f, 1.2f, 2.0f, -0.4f},
        {"at target", 1.0f, 1.0f, 2.0f, 0.0f},
        {"zero gain", 1.0f, 0.0f, 0.0f, 0.0f},
        {"accumulated angle", 7.0f, 6.0f, 0.5f, 0.5f},
    };
    unsigned failures = 0;

    puts("Host C check: position error -> target speed. No motor or speed PI is run.");
    for (unsigned index = 0; index < sizeof(cases) / sizeof(cases[0]); ++index) {
        const float actual = position_p_output(cases[index].target_rad,
                                                cases[index].measured_rad,
                                                cases[index].kp_per_s);
        if (!isfinite(actual)) {
            puts("NOT IMPLEMENTED or non-finite output: complete src/position_p.c.");
            puts("The executable built and started; the position P exercise is unfinished.");
            return 2;
        }
        const int passed = fabsf(actual - cases[index].expected_rad_s) <= 0.00001f;
        printf("[%s] %-18s target=%.2f measured=%.2f rad kp=%.2f 1/s speed=%.5f expected=%.5f rad/s\n",
               passed ? "PASS" : "FAIL", cases[index].name,
               cases[index].target_rad, cases[index].measured_rad,
               cases[index].kp_per_s, actual, cases[index].expected_rad_s);
        if (!passed) {
            ++failures;
        }
    }
    if (failures != 0) {
        puts("Position P checks failed. Check the error sign, gain and returned unit.");
        return EXIT_FAILURE;
    }
    puts("All 5 position P checks passed. Cascaded-loop integration is a later step.");
    return EXIT_SUCCESS;
}
