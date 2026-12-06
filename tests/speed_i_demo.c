#include "speed_controller.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

int main(void)
{
    SpeedI first = {.integral_v = 0.0f};
    SpeedI second = {.integral_v = 1.5f};
    const struct {
        const char *name;
        SpeedI *state;
        float error_rad_s;
        float ki;
        float dt_s;
        float expected_v;
    } cases[] = {
        {"first increment", &first, 0.2f, 2.0f, 0.01f, 0.004f},
        {"accumulate", &first, 0.2f, 2.0f, 0.01f, 0.008f},
        {"zero error holds", &first, 0.0f, 2.0f, 0.01f, 0.008f},
        {"negative error", &first, -0.1f, 2.0f, 0.01f, 0.006f},
        {"zero ki holds", &first, 0.2f, 0.0f, 0.01f, 0.006f},
        {"different dt", &first, 0.2f, 2.0f, 0.02f, 0.014f},
        {"second instance", &second, -0.25f, 4.0f, 0.02f, 1.480f},
        {"first preserved", &first, 0.0f, 2.0f, 0.01f, 0.014f},
    };
    unsigned failures = 0;

    puts("Host C program started. Checking the stateful I term only.");
    for (unsigned index = 0; index < sizeof(cases) / sizeof(cases[0]); ++index) {
        const float first_before = first.integral_v;
        const float second_before = second.integral_v;
        const float actual = speed_i_update(cases[index].state,
                                             cases[index].error_rad_s,
                                             cases[index].ki,
                                             cases[index].dt_s);
        if (!isfinite(actual)) {
            puts("NOT IMPLEMENTED or non-finite output: edit src/speed_i.c.");
            puts("The program compiled and started; the I-term exercise is unfinished.");
            return 2;
        }
        const int other_unchanged = cases[index].state == &first
            ? second.integral_v == second_before
            : first.integral_v == first_before;
        const int passed = isfinite(cases[index].state->integral_v)
            && fabsf(actual - cases[index].expected_v) <= 0.00001f
            && fabsf(cases[index].state->integral_v - cases[index].expected_v) <= 0.00001f
            && other_unchanged;
        printf("[%s] %-17s returned=%.5f state=%.5f expected=%.5f V other=%s\n",
               passed ? "PASS" : "FAIL", cases[index].name,
               actual, cases[index].state->integral_v, cases[index].expected_v,
               other_unchanged ? "unchanged" : "CHANGED");
        if (!passed) {
            ++failures;
        }
    }
    if (failures != 0) {
        puts("I-term checks failed. Check accumulation, dt, saved state and return value.");
        return EXIT_FAILURE;
    }
    puts("All 8 I-term checks passed. This is not a closed-loop PI test.");
    return EXIT_SUCCESS;
}
