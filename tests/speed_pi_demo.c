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
        float target_rad_s;
        float measured_rad_s;
        float kp;
        float ki;
        float dt_s;
        float expected_request_v;
        float expected_integral_v;
    } cases[] = {
        {"P plus new I", &first, 1.0f, 0.8f, 2.0f, 2.0f, 0.01f, 0.404f, 0.004f},
        {"accumulation", &first, 1.0f, 0.8f, 2.0f, 2.0f, 0.01f, 0.408f, 0.008f},
        {"zero error holds I", &first, 1.0f, 1.0f, 2.0f, 2.0f, 0.01f, 0.008f, 0.008f},
        {"negative error", &first, 1.0f, 1.1f, 2.0f, 2.0f, 0.01f, -0.194f, 0.006f},
        {"second and zero Ki", &second, 1.0f, 0.5f, 4.0f, 0.0f, 0.01f, 3.500f, 1.500f},
        {"first preserved", &first, 1.0f, 1.0f, 2.0f, 2.0f, 0.01f, 0.006f, 0.006f},
        {"unlimited request", &first, 1.0f, 0.0f, 20.0f, 2.0f, 0.01f, 20.026f, 0.026f},
        {"forward Ki and dt", &first, 1.0f, 0.5f, 4.0f, 3.0f, 0.02f, 2.056f, 0.056f},
    };
    unsigned failures = 0;

    puts("Host C program started. Checking PI composition only.");
    for (unsigned index = 0; index < sizeof(cases) / sizeof(cases[0]); ++index) {
        const float first_before = first.integral_v;
        const float second_before = second.integral_v;
        const float actual = speed_pi_update(cases[index].state,
                                              cases[index].target_rad_s,
                                              cases[index].measured_rad_s,
                                              cases[index].kp,
                                              cases[index].ki,
                                              cases[index].dt_s);
        if (!isfinite(actual)) {
            puts("NOT IMPLEMENTED or non-finite output: edit src/speed_pi.c.");
            puts("The program compiled and started; the PI composition is unfinished.");
            return 2;
        }
        const int other_unchanged = cases[index].state == &first
            ? second.integral_v == second_before
            : first.integral_v == first_before;
        const int passed = isfinite(cases[index].state->integral_v)
            && fabsf(actual - cases[index].expected_request_v) <= 0.00001f
            && fabsf(cases[index].state->integral_v - cases[index].expected_integral_v) <= 0.00001f
            && other_unchanged;
        printf("[%s] %-19s request=%.5f expected=%.5f I=%.5f expected_I=%.5f V other=%s\n",
               passed ? "PASS" : "FAIL", cases[index].name, actual,
               cases[index].expected_request_v, cases[index].state->integral_v,
               cases[index].expected_integral_v, other_unchanged ? "unchanged" : "CHANGED");
        if (!passed) {
            ++failures;
        }
    }
    if (failures != 0) {
        puts("PI composition checks failed. Check function arguments, update count and sum.");
        return EXIT_FAILURE;
    }
    puts("All 8 PI composition checks passed. Motor closed-loop testing is the next step.");
    return EXIT_SUCCESS;
}
