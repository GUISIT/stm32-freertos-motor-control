#include "speed_controller.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

int main(void)
{
    const struct {
        const char *name;
        float initial_i_v;
        float target_rad_s;
        float measured_rad_s;
        float kp;
        float ki;
        float dt_s;
        float lower_v;
        float upper_v;
        float expected_request_v;
        float expected_i_v;
    } cases[] = {
        {"inside accepts", 0.0f, 1.0f, 0.75f, 2.0f, 4.0f, 0.25f, -1.0f, 1.0f, 0.75f, 0.25f},
        {"upper crossing blocks", 0.25f, 1.0f, 0.75f, 2.0f, 8.0f, 0.25f, -1.0f, 1.0f, 0.75f, 0.25f},
        {"lower crossing blocks", -0.25f, 0.75f, 1.0f, 2.0f, 8.0f, 0.25f, -1.0f, 1.0f, -0.75f, -0.25f},
        {"P alone above limit", 0.0f, 1.0f, 0.0f, 2.0f, 8.0f, 0.01f, -1.0f, 1.0f, 2.0f, 0.0f},
        {"upper allows unwind", 3.0f, 0.75f, 1.0f, 2.0f, 4.0f, 0.25f, -1.0f, 1.0f, 2.25f, 2.75f},
        {"lower allows unwind", -3.0f, 1.0f, 0.75f, 2.0f, 4.0f, 0.25f, -1.0f, 1.0f, -2.25f, -2.75f},
        {"at upper accepts", 0.25f, 1.0f, 0.75f, 2.0f, 4.0f, 0.25f, -1.0f, 1.0f, 1.0f, 0.5f},
        {"at lower accepts", -0.25f, 0.75f, 1.0f, 2.0f, 4.0f, 0.25f, -1.0f, 1.0f, -1.0f, -0.5f},
        {"zero error holds", 2.0f, 1.0f, 1.0f, 2.0f, 4.0f, 0.25f, -1.0f, 1.0f, 2.0f, 2.0f},
        {"zero Ki holds", 0.375f, 1.0f, 0.75f, 2.0f, 0.0f, 0.25f, -1.0f, 1.0f, 0.875f, 0.375f},
        {"asymmetric bounds", 0.25f, 0.75f, 1.0f, 2.0f, 4.0f, 0.25f, 0.0f, 2.0f, -0.25f, 0.25f},
        {"equal bounds", 0.0f, 1.0f, 0.0f, 2.0f, 8.0f, 0.01f, 0.0f, 0.0f, 2.0f, 0.0f},
    };
    unsigned failures = 0;

    puts("Host C program started. Checking candidate-based conditional integration only.");
    for (unsigned index = 0; index < sizeof(cases) / sizeof(cases[0]); ++index) {
        SpeedI state = {.integral_v = cases[index].initial_i_v};
        const float actual = speed_pi_aw_update(&state,
                                                 cases[index].target_rad_s,
                                                 cases[index].measured_rad_s,
                                                 cases[index].kp,
                                                 cases[index].ki,
                                                 cases[index].dt_s,
                                                 cases[index].lower_v,
                                                 cases[index].upper_v);
        if (!isfinite(actual)) {
            puts("NOT IMPLEMENTED or non-finite output: edit src/speed_pi_aw.c.");
            puts("The program compiled and started; the conditional integration is unfinished.");
            return 2;
        }
        const int passed = isfinite(state.integral_v)
            && fabsf(actual - cases[index].expected_request_v) <= 0.00001f
            && fabsf(state.integral_v - cases[index].expected_i_v) <= 0.00001f;
        printf("[%s] %-23s request=%.5f expected=%.5f I=%.5f expected_I=%.5f V\n",
               passed ? "PASS" : "FAIL", cases[index].name, actual,
               cases[index].expected_request_v, state.integral_v, cases[index].expected_i_v);
        if (!passed) {
            ++failures;
        }
    }
    if (failures != 0) {
        puts("Conditional integration checks failed. Check candidate state, direction and returned request.");
        return EXIT_FAILURE;
    }
    puts("All 12 conditional integration checks passed. Actuator limiting and motor tests are separate.");
    return EXIT_SUCCESS;
}
