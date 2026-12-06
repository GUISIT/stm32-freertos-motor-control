#include "speed_controller.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

int main(void)
{
    const struct {
        const char *name;
        float requested_v;
        float lower_v;
        float upper_v;
        float expected_v;
    } cases[] = {
        {"above upper", 20.0f, -6.0f, 6.0f, 6.0f},
        {"below lower", -20.0f, -6.0f, 6.0f, -6.0f},
        {"inside", 3.0f, -6.0f, 6.0f, 3.0f},
        {"at upper", 6.0f, -6.0f, 6.0f, 6.0f},
        {"at lower", -6.0f, -6.0f, 6.0f, -6.0f},
        {"zero", 0.0f, -6.0f, 6.0f, 0.0f},
        {"asymmetric", -2.0f, 0.0f, 6.0f, 0.0f},
        {"equal bounds", 3.0f, 2.0f, 2.0f, 2.0f},
    };
    unsigned failures = 0;

    for (unsigned index = 0; index < sizeof(cases) / sizeof(cases[0]); ++index) {
        const float actual = voltage_limit(cases[index].requested_v,
                                           cases[index].lower_v,
                                           cases[index].upper_v);
        if (!isfinite(actual)) {
            puts("NOT IMPLEMENTED or non-finite output: edit src/voltage_limit.c.");
            puts("The program compiled and started; the exercise is not finished.");
            return 2;
        }
        const int passed = fabsf(actual - cases[index].expected_v) <= 0.00001f;
        printf("[%s] %-12s request=%.2f range=[%.2f, %.2f] actual=%.2f expected=%.2f V\n",
               passed ? "PASS" : "FAIL", cases[index].name,
               cases[index].requested_v, cases[index].lower_v, cases[index].upper_v,
               actual, cases[index].expected_v);
        if (!passed) {
            ++failures;
        }
    }
    if (failures != 0) {
        puts("Voltage limit checks failed. Check both boundaries and the unchanged case.");
        return EXIT_FAILURE;
    }
    puts("All 8 voltage limit checks passed. Feedback integration is the next step.");
    return EXIT_SUCCESS;
}
