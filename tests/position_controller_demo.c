//
// Created by 29843 on 2026/11/18.
//
#include "position_controller.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

/* 各案例共用的基础控制参数。 */
const PositionControllerConfig base_config = {
    .kp_position_per_s = 0.5f,
    .kp_speed = 2.0f,
    .ki_speed = 8.0f,
    .speeed_limit_rad_s = 0.8f,
    .voltage_limit_v = 6.0f,
    .dt_s = 0.01f,
};

/* 浮点检查：允许微小误差，并打印实际值和预期值。 */
static bool check_float(const char *case_name, const char *field_name, float actual, float expected)
{
    const bool passed = isfinite(actual) && isfinite(expected) && fabsf(actual - expected) <= 0.00001f;

    printf("[%s] %s / %s: actual=%.5f expected=%.5f\n", passed ? "PASS" : "FAIL", case_name, field_name, actual, expected);

    return passed;
}

/* 布尔检查：检查接口返回值或状态标志。 */
static bool check_bool(const char *case_name, const char *field_name, bool actual, bool expected)
{
    const bool passed = actual == expected;

    printf("[%s] %s / %s: actual=%s expected=%s\n", passed ? "PASS" : "FAIL", case_name, field_name, actual ? "true" : "false", expected ? "true" : "false");

    return passed;
}

/* 测试入口：准备数据、执行案例并汇总失败次数。 */
int main(void)
{
    /* 案例包含固定输入、首拍输出，以及第二拍变化的三个电压预期值。 */
    typedef struct
    {
        const char *name;

        float target_position_rad;
        float measured_position_rad;
        float measured_speed_rad_s;

        float voltage_limit_v;

        PositionControllerOutput expected;
        float second_i_voltage_v;
        float second_voltage_requested_v;
        float second_voltage_applied_v;
    } UpdateCase;

    unsigned failures = 0;

    /* 初始化测试：预先放入旧积分，确认初始化会将其清零。 */
    PositionController controller = {0};
    controller.speed_integrator.integral_v = 123.0f;

    const bool init_ok = position_controller_init(&controller, &base_config);
    const float actual = controller.speed_integrator.integral_v;
    const float expected = 0.0f;
    const bool passed = init_ok && isfinite(actual) && fabsf(actual - expected) <= 0.00001f;

    failures += !passed;
    printf("[%s] init clears integral: actual=%.5f expected=%.5f\n", passed ? "PASS" : "FAIL", actual, expected);

    /* 两拍案例表：各案例独立初始化，同一案例的两拍共享积分状态。 */
    const UpdateCase cases[] = {
        {
            .name = "positive first tick",

            .target_position_rad = 1.0f,
            .measured_position_rad = 0.0f,
            .measured_speed_rad_s = 0.0f,

            .voltage_limit_v = 6.0f,

            .expected = {
                .position_error_rad = 1.0f,
                .speed_requested_rad_s = 0.5f,
                .speed_reference_rad_s = 0.5f,
                .speed_error_rad_s = 0.5f,

                .p_voltage_v = 1.0f,
                .i_voltage_v = 0.04f,
                .voltage_requested_v = 1.04f,
                .voltage_applied_v = 1.04f,

                .speed_limited = false,
                .voltage_limited = false,
            },
            .second_i_voltage_v = 0.08f,
            .second_voltage_requested_v = 1.08f,
            .second_voltage_applied_v = 1.08f,
        },
        {
            .name = "positive speed limited",

            .target_position_rad = 2.3f,
            .measured_position_rad = 0.3f,
            .measured_speed_rad_s = 0.0f,

            .voltage_limit_v = 6.0f,

            .expected = {
                .position_error_rad = 2.0f,
                .speed_requested_rad_s = 1.0f,
                .speed_reference_rad_s = 0.8f,
                .speed_error_rad_s = 0.8f,

                .p_voltage_v = 1.6f,
                .i_voltage_v = 0.064f,
                .voltage_requested_v = 1.664f,
                .voltage_applied_v = 1.664f,

                .speed_limited = true,
                .voltage_limited = false,
            },
            .second_i_voltage_v = 0.128f,
            .second_voltage_requested_v = 1.728f,
            .second_voltage_applied_v = 1.728f,
        },
        {
            .name = "positive speed and voltage limited",

            .target_position_rad = 2.3f,
            .measured_position_rad = 0.3f,
            .measured_speed_rad_s = 0.0f,

            .voltage_limit_v = 1.0f,

            .expected = {
                .position_error_rad = 2.0f,
                .speed_requested_rad_s = 1.0f,
                .speed_reference_rad_s = 0.8f,
                .speed_error_rad_s = 0.8f,

                .p_voltage_v = 1.6f,
                .i_voltage_v = 0.0f,
                .voltage_requested_v = 1.6f,
                .voltage_applied_v = 1.0f,

                .speed_limited = true,
                .voltage_limited = true,
            },
            .second_i_voltage_v = 0.0f,
            .second_voltage_requested_v = 1.6f,
            .second_voltage_applied_v = 1.0f,
        },
    };

    /* 独立案例每次重新初始化，避免上一案例的积分影响下一案例。 */
    for (size_t index = 0; index < sizeof(cases) / sizeof(cases[0]); ++index)
    {
        const UpdateCase *test = &cases[index];
        PositionControllerConfig config = base_config;
        config.voltage_limit_v = test->voltage_limit_v;

        PositionController controller = {0};
        PositionControllerOutput output = {0};

        /* 初始化失败时跳过本案例，避免继续使用控制器。 */
        bool init = position_controller_init(&controller, &config);
        if (!check_bool(test->name, "init", init, true))
        {
            ++failures;
            continue;
        }

        /* 更新成功后才检查本拍输出。 */
        bool update_1 = position_controller_update(&controller, test->target_position_rad, test->measured_position_rad, test->measured_speed_rad_s, &output);
        if (!check_bool(test->name, "update_1", update_1, true))
        {
            ++failures;
            continue;
        }
        failures += !check_float(test->name, "position_error_rad", output.position_error_rad, test->expected.position_error_rad);
        failures += !check_float(test->name, "speed_requested_rad_s", output.speed_requested_rad_s, test->expected.speed_requested_rad_s);
        failures += !check_float(test->name, "speed_reference_rad_s", output.speed_reference_rad_s, test->expected.speed_reference_rad_s);
        failures += !check_float(test->name, "speed_error_rad_s", output.speed_error_rad_s, test->expected.speed_error_rad_s);

        failures += !check_float(test->name, "p_voltage_v", output.p_voltage_v, test->expected.p_voltage_v);
        failures += !check_float(test->name, "i_voltage_v", output.i_voltage_v, test->expected.i_voltage_v);
        failures += !check_float(test->name, "voltage_requested_v", output.voltage_requested_v, test->expected.voltage_requested_v);
        failures += !check_float(test->name, "voltage_applied_v", output.voltage_applied_v, test->expected.voltage_applied_v);

        failures += !check_bool(test->name, "speed_limited", output.speed_limited, test->expected.speed_limited);
        failures += !check_bool(test->name, "voltage_limited", output.voltage_limited, test->expected.voltage_limited);

        /* 第二拍沿用未变化的预期，只覆盖积分、请求电压和实际电压。 */
        PositionControllerOutput expected_second = test->expected;
        expected_second.i_voltage_v = test->second_i_voltage_v;
        expected_second.voltage_requested_v = test->second_voltage_requested_v;
        expected_second.voltage_applied_v = test->second_voltage_applied_v;
        bool update_2 = position_controller_update(&controller, test->target_position_rad, test->measured_position_rad, test->measured_speed_rad_s, &output);

        if (!check_bool(test->name, "update_2", update_2, true))
        {
            ++failures;
            continue;
        }
        /* 检查第二拍全部输出，不再复用第一拍的积分预期。 */
        failures += !check_float(test->name, "tick2/position_error_rad", output.position_error_rad, expected_second.position_error_rad);
        failures += !check_float(test->name, "tick2/speed_requested_rad_s", output.speed_requested_rad_s, expected_second.speed_requested_rad_s);
        failures += !check_float(test->name, "tick2/speed_reference_rad_s", output.speed_reference_rad_s, expected_second.speed_reference_rad_s);
        failures += !check_float(test->name, "tick2/speed_error_rad_s", output.speed_error_rad_s, expected_second.speed_error_rad_s);

        failures += !check_float(test->name, "tick2/p_voltage_v", output.p_voltage_v, expected_second.p_voltage_v);
        failures += !check_float(test->name, "tick2/i_voltage_v", output.i_voltage_v, expected_second.i_voltage_v);
        failures += !check_float(test->name, "tick2/voltage_requested_v", output.voltage_requested_v, expected_second.voltage_requested_v);
        failures += !check_float(test->name, "tick2/voltage_applied_v", output.voltage_applied_v, expected_second.voltage_applied_v);

        failures += !check_bool(test->name, "tick2/speed_limited", output.speed_limited, expected_second.speed_limited);
        failures += !check_bool(test->name, "tick2/voltage_limited", output.voltage_limited, expected_second.voltage_limited);
    }

    /* 所有检查共用同一个计数器，退出码反映整体测试结果。 */
    printf("Failed checks: %u\n", failures);
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
