#include "motion_app.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks = 0;
static unsigned failures = 0;

static void check(const char *name, bool passed)
{
    ++checks;
    failures += !passed;
    printf("[%s] %s\n", passed ? "PASS" : "FAIL", name);
}

/* 通过公开接口构造运行初态；正、负目标及故障均可重复验证。 */
static const PositionControllerConfig flow_config = {
    .kp_position_per_s = 0.5f, .kp_speed = 2.0f, .ki_speed = 8.0f,
    .speeed_limit_rad_s = 0.8f, .voltage_limit_v = 6.0f, .dt_s = 0.01f,
};

static bool near(float actual, float expected)
{
    return fabsf(actual - expected) < 1e-6f;
}

static bool rejected_unchanged(bool accepted, const unsigned char *before, const MotionApp *app)
{
    return !accepted && memcmp(before, app, sizeof *app) == 0;
}

static MotionApp fresh_running(void)
{
    MotionApp app = {0};
    if (!motion_app_init(&app, &flow_config) || !motion_app_set_target(&app, 1.0f) ||
        !motion_app_start(&app, 0.0f, 0.0f, true)) {
        fputs("Fixture setup failed.\n", stderr);
        exit(2);
    }
    return app;
}

static void check_motion_flow(void)
{
    MotionApp app = {0};
    unsigned char before[sizeof app];
    check("null step rejected", !motion_app_step(NULL, 0.0f, 0.0f, true));
    check("null target rejected", !motion_app_set_target(NULL, 1.0f));
    check("null start rejected", !motion_app_start(NULL, 0.0f, 0.0f, true));
    if (!motion_app_init(&app, &flow_config)) exit(2);
    memcpy(before, &app, sizeof app);
    check("NaN target rejected unchanged", rejected_unchanged(motion_app_set_target(&app, NAN), before, &app));
    check("Inf target rejected unchanged", rejected_unchanged(motion_app_set_target(&app, INFINITY), before, &app));
    check("unhealthy start rejected unchanged", rejected_unchanged(motion_app_start(&app, 0.0f, 0.0f, false), before, &app));
    check("NaN position start rejected unchanged", rejected_unchanged(motion_app_start(&app, NAN, 0.0f, true), before, &app));
    check("Inf speed start rejected unchanged", rejected_unchanged(motion_app_start(&app, 0.0f, INFINITY, true), before, &app));
    check("set target accepted", motion_app_set_target(&app, 1.0f) && app.target_position_rad == 1.0f);
    check("start accepted with zero output and integral", motion_app_start(&app, 0.0f, 0.0f, true) && app.state == MOTION_RUNNING && app.voltage_applied_v == 0.0f && app.controller.speed_integrator.integral_v == 0.0f);
    check("first tick I=0.04 V=1.04", motion_app_step(&app, 0.0f, 0.0f, true) && near(app.controller.speed_integrator.integral_v, 0.04f) && near(app.voltage_applied_v, 1.04f));
    check("second tick I=0.08 V=1.08", motion_app_step(&app, 0.0f, 0.0f, true) && near(app.controller.speed_integrator.integral_v, 0.08f) && near(app.voltage_applied_v, 1.08f));
    memcpy(before, &app, sizeof app);
    check("duplicate start rejected unchanged", rejected_unchanged(motion_app_start(&app, 0.0f, 0.0f, true), before, &app));
    check("online target update retains integral and voltage", motion_app_set_target(&app, 2.0f) && near(app.controller.speed_integrator.integral_v, 0.08f) && near(app.voltage_applied_v, 1.08f) && app.state == MOTION_RUNNING);
    motion_app_stop(&app);
    check("stopped step zero and target retained", motion_app_step(&app, 0.0f, 0.0f, true) && app.state == MOTION_STOPPED && app.voltage_applied_v == 0.0f && app.controller.speed_integrator.integral_v == 0.0f && app.target_position_rad == 2.0f);
    check("negative target produces negative output", motion_app_set_target(&app, -1.0f) && motion_app_start(&app, 0.0f, 0.0f, true) && motion_app_step(&app, 0.0f, 0.0f, true) && near(app.controller.speed_integrator.integral_v, -0.04f) && near(app.voltage_applied_v, -1.04f));
    motion_app_stop(&app);
    check("stopped step ignores communication and feedback", motion_app_step(&app, NAN, INFINITY, false) && app.state == MOTION_STOPPED && app.voltage_applied_v == 0.0f && app.controller.speed_integrator.integral_v == 0.0f);

    const struct {
        const char *name;
        float position, speed, target;
        bool communication_ok;
        MotionFault fault;
    } cases[] = {
        {"communication timeout", 0.0f, 0.0f, 1.0f, false, MOTION_FAULT_COMM_TIMEOUT},
        {"NaN position feedback", NAN, 0.0f, 1.0f, true, MOTION_FAULT_FEEDBACK_INVALID},
        {"Inf speed feedback", 0.0f, INFINITY, 1.0f, true, MOTION_FAULT_FEEDBACK_INVALID},
        {"finite inputs overflow control calculation", -FLT_MAX, 0.0f, FLT_MAX, true, MOTION_FAULT_CONTROL_FAILED},
    };
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        app = fresh_running();
        if (!motion_app_step(&app, 0.0f, 0.0f, true) || !motion_app_step(&app, 0.0f, 0.0f, true) || !motion_app_set_target(&app, cases[i].target)) exit(2);
        printf("\nCASE %s; before V=%.5f I=%.5f\n", cases[i].name, app.voltage_applied_v, app.controller.speed_integrator.integral_v);
        const bool ok = motion_app_step(&app, cases[i].position, cases[i].speed, cases[i].communication_ok);
        printf("After fault tick: state=%d fault=%d V=%.5f I=%.5f\n", (int)app.state, (int)app.fault, app.voltage_applied_v, app.controller.speed_integrator.integral_v);
        check("fault tick returns false", !ok);
        check("fault state and reason recorded", app.state == MOTION_FAULT && app.fault == cases[i].fault);
        check("fault tick voltage immediately zero", app.voltage_applied_v == 0.0f);
        check("fault tick integral immediately zero", app.controller.speed_integrator.integral_v == 0.0f);
        memcpy(before, &app, sizeof app);
        check("fault start rejected unchanged", rejected_unchanged(motion_app_start(&app, 0.0f, 0.0f, true), before, &app));
        check("fault target rejected unchanged", rejected_unchanged(motion_app_set_target(&app, 2.0f), before, &app));
        check("next healthy tick keeps original fault and zeros", !motion_app_step(&app, 0.0f, 0.0f, true) && app.state == MOTION_FAULT && app.fault == cases[i].fault && app.voltage_applied_v == 0.0f && app.controller.speed_integrator.integral_v == 0.0f);
    }
}

/* 用真实接口建立故障初态，避免绕过正在验收的故障入口。 */
static MotionApp fresh_fault(MotionFault reason)
{
    MotionApp app = fresh_running();
    if (!motion_app_step(&app, 0.0f, 0.0f, true) ||
        !motion_app_step(&app, 0.0f, 0.0f, true)) {
        fputs("Fault fixture priming failed.\n", stderr);
        exit(2);
    }

    bool update_ok;
    switch (reason) {
    case MOTION_FAULT_COMM_TIMEOUT:
        update_ok = motion_app_step(&app, 0.0f, 0.0f, false);
        break;
    case MOTION_FAULT_FEEDBACK_INVALID:
        update_ok = motion_app_step(&app, NAN, 0.0f, true);
        break;
    case MOTION_FAULT_CONTROL_FAILED:
        if (!motion_app_set_target(&app, FLT_MAX)) exit(2);
        update_ok = motion_app_step(&app, -FLT_MAX, 0.0f, true);
        break;
    default:
        fputs("Unsupported fault fixture.\n", stderr);
        exit(2);
    }
    if (update_ok || app.state != MOTION_FAULT || app.fault != reason) {
        fputs("Fault fixture did not enter expected fault.\n", stderr);
        exit(2);
    }
    return app;
}

static void check_fault_recovery(void)
{
    MotionApp app = {0};
    unsigned char before[sizeof app];
    check("clear null app rejected", !motion_app_clear_fault(NULL, 0.0f, 0.0f, true));

    if (!motion_app_init(&app, &flow_config)) exit(2);
    memcpy(before, &app, sizeof app);
    check("clear while stopped rejected unchanged", rejected_unchanged(motion_app_clear_fault(&app, 0.0f, 0.0f, true), before, &app));

    app = fresh_running();
    if (!motion_app_step(&app, 0.0f, 0.0f, true)) exit(2);
    memcpy(before, &app, sizeof app);
    check("clear while running rejected unchanged", rejected_unchanged(motion_app_clear_fault(&app, 0.0f, 0.0f, true), before, &app));

    app = fresh_fault(MOTION_FAULT_COMM_TIMEOUT);
    app.fault = MOTION_FAULT_NONE; /* 仅用于检查不一致的测试初态。 */
    memcpy(before, &app, sizeof app);
    check("fault state without reason rejected unchanged", rejected_unchanged(motion_app_clear_fault(&app, 0.0f, 0.0f, true), before, &app));

    enum Mutation { UNCHANGED, TARGET_NAN, TARGET_INF, PERIOD_ZERO, GAIN_NAN };
    const struct {
        const char *name;
        MotionFault fault;
        float position, speed;
        bool communication_ok;
        enum Mutation mutation;
    } rejected[] = {
        {"clear bad communication", MOTION_FAULT_COMM_TIMEOUT, 0.0f, 0.0f, false, UNCHANGED},
        {"clear NaN position", MOTION_FAULT_COMM_TIMEOUT, NAN, 0.0f, true, UNCHANGED},
        {"clear Inf position", MOTION_FAULT_COMM_TIMEOUT, INFINITY, 0.0f, true, UNCHANGED},
        {"clear NaN speed", MOTION_FAULT_COMM_TIMEOUT, 0.0f, NAN, true, UNCHANGED},
        {"clear Inf speed", MOTION_FAULT_COMM_TIMEOUT, 0.0f, INFINITY, true, UNCHANGED},
        {"clear NaN stored target", MOTION_FAULT_COMM_TIMEOUT, 0.0f, 0.0f, true, TARGET_NAN},
        {"clear Inf stored target", MOTION_FAULT_COMM_TIMEOUT, 0.0f, 0.0f, true, TARGET_INF},
        {"clear zero configured period", MOTION_FAULT_COMM_TIMEOUT, 0.0f, 0.0f, true, PERIOD_ZERO},
        {"clear NaN configured gain", MOTION_FAULT_COMM_TIMEOUT, 0.0f, 0.0f, true, GAIN_NAN},
        {"clear persistent finite-input overflow", MOTION_FAULT_CONTROL_FAILED, -FLT_MAX, 0.0f, true, UNCHANGED},
    };
    for (size_t i = 0; i < sizeof rejected / sizeof rejected[0]; ++i) {
        app = fresh_fault(rejected[i].fault);
        /* 人工注入旧值，检查失败不写对象；生产故障入口已清零。 */
        app.controller.speed_integrator.integral_v = 0.37f;
        app.voltage_applied_v = 2.0f;
        switch (rejected[i].mutation) {
        case TARGET_NAN: app.target_position_rad = NAN; break;
        case TARGET_INF: app.target_position_rad = INFINITY; break;
        case PERIOD_ZERO: app.controller.config.dt_s = 0.0f; break;
        case GAIN_NAN: app.controller.config.kp_speed = NAN; break;
        case UNCHANGED: break;
        }
        memcpy(before, &app, sizeof app);
        const bool accepted = motion_app_clear_fault(&app, rejected[i].position, rejected[i].speed, rejected[i].communication_ok);
        check(rejected[i].name, rejected_unchanged(accepted, before, &app));
    }

    const struct {
        const char *name;
        MotionFault fault;
        float first_integral_v, first_voltage_v;
    } recovered[] = {
        {"communication", MOTION_FAULT_COMM_TIMEOUT, 0.04f, 1.04f},
        {"feedback", MOTION_FAULT_FEEDBACK_INVALID, 0.04f, 1.04f},
        {"control overflow", MOTION_FAULT_CONTROL_FAILED, 0.064f, 1.664f},
    };
    for (size_t i = 0; i < sizeof recovered / sizeof recovered[0]; ++i) {
        app = fresh_fault(recovered[i].fault);
        const float target = app.target_position_rad;
        const PositionControllerConfig saved_config = app.controller.config;
        /* 非零旧积分也不能被带入试算或清除后的实际控制。 */
        app.controller.speed_integrator.integral_v = 0.37f;
        app.voltage_applied_v = 2.0f;
        printf("\nRECOVER %s\n", recovered[i].name);
        check("healthy clear accepted", motion_app_clear_fault(&app, 0.0f, 0.0f, true));
        check("clear returns stopped with no reason", app.state == MOTION_STOPPED && app.fault == MOTION_FAULT_NONE);
        check("clear leaves real integral and voltage zero", app.controller.speed_integrator.integral_v == 0.0f && app.voltage_applied_v == 0.0f);
        check("clear retains target and configuration", app.target_position_rad == target && memcmp(&app.controller.config, &saved_config, sizeof saved_config) == 0);
        check("healthy step after clear does not auto-start", motion_app_step(&app, 0.0f, 0.0f, true) && app.state == MOTION_STOPPED && app.voltage_applied_v == 0.0f && app.controller.speed_integrator.integral_v == 0.0f);
        memcpy(before, &app, sizeof app);
        check("repeated clear rejected unchanged", rejected_unchanged(motion_app_clear_fault(&app, 0.0f, 0.0f, true), before, &app));
        const bool restarted = motion_app_start(&app, 0.0f, 0.0f, true);
        const bool updated = restarted && motion_app_step(&app, 0.0f, 0.0f, true);
        check("explicit restart first tick excludes probe integral", updated && app.state == MOTION_RUNNING && near(app.controller.speed_integrator.integral_v, recovered[i].first_integral_v) && near(app.voltage_applied_v, recovered[i].first_voltage_v));
    }

    MotionApp other = fresh_running();
    if (!motion_app_step(&other, 0.0f, 0.0f, true)) exit(2);
    unsigned char other_before[sizeof other];
    memcpy(other_before, &other, sizeof other);
    app = fresh_fault(MOTION_FAULT_FEEDBACK_INVALID);
    check("clear preserves other running instance", motion_app_clear_fault(&app, 0.0f, 0.0f, true) && memcmp(other_before, &other, sizeof other) == 0);
}


int main(void)
{
    const PositionControllerConfig config = {
        .kp_position_per_s = 0.5f, .kp_speed = 2.0f, .ki_speed = 8.0f,
        .speeed_limit_rad_s = 0.8f, .voltage_limit_v = 6.0f, .dt_s = 0.01f,
    };
    MotionApp app = {0};

    /* 初始化建立安全上电状态，并把参数传递给内部控制器。 */
    const bool initialized = motion_app_init(&app, &config);
    check("init returns true", initialized);
    if (!initialized) return EXIT_FAILURE;
    check("init copies controller config", memcmp(&app.controller.config, &config, sizeof config) == 0);
    check("init state stopped", app.state == MOTION_STOPPED);
    check("init no fault", app.fault == MOTION_FAULT_NONE);
    check("init target zero", app.target_position_rad == 0.0f);
    check("init voltage zero", app.voltage_applied_v == 0.0f);
    check("init integral zero", app.controller.speed_integrator.integral_v == 0.0f);

    /* 非零旧状态便于发现失败时偷偷清零或部分写入的问题。 */
    app.state = MOTION_RUNNING;
    app.target_position_rad = 1.5f;
    app.voltage_applied_v = 2.0f;
    app.controller.speed_integrator.integral_v = 1.2f;
    unsigned char before[sizeof app];
    memcpy(before, &app, sizeof app);
    PositionControllerConfig bad = config;
    bad.dt_s = 0.0f;
    check("invalid config rejected", !motion_app_init(&app, &bad));
    check("invalid init preserves whole app", memcmp(before, &app, sizeof app) == 0);
    check("null app rejected", !motion_app_init(NULL, &config));
    check("null config rejected", !motion_app_init(&app, NULL));
    check("both init pointers null rejected", !motion_app_init(NULL, NULL));
    check("null config preserves whole app", memcmp(before, &app, sizeof app) == 0);

    /* 直接设置状态仅用于测试夹具；生产代码后续通过启动接口转换。 */
    motion_app_stop(&app);
    check("running stop becomes stopped", app.state == MOTION_STOPPED);
    check("running stop keeps no fault", app.fault == MOTION_FAULT_NONE);
    check("running stop voltage zero", app.voltage_applied_v == 0.0f);
    check("running stop integral zero", app.controller.speed_integrator.integral_v == 0.0f);
    check("running stop retains target", app.target_position_rad == 1.5f);
    check("running stop retains config", memcmp(&app.controller.config, &config, sizeof config) == 0);
    memcpy(before, &app, sizeof app);
    motion_app_stop(&app);
    check("repeated normal stop unchanged", memcmp(before, &app, sizeof app) == 0);

    /* 停止不代替清故障，状态和原因必须保持锁定。 */
    app.state = MOTION_FAULT;
    app.fault = MOTION_FAULT_COMM_TIMEOUT;
    app.voltage_applied_v = 2.0f;
    app.controller.speed_integrator.integral_v = 1.2f;
    motion_app_stop(&app);
    check("fault stop retains fault state", app.state == MOTION_FAULT);
    check("fault stop retains reason", app.fault == MOTION_FAULT_COMM_TIMEOUT);
    check("fault stop voltage zero", app.voltage_applied_v == 0.0f);
    check("fault stop integral zero", app.controller.speed_integrator.integral_v == 0.0f);
    check("fault stop retains target", app.target_position_rad == 1.5f);
    memcpy(before, &app, sizeof app);
    motion_app_stop(&app);
    check("repeated fault stop unchanged", memcmp(before, &app, sizeof app) == 0);
    motion_app_stop(NULL);
    check("null stop returns safely", true);

    /* 命令、跨拍更新和故障当拍停机。 */
    check_motion_flow();

    /* 显式清故障、拒绝保留和重新启动的恢复链。 */
    check_fault_recovery();

    printf("Checks: %u, failed: %u\n", checks, failures);
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
