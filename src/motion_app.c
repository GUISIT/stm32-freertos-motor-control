//
// Created by 29843 on 2026/11/19.
//

#include "motion_app.h"

#include <math.h>


bool motion_app_init(MotionApp *app, const PositionControllerConfig *config)
{
    if (app == NULL ||config ==NULL)
    {
        return  false;
    }
    // 先构造局部对象，配置非法时不覆盖调用方的旧应用。
    MotionApp init_app = {0};
    if (!position_controller_init(&init_app.controller, config))
    {
        return false;
    }
    init_app.state = MOTION_STOPPED;
    init_app.fault = MOTION_FAULT_NONE;
    init_app.target_position_rad = 0.0f;
    init_app.voltage_applied_v = 0.0f;
    *app = init_app;
    return true;
}

void motion_app_stop(MotionApp *app)
{
    if (app == NULL)
    {
        return;
    }
    position_controller_reset(&app->controller);
    app->voltage_applied_v = 0.0f;
    app->sample.voltage_requested_v = 0.0f;
    // 没有新的反馈输入，保留缓存的位置、速度和有效标志。
    // stop 不负责解锁故障，避免停止命令绕过显式恢复。
    if (app->state != MOTION_FAULT)
    {
        app->state = MOTION_STOPPED;
    }
}

bool motion_app_set_target(MotionApp *app, float target_position_rad)
{
    if ((app == NULL) || (!isfinite(target_position_rad)))
    {
        return  false;
    }
    if (app->state == MOTION_FAULT)
    {
        return false;
    }
    // 只保存目标，控制计算和积分更新留到下一次 step。
    app->target_position_rad = target_position_rad;
    return true;
}

bool motion_app_start(
    MotionApp *app,
    float measured_position_rad,
    float measured_speed_rad_s,
    bool communication_ok)
{
    // 拒绝运行中重复启动，防止 START 意外重置正在累计的积分。
    if ((app == NULL) || (!isfinite(app->target_position_rad)) || (!isfinite(measured_position_rad)) ||
        (!isfinite(measured_speed_rad_s)) || (app->state != MOTION_STOPPED) || (!communication_ok) || (app->fault != MOTION_FAULT_NONE))
    {
        return false;
    }
    // 所有拒绝条件已检查；成功启动才采纳本次反馈，不计算控制电压。
    position_controller_reset(&app->controller);
    app->voltage_applied_v = 0.0f;
    app->sample.voltage_requested_v = 0.0f;
    app->sample.measured_position_rad = measured_position_rad;
    app->sample.measured_speed_rad_s = measured_speed_rad_s;
    app->sample.feedback_valid = true;
    app->state = MOTION_RUNNING;
    return  true;
}

bool motion_app_step(
    MotionApp *app,
    float measured_position_rad,
    float measured_speed_rad_s,
    bool communication_ok)
{
    if (app == NULL)
    {
        return false;
    }
    // 所有状态都接收反馈；非法时保留上一组有限数值，继续走状态机。
    if (isfinite(measured_position_rad) && isfinite(measured_speed_rad_s))
    {
        app->sample.measured_position_rad = measured_position_rad;
        app->sample.measured_speed_rad_s = measured_speed_rad_s;
        app->sample.feedback_valid = true;
    }
    else
    {
        app->sample.feedback_valid = false;
        // 这里不能提前返回，运行态仍须进入下面的故障停机路径。
    }
    // 停止与故障均不执行控制更新，避免继续累计积分。
    if (app->state == MOTION_STOPPED)
    {
        app->voltage_applied_v = 0.0f;
        app->sample.voltage_requested_v = 0.0f;
        app->controller.speed_integrator.integral_v = 0.0f;
        return true;
    }
    if (app->state == MOTION_FAULT)
    {
        app->voltage_applied_v = 0.0f;
        app->sample.voltage_requested_v = 0.0f;
        app->controller.speed_integrator.integral_v = 0.0f;
        // 健康输入不会自动解锁，必须显式调用 clear_fault。
        return false;
    }
    if (app->state == MOTION_RUNNING)
    {
        // 先检查健康条件，异常时在本次调用内清积分、置零输出。
        if (!communication_ok)
        {
            app->state = MOTION_FAULT;
            app->fault = MOTION_FAULT_COMM_TIMEOUT;
            motion_app_stop(app);
            return false;
        }
        if (!isfinite(measured_position_rad) || !isfinite(measured_speed_rad_s))
        {
            app->state = MOTION_FAULT;
            app->fault = MOTION_FAULT_FEEDBACK_INVALID;
            motion_app_stop(app);
            return false;
        }
        PositionControllerOutput output = {0};
        bool const ok = position_controller_update(&app->controller,app->target_position_rad,measured_position_rad,measured_speed_rad_s,&output);
        if (!ok)
        {
            app->state = MOTION_FAULT;
            app->fault = MOTION_FAULT_CONTROL_FAILED;
            // 控制器失败保留旧积分，应用故障停机仍须主动清零。
            motion_app_stop(app);
            return false;
        }
        else
        {
            app->voltage_applied_v = output.voltage_applied_v;
            app->sample.voltage_requested_v = output.voltage_requested_v;
            return true;
        }
    }
    return false;
}

bool motion_app_clear_fault(
    MotionApp *app,
    float measured_position_rad,
    float measured_speed_rad_s,
    bool communication_ok)
{
    // 所有检查均在修改真实应用前完成，失败保留原对象。
    if (app == NULL)
    {
        return false;
    }
    if (app->state != MOTION_FAULT || app->fault == MOTION_FAULT_NONE)
    {
        return false;
    }
    if (!communication_ok)
    {
        return false;
    }
    if (!isfinite(measured_position_rad) || !isfinite(measured_speed_rad_s)|| !isfinite(app->target_position_rad))
    {
        return false;
    }

    // 临时实例从零积分试算，恢复检查不会污染真实控制状态。
    PositionController probe = {0};
    PositionControllerOutput probe_output = {0};
    // 复用初始化检查配置；这里不会重新初始化真实应用。
    if (!position_controller_init(&probe,&app->controller.config))
    {
        return false;
    }
    // 有限输入仍可能运算溢出，复用 update 对本拍结果的校验。
    if (!position_controller_update(&probe,app->target_position_rad,measured_position_rad,measured_speed_rad_s,&probe_output))
    {
        return false;
    }
    
    // 只用试算结果判断能否恢复，不发布其积分或电压。
    // 全部通过后才清真实输出，回到停止；新的 START 才允许运行。
    motion_app_stop(app);
    app->state = MOTION_STOPPED;
    app->fault = MOTION_FAULT_NONE;
    // 恢复检查通过后才采纳反馈；probe 的电压和积分不发布。
    app->sample.measured_position_rad = measured_position_rad;
    app->sample.measured_speed_rad_s = measured_speed_rad_s;
    app->sample.feedback_valid = true;
    return true;
}
/* 只复制当前状态与已保存的控制数据，不额外运行控制器。 */
bool motion_app_get_status(const MotionApp *app, MotionStatus *status)
{
    if (app == NULL || status == NULL)
    {
        return false;
    }
    // 局部结果完整填写后再提交；读取不会改变积分或任何应用字段。
    MotionStatus next = {0};
    next.state = app->state;
    next.fault = app->fault;
    next.target_position_rad = app->target_position_rad;
    next.measured_position_rad = app->sample.measured_position_rad;
    next.measured_speed_rad_s = app->sample.measured_speed_rad_s;
    next.voltage_requested_v = app->sample.voltage_requested_v;
    next.voltage_applied_v = app->voltage_applied_v;
    next.feedback_valid = app->sample.feedback_valid;
    *status = next;
    return true;
}
