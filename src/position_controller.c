//
// Created by 29843 on 2026/11/16.
//

#include "position_controller.h"

#include <math.h>
#include <stddef.h>



/* 位置外环只计算原始速度指令，后续由组合控制器限速。 */
float position_p_output(float target_position_rad, float measured_position_rad,
                        float kp_position_per_s)
{
    float error_position = target_position_rad - measured_position_rad;
    float target_speed = error_position * kp_position_per_s;
    return target_speed;
}

bool position_controller_init(PositionController *controller, const PositionControllerConfig *config)
{
    // 先检查指针，后续才能读取配置或修改控制器。
    if (controller == NULL || config == NULL)
    {
        return false;
    }

    // 范围比较不能可靠地排除 NaN 和无穷，先检查六个字段是否有限。
    if (!isfinite(config->kp_position_per_s) ||
        !isfinite(config->kp_speed) ||
        !isfinite(config->ki_speed) ||
        !isfinite(config->speeed_limit_rad_s) ||
        !isfinite(config->voltage_limit_v) ||
        !isfinite(config->dt_s))
    {
        return false;
    }

    // 周期必须为正；零增益、零限速或零限压是允许的配置。
    if (config->kp_position_per_s < 0.0f ||
        config->kp_speed < 0.0f ||
        config->ki_speed < 0.0f ||
        config->speeed_limit_rad_s < 0.0f ||
        config->voltage_limit_v < 0.0f ||
        config->dt_s <= 0.0f)
    {
        return false;
    }

    // 全部校验通过后再写入，失败时保留旧配置和积分。
    controller->config = *config;
    controller->speed_integrator.integral_v = 0.0f;
    return true;
}

bool position_controller_update(
    PositionController *controller,
    float target_position_rad,
    float measured_position_rad,
    float measured_speed_rad_s,
    PositionControllerOutput *output)
{
    // 零或负的位置/速度是合法输入；这里只拒绝空指针和非有限数。
    if (controller == NULL || output == NULL)
    {
        return false;
    }
    if (!isfinite(target_position_rad) ||
        !isfinite(measured_position_rad) ||
        !isfinite(measured_speed_rad_s))
    {
        return false;
    }
    if (!isfinite(controller->speed_integrator.integral_v))
    {
        return false;
    }

    // 外层副本保护整拍计算：只有最终检查通过，才保存到真实控制器。
    SpeedI next_integrator = controller->speed_integrator;
    // 本拍快照与跨拍积分分开存储，失败时不覆盖调用方的旧输出。
    PositionControllerOutput result = {0};

    // 位置外环：位置误差 rad -> 原始速度指令 rad/s -> 限幅后的内环目标。
    result.position_error_rad = target_position_rad - measured_position_rad;
    result.speed_requested_rad_s = position_p_output(target_position_rad, measured_position_rad, controller->config.kp_position_per_s);
    result.speed_reference_rad_s = speed_limit(result.speed_requested_rad_s, -controller->config.speeed_limit_rad_s, controller->config.speeed_limit_rad_s);
    // 速度内环使用限幅后的目标；P 只做记录，有状态的抗饱和 PI 只调用一次。
    result.speed_error_rad_s = result.speed_reference_rad_s - measured_speed_rad_s;
    result.p_voltage_v = speed_p_output(result.speed_reference_rad_s, measured_speed_rad_s,controller->config.kp_speed);
    result.voltage_requested_v  = speed_pi_aw_update(&next_integrator,result.speed_reference_rad_s, measured_speed_rad_s,
                         controller->config.kp_speed,controller->config.ki_speed,  controller->config.dt_s,
                         -controller->config.voltage_limit_v,controller->config.voltage_limit_v);
    // PI 返回请求电压；实际允许施加的电压还必须经过独立限幅。
    result.voltage_applied_v = voltage_limit(result.voltage_requested_v, -controller->config.voltage_limit_v, controller->config.voltage_limit_v);
    // 读取试算后被接受的 I，不再调用积分更新函数。
    result.i_voltage_v = next_integrator.integral_v;

    // 标志按未限幅请求判断；恰好等于边界不算发生限幅。
    if (result.speed_requested_rad_s > controller->config.speeed_limit_rad_s || result.speed_requested_rad_s < -controller->config.speeed_limit_rad_s)
    {
        result.speed_limited = true;
    }
    else
    {
        result.speed_limited = false;
    }
    if (result.voltage_requested_v > controller->config.voltage_limit_v || result.voltage_requested_v < - controller->config.voltage_limit_v)
    {
        result.voltage_limited = true;
    }
    else
    {
        result.voltage_limited = false;
    }

    // 任一计算结果异常时丢弃本拍副本，保留真实积分和上一拍输出。
    if (!isfinite(result.position_error_rad) ||
        !isfinite(result.speed_requested_rad_s) ||
        !isfinite(result.speed_reference_rad_s) ||
        !isfinite(result.speed_error_rad_s) ||
        !isfinite(result.p_voltage_v) ||
        !isfinite(result.i_voltage_v) ||
        !isfinite(result.voltage_requested_v) ||
        !isfinite(result.voltage_applied_v))
    {
        return false;
    }

    // 全部检查通过后发布本拍快照并保存积分，不提供跨任务的原子访问。
    *output = result;
    controller->speed_integrator = next_integrator;
    return true;
}

void position_controller_reset(
    PositionController *controller)
{
    // reset 只清积分，配置保持；执行电压置零由调用方的启停/故障逻辑负责。
    if (controller == NULL)
    {
        return;
    }
    controller->speed_integrator.integral_v = 0.0f;
}
