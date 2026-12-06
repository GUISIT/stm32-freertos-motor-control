//
// Created by 29843 on 2026/11/16.
//

#ifndef MOTORCONTROLLAB_POSITION_CONTROLLER_H
#define MOTORCONTROLLAB_POSITION_CONTROLLER_H

#include <stdbool.h>
#include "speed_controller.h"

/* 位置 P 外环：带符号累计角度 rad 转为未限幅速度参考 rad/s。
 * kp_position_per_s 单位 1/s；不进行角度回绕、限速或积分。
 * 参数及预期输出须有限，kp_position_per_s >= 0。
 */
float position_p_output(float target_position_rad, float measured_position_rad,
                        float kp_position_per_s);

typedef struct
{
    float kp_position_per_s;   // 位置外环增益，单位 1/s。
    float kp_speed;            // 速度比例增益，单位 V/(rad/s)。
    float ki_speed;            // 速度积分增益，单位 V/rad。
    float speeed_limit_rad_s;  // 对称的速度参考上限，单位 rad/s；保留现有字段拼写。
    float voltage_limit_v;     // 对称的实际电压上限，单位 V。
    float dt_s;                // 控制调用周期，单位 s。
}PositionControllerConfig;

typedef struct
{
    PositionControllerConfig config;  // 成功初始化后保存的控制参数。
    SpeedI speed_integrator;           // 跨拍保存的 I 输出，已包含 Ki，单位 V。
}PositionController;

typedef struct
{
    // 一次成功 update 的诊断快照；位置为 rad、速度为 rad/s、电压为 V。
    float position_error_rad;

    float speed_requested_rad_s;
    float speed_reference_rad_s;
    float speed_error_rad_s;

    float p_voltage_v;
    float i_voltage_v;
    float voltage_requested_v;  // 抗饱和处理后的 P+I 请求，仍可能超过电压能力。
    float voltage_applied_v;    // 请求经限幅后的控制器输出，不代表实际硬件已执行。

    bool speed_limited;
    bool voltage_limited;
}PositionControllerOutput;

// 六个配置值必须有限；dt_s > 0，其余字段 >= 0。
// 成功复制配置并清零积分；失败返回 false，保留控制器原状态。
bool position_controller_init(
    PositionController *controller,
    const PositionControllerConfig *config);

// 控制器须已成功初始化，输入允许为零或负数；失败保留原积分和输出快照。
// 返回 false 时由调用方处理故障，不代表已经输出零电压。
bool position_controller_update(
    PositionController *controller,
    float target_position_rad,
    float measured_position_rad,
    float measured_speed_rad_s,
    PositionControllerOutput *output);

void position_controller_reset(
    PositionController *controller);

#endif //MOTORCONTROLLAB_POSITION_CONTROLLER_H
