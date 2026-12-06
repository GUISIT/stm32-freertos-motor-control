#include "speed_controller.h"

/* 速度比例项 P */
float speed_p_output(float target_rad_s, float measured_rad_s, float kp)
{
    float e = target_rad_s - measured_rad_s;
    float up = kp * e;
    return up;
}

/* 速度积分项 I */
float speed_i_update(SpeedI *state, float error_rad_s, float ki, float dt_s)
{
    state->integral_v = state->integral_v + error_rad_s * ki * dt_s;
    return state->integral_v;
}

/* 普通速度 PI */
float speed_pi_update(SpeedI *integrator, float target_rad_s, float measured_rad_s,
                      float kp, float ki, float dt_s)
{
    /* P 只与当前误差有关；I 通过 integrator 保存跨拍累计结果，单位均为 V。 */
    float p_output = speed_p_output(target_rad_s, measured_rad_s, kp);
    /* 此调用会修改传入状态，每拍只更新一次；dt_s 是控制周期，不是运行总时长。 */
    float i_output = speed_i_update(integrator, target_rad_s - measured_rad_s, ki, dt_s);
    /* 返回未限幅的请求电压，执行器约束由调用方处理。 */
    return p_output + i_output;
}

/* 条件积分抗饱和 PI */
float speed_pi_aw_update(SpeedI *integrator, float target_rad_s, float measured_rad_s,
                         float kp, float ki, float dt_s,
                         float lower_v, float upper_v)
{
    /* 内层副本用于试算本次积分；调用普通 PI 时先不修改传入的积分状态。 */
    SpeedI candidate = *integrator;
    float e = target_rad_s - measured_rad_s;
    /* 返回值是候选 P+I；candidate.integral_v 才是候选 I，不能混用。 */
    float candidate_output = speed_pi_update(&candidate, target_rad_s, measured_rad_s, kp, ki, dt_s);
    /* 单独读取 P 用于组成最终请求，不会再次累加积分。 */
    float p_output = speed_p_output(target_rad_s, measured_rad_s, kp);
    /* 候选请求越界且误差还在推动同方向饱和时，拒绝本次积分。 */
    if ((candidate_output > upper_v && e > 0 ) || (candidate_output < lower_v && e < 0 ))
    {
        /* 保留旧 I；P+旧 I 仍可能越界，所以调用方还要进行实际电压限幅。 */
        return p_output + integrator->integral_v;
    }
    else
    {
        /* 未触发拒绝条件就保存候选 I，也允许有助于退出饱和的积分变化。 */
        *integrator = candidate;
        return p_output + integrator->integral_v;
    }
}

/* 速度参考限幅 */
float speed_limit(float requested_speed, float lower_speed, float upper_speed)
{
    if (requested_speed < lower_speed) {
        return lower_speed;
    } else if (requested_speed > upper_speed) {
        return upper_speed;
    } else {
        return requested_speed;
    }
}

/* 实际电压限幅 */
float voltage_limit(float requested_v, float lower_v, float upper_v)
{
    if (requested_v < lower_v) {
        return lower_v;
    } else if (requested_v > upper_v) {
        return upper_v;
    } else {
        return requested_v;
    }
}
