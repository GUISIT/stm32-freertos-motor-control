#ifndef MOTORCONTROLLAB_SPEED_CONTROLLER_H
#define MOTORCONTROLLAB_SPEED_CONTROLLER_H

/* 速度比例项 P */
/* 输入：目标/实际速度 rad/s，kp 单位 V/(rad/s)；返回比例项电压 V。 */
float speed_p_output(float target_rad_s, float measured_rad_s, float kp);

/* 速度积分项 I */
typedef struct {
    float integral_v; /* 已累计的积分项输出，单位 V。 */
} SpeedI;

/* 更新 state->integral_v，并返回更新后的积分项电压 V；不在此处限幅。
 * state 指向调用方已初始化的独立状态；本节只由一个调用方顺序更新。
 * 输入均有限，ki >= 0，dt_s > 0；误差 rad/s，ki 为 V/rad，dt_s 为 s。
 */
float speed_i_update(SpeedI *state, float error_rad_s, float ki, float dt_s);

/* 普通速度 PI */
/* 调用已有 P、I 函数；每次更新一次积分，返回 P + 更新后的 I，请求单位 V。
 * 目标/反馈为 rad/s；kp 为 V/(rad/s)，ki 为 V/rad，dt_s 为 s。
 * integrator 指向已初始化的独立状态；参数有限，kp/ki >= 0，dt_s > 0。
 * 本节返回未限幅请求，实际电压由调用方随后调用 voltage_limit() 得到。
 */
float speed_pi_update(SpeedI *integrator, float target_rad_s, float measured_rad_s,
                      float kp, float ki, float dt_s);

/* 条件积分抗饱和 PI */
/* 候选 P+I 严格超过上限且误差为正，或严格低于下限且误差为负时，拒绝本次积分。
 * 其他情况保存候选积分；返回 P + 最终保存的 I，仍为未限幅请求 V。
 * integrator 有效且已初始化；输入有限，kp/ki >= 0，dt_s > 0，lower_v <= upper_v。
 * 单位沿用 P/I 接口；上下界为 V，调用方随后仍须对实际输出限幅。
 * 此函数会更新传入的 SpeedI；整拍失败回滚由外层控制器的副本负责。
 */
float speed_pi_aw_update(SpeedI *integrator, float target_rad_s, float measured_rad_s,
                         float kp, float ki, float dt_s,
                         float lower_v, float upper_v);

/* 速度参考限幅 */
float speed_limit(float requested_speed, float lower_speed, float upper_speed);

/* 实际电压限幅 */
/* 单位均为 V；本节约定三个输入有限，且 lower_v <= upper_v。 */
float voltage_limit(float requested_v, float lower_v, float upper_v);

#endif
