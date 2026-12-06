#ifndef MOTORCONTROLLAB_MOTOR_MODEL_H
#define MOTORCONTROLLAB_MOTOR_MODEL_H

#include <stdbool.h>

/* 与sim/motor_model.py相同的教学参数，不代表130马达实测参数。
 * 每次调用固定推进10ms，内部用十个1ms显式Euler小步。
 */
#define MOTOR_MODEL_DT_S 0.01f

typedef struct
{
    float current_a;
    float speed_rad_s;
    float position_rad;
} MotorModel;

/* model由调用方用{0}初始化，只由ControlTask持有。
 * 电压V、负载N*m在整个10ms内保持；正负载沿负方向施加。
 * 成功保存区间末状态；NULL、非有限输入/结果失败，保留原状态。
 * 停止/故障仍以零电压推进，不强制清零速度或位置。
 */
bool motor_model_step(MotorModel *model, float voltage_v, float load_torque_nm);

#endif
