#include "motor_model.h"

#include <math.h>
#include <stddef.h>

bool motor_model_step(MotorModel *model, float voltage_v, float load_torque_nm)
{
    if (model == NULL || !isfinite(voltage_v) || !isfinite(load_torque_nm) ||
        !isfinite(model->current_a) || !isfinite(model->speed_rad_s) || !isfinite(model->position_rad))
    {
        return false;
    }

    /* 固定参数与PC教学模型一致；不在板上动态分配或使用HAL。 */
    const float resistance_ohm = 2.0f;
    const float inductance_h = 0.5f;
    const float torque_constant_nm_per_a = 0.1f;
    const float back_emf_v_per_rad_s = 0.1f;
    const float inertia_kg_m2 = 0.02f;
    const float damping_nm_per_rad_s = 0.2f;
    const float substep_s = 0.001f;
    MotorModel next = *model;

    for (unsigned int i = 0; i < 10u; i++)
    {
        /* 三个导数都读取同一小步的旧状态，避免更新顺序改变离散方法。 */
        float di_dt = (voltage_v - resistance_ohm * next.current_a - back_emf_v_per_rad_s * next.speed_rad_s) / inductance_h;
        float dw_dt = (torque_constant_nm_per_a * next.current_a - damping_nm_per_rad_s * next.speed_rad_s - load_torque_nm) / inertia_kg_m2;
        float dtheta_dt = next.speed_rad_s;
        next.current_a += di_dt * substep_s;
        next.speed_rad_s += dw_dt * substep_s;
        next.position_rad += dtheta_dt * substep_s;
        if (!isfinite(next.current_a) || !isfinite(next.speed_rad_s) || !isfinite(next.position_rad))
        {
            return false;
        }
    }

    *model = next;
    return true;
}
