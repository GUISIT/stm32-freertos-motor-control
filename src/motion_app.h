//
// Created by 29843 on 2026/11/19.
//

#ifndef MOTORCONTROLLAB_MOTION_APP_H
#define MOTORCONTROLLAB_MOTION_APP_H

#include "position_controller.h"
#include <stddef.h>

/* 单轴应用层：有效对象须先成功 init，各接口由同一执行路径顺序调用。
 * 位置为累计角度 rad、速度 rad/s、电压 V；本模块不计时或直接驱动硬件。
 */


typedef enum
{
    MOTION_STOPPED, // 软件失能，不保证运动立即停止。
    MOTION_RUNNING, // step 根据健康条件周期更新控制器。
    MOTION_FAULT    // 锁存故障，健康输入本身不会恢复。
} MotionState;

typedef enum
{
    MOTION_FAULT_NONE,
    MOTION_FAULT_COMM_TIMEOUT,
    MOTION_FAULT_FEEDBACK_INVALID,
    MOTION_FAULT_CONTROL_FAILED
} MotionFault;

/* 最近一次 start/step/clear_fault 接受的反馈，以及最近一拍请求电压。
 * invalid 反馈保留上次数值，feedback_valid=false；初始数值为零但无有效反馈。
 */
typedef struct
{
    float measured_position_rad;
    float measured_speed_rad_s;
    float voltage_requested_v;
    bool feedback_valid;
} MotionSample;

/* 只读状态输出；命令状态/目标取当前值，反馈和电压取已保存数据。
 * 在线改目标后，旧输出保留到下一拍；读取不得调用 update/step。
 */
typedef struct
{
    MotionState state;
    MotionFault fault;
    float target_position_rad;
    float measured_position_rad;
    float measured_speed_rad_s;
    float voltage_requested_v;
    float voltage_applied_v;
    bool feedback_valid;
} MotionStatus;

typedef struct
{
    PositionController controller; // 控制配置与跨拍积分，由应用持有。
    MotionState state;             // 当前软件状态。
    MotionFault fault;             // 锁存原因，stop 不清除。
    float target_position_rad;     // 累计目标角度；停止和清故障均保留。
    float voltage_applied_v;       // 软件允许输出，不是硬件执行回执。
    MotionSample sample;           // 反馈及请求电压缓存，由应用生命周期维护。
} MotionApp;

/* 成功复制配置，目标/积分/电压为零，进入停止；失败保持旧对象。 */
bool motion_app_init(MotionApp *app, const PositionControllerConfig *config);

/* 清积分及请求/实际电压，保留目标、配置和缓存反馈；故障时保留原因。
 * NULL 安全；软件置零不包含主动制动，也不清除模型位置/速度。
 */
void motion_app_stop(MotionApp *app);

/* 停止或运行时保存有限目标，不重算电压或清积分；拒绝时对象不变。 */
bool motion_app_set_target(MotionApp *app, float target_position_rad);

/* 仅无故障的停止状态可启动，且目标/反馈有限、通信健康。
 * 成功采纳反馈、清积分和两种电压并进入运行；保留目标；失败不写对象。
 * communication_ok 由外部提供，不代表本模块已实现通信超时检测。
 */
bool motion_app_start(
    MotionApp *app,
    float measured_position_rad,
    float measured_speed_rad_s,
    bool communication_ok);

/* 按 controller.config.dt_s 周期调用，有效对象须先成功初始化。
 * 停止返回 true；故障或运行异常返回 false，并保持/进入故障、清输出。
 * 各状态均采样反馈；非法时保留上次有限数值并标无效，继续状态处理。
 * true 表示本次处理正常，是否正在运行应读取 state。
 */
bool motion_app_step(
    MotionApp *app,
    float measured_position_rad,
    float measured_speed_rad_s,
    bool communication_ok);

/* 仅已有故障且当前通信、反馈、配置及控制试算通过时允许清除。
 * 成功采纳反馈并返回停止，清原因/积分/两种电压；保留目标和配置。
 * 失败保留完整对象；临时试算状态不会保存回真实控制器。
 */
bool motion_app_clear_fault(
    MotionApp *app,
    float measured_position_rad,
    float measured_speed_rad_s,
    bool communication_ok);

/* 有效 app 须成功 init，单一执行路径顺序调用；成功复制当前只读状态。
 * status 是不与 app 重叠的独立输出对象；NULL 返回 false，保留旧输出。
 * 不计算控制，不改变 app 或积分。
 * 反馈有效只表示最近采样的两个浮点值有限，不包含超时判定。
 */
bool motion_app_get_status(const MotionApp *app, MotionStatus *status);

#endif //MOTORCONTROLLAB_MOTION_APP_H
