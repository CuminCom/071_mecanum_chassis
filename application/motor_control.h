/**
 ******************************************************************************
 * @file    motor_control.h
 * @brief   TIM6 1 ms 电机控制任务接口和 Ozone 观察变量
 ******************************************************************************
 */

#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdint.h>

void MotorControlInit(void);
void MotorControlTask(void);

typedef struct
{
    float vx;
    float vy;
    float omega;
} ChassisDebugAxis_s;

typedef struct
{
    float lf;
    float lr;
    float rr;
    float rf;
} ChassisDebugWheelSpeed_s;

typedef struct
{
    int16_t lf;
    int16_t lr;
    int16_t rr;
    int16_t rf;
} ChassisDebugWheelCurrent_s;

typedef struct
{
    uint8_t remote_online;
    uint8_t remote_failsafe;
    uint8_t motors_all_online;
    uint32_t status;

    /** 遥控归一化指令，范围 -1.0~+1.0。 */
    ChassisDebugAxis_s command;
} ChassisDebugInput_s;

typedef struct
{
    /** 物理底盘速度，单位 m/s、m/s、rad/s。 */
    ChassisDebugAxis_s speed;
    uint32_t status;
} ChassisDebugVelocity_s;

typedef struct
{
    uint32_t status;
    float scale;
    uint8_t speed_limited;
} ChassisDebugKinematics_s;

typedef struct
{
    /** 0：急停；1：恢复等待；2：允许运行。 */
    uint8_t state;

    /** 急停开关当前原始通道值。 */
    int16_t switch_raw;

    /** 当前急停输出模式：0 切电，1 反向制动。 */
    uint8_t output_mode;

    /** 1：当前正在使用反向制动；0：切电或等待恢复。 */
    uint8_t reverse_braking;
} ChassisDebugSafety_s;

/**
 * @brief 底盘控制链的集中诊断快照
 *
 * 顶层按控制阶段分组；查看某一阶段时只需展开对应分支。
 */
typedef struct
{
    /** 遥控器输入、归一化指令和状态码。 */
    ChassisDebugInput_s input;

    /** 物理底盘速度，单位 m/s、m/s、rad/s。 */
    ChassisDebugVelocity_s velocity;

    /** 四轮 M3508 转子目标速度，单位 degree/s。 */
    ChassisDebugWheelSpeed_s wheel_target;

    /** 四轮实际反馈速度，单位 degree/s。 */
    ChassisDebugWheelSpeed_s wheel_actual;

    /**
     * 四轮速度 PI 计算出的电流。
     *
     * 安全开关关闭时仅用于观察，实际 0x200 仍发送四路零电流。
     */
    ChassisDebugWheelCurrent_s wheel_current;

    ChassisDebugKinematics_s kinematics;
    ChassisDebugSafety_s safety;
} ChassisDebug_s;

/** Ozone 中查看底盘控制链的单一入口。 */
extern volatile ChassisDebug_s chassis_debug;

#endif /* MOTOR_CONTROL_H */
