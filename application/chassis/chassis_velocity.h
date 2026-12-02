/**
 ******************************************************************************
 * @file    chassis_velocity.h
 * @brief   归一化底盘三轴指令到物理速度
 ******************************************************************************
 */

#ifndef CHASSIS_VELOCITY_H
#define CHASSIS_VELOCITY_H

#include "chassis_input.h"
#include "chassis_kinematics.h"

#include <stdint.h>

typedef enum
{
    CHASSIS_VELOCITY_OK = 0,
    CHASSIS_VELOCITY_INVALID_ARGUMENT = 1,
    CHASSIS_VELOCITY_INVALID_CONFIG = 2
} ChassisVelocityStatus_e;

typedef struct
{
    /** 归一化 vx 为 +1 时对应的前进速度，单位 m/s。 */
    float max_vx_mps;

    /** 归一化 vy 为 +1 时对应的左移速度，单位 m/s。 */
    float max_vy_mps;

    /** 归一化 omega 为 +1 时对应的逆时针角速度，单位 rad/s。 */
    float max_omega_radps;
} ChassisVelocityLimit_t;

/**
 * @brief 从实车配置文件加载满杆物理速度
 */
void ChassisVelocity_DefaultLimit(
    ChassisVelocityLimit_t *limits);

/**
 * @brief 检查三个满杆速度是否为正的有限数
 */
uint8_t ChassisVelocity_IsLimitValid(
    const ChassisVelocityLimit_t *limits);

/**
 * @brief 将 [-1, 1] 的三轴指令线性换算为物理速度
 *
 * 超范围或非有限指令会被拒绝，不会静默截断。
 */
ChassisVelocityStatus_e ChassisVelocity_FromNormalized(
    const ChassisInputCommand_t *command,
    const ChassisVelocityLimit_t *limits,
    ChassisVelocity_t *velocity);

#endif /* CHASSIS_VELOCITY_H */
