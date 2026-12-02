/**
 ******************************************************************************
 * @file    chassis_input.h
 * @brief   遥控摇杆到麦轮底盘三轴运动指令的映射
 ******************************************************************************
 *
 * 本模块只输出无量纲指令：
 *   - vx：前进为正，范围 -1.0~+1.0；
 *   - vy：左移为正，范围 -1.0~+1.0；
 *   - omega：逆时针为正，范围 -1.0~+1.0。
 *
 * 任务书没有规定实际最大线速度和角速度，因此不在本层擅自填入
 * 物理速度上限。标定底盘参数后，再由下一层统一换算成 m/s 和 rad/s。
 */

#ifndef CHASSIS_INPUT_H
#define CHASSIS_INPUT_H

#include "chassis_config.h"

#include <stdint.h>

typedef enum
{
    CHASSIS_INPUT_OK = 0,
    CHASSIS_INPUT_REMOTE_OFFLINE = 1,
    CHASSIS_INPUT_REMOTE_FAILSAFE = 2,
    CHASSIS_INPUT_INVALID_ARGUMENT = 3
} ChassisInputStatus_e;

typedef struct
{
    /** 前进方向归一化目标，+1 表示向前。 */
    float vx;

    /** 左移方向归一化目标，+1 表示向左。 */
    float vy;

    /** 逆时针方向归一化目标，+1 表示逆时针。 */
    float omega;
} ChassisInputCommand_t;

/**
 * @brief 把三个遥控通道转换成底盘三轴运动指令
 *
 * 当前映射：
 *   右摇杆竖直 -> vx
 *   右摇杆水平 -> vy
 *   左摇杆水平 -> omega
 *
 * 当遥控器离线或进入 failsafe 时，输出强制清零。
 */
ChassisInputStatus_e ChassisInput_Update(
    int16_t forward_raw,
    int16_t left_raw,
    int16_t ccw_raw,
    uint8_t remote_online,
    uint8_t remote_failsafe,
    ChassisInputCommand_t *command);

#endif /* CHASSIS_INPUT_H */
