/**
 ******************************************************************************
 * @file    chassis_input.c
 * @brief   遥控摇杆到麦轮底盘三轴运动指令的映射
 ******************************************************************************
 */

#include "chassis_input.h"

#include <math.h>

static float ClampUnit(float value)
{
    if (value < -1.0f)
    {
        return -1.0f;
    }

    if (value > 1.0f)
    {
        return 1.0f;
    }

    return value;
}

/**
 * @brief 归一化摇杆输入
 * @param raw 原始摇杆输入
 * @return 归一化后的值
 */
static float NormalizeAxis(int16_t raw)
{
    float normalized =
        (float)raw / CHASSIS_CONFIG_RC_STICK_SPAN;

    normalized = ClampUnit(normalized);

    if (fabsf(normalized) < CHASSIS_CONFIG_RC_DEADBAND)
    {
        return 0.0f;
    }

    return normalized;
}

static void ClearCommand(ChassisInputCommand_t *command)
{
    command->vx = 0.0f;
    command->vy = 0.0f;
    command->omega = 0.0f;
}

ChassisInputStatus_e ChassisInput_Update(
    int16_t forward_raw,
    int16_t left_raw,
    int16_t ccw_raw,
    uint8_t remote_online,
    uint8_t remote_failsafe,
    ChassisInputCommand_t *command)
{
    float forward;
    float left;
    float ccw;

    if (command == 0)
    {
        return CHASSIS_INPUT_INVALID_ARGUMENT;
    }

    ClearCommand(command);

    if (remote_online == 0U)
    {
        return CHASSIS_INPUT_REMOTE_OFFLINE;
    }

    if (remote_failsafe != 0U)
    {
        return CHASSIS_INPUT_REMOTE_FAILSAFE;
    }

    forward = NormalizeAxis(forward_raw);
    left = NormalizeAxis(left_raw);
    ccw = NormalizeAxis(ccw_raw);

    command->vx =
        CHASSIS_CONFIG_RC_FORWARD_SIGN * forward;
    command->vy =
        CHASSIS_CONFIG_RC_LEFT_SIGN * left;
    command->omega =
        CHASSIS_CONFIG_RC_CCW_SIGN * ccw;

    if ((isfinite(command->vx) == 0) ||
        (isfinite(command->vy) == 0) ||
        (isfinite(command->omega) == 0))
    {
        ClearCommand(command);
        return CHASSIS_INPUT_INVALID_ARGUMENT;
    }

    return CHASSIS_INPUT_OK;
}
