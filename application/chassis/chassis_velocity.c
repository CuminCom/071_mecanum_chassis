/**
 ******************************************************************************
 * @file    chassis_velocity.c
 * @brief   归一化底盘三轴指令到物理速度
 ******************************************************************************
 */

#include "chassis_velocity.h"

#include <math.h>

static uint8_t FloatIsUsable(float value)
{
    return (uint8_t)(isfinite(value) != 0);
}

static void ClearVelocity(ChassisVelocity_t *velocity)
{
    velocity->vx_mps = 0.0f;
    velocity->vy_mps = 0.0f;
    velocity->omega_radps = 0.0f;
}

void ChassisVelocity_DefaultLimit(
    ChassisVelocityLimit_t *limits)
{
    if (limits == 0)
    {
        return;
    }

    limits->max_vx_mps =
        CHASSIS_CONFIG_CMD_MAX_VX_MPS;
    limits->max_vy_mps =
        CHASSIS_CONFIG_CMD_MAX_VY_MPS;
    limits->max_omega_radps =
        CHASSIS_CONFIG_CMD_MAX_OMEGA_RADPS;
}

uint8_t ChassisVelocity_IsLimitValid(
    const ChassisVelocityLimit_t *limits)
{
    if (limits == 0)
    {
        return 0U;
    }

    if ((limits->max_vx_mps <= 0.0f) ||
        (limits->max_vy_mps <= 0.0f) ||
        (limits->max_omega_radps <= 0.0f))
    {
        return 0U;
    }

    if ((FloatIsUsable(limits->max_vx_mps) == 0U) ||
        (FloatIsUsable(limits->max_vy_mps) == 0U) ||
        (FloatIsUsable(limits->max_omega_radps) == 0U))
    {
        return 0U;
    }

    return 1U;
}

ChassisVelocityStatus_e ChassisVelocity_FromNormalized(
    const ChassisInputCommand_t *command,
    const ChassisVelocityLimit_t *limits,
    ChassisVelocity_t *velocity)
{
    /*唯唯诺诺的安全检查*/
    if ((command == 0) || (limits == 0) || (velocity == 0))
    {
        return CHASSIS_VELOCITY_INVALID_ARGUMENT;
    }

    ClearVelocity(velocity);

    if ((FloatIsUsable(command->vx) == 0U) ||
        (FloatIsUsable(command->vy) == 0U) ||
        (FloatIsUsable(command->omega) == 0U) ||
        (command->vx < -1.0f) || (command->vx > 1.0f) ||
        (command->vy < -1.0f) || (command->vy > 1.0f) ||
        (command->omega < -1.0f) || (command->omega > 1.0f))
    {
        return CHASSIS_VELOCITY_INVALID_ARGUMENT;
    }

    if (ChassisVelocity_IsLimitValid(limits) == 0U)
    {
        return CHASSIS_VELOCITY_INVALID_CONFIG;
    }

    /*真正的函数主体*/
    velocity->vx_mps =
        command->vx * limits->max_vx_mps;
    velocity->vy_mps =
        command->vy * limits->max_vy_mps;
    velocity->omega_radps =
        command->omega * limits->max_omega_radps;

    return CHASSIS_VELOCITY_OK;
}
