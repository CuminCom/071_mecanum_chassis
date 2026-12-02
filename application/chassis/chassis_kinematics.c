/**
 ******************************************************************************
 * @file    chassis_kinematics.c
 * @brief   四轮麦轮底盘速度逆解与统一限幅
 ******************************************************************************
 */

#include "chassis_kinematics.h"

#include <math.h>

#define RADPS_TO_DPS (57.29577951308232f)

static uint8_t FloatIsUsable(float value)
{
    return (uint8_t)(isfinite(value) != 0);
}

static float AbsoluteFloat(float value)
{
    return (value < 0.0f) ? -value : value;
}

void ChassisKinematics_DefaultConfig(ChassisKinematicsConfig_t *config)
{
    if (config == 0)
    {
        return;
    }

    config->wheel_radius_m =
        CHASSIS_CONFIG_WHEEL_RADIUS_M;
    config->half_length_m =
        CHASSIS_CONFIG_HALF_LENGTH_M;
    config->half_width_m =
        CHASSIS_CONFIG_HALF_WIDTH_M;
    config->gear_ratio =
        CHASSIS_CONFIG_GEAR_RATIO;
    config->max_motor_speed_dps =
        CHASSIS_CONFIG_MAX_MOTOR_SPEED_DPS;

    config->motor_direction[CHASSIS_WHEEL_LEFT_FRONT] =
        CHASSIS_CONFIG_MOTOR_DIR_LEFT_FRONT;
    config->motor_direction[CHASSIS_WHEEL_LEFT_REAR] =
        CHASSIS_CONFIG_MOTOR_DIR_LEFT_REAR;
    config->motor_direction[CHASSIS_WHEEL_RIGHT_REAR] =
        CHASSIS_CONFIG_MOTOR_DIR_RIGHT_REAR;
    config->motor_direction[CHASSIS_WHEEL_RIGHT_FRONT] =
        CHASSIS_CONFIG_MOTOR_DIR_RIGHT_FRONT;
}

uint8_t ChassisKinematics_IsConfigValid(
    const ChassisKinematicsConfig_t *config)
{
    uint8_t i;

    if (config == 0)
    {
        return 0U;
    }

    if ((config->wheel_radius_m <= 0.0f) ||
        (config->half_length_m <= 0.0f) ||
        (config->half_width_m <= 0.0f) ||
        (config->gear_ratio <= 0.0f) ||
        (config->max_motor_speed_dps <= 0.0f))
    {
        return 0U;
    }

    if ((FloatIsUsable(config->wheel_radius_m) == 0U) ||
        (FloatIsUsable(config->half_length_m) == 0U) ||
        (FloatIsUsable(config->half_width_m) == 0U) ||
        (FloatIsUsable(config->gear_ratio) == 0U) ||
        (FloatIsUsable(config->max_motor_speed_dps) == 0U))
    {
        return 0U;
    }

    for (i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        if ((config->motor_direction[i] != 1.0f) &&
            (config->motor_direction[i] != -1.0f))
        {
            return 0U;
        }
    }

    return 1U;
}

ChassisKinematicsStatus_e ChassisKinematics_Inverse(
    const ChassisKinematicsConfig_t *config,
    const ChassisVelocity_t *velocity,
    ChassisWheelTarget_t *target)
{
    float rotation_term;
    float max_abs_speed = 0.0f;
    float scale = 1.0f;
    uint8_t i;

    if ((config == 0) || (velocity == 0) || (target == 0))
    {
        return CHASSIS_KINEMATICS_INVALID_ARGUMENT;
    }

    if (ChassisKinematics_IsConfigValid(config) == 0U)
    {
        return CHASSIS_KINEMATICS_INVALID_CONFIG;
    }

    if ((FloatIsUsable(velocity->vx_mps) == 0U) ||
        (FloatIsUsable(velocity->vy_mps) == 0U) ||
        (FloatIsUsable(velocity->omega_radps) == 0U))
    {
        return CHASSIS_KINEMATICS_INVALID_ARGUMENT;
    }

    rotation_term =
        velocity->omega_radps *
        (config->half_length_m + config->half_width_m);

    target->wheel_radps[CHASSIS_WHEEL_LEFT_FRONT] =
        (-velocity->vx_mps + velocity->vy_mps + rotation_term) /
        config->wheel_radius_m;

    target->wheel_radps[CHASSIS_WHEEL_LEFT_REAR] =
        (-velocity->vx_mps - velocity->vy_mps + rotation_term) /
        config->wheel_radius_m;

    target->wheel_radps[CHASSIS_WHEEL_RIGHT_REAR] =
        (velocity->vx_mps - velocity->vy_mps + rotation_term) /
        config->wheel_radius_m;

    target->wheel_radps[CHASSIS_WHEEL_RIGHT_FRONT] =
        (velocity->vx_mps + velocity->vy_mps + rotation_term) /
        config->wheel_radius_m;

    for (i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        target->motor_speed_dps[i] =
            target->wheel_radps[i] *
            config->gear_ratio *
            RADPS_TO_DPS *
            config->motor_direction[i];

        if (AbsoluteFloat(target->motor_speed_dps[i]) > max_abs_speed)
        {
            max_abs_speed = AbsoluteFloat(target->motor_speed_dps[i]);
        }
    }

    target->speed_limited = 0U;

    if (max_abs_speed > config->max_motor_speed_dps)
    {
        scale = config->max_motor_speed_dps / max_abs_speed;
        target->speed_limited = 1U;
    }

    for (i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        target->wheel_radps[i] *= scale;
        target->motor_speed_dps[i] *= scale;
    }

    target->scale = scale;

    return CHASSIS_KINEMATICS_OK;
}
