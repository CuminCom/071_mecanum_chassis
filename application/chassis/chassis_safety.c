/**
 ******************************************************************************
 * @file    chassis_safety.c
 * @brief   底盘急停与恢复状态机
 ******************************************************************************
 */

#include "chassis_safety.h"
#include "chassis_config.h"

#include <math.h>

/**
 * @brief 将遥控开关原始值乘上配置的符号，得到正数表示运行、负数表示急停
 */
static int32_t EffectiveSwitchValue(int16_t raw)
{
    float signed_value =
        (float)raw * CHASSIS_CONFIG_ESTOP_RUN_SIGN;

    return (int32_t)signed_value;
}

/**
 * @brief 进入急停状态
 */
static ChassisEmergencyState_e EnterEmergencyStop(
    ChassisEmergencyStop_s *safety)
{
    safety->state = CHASSIS_ESTOP_ACTIVE;
    safety->arming_start_ms = 0U;
    return safety->state;
}

void ChassisSafety_Init(
    ChassisEmergencyStop_s *safety,
    uint32_t now_ms)
{
    if (safety == 0)
    {
        return;
    }

    safety->state = CHASSIS_ESTOP_ACTIVE;
    safety->arming_start_ms = now_ms;
}

ChassisEmergencyState_e ChassisSafety_Update(
    ChassisEmergencyStop_s *safety,
    int16_t estop_raw,
    uint8_t remote_online,
    uint8_t remote_failsafe,
    uint32_t now_ms)
{
    int32_t switch_value;

    if (safety == 0)
    {
        return CHASSIS_ESTOP_ACTIVE;
    }


    /*遥控器不在线或者崩了要急停*/
    if ((remote_online == 0U) || (remote_failsafe != 0U))
    {
        return EnterEmergencyStop(safety);
    }

    /*原来是操作员自己要急停*/
    switch_value = EffectiveSwitchValue(estop_raw);

    if (switch_value <= CHASSIS_CONFIG_ESTOP_STOP_RAW)
    {
        return EnterEmergencyStop(safety);
    }

    if (switch_value < CHASSIS_CONFIG_ESTOP_RUN_RAW)
    {
        /*
         * 位于两阈值之间时保持当前状态，避免开关抖动导致恢复计时
         * 和急停状态反复切换；已经急停时不会仅因滞回区而恢复。
         */
        return safety->state;
    }

    if (safety->state == CHASSIS_ESTOP_ACTIVE)
    {
        safety->state = CHASSIS_ESTOP_ARMING;
        safety->arming_start_ms = now_ms;
        return safety->state;
    }

    if (safety->state == CHASSIS_ESTOP_ARMING)
    {
        if ((uint32_t)(now_ms - safety->arming_start_ms) >=
            CHASSIS_CONFIG_ESTOP_RECOVERY_MS)
        {
            safety->state = CHASSIS_ESTOP_RUNNING;
        }

        return safety->state;
    }

    return CHASSIS_ESTOP_RUNNING;
}

uint8_t ChassisSafety_IsRunning(
    const ChassisEmergencyStop_s *safety)
{
    return (uint8_t)(
        (safety != 0) &&
        (safety->state == CHASSIS_ESTOP_RUNNING));
}

static void ClearCurrents(
    int16_t current_cmd[CHASSIS_CONFIG_WHEEL_COUNT])
{
    uint8_t i;

    for (i = 0U; i < CHASSIS_CONFIG_WHEEL_COUNT; ++i)
    {
        current_cmd[i] = 0;
    }
}

uint8_t ChassisSafety_CalculateEmergencyCurrents(
    uint8_t output_mode,
    const float motor_speed_dps[CHASSIS_CONFIG_WHEEL_COUNT],
    uint8_t motors_all_online,
    int16_t current_cmd[CHASSIS_CONFIG_WHEEL_COUNT])
{
    float brake_current;
    float brake_limit;
    uint8_t i;

    if ((motor_speed_dps == 0) || (current_cmd == 0))
    {
        return 0U;
    }

    ClearCurrents(current_cmd);

    if ((output_mode != CHASSIS_CONFIG_ESTOP_MODE_REVERSE_BRAKE) ||
        (motors_all_online == 0U))
    {
        return 0U;
    }

    if ((isfinite(CHASSIS_CONFIG_ESTOP_BRAKE_GAIN) == 0) ||
        (CHASSIS_CONFIG_ESTOP_BRAKE_GAIN <= 0.0f) ||
        (isfinite(CHASSIS_CONFIG_ESTOP_BRAKE_MAX_CURRENT) == 0) ||
        (CHASSIS_CONFIG_ESTOP_BRAKE_MAX_CURRENT <= 0.0f) ||
        (isfinite(CHASSIS_CONFIG_ESTOP_BRAKE_STOP_DPS) == 0) ||
        (CHASSIS_CONFIG_ESTOP_BRAKE_STOP_DPS < 0.0f))
    {
        return 0U;
    }

    for (i = 0U; i < CHASSIS_CONFIG_WHEEL_COUNT; ++i)
    {
        if (isfinite(motor_speed_dps[i]) == 0)
        {
            ClearCurrents(current_cmd);
            return 0U;
        }
    }

    brake_limit =
        CHASSIS_CONFIG_ESTOP_BRAKE_MAX_CURRENT;

    if (brake_limit > CHASSIS_CONFIG_MAX_CURRENT_CMD)
    {
        brake_limit = CHASSIS_CONFIG_MAX_CURRENT_CMD;
    }

    for (i = 0U; i < CHASSIS_CONFIG_WHEEL_COUNT; ++i)
    {
        if (fabsf(motor_speed_dps[i]) <=
            CHASSIS_CONFIG_ESTOP_BRAKE_STOP_DPS)
        {
            current_cmd[i] = 0;
            continue;
        }

        brake_current =
            -CHASSIS_CONFIG_ESTOP_BRAKE_GAIN *
            motor_speed_dps[i];

        if (brake_current > brake_limit)
        {
            brake_current = brake_limit;
        }
        else if (brake_current < -brake_limit)
        {
            brake_current = -brake_limit;
        }

        current_cmd[i] = (int16_t)brake_current;
    }

    return 1U;
}
