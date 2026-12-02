#include "chassis_safety.h"
#include "chassis_config.h"

#include <stdio.h>

static int g_failures;

static void ExpectState(
    const char *name,
    ChassisEmergencyState_e actual,
    ChassisEmergencyState_e expected)
{
    if (actual != expected)
    {
        (void)printf(
            "FAIL %-28s actual=%d expected=%d\n",
            name,
            (int)actual,
            (int)expected);
        ++g_failures;
    }
}

int main(void)
{
    ChassisEmergencyStop_s safety;
    float motor_speed_dps[CHASSIS_CONFIG_WHEEL_COUNT] =
    {
        CHASSIS_CONFIG_ESTOP_BRAKE_STOP_DPS + 100.0f,
        -(CHASSIS_CONFIG_ESTOP_BRAKE_STOP_DPS + 200.0f),
        (CHASSIS_CONFIG_ESTOP_BRAKE_MAX_CURRENT /
         CHASSIS_CONFIG_ESTOP_BRAKE_GAIN) * 2.0f,
        0.0f
    };
    int16_t current_cmd[CHASSIS_CONFIG_WHEEL_COUNT];
    int16_t expected_brake_limit;
    int16_t run_raw = (int16_t)(
        CHASSIS_CONFIG_ESTOP_RUN_SIGN < 0.0f ?
        -CHASSIS_CONFIG_ESTOP_RUN_RAW :
        CHASSIS_CONFIG_ESTOP_RUN_RAW);

    ChassisSafety_Init(&safety, 0U);
    expected_brake_limit = (int16_t)(
        CHASSIS_CONFIG_ESTOP_BRAKE_MAX_CURRENT <
        CHASSIS_CONFIG_MAX_CURRENT_CMD ?
        CHASSIS_CONFIG_ESTOP_BRAKE_MAX_CURRENT :
        CHASSIS_CONFIG_MAX_CURRENT_CMD);
    ExpectState(
        "initial-active",
        safety.state,
        CHASSIS_ESTOP_ACTIVE);

    ExpectState(
        "offline-active",
        ChassisSafety_Update(
            &safety, run_raw, 0U, 0U, 10U),
        CHASSIS_ESTOP_ACTIVE);

    ExpectState(
        "run-arming",
        ChassisSafety_Update(
            &safety, run_raw, 1U, 0U, 20U),
        CHASSIS_ESTOP_ARMING);

    ExpectState(
        "arming-not-elapsed",
        ChassisSafety_Update(
            &safety,
            run_raw,
            1U,
            0U,
            20U + CHASSIS_CONFIG_ESTOP_RECOVERY_MS - 1U),
        CHASSIS_ESTOP_ARMING);

    ExpectState(
        "recovery-running",
        ChassisSafety_Update(
            &safety,
            run_raw,
            1U,
            0U,
            20U + CHASSIS_CONFIG_ESTOP_RECOVERY_MS),
        CHASSIS_ESTOP_RUNNING);

    ExpectState(
        "center-stops",
        ChassisSafety_Update(
            &safety, 0, 1U, 0U, 200U),
        CHASSIS_ESTOP_ACTIVE);

    ExpectState(
        "failsafe-stops",
        ChassisSafety_Update(
            &safety, run_raw, 1U, 1U, 210U),
        CHASSIS_ESTOP_ACTIVE);

    if (ChassisSafety_IsRunning(&safety) != 0U)
    {
        (void)puts("FAIL stopped state reported as running");
        ++g_failures;
    }

    if (ChassisSafety_CalculateEmergencyCurrents(
            CHASSIS_CONFIG_ESTOP_MODE_CUT_POWER,
            motor_speed_dps,
            1U,
            current_cmd) != 0U)
    {
        (void)puts("FAIL cut-power mode reported braking");
        ++g_failures;
    }

    if ((current_cmd[0] != 0) || (current_cmd[1] != 0) ||
        (current_cmd[2] != 0) || (current_cmd[3] != 0))
    {
        (void)puts("FAIL cut-power mode produced current");
        ++g_failures;
    }

    if (ChassisSafety_CalculateEmergencyCurrents(
            CHASSIS_CONFIG_ESTOP_MODE_REVERSE_BRAKE,
            motor_speed_dps,
            1U,
            current_cmd) != 1U)
    {
        (void)puts("FAIL reverse-brake mode not activated");
        ++g_failures;
    }

    if ((current_cmd[0] >= 0) || (current_cmd[1] <= 0) ||
        (current_cmd[2] != -expected_brake_limit) ||
        (current_cmd[3] != 0))
    {
        (void)puts("FAIL reverse-brake current calculation");
        ++g_failures;
    }

    if (ChassisSafety_CalculateEmergencyCurrents(
            CHASSIS_CONFIG_ESTOP_MODE_REVERSE_BRAKE,
            motor_speed_dps,
            0U,
            current_cmd) != 0U)
    {
        (void)puts("FAIL offline motors allowed braking");
        ++g_failures;
    }

    if (g_failures != 0)
    {
        (void)printf("%d chassis safety test(s) failed.\n", g_failures);
        return 1;
    }

    (void)puts("All chassis safety tests passed.");
    return 0;
}
