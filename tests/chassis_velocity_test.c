#include "chassis_velocity.h"

#include <math.h>
#include <stdio.h>

static int g_failures;

static int FloatNear(float actual, float expected)
{
    return fabsf(actual - expected) < 0.0001f;
}

static void ExpectNear(
    const char *name,
    float actual,
    float expected)
{
    if (FloatNear(actual, expected) == 0)
    {
        (void)printf(
            "FAIL %-28s actual=%f expected=%f\n",
            name,
            actual,
            expected);
        ++g_failures;
    }
}

static void TestConversion(void)
{
    ChassisVelocityLimit_t limits;
    ChassisInputCommand_t command;
    ChassisVelocity_t velocity;
    ChassisVelocityStatus_e status;

    ChassisVelocity_DefaultLimit(&limits);

    command.vx = 0.0f;
    command.vy = 0.0f;
    command.omega = 0.0f;
    status = ChassisVelocity_FromNormalized(
        &command, &limits, &velocity);
    ExpectNear("status-zero", (float)status, 0.0f);
    ExpectNear("vx-zero", velocity.vx_mps, 0.0f);
    ExpectNear("vy-zero", velocity.vy_mps, 0.0f);
    ExpectNear("omega-zero", velocity.omega_radps, 0.0f);

    command.vx = 1.0f;
    command.vy = -0.5f;
    command.omega = 0.25f;
    status = ChassisVelocity_FromNormalized(
        &command, &limits, &velocity);
    ExpectNear("status-scale", (float)status, 0.0f);
    ExpectNear(
        "vx-full",
        velocity.vx_mps,
        CHASSIS_CONFIG_CMD_MAX_VX_MPS);
    ExpectNear(
        "vy-half",
        velocity.vy_mps,
        -0.5f * CHASSIS_CONFIG_CMD_MAX_VY_MPS);
    ExpectNear(
        "omega-quarter",
        velocity.omega_radps,
        0.25f * CHASSIS_CONFIG_CMD_MAX_OMEGA_RADPS);
}

static void TestRejection(void)
{
    ChassisVelocityLimit_t limits;
    ChassisInputCommand_t command = {0.0f, 0.0f, 0.0f};
    ChassisVelocity_t velocity = {1.0f, 2.0f, 3.0f};

    ChassisVelocity_DefaultLimit(&limits);

    command.vx = 1.01f;
    if (ChassisVelocity_FromNormalized(
            &command, &limits, &velocity) !=
        CHASSIS_VELOCITY_INVALID_ARGUMENT)
    {
        (void)puts("FAIL out-of-range command accepted");
        ++g_failures;
    }

    command.vx = NAN;
    if (ChassisVelocity_FromNormalized(
            &command, &limits, &velocity) !=
        CHASSIS_VELOCITY_INVALID_ARGUMENT)
    {
        (void)puts("FAIL NaN command accepted");
        ++g_failures;
    }

    command.vx = 0.0f;
    limits.max_omega_radps = 0.0f;
    if (ChassisVelocity_FromNormalized(
            &command, &limits, &velocity) !=
        CHASSIS_VELOCITY_INVALID_CONFIG)
    {
        (void)puts("FAIL invalid limit accepted");
        ++g_failures;
    }

    ExpectNear("invalid clears vx", velocity.vx_mps, 0.0f);
    ExpectNear("invalid clears vy", velocity.vy_mps, 0.0f);
    ExpectNear("invalid clears omega", velocity.omega_radps, 0.0f);
}

static void TestEndToEnd(void)
{
    ChassisVelocityLimit_t limits;
    ChassisKinematicsConfig_t config;
    ChassisInputCommand_t command;
    ChassisVelocity_t velocity;
    ChassisWheelTarget_t target;
    uint8_t i;

    ChassisVelocity_DefaultLimit(&limits);
    ChassisKinematics_DefaultConfig(&config);
    config.max_motor_speed_dps = 100000.0f;

    for (i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        config.motor_direction[i] = 1.0f;
    }

    command.vx = 1.0f;
    command.vy = 0.0f;
    command.omega = 0.0f;

    if (ChassisVelocity_FromNormalized(
            &command, &limits, &velocity) !=
        CHASSIS_VELOCITY_OK)
    {
        ++g_failures;
        return;
    }

    if (ChassisKinematics_Inverse(
            &config, &velocity, &target) !=
        CHASSIS_KINEMATICS_OK)
    {
        ++g_failures;
        return;
    }

    if ((target.motor_speed_dps[CHASSIS_WHEEL_LEFT_FRONT] >= 0.0f) ||
        (target.motor_speed_dps[CHASSIS_WHEEL_LEFT_REAR] >= 0.0f) ||
        (target.motor_speed_dps[CHASSIS_WHEEL_RIGHT_REAR] <= 0.0f) ||
        (target.motor_speed_dps[CHASSIS_WHEEL_RIGHT_FRONT] <= 0.0f))
    {
        (void)puts("FAIL full-forward wheel signs");
        ++g_failures;
    }

    command.vx = 0.0f;
    command.omega = 1.0f;

    if ((ChassisVelocity_FromNormalized(
             &command, &limits, &velocity) != CHASSIS_VELOCITY_OK) ||
        (ChassisKinematics_Inverse(
             &config, &velocity, &target) != CHASSIS_KINEMATICS_OK))
    {
        ++g_failures;
        return;
    }

    for (i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        if (target.motor_speed_dps[i] <= 0.0f)
        {
            (void)puts("FAIL CCW wheel signs");
            ++g_failures;
            break;
        }
    }
}

int main(void)
{
    TestConversion();
    TestRejection();
    TestEndToEnd();

    if (g_failures != 0)
    {
        (void)printf("%d chassis velocity test(s) failed.\n", g_failures);
        return 1;
    }

    (void)puts("All chassis velocity tests passed.");
    return 0;
}
