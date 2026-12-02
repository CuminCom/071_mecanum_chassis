#include "chassis_kinematics.h"

#include <math.h>
#include <stdio.h>

#define TEST_EPSILON (0.001f)

static int g_failures;

static void ExpectNear(const char *name, float actual, float expected)
{
    float difference = fabsf(actual - expected);

    if (difference > TEST_EPSILON)
    {
        printf("FAIL %-28s actual=%f expected=%f\n",
               name, actual, expected);
        ++g_failures;
    }
}

static void TestPureTranslation(
    const ChassisKinematicsConfig_t *config)
{
    ChassisVelocity_t velocity = {0.10f, 0.0f, 0.0f};
    ChassisWheelTarget_t target;

    ChassisKinematics_Inverse(config, &velocity, &target);

    ExpectNear("前进-左前", target.wheel_radps[0], -2.0f);
    ExpectNear("前进-左后", target.wheel_radps[1], -2.0f);
    ExpectNear("前进-右后", target.wheel_radps[2], 2.0f);
    ExpectNear("前进-右前", target.wheel_radps[3], 2.0f);

    velocity.vx_mps = 0.0f;
    velocity.vy_mps = 0.10f;
    ChassisKinematics_Inverse(config, &velocity, &target);

    ExpectNear("左移-左前", target.wheel_radps[0], 2.0f);
    ExpectNear("左移-左后", target.wheel_radps[1], -2.0f);
    ExpectNear("左移-右后", target.wheel_radps[2], -2.0f);
    ExpectNear("左移-右前", target.wheel_radps[3], 2.0f);
}

static void TestRotation(
    const ChassisKinematicsConfig_t *config)
{
    ChassisVelocity_t velocity = {0.0f, 0.0f, 1.0f};
    ChassisWheelTarget_t target;
    uint8_t i;

    ChassisKinematics_Inverse(config, &velocity, &target);

    for (i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        ExpectNear("逆时针四轮同向", target.wheel_radps[i], 9.0f);
    }
}

static void TestUniformLimit(
    const ChassisKinematicsConfig_t *config)
{
    ChassisVelocity_t velocity = {10.0f, -5.0f, 3.0f};
    ChassisWheelTarget_t target;
    float max_abs = 0.0f;
    float ratio_0;
    float ratio_1;
    uint8_t i;

    target.scale = 0.0f;
    target.speed_limited = 0U;
    ChassisKinematics_Inverse(config, &velocity, &target);

    ratio_0 = target.wheel_radps[0] / target.motor_speed_dps[0];
    ratio_1 = target.wheel_radps[1] / target.motor_speed_dps[1];

    for (i = 0U; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        if (fabsf(target.motor_speed_dps[i]) > max_abs)
        {
            max_abs = fabsf(target.motor_speed_dps[i]);
        }
    }

    ExpectNear("统一缩放-达到上限",
               max_abs, config->max_motor_speed_dps);
    ExpectNear("统一缩放-比例一致", ratio_0, ratio_1);

    if (target.speed_limited != 1U)
    {
        printf("FAIL %-28s expected speed_limited=1\n", "统一缩放标志");
        ++g_failures;
    }
}

static void TestMotorDirection(
    const ChassisKinematicsConfig_t *config_template)
{
    ChassisKinematicsConfig_t config = *config_template;
    ChassisVelocity_t velocity = {0.10f, 0.0f, 0.0f};
    ChassisWheelTarget_t forward_target;
    ChassisWheelTarget_t reversed_target;
    float wheel_speed_without_direction;

    config.max_motor_speed_dps = 100000.0f;
    ChassisKinematics_Inverse(
        &config, &velocity, &forward_target);

    wheel_speed_without_direction =
        forward_target.motor_speed_dps[CHASSIS_WHEEL_LEFT_FRONT];

    config.motor_direction[CHASSIS_WHEEL_LEFT_FRONT] = -1.0f;
    ChassisKinematics_Inverse(
        &config, &velocity, &reversed_target);

    ExpectNear(
        "电机方向-逻辑轮速不变",
        reversed_target.wheel_radps[CHASSIS_WHEEL_LEFT_FRONT],
        forward_target.wheel_radps[CHASSIS_WHEEL_LEFT_FRONT]);
    ExpectNear(
        "电机方向-目标符号翻转",
        reversed_target.motor_speed_dps[CHASSIS_WHEEL_LEFT_FRONT],
        -wheel_speed_without_direction);
}

static void TestValidation(
    const ChassisKinematicsConfig_t *config)
{
    ChassisKinematicsConfig_t invalid_config = *config;
    ChassisVelocity_t velocity = {0.0f, 0.0f, 0.0f};
    ChassisWheelTarget_t target;

    invalid_config.wheel_radius_m = 0.0f;

    if (ChassisKinematics_Inverse(
            &invalid_config, &velocity, &target) !=
        CHASSIS_KINEMATICS_INVALID_CONFIG)
    {
        printf("FAIL %-28s expected INVALID_CONFIG\n", "非法轮半径");
        ++g_failures;
    }

    invalid_config = *config;
    invalid_config.motor_direction[CHASSIS_WHEEL_LEFT_FRONT] = 0.0f;

    if (ChassisKinematics_Inverse(
            &invalid_config, &velocity, &target) !=
        CHASSIS_KINEMATICS_INVALID_CONFIG)
    {
        printf("FAIL %-28s expected INVALID_CONFIG\n", "非法电机方向");
        ++g_failures;
    }

    velocity.vx_mps = NAN;

    if (ChassisKinematics_Inverse(
            config, &velocity, &target) !=
        CHASSIS_KINEMATICS_INVALID_ARGUMENT)
    {
        printf("FAIL %-28s expected INVALID_ARGUMENT\n", "NaN 输入");
        ++g_failures;
    }
}

int main(void)
{
    ChassisKinematicsConfig_t config;

    ChassisKinematics_DefaultConfig(&config);
    config.max_motor_speed_dps = 100000.0f;

    TestPureTranslation(&config);
    TestRotation(&config);
    TestMotorDirection(&config);

    ChassisKinematics_DefaultConfig(&config);
    TestUniformLimit(&config);
    TestValidation(&config);

    if (g_failures != 0)
    {
        printf("%d chassis kinematics test(s) failed.\n", g_failures);
        return 1;
    }

    printf("All chassis kinematics tests passed.\n");
    return 0;
}
