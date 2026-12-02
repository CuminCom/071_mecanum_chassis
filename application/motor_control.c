/**
 ******************************************************************************
 * @file    motor_control.c
 * @brief   四轮麦轮底盘 1 ms 控制任务
 ******************************************************************************
 *
 * 控制链：
 *   SBUS
 *   -> 归一化 vx/vy/omega
 *   -> 物理底盘速度
 *   -> 四轮目标转子速度
 *   -> 四路速度 PI
 *   -> 0x200 四路电流指令
 ******************************************************************************
 */

#include "motor_control.h"
#include "chassis_config.h"
#include "chassis_input.h"
#include "chassis_kinematics.h"
#include "chassis_safety.h"
#include "chassis_velocity.h"
#include "dji_motor.h"
#include "pid.h"
#include "remote_control.h"
#include "tim.h"

#include <math.h>

#define CONTROL_DT_S \
    CHASSIS_CONFIG_CONTROL_PERIOD_S

#define MAX_CURRENT_CMD \
    CHASSIS_CONFIG_MAX_CURRENT_CMD

#define CHASSIS_FOUR_WHEEL_CONTROL_READY \
    CHASSIS_CONFIG_FOUR_WHEEL_CONTROL_READY

/*
 * 四轮速度 PI 的初始参数。
 *
 * 这些值沿用 061 中已经验证过的速度控制起点，仍属于需要实车调试的
 * PID 参数，因此不放进 chassis_config.h。
 */
#define SPEED_KP_START              (1.4f)
#define SPEED_KI_START              (1.0f)
#define SPEED_KD_START              (0.0f)
#define SPEED_INTEGRAL_START        (3000.0f)

/* 左前、左后、右后、右前各使用一个独立 PID 实例。 */
static PIDInstance chassis_speed_pid[DJI_MOTOR_COUNT];

static ChassisKinematicsConfig_t chassis_kinematics_config;
static ChassisVelocityLimit_t chassis_velocity_limit;
static ChassisEmergencyStop_s emergency_stop;

/* Ozone 中查看整条底盘控制链的单一入口。 */
volatile ChassisDebug_s chassis_debug;

/**
 * @brief 清空底盘诊断数据
 */
static void ChassisDebugClear(void)
{
    chassis_debug.input.remote_online = 0U;
    chassis_debug.input.remote_failsafe = 0U;
    chassis_debug.input.motors_all_online = 0U;
    chassis_debug.input.status = 0U;
    chassis_debug.input.command.vx = 0.0f;
    chassis_debug.input.command.vy = 0.0f;
    chassis_debug.input.command.omega = 0.0f;

    chassis_debug.velocity.speed.vx = 0.0f;
    chassis_debug.velocity.speed.vy = 0.0f;
    chassis_debug.velocity.speed.omega = 0.0f;
    chassis_debug.velocity.status = 0U;

    chassis_debug.wheel_target.lf = 0.0f;
    chassis_debug.wheel_target.lr = 0.0f;
    chassis_debug.wheel_target.rr = 0.0f;
    chassis_debug.wheel_target.rf = 0.0f;

    chassis_debug.wheel_actual.lf = 0.0f;
    chassis_debug.wheel_actual.lr = 0.0f;
    chassis_debug.wheel_actual.rr = 0.0f;
    chassis_debug.wheel_actual.rf = 0.0f;

    chassis_debug.wheel_current.lf = 0;
    chassis_debug.wheel_current.lr = 0;
    chassis_debug.wheel_current.rr = 0;
    chassis_debug.wheel_current.rf = 0;

    chassis_debug.kinematics.status = 0U;
    chassis_debug.kinematics.scale = 0.0f;
    chassis_debug.kinematics.speed_limited = 0U;

    chassis_debug.safety.state =
        (uint8_t)CHASSIS_ESTOP_ACTIVE;
    chassis_debug.safety.switch_raw = 0;
    chassis_debug.safety.output_mode =
        (uint8_t)CHASSIS_CONFIG_ESTOP_OUTPUT_MODE;
    chassis_debug.safety.reverse_braking = 0U;
}

/**
 * @brief 本周期未产生有效电流时清除上周期电流快照
 */
static void ChassisDebugClearCurrent(void)
{
    chassis_debug.wheel_current.lf = 0;
    chassis_debug.wheel_current.lr = 0;
    chassis_debug.wheel_current.rr = 0;
    chassis_debug.wheel_current.rf = 0;
}

static float ClampFloat(float value, float min_value, float max_value)
{
    if (value < min_value)
    {
        return min_value;
    }

    if (value > max_value)
    {
        return max_value;
    }

    return value;
}

/**
 * @brief 清空四个速度 PI 的积分和历史状态
 */
static void MotorControlResetPids(void)
{
    uint8_t i;

    for (i = 0U; i < DJI_MOTOR_COUNT; ++i)
    {
        PIDClear(&chassis_speed_pid[i]);
    }
}

/**
 * @brief 安全失能：清 PI 历史并通过 0x200 发送四路零电流
 */
static void MotorControlSafeStop(void)
{
    MotorControlResetPids();
    MotorSendZeroCurrents();
}

/**
 * @brief 根据分阶段安全开关发送或拦截计算出的四路电流
 */
static void MotorControlSendOutput(
    const int16_t current_cmd[DJI_MOTOR_COUNT])
{
#if (CHASSIS_FOUR_WHEEL_CONTROL_READY == 0U)
    (void)current_cmd;
    MotorControlSafeStop();
#else
    (void)MotorSetCurrents(current_cmd);
#endif
}

/**
 * @brief 将四路电流同步到 Ozone 诊断结构体
 */
static void ChassisDebugSetCurrents(
    const int16_t current_cmd[DJI_MOTOR_COUNT])
{
    chassis_debug.wheel_current.lf =
        current_cmd[DJI_MOTOR_LEFT_FRONT];
    chassis_debug.wheel_current.lr =
        current_cmd[DJI_MOTOR_LEFT_REAR];
    chassis_debug.wheel_current.rr =
        current_cmd[DJI_MOTOR_RIGHT_REAR];
    chassis_debug.wheel_current.rf =
        current_cmd[DJI_MOTOR_RIGHT_FRONT];
}

/**
 * @brief 判断闭环所需输入是否都有效
 */
static uint8_t MotorControlInputsAreSafe(
    uint8_t remote_online,
    uint8_t motors_all_online)
{
    if (remote_online == 0U)
    {
        return 0U;
    }

    if (rc_data.error_protect != 0U)
    {
        return 0U;
    }

    if (motors_all_online == 0U)
    {
        return 0U;
    }

    return 1U;
}

/**
 * @brief 初始化四轮速度 PI、底盘配置和 TIM6 控制中断
 */
void MotorControlInit(void)
{
    PID_Init_Config_s speed_config =
    {
        .Kp = SPEED_KP_START,
        .Ki = SPEED_KI_START,
        .Kd = SPEED_KD_START,
        .MaxOut = MAX_CURRENT_CMD,
        .IntegralLimit = SPEED_INTEGRAL_START
    };
    uint8_t i;

    for (i = 0U; i < DJI_MOTOR_COUNT; ++i)
    {
        PIDInit(
            &chassis_speed_pid[i],
            &speed_config,
            CONTROL_DT_S);
        PIDClear(&chassis_speed_pid[i]);
    }

    ChassisKinematics_DefaultConfig(
        &chassis_kinematics_config);
    ChassisVelocity_DefaultLimit(
        &chassis_velocity_limit);
    ChassisSafety_Init(
        &emergency_stop,
        HAL_GetTick());

    if ((ChassisKinematics_IsConfigValid(
             &chassis_kinematics_config) == 0U) ||
        (ChassisVelocity_IsLimitValid(
             &chassis_velocity_limit) == 0U))
    {
        Error_Handler();
    }

    ChassisDebugClear();
    MotorControlSafeStop();

    if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK)
    {
        Error_Handler();
    }
}

/**
 * @brief TIM6 每 1 ms 调用一次
 *
 * 执行顺序：
 *   1. 遥控输入 -> 归一化三轴指令；
 *   2. 归一化指令 -> 物理底盘速度；
 *   3. 物理速度 -> 四轮目标速度；
 *   4. 四轮速度 PI -> 四路电流；
 *   5. 安全检查；
 *   6. 0x200 发送。
 *
 * 安全开关关闭时，前 4 步仍会执行并写入 chassis_debug，但发送给
 * C620 的始终是四路零电流。
 */
void MotorControlTask(void)
{
    uint8_t remote_online;
    uint8_t motors_all_online;
    uint8_t i;
    uint32_t now_ms;
    float current_output;
    float motor_speed_dps[DJI_MOTOR_COUNT];
    ChassisInputCommand_t chassis_command;
    ChassisVelocity_t chassis_velocity = {0};
    ChassisWheelTarget_t chassis_target = {0};
    int16_t current_cmd[DJI_MOTOR_COUNT] =
    {
        0, 0, 0, 0
    };

    /* 每个周期先清除电流快照，避免安全退出时留下上一周期旧值。 */
    ChassisDebugClearCurrent();
    now_ms = HAL_GetTick();

    /*
     * 第一步：遥控原始通道 -> 归一化 vx/vy/omega。
     *
     * 右摇杆竖直 -> vx，右摇杆水平 -> vy，左摇杆水平 -> omega。
     * 函数内部处理死区、方向、限幅、遥控离线和 failsafe。
     */
    remote_online = RemoteControlIsOnline();
    chassis_debug.input.remote_online = remote_online;
    chassis_debug.input.remote_failsafe = rc_data.error_protect;

    chassis_debug.input.status = (uint32_t)ChassisInput_Update(
        rc_data.rocker_r1,
        rc_data.rocker_r_,
        rc_data.rocker_l_,
        remote_online,
        rc_data.error_protect,
        &chassis_command);

    chassis_debug.input.command.vx = chassis_command.vx;
    chassis_debug.input.command.vy = chassis_command.vy;
    chassis_debug.input.command.omega = chassis_command.omega;

    /*
     * 第二步：归一化指令 -> 物理底盘速度。
     *
     * 无效输入时 chassis_velocity 保持全零，并记录转换状态。
     */
    chassis_debug.velocity.status = (uint32_t)
        ChassisVelocity_FromNormalized(
            &chassis_command,
            &chassis_velocity_limit,
            &chassis_velocity);

    /*
     * 第三步：物理速度 -> 四轮 M3508 转子目标速度。
     *
     * 逆解内部应用每个电机的方向系数，并执行四轮统一限幅。
     */
    if (chassis_debug.velocity.status ==
        (uint32_t)CHASSIS_VELOCITY_OK)
    {
        chassis_debug.kinematics.status = (uint32_t)
            ChassisKinematics_Inverse(
                &chassis_kinematics_config,
                &chassis_velocity,
                &chassis_target);
    }
    else
    {
        chassis_debug.kinematics.status =
            (uint32_t)CHASSIS_KINEMATICS_INVALID_ARGUMENT;
    }

    chassis_debug.velocity.speed.vx = chassis_velocity.vx_mps;
    chassis_debug.velocity.speed.vy = chassis_velocity.vy_mps;
    chassis_debug.velocity.speed.omega = chassis_velocity.omega_radps;

    chassis_debug.wheel_target.lf =
        chassis_target.motor_speed_dps[DJI_MOTOR_LEFT_FRONT];
    chassis_debug.wheel_target.lr =
        chassis_target.motor_speed_dps[DJI_MOTOR_LEFT_REAR];
    chassis_debug.wheel_target.rr =
        chassis_target.motor_speed_dps[DJI_MOTOR_RIGHT_REAR];
    chassis_debug.wheel_target.rf =
        chassis_target.motor_speed_dps[DJI_MOTOR_RIGHT_FRONT];

    for (i = 0U; i < DJI_MOTOR_COUNT; ++i)
    {
        motor_speed_dps[i] = motor_measure[i].speed_aps;
    }

    chassis_debug.wheel_actual.lf =
        motor_speed_dps[DJI_MOTOR_LEFT_FRONT];
    chassis_debug.wheel_actual.lr =
        motor_speed_dps[DJI_MOTOR_LEFT_REAR];
    chassis_debug.wheel_actual.rr =
        motor_speed_dps[DJI_MOTOR_RIGHT_REAR];
    chassis_debug.wheel_actual.rf =
        motor_speed_dps[DJI_MOTOR_RIGHT_FRONT];

    chassis_debug.kinematics.scale = chassis_target.scale;
    chassis_debug.kinematics.speed_limited =
        chassis_target.speed_limited;

    motors_all_online = MotorAllOnline();
    chassis_debug.input.motors_all_online = motors_all_online;

    /*
     * 更新遥控急停状态。
     *
     * 上电默认急停；开关必须持续处于运行区达到配置时间，才能依次
     * 经过 ACTIVE -> ARMING -> RUNNING。遥控离线、failsafe、开关回中
     * 或拉低都会立即回到 ACTIVE。
     */
    chassis_debug.safety.switch_raw =
        rc_data.channel[CHASSIS_CONFIG_ESTOP_CHANNEL_INDEX];
    chassis_debug.safety.state = (uint8_t)
        ChassisSafety_Update(
            &emergency_stop,
            chassis_debug.safety.switch_raw,
            remote_online,
            rc_data.error_protect,
            now_ms);
    chassis_debug.safety.output_mode =
        (uint8_t)CHASSIS_CONFIG_ESTOP_OUTPUT_MODE;

    /*
     * 急停 ACTIVE：
     *   - 切电模式：四路零电流；
     *   - 反向制动模式：根据每个电机的实测速度计算反向电流。
     *
     * 电机反馈不完整时，反向制动不可信，自动退化为四路零电流。
     */
    if (chassis_debug.safety.state ==
        (uint8_t)CHASSIS_ESTOP_ACTIVE)
    {
        MotorControlResetPids();

        chassis_debug.safety.reverse_braking =
            ChassisSafety_CalculateEmergencyCurrents(
                CHASSIS_CONFIG_ESTOP_OUTPUT_MODE,
                motor_speed_dps,
                motors_all_online,
                current_cmd);

        ChassisDebugSetCurrents(current_cmd);
        MotorControlSendOutput(current_cmd);
        return;
    }

    /*
     * ARMING 是恢复防抖阶段，不允许输出任何电流；速度 PI 保持清零。
     */
    if (chassis_debug.safety.state ==
        (uint8_t)CHASSIS_ESTOP_ARMING)
    {
        chassis_debug.safety.reverse_braking = 0U;
        MotorControlSafeStop();
        return;
    }

    chassis_debug.safety.reverse_braking = 0U;

    /*
     * 正常运行时，只要遥控、电机反馈或前级转换中存在无效状态，
     * 就不运行速度 PI，并持续发送四路零电流。
     */
    if ((MotorControlInputsAreSafe(
             remote_online,
             motors_all_online) == 0U) ||
        (chassis_debug.input.status != (uint32_t)CHASSIS_INPUT_OK) ||
        (chassis_debug.velocity.status !=
         (uint32_t)CHASSIS_VELOCITY_OK) ||
        (chassis_debug.kinematics.status !=
         (uint32_t)CHASSIS_KINEMATICS_OK))
    {
        MotorControlSafeStop();
        return;
    }

    /*
     * 第四步：四轮独立速度 PI。
     *
     * 目标与实测都使用同一轮序和已经应用方向系数的转子速度，
     * 因此这里可以直接逐轮计算误差。
     */
    for (i = 0U; i < DJI_MOTOR_COUNT; ++i)
    {
        current_output = PIDCalculate(
            &chassis_speed_pid[i],
            motor_measure[i].speed_aps,
            chassis_target.motor_speed_dps[i]);

        if (isfinite(current_output) == 0)
        {
            MotorControlSafeStop();
            return;
        }

        current_output = ClampFloat(
            current_output,
            -MAX_CURRENT_CMD,
            MAX_CURRENT_CMD);

        current_cmd[i] = (int16_t)current_output;
    }

    ChassisDebugSetCurrents(current_cmd);
    MotorControlSendOutput(current_cmd);
}

/**
 * @brief HAL 定时器更新中断回调
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        MotorControlTask();
    }
}
