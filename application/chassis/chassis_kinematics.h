/**
 ******************************************************************************
 * @file    chassis_kinematics.h
 * @brief   四轮麦轮底盘速度逆解与统一限幅
 ******************************************************************************
 *
 * 坐标约定与《底盘运动学与动力学解算-通俗详解》一致：
 *   - x 轴指向车头，vx > 0 表示前进；
 *   - y 轴指向车辆左侧，vy > 0 表示左移；
 *   - 从上往下看逆时针为正，omega > 0 表示逆时针旋转；
 *   - 轮号 0/1/2/3 分别为左前、左后、右后、右前。
 *
 * 输入使用物理单位，输出同时给出车轮角速度和 M3508 转子目标速度。
 * 本模块不依赖 HAL，可在电脑上单独编译并做公式测试。
 */

#ifndef CHASSIS_KINEMATICS_H
#define CHASSIS_KINEMATICS_H

#include "chassis_config.h"

#include <stdint.h>

#define CHASSIS_WHEEL_COUNT CHASSIS_CONFIG_WHEEL_COUNT

typedef enum ChassisWheel_e
{
    CHASSIS_WHEEL_LEFT_FRONT = 0,
    CHASSIS_WHEEL_LEFT_REAR = 1,
    CHASSIS_WHEEL_RIGHT_REAR = 2,
    CHASSIS_WHEEL_RIGHT_FRONT = 3
} ChassisWheel_e;

typedef enum ChassisKinematicsStatus_e
{
    CHASSIS_KINEMATICS_OK = 0,
    CHASSIS_KINEMATICS_INVALID_ARGUMENT = 1,
    CHASSIS_KINEMATICS_INVALID_CONFIG = 2
} ChassisKinematicsStatus_e;

typedef struct
{
    /** 车轮半径，单位 m。 */
    float wheel_radius_m;

    /** 轮组中心到车辆中心的前后距离 a，单位 m。 */
    float half_length_m;

    /** 轮组中心到车辆中心的左右距离 b，单位 m。 */
    float half_width_m;

    /** M3508 经 C620 减速后的总减速比。 */
    float gear_ratio;

    /** 允许的 M3508 转子最大目标速度，单位 degree/s。 */
    float max_motor_speed_dps;

    /**
     * 每个轮子的电机正向系数，元素必须是 +1.0f 或 -1.0f。
     *
     * 按左前、左后、右后、右前排列。
     */
    float motor_direction[CHASSIS_WHEEL_COUNT];
} ChassisKinematicsConfig_t;

typedef struct
{
    /** 底盘前进速度，单位 m/s，向前为正。 */
    float vx_mps;

    /** 底盘左移速度，单位 m/s，向左为正。 */
    float vy_mps;

    /** 底盘旋转角速度，单位 rad/s，逆时针为正。 */
    float omega_radps;
} ChassisVelocity_t;

typedef struct
{
    /** 限幅后的车轮角速度，单位 rad/s，轮号见 ChassisWheel_e。 */
    float wheel_radps[CHASSIS_WHEEL_COUNT];

    /** 限幅后的 M3508 转子目标速度，单位 degree/s。 */
    float motor_speed_dps[CHASSIS_WHEEL_COUNT];

    /** 本次统一缩放系数；未超限时为 1.0。 */
    float scale;

    /** 1 表示发生过统一缩放，0 表示没有缩放。 */
    uint8_t speed_limited;
} ChassisWheelTarget_t;

/**
 * @brief 填入参考项目的默认几何和保守转速参数
 *
 * 尺寸来自学习文档的数值示例，减速比按 M3508 + C620 的 3591/187 填写。
 * 上实车前必须按实验室实际底盘复核这些参数，但不能通过单独截断某个轮子
 * 来掩盖参数错误。
 */
void ChassisKinematics_DefaultConfig(ChassisKinematicsConfig_t *config);

/**
 * @brief 检查几何参数和目标速度上限是否可用于除法运算
 */
uint8_t ChassisKinematics_IsConfigValid(
    const ChassisKinematicsConfig_t *config);

/**
 * @brief 将底盘目标速度转换为四轮目标速度
 *
 * 先计算四个轮子的原始目标，再以最大绝对值为基准统一缩放。不会只截断
 * 某个轮子，因此超限后仍保持四轮速度比例和合成运动方向。
 */
ChassisKinematicsStatus_e ChassisKinematics_Inverse(
    const ChassisKinematicsConfig_t *config,
    const ChassisVelocity_t *velocity,
    ChassisWheelTarget_t *target);

#endif /* CHASSIS_KINEMATICS_H */
