/**
 ******************************************************************************
 * @file    chassis_safety.h
 * @brief   底盘急停与恢复状态机
 ******************************************************************************
 */

#ifndef CHASSIS_SAFETY_H
#define CHASSIS_SAFETY_H

#include "chassis_config.h"

#include <stdint.h>

/**
 * @brief 底盘急停状态机的三个状态
 *
 * ACTIVE：急停状态，底盘不允许闭环输出；
 * ARMING：开关处于运行区，等待恢复时间到达；
 * RUNNING：开关处于运行区且恢复时间已到，允许闭环输出。
 */
typedef enum
{
    CHASSIS_ESTOP_ACTIVE = 0,
    CHASSIS_ESTOP_ARMING = 1,
    CHASSIS_ESTOP_RUNNING = 2
} ChassisEmergencyState_e;

/**
 * @brief 底盘急停状态机的结构体
 */
typedef struct
{
    ChassisEmergencyState_e state;
    uint32_t arming_start_ms;
} ChassisEmergencyStop_s;

/**
 * @brief 上电初始化：默认处于急停状态
 */
void ChassisSafety_Init(
    ChassisEmergencyStop_s *safety,
    uint32_t now_ms);

/**
 * @brief 更新急停状态机
 * @param safety 急停状态机结构体
 * @param estop_raw 遥控开关原始值
 * @param remote_online 遥控是否在线
 * @param remote_failsafe 遥控是否处于 failsafe
 * @param now_ms 当前时间，单位 ms
 * @return 当前急停状态
 * 只有急停开关连续处于运行区达到恢复时间后才返回 RUNNING。
 * 遥控离线、failsafe 或开关回到停止区都会立即重新进入 ACTIVE。
 */
ChassisEmergencyState_e ChassisSafety_Update(
    ChassisEmergencyStop_s *safety,
    int16_t estop_raw,
    uint8_t remote_online,
    uint8_t remote_failsafe,
    uint32_t now_ms);

/**
 * @brief 当前是否允许底盘闭环输出
 */
uint8_t ChassisSafety_IsRunning(
    const ChassisEmergencyStop_s *safety);

/**
 * @brief 计算急停时每一路应输出的电流
 *
 * 切电模式始终输出四路零电流；反向制动模式根据每个电机的实测
 * 转子角速度计算反向电流，并执行制动电流上限和低速门限。
 *
 * @return 1：当前采用反向制动；0：切电或不具备制动条件
 */
uint8_t ChassisSafety_CalculateEmergencyCurrents(
    uint8_t output_mode,
    const float motor_speed_dps[CHASSIS_CONFIG_WHEEL_COUNT],
    uint8_t motors_all_online,
    int16_t current_cmd[CHASSIS_CONFIG_WHEEL_COUNT]);

#endif /* CHASSIS_SAFETY_H */
