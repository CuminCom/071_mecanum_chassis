/**
 ******************************************************************************
 * @file    dji_motor.h
 * @brief   CAN1 / C620 / M3508 四电机通信与反馈解析接口
 ******************************************************************************
 */

#ifndef DJI_MOTOR_H
#define DJI_MOTOR_H

#include "can.h"
#include "chassis_config.h"

#include <stdint.h>

#define DJI_MOTOR_COUNT             CHASSIS_CONFIG_WHEEL_COUNT

/* 1\~4 号 C620 的反馈 ID 为 0x201\~0x204，共用 0x200 控制帧。 */
/* 反馈超过 20 ms 未刷新，就认为该电机通信离线。 */
#define DJI_MOTOR_ONLINE_TIMEOUT_MS \
    CHASSIS_CONFIG_MOTOR_OFFLINE_TIMEOUT_MS

/**
 * @brief 四个电机的逻辑编号
 *
 * 编号与底盘运动学中的轮序保持一致：
 *   左前、左后、右后、右前。
 *
 * 当前只确定 CAN 反馈 ID 到逻辑编号的映射：
 *   左前 = 0x201，左后 = 0x202，
 *   右后 = 0x203，右前 = 0x204。
 *
 * 实车接线后仍需架空验证每个逻辑轮是否确实对应物理位置；
 * 如果接线不同，只调整实例数组的映射，不改运动学公式。
 */
typedef enum
{
    DJI_MOTOR_LEFT_FRONT = 0,
    DJI_MOTOR_LEFT_REAR = 1,
    DJI_MOTOR_RIGHT_REAR = 2,
    DJI_MOTOR_RIGHT_FRONT = 3
} DJI_Motor_e;

/**
 * @brief 单个 C620 / M3508 的反馈和派生数据
 *
 * 字段分为四组：
 *   1. CAN 报文中的原始反馈；
 *   2. 滤波后的物理量；
 *   3. 编码器跨零和多圈角度解算；
 *   4. 首帧、在线检测等运行状态。
 *
 * 注意：这里的角度和转速都是 M3508 转子侧数据，
 * 不是减速箱输出轴数据。
 */
typedef struct
{
    /* -------- 反馈报文中的原始数据 -------- */

    /** 转子单圈编码器值，范围 0~8191。 */
    uint16_t ecd;

    /** 转子机械转速，单位 rpm。 */
    int16_t speed_rpm;

    /** C620 反馈的实际转矩电流。 */
    int16_t real_current;

    /** 电机温度，单位摄氏度。 */
    uint8_t temperature;

    /* -------- 滤波后的物理量 -------- */

    /** 一阶低通滤波后的实际转矩电流。 */
    float real_current_handle;

    /** 一阶低通滤波后的转子角速度，单位 °/s。 */
    float speed_aps;

    /* -------- 编码器跨零和多圈角度解算 -------- */

    /** 上一帧的 ecd，用于判断 8191/0 跨零。 */
    uint16_t last_ecd;

    /** 当前单圈角度，单位 °。 */
    float angle_single_round;

    /** 累计圈数。 */
    int32_t total_round;

    /** 连续多圈角度，单位 °。 */
    float total_angle;

    /* -------- 运行状态 -------- */

    /** 0：尚未收到首帧；1：首帧初始化已完成。 */
    uint8_t is_initialized;

    /** 最近一次收到有效反馈时的 HAL_GetTick()。 */
    uint32_t last_feedback_ms;
} DJI_Motor_Measure_s;

/** 按 DJI_Motor_e 索引的四个电机反馈数据。 */
extern DJI_Motor_Measure_s motor_measure[DJI_MOTOR_COUNT];

/**
 * @brief 配置四路反馈过滤器并启动 CAN1
 */
void MotorInit(void);

/**
 * @brief 通过一帧 0x200 同时下发四路 C620 电流指令
 *
 * current_cmd[0..3] 依次对应左前、左后、右后、右前。
 *
 * @return 1：报文已写入 CAN 发送邮箱；0：没有空闲邮箱或发送失败
 */
uint8_t MotorSetCurrents(
    const int16_t current_cmd[DJI_MOTOR_COUNT]);

/**
 * @brief 通过 0x200 下发一帧四路零电流
 */
void MotorSendZeroCurrents(void);

/**
 * @brief 指定电机最近 20 ms 内是否收到过有效反馈
 */
uint8_t MotorIsOnline(DJI_Motor_e motor);

/**
 * @brief 四个电机是否都在线
 */
uint8_t MotorAllOnline(void);

#endif /* DJI_MOTOR_H */
