/**
 ******************************************************************************
 * @file    remote_control.h
 * @brief   FS-I6X / SBUS 遥控器接收与数据解析接口
 ******************************************************************************
 */

#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H

#include "chassis_config.h"

#include <stdint.h>

/**
 * @brief 解析后的遥控器数据
 *
 * 通道原始值先减去 1024，因此摇杆/开关的中位值约为 0。
 * 正常连续范围约为 -784 ~ +784，具体边界会因遥控器校准略有差异。
 */
typedef struct
{
    /**
     * 已减去 1024 的原始通道值。
     *
     * channel[0] 对应物理 CH1，channel[11] 对应物理 CH12。
     * 用于在 Ozone 中逐路确认遥控器的实际通道顺序。
     */
    int16_t channel[CHASSIS_CONFIG_RC_CHANNEL_COUNT];

    int16_t rocker_l_;   /* 左摇杆水平 */
    int16_t rocker_l1;   /* 左摇杆竖直 */
    int16_t rocker_r_;   /* 右摇杆水平 */
    int16_t rocker_r1;   /* 右摇杆竖直 */

    int16_t SWA;         /* 拨杆 A */
    int16_t SWB;         /* 拨杆 B */
    int16_t SWC;         /* 拨杆 C */
    int16_t SWD;         /* 拨杆 D */

    int16_t VRA;         /* 旋钮 A */
    int16_t VRB;         /* 旋钮 B */

    uint8_t error_protect; /* 1：遥控器或接收机进入 failsafe */
    uint8_t byte_lose;     /* 1：最近一帧报告丢帧 */
    volatile uint8_t online; /* 1：最近 100 ms 内收到过有效帧 */
} RC_ctrl_t;

/**
 * @brief 全局遥控器数据
 *
 * 接收中断负责写入，控制任务负责读取，因此加 volatile。
 * 定义位于 remote_control.c；其他文件只通过 extern 引用。
 */
extern volatile RC_ctrl_t rc_data;

/**
 * @brief 启动 USART3 + DMA 的 SBUS 接收
 *
 * 调用前必须先完成 MX_USART3_UART_Init()。
 */
void RemoteControlInit(void);

/**
 * @brief 返回遥控器当前是否在线
 *
 * 每次调用都会根据最后一帧有效数据的时间更新 rc_data.online。
 *
 * @return 1：在线；0：离线
 */
uint8_t RemoteControlIsOnline(void);

#endif /* REMOTE_CONTROL_H */
