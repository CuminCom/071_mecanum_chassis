/**
 ******************************************************************************
 * @file    remote_control.c
 * @brief   FS-I6X / SBUS 遥控器接收与数据解析实现
 ******************************************************************************
 *
 * 数据路径：
 *
 *   遥控器
 *     -> 接收机
 *     -> SBUS，100000 bit/s，8E2
 *     -> USART3
 *     -> DMA1 Stream1，Normal 模式
 *     -> HAL_UARTEx_RxEventCallback()
 *     -> remote_control.c 解析
 *     -> rc_data
 *
 ******************************************************************************
 */

#include "remote_control.h"
#include "usart.h"

#include <string.h>

/* SBUS 数据区掩码：每个通道占 11 位。 */
#define SBUS_CHANNEL_MASK   CHASSIS_CONFIG_SBUS_CHANNEL_MASK

/* SBUS 每个通道的零点是 1024。 */
#define SBUS_CHANNEL_CENTER CHASSIS_CONFIG_SBUS_CHANNEL_CENTER

/*
 * 当前接收机实际输出的辅助通道顺序：
 *   CH1~CH4 ：两个摇杆
 *   CH5     ：VRA
 *   CH6     ：VRB
 *   CH7     ：SWA
 *   CH8     ：SWB
 *   CH9     ：SWC
 *   CH10    ：SWD
 *
 * 数组下标从 0 开始，因此 SWA 对应 sbus_channels[6]。
 * 以后若接收机通道顺序再次调整，只需要修改这六个下标。
 */
#define RC_VRA_INDEX        CHASSIS_CONFIG_RC_VRA_INDEX
#define RC_VRB_INDEX        CHASSIS_CONFIG_RC_VRB_INDEX
#define RC_SWA_INDEX        CHASSIS_CONFIG_RC_SWA_INDEX
#define RC_SWB_INDEX        CHASSIS_CONFIG_RC_SWB_INDEX
#define RC_SWC_INDEX        CHASSIS_CONFIG_RC_SWC_INDEX
#define RC_SWD_INDEX        CHASSIS_CONFIG_RC_SWD_INDEX

/* 接收 DMA 直接写入这个缓冲区。 */
static uint8_t sbus_rx_buffer[CHASSIS_CONFIG_SBUS_FRAME_SIZE];

/* 暂存解析后的 11 位原始通道值，减去中心值后写入 rc_data。 */
static int16_t sbus_channels[16];

/* 最近一次有效帧的 HAL tick。 */
static volatile uint32_t last_valid_tick;

/* 记录接收启动状态，便于 Ozone 或调试器检查。 */
static volatile HAL_StatusTypeDef rx_start_status;

/* 接收中断写入，控制任务读取。 */
volatile RC_ctrl_t rc_data;

/**
 * @brief 重新启动一次 25 字节的 DMA 空闲接收
 */
static HAL_StatusTypeDef RemoteControlStartReceive(void)
{
    HAL_StatusTypeDef status;

    status = HAL_UARTEx_ReceiveToIdle_DMA(
        &huart3,
        sbus_rx_buffer,
        CHASSIS_CONFIG_SBUS_FRAME_SIZE);

    if (status == HAL_OK)
    {
        /*
         * 本模块只在整帧结束或空闲时解析。
         * 关闭半传输中断，避免 DMA 刚写一半就进入 RxEventCallback。
         */
        __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
    }

    return status;
}

/**
 * @brief 解析摇杆、开关和旋钮，并写入 rc_data
 *
 * 每一路都是连续的 11 位数据，可能跨两个或三个字节。
 */
static void RemoteControlDecodeFrame(uint8_t flag_byte)
{
    /* CH0 */
    sbus_channels[0] =
        ((((int16_t)sbus_rx_buffer[1] >> 0) |
          ((int16_t)sbus_rx_buffer[2] << 8)) &
         SBUS_CHANNEL_MASK) - SBUS_CHANNEL_CENTER;

    /* CH1 */
    sbus_channels[1] =
        ((((int16_t)sbus_rx_buffer[2] >> 3) |
          ((int16_t)sbus_rx_buffer[3] << 5)) &
         SBUS_CHANNEL_MASK) - SBUS_CHANNEL_CENTER;

    /* CH2 */
    sbus_channels[2] =
        ((((int16_t)sbus_rx_buffer[3] >> 6) |
          ((int16_t)sbus_rx_buffer[4] << 2) |
          ((int16_t)sbus_rx_buffer[5] << 10)) &
         SBUS_CHANNEL_MASK) - SBUS_CHANNEL_CENTER;

    /* CH3 */
    sbus_channels[3] =
        ((((int16_t)sbus_rx_buffer[5] >> 1) |
          ((int16_t)sbus_rx_buffer[6] << 7)) &
         SBUS_CHANNEL_MASK) - SBUS_CHANNEL_CENTER;

    /* CH4 */
    sbus_channels[4] =
        ((((int16_t)sbus_rx_buffer[6] >> 4) |
          ((int16_t)sbus_rx_buffer[7] << 4)) &
         SBUS_CHANNEL_MASK) - SBUS_CHANNEL_CENTER;

    /* CH5 */
    sbus_channels[5] =
        ((((int16_t)sbus_rx_buffer[7] >> 7) |
          ((int16_t)sbus_rx_buffer[8] << 1) |
          ((int16_t)sbus_rx_buffer[9] << 9)) &
         SBUS_CHANNEL_MASK) - SBUS_CHANNEL_CENTER;

    /* CH6 */
    sbus_channels[6] =
        ((((int16_t)sbus_rx_buffer[9] >> 2) |
          ((int16_t)sbus_rx_buffer[10] << 6)) &
         SBUS_CHANNEL_MASK) - SBUS_CHANNEL_CENTER;

    /* CH7 */
    sbus_channels[7] =
        ((((int16_t)sbus_rx_buffer[10] >> 5) |
          ((int16_t)sbus_rx_buffer[11] << 3)) &
         SBUS_CHANNEL_MASK) - SBUS_CHANNEL_CENTER;

    /* CH8 */
    sbus_channels[8] =
        ((((int16_t)sbus_rx_buffer[12] >> 0) |
          ((int16_t)sbus_rx_buffer[13] << 8)) &
         SBUS_CHANNEL_MASK) - SBUS_CHANNEL_CENTER;

    /* CH9 */
    sbus_channels[9] =
        ((((int16_t)sbus_rx_buffer[13] >> 3) |
          ((int16_t)sbus_rx_buffer[14] << 5)) &
         SBUS_CHANNEL_MASK) - SBUS_CHANNEL_CENTER;

    /* CH10 */
    sbus_channels[10] =
        ((((int16_t)sbus_rx_buffer[14] >> 6) |
          ((int16_t)sbus_rx_buffer[15] << 2) |
          ((int16_t)sbus_rx_buffer[16] << 10)) &
         SBUS_CHANNEL_MASK) - SBUS_CHANNEL_CENTER;

    /* CH11 */
    sbus_channels[11] =
        ((((int16_t)sbus_rx_buffer[16] >> 1) |
          ((int16_t)sbus_rx_buffer[17] << 7)) &
         SBUS_CHANNEL_MASK) - SBUS_CHANNEL_CENTER;

    /*
     * CH1~CH12 全部保存到 rc_data.channel[]。
     * 数组下标 = 物理通道号 - 1。
     */
    rc_data.channel[0] = sbus_channels[0];   /* CH1 */
    rc_data.channel[1] = sbus_channels[1];   /* CH2 */
    rc_data.channel[2] = sbus_channels[2];   /* CH3 */
    rc_data.channel[3] = sbus_channels[3];   /* CH4 */
    rc_data.channel[4] = sbus_channels[4];   /* CH5 */
    rc_data.channel[5] = sbus_channels[5];   /* CH6 */
    rc_data.channel[6] = sbus_channels[6];   /* CH7 */
    rc_data.channel[7] = sbus_channels[7];   /* CH8 */
    rc_data.channel[8] = sbus_channels[8];   /* CH9 */
    rc_data.channel[9] = sbus_channels[9];   /* CH10 */
    rc_data.channel[10] = sbus_channels[10]; /* CH11 */
    rc_data.channel[11] = sbus_channels[11]; /* CH12 */

    /* 再把有用的通道映射成有明确含义的字段。 */
    rc_data.rocker_r_ =
        rc_data.channel[CHASSIS_CONFIG_RC_RIGHT_HORIZONTAL_INDEX];
    rc_data.rocker_r1 =
        rc_data.channel[CHASSIS_CONFIG_RC_RIGHT_VERTICAL_INDEX];
    rc_data.rocker_l1 =
        rc_data.channel[CHASSIS_CONFIG_RC_LEFT_VERTICAL_INDEX];
    rc_data.rocker_l_ =
        rc_data.channel[CHASSIS_CONFIG_RC_LEFT_HORIZONTAL_INDEX];

    rc_data.SWA = rc_data.channel[RC_SWA_INDEX];
    rc_data.SWB = rc_data.channel[RC_SWB_INDEX];
    rc_data.SWC = rc_data.channel[RC_SWC_INDEX];
    rc_data.SWD = rc_data.channel[RC_SWD_INDEX];

    rc_data.VRA = rc_data.channel[RC_VRA_INDEX];
    rc_data.VRB = rc_data.channel[RC_VRB_INDEX];

    rc_data.error_protect = (uint8_t)((flag_byte >> 3) & 0x01U);
    rc_data.byte_lose = (uint8_t)((flag_byte >> 2) & 0x01U);
}

/**
 * @brief 模块初始化
 */
void RemoteControlInit(void)
{
    /*
     * 初始化阶段还没有中断竞争，可以安全地清空全局数据。
     * rc_data 被声明为 volatile，因此这里显式转型后再交给 memset。
     */
    (void)memset((void *)&rc_data, 0, sizeof(rc_data));

    last_valid_tick = 0U;
    rc_data.online = 0U;

    rx_start_status = RemoteControlStartReceive();
    if (rx_start_status != HAL_OK)
    {
        Error_Handler();
    }
}

/**
 * @brief 判断遥控器是否在线
 */
uint8_t RemoteControlIsOnline(void)
{
    if ((rc_data.online != 0U) &&
        ((HAL_GetTick() - last_valid_tick) >
         CHASSIS_CONFIG_RC_OFFLINE_TIMEOUT_MS))
    {
        rc_data.online = 0U;
    }

    return rc_data.online;
}

/**
 * @brief HAL 串口 DMA 空闲/接收事件回调
 *
 * 该回调由 HAL 调用，全局只能有一个实现。不要再在 main.c 中重复定义。
 */
void HAL_UARTEx_RxEventCallback(
    UART_HandleTypeDef *huart,
    uint16_t Size)
{
    if (huart == &huart3)
    {
        if ((Size == CHASSIS_CONFIG_SBUS_FRAME_SIZE) &&
            (sbus_rx_buffer[0] == 0x0F) &&
            (sbus_rx_buffer[24] == 0x00))
        {
            uint8_t flag_byte = sbus_rx_buffer[23];

            RemoteControlDecodeFrame(flag_byte);

            last_valid_tick = HAL_GetTick();
            rc_data.online = 1U;
        }

        /*
         * 无论本帧是否有效都重新开启接收。
         * Normal 模式不会自动循环，不重新启动就只能收到一帧。
         */
        rx_start_status = RemoteControlStartReceive();
    }
}

/**
 * @brief 串口/DMA 错误恢复
 *
 * 该回调同样只能有一个实现。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart3)
    {
        rx_start_status = RemoteControlStartReceive();
    }
}
