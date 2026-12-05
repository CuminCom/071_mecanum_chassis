/**
 ******************************************************************************
 * @file    dji_motor.c
 * @brief   CAN1 / C620 / M3508 四电机通信与反馈解析实现
 ******************************************************************************
 */

#include "dji_motor.h"

#include <string.h>

/* 转速一阶低通滤波系数：0.85 更相信本次测量。 */
#define SPEED_FILTER_ALPHA \
    CHASSIS_CONFIG_SPEED_FILTER_ALPHA

/* 实际电流一阶低通滤波系数。 */
#define CURRENT_FILTER_ALPHA \
    CHASSIS_CONFIG_CURRENT_FILTER_ALPHA

typedef struct
{
    uint32_t rx_id;
    uint8_t rx_buff[8];
} DJI_MotorCanRx_s;

static DJI_MotorCanRx_s dji_motor_rx[DJI_MOTOR_COUNT];

static CAN_TxHeaderTypeDef dji_motor_tx_header;
static uint8_t dji_motor_tx_buff[8];
static uint32_t dji_motor_tx_mailbox;

DJI_Motor_Measure_s motor_measure[DJI_MOTOR_COUNT];

/**
 * @brief 从指定反馈报文的 8 字节中读取原始数据
 */
static void MotorDataRead(uint8_t motor_index)
{
    const uint8_t *rx_buff = dji_motor_rx[motor_index].rx_buff;
    DJI_Motor_Measure_s *measure = &motor_measure[motor_index];

    measure->ecd =
        (uint16_t)(((uint16_t)rx_buff[0] << 8) |
                   rx_buff[1]);

    measure->speed_rpm =
        (int16_t)(((uint16_t)rx_buff[2] << 8) |
                  rx_buff[3]);

    measure->real_current =
        (int16_t)(((uint16_t)rx_buff[4] << 8) |
                  rx_buff[5]);

    measure->temperature = rx_buff[6];
}

/**
 * @brief 处理一个电机的一帧完整反馈
 */
static void MotorUpdateMeasure(uint8_t motor_index)
{
    DJI_Motor_Measure_s *measure = &motor_measure[motor_index];
    uint16_t previous_ecd = measure->ecd;
    int32_t ecd_delta;

    MotorDataRead(motor_index);

    if (measure->is_initialized == 0U)
    {
        /*
         * 首帧只初始化，避免把默认的 ecd = 0 当作上一帧，
         * 从而误判一次编码器跨零。
         */
        measure->is_initialized = 1U;
        measure->last_ecd = measure->ecd;
        measure->speed_aps =
            (360.0f / 60.0f) * (float)measure->speed_rpm;
        measure->real_current_handle =
            (float)measure->real_current;
    }
    else
    {
        measure->last_ecd = previous_ecd;

        measure->speed_aps =
            (1.0f - SPEED_FILTER_ALPHA) * measure->speed_aps +
            SPEED_FILTER_ALPHA * (360.0f / 60.0f) *
            (float)measure->speed_rpm;

        measure->real_current_handle =
            (1.0f - CURRENT_FILTER_ALPHA) *
                measure->real_current_handle +
            CURRENT_FILTER_ALPHA * (float)measure->real_current;

        ecd_delta =
            (int32_t)measure->ecd -
            (int32_t)measure->last_ecd;

        if (ecd_delta > 4096)
        {
            measure->total_round--;
        }
        else if (ecd_delta < -4096)
        {
            measure->total_round++;
        }
    }

    measure->angle_single_round =
        (360.0f / CHASSIS_CONFIG_ENCODER_COUNTS_PER_REV) *
        (float)measure->ecd;

    measure->total_angle =
        360.0f * (float)measure->total_round +
        measure->angle_single_round;

    measure->last_feedback_ms = HAL_GetTick();
}

/**
 * @brief 清空并读取 CAN 接收 FIFO
 */
static void MotorCanFifoCallback(
    CAN_HandleTypeDef *hcan,
    uint32_t fifo)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];
    uint8_t motor_index;

    while (HAL_CAN_GetRxFifoFillLevel(hcan, fifo) > 0U)
    {
        if (HAL_CAN_GetRxMessage(
                hcan,
                fifo,
                &rx_header,
                rx_data) != HAL_OK)
        {
            break;
        }

        if ((hcan != &hcan1) ||
            (rx_header.IDE != CAN_ID_STD) ||
            (rx_header.RTR != CAN_RTR_DATA) ||
            (rx_header.DLC != 8U))
        {
            continue;
        }

        for (motor_index = 0U;
             motor_index < DJI_MOTOR_COUNT;
             ++motor_index)
        {
            if (rx_header.StdId ==
                dji_motor_rx[motor_index].rx_id)
            {
                (void)memcpy(
                    dji_motor_rx[motor_index].rx_buff,
                    rx_data,
                    sizeof(dji_motor_rx[motor_index].rx_buff));

                MotorUpdateMeasure(motor_index);
                break;
            }
        }
    }
}

/**
 * @brief 配置一个 16 位标识符列表过滤器，容纳两个反馈 ID
 */
static HAL_StatusTypeDef MotorConfigFilterBank(
    uint32_t filter_bank,
    uint32_t rx_id_1,
    uint32_t rx_id_2)
{
    CAN_FilterTypeDef filter = {0};

    filter.FilterBank = filter_bank;
    filter.SlaveStartFilterBank = 14U;
    filter.FilterMode = CAN_FILTERMODE_IDLIST;
    filter.FilterScale = CAN_FILTERSCALE_16BIT;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO1;
    filter.FilterActivation = CAN_FILTER_ENABLE;

    /*
     * 标准 ID 位于 16 位过滤项的第 15~5 位，
     * 因此每个 ID 都要左移 5 位。
     */
    filter.FilterIdHigh = (rx_id_1 << 5);
    filter.FilterIdLow = (rx_id_2 << 5);
    filter.FilterMaskIdHigh = 0U;
    filter.FilterMaskIdLow = 0U;

    return HAL_CAN_ConfigFilter(&hcan1, &filter);
}

/**
 * @brief 配置发送报文、四路接收过滤器并启动 CAN1
 */
void MotorInit(void)
{
    (void)memset(
        motor_measure,
        0,
        sizeof(motor_measure));

    (void)memset(
        dji_motor_rx,
        0,
        sizeof(dji_motor_rx));

    dji_motor_rx[DJI_MOTOR_LEFT_FRONT].rx_id =
        CHASSIS_CONFIG_MOTOR_RX_ID_LEFT_FRONT;
    dji_motor_rx[DJI_MOTOR_LEFT_REAR].rx_id =
        CHASSIS_CONFIG_MOTOR_RX_ID_LEFT_REAR;
    dji_motor_rx[DJI_MOTOR_RIGHT_REAR].rx_id =
        CHASSIS_CONFIG_MOTOR_RX_ID_RIGHT_REAR;
    dji_motor_rx[DJI_MOTOR_RIGHT_FRONT].rx_id =
        CHASSIS_CONFIG_MOTOR_RX_ID_RIGHT_FRONT;

    dji_motor_tx_header.StdId =
        CHASSIS_CONFIG_MOTOR_TX_ID;
    dji_motor_tx_header.IDE = CAN_ID_STD;
    dji_motor_tx_header.RTR = CAN_RTR_DATA;
    dji_motor_tx_header.DLC = 8U;

    if (MotorConfigFilterBank(
            0U,
            CHASSIS_CONFIG_MOTOR_RX_ID_LEFT_FRONT,
            CHASSIS_CONFIG_MOTOR_RX_ID_LEFT_REAR) != HAL_OK)
    {
        Error_Handler();
    }

    if (MotorConfigFilterBank(
            1U,
            CHASSIS_CONFIG_MOTOR_RX_ID_RIGHT_REAR,
            CHASSIS_CONFIG_MOTOR_RX_ID_RIGHT_FRONT) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_CAN_Start(&hcan1) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_CAN_ActivateNotification(
            &hcan1,
            CAN_IT_RX_FIFO1_MSG_PENDING) != HAL_OK)
    {
        Error_Handler();
    }
}

/**
 * @brief 用一帧 0x200 同时发送四路电流指令
 *
 * 电流槽位按 C620 反馈 ID 排列，与逻辑轮序独立。
 */
uint8_t MotorSetCurrents(
    const int16_t current_cmd[DJI_MOTOR_COUNT])
{
    uint16_t raw; /* 当前电流指令转换为 16 位原始数据，用于拆分发送 */
    uint8_t motor_index;
    uint32_t tx_slot;
    uint32_t used_slots = 0U;

    if (current_cmd == NULL)
    {
        return 0U;
    }

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U)
    {
        return 0U;
    }

    for (motor_index = 0U;
         motor_index < DJI_MOTOR_COUNT;
         ++motor_index)
    {
        tx_slot = dji_motor_rx[motor_index].rx_id - 0x201U;
        if ((tx_slot >= DJI_MOTOR_COUNT) ||
            ((used_slots & (1U << tx_slot)) != 0U))
        {
            return 0U;
        }
        used_slots |= 1U << tx_slot;

        raw = (uint16_t)current_cmd[motor_index];
        dji_motor_tx_buff[2U * tx_slot] =
            (uint8_t)(raw >> 8);
        dji_motor_tx_buff[2U * tx_slot + 1U] =
            (uint8_t)(raw & 0xFFU);
    }

    if (HAL_CAN_AddTxMessage(
            &hcan1,
            &dji_motor_tx_header,
            dji_motor_tx_buff,
            &dji_motor_tx_mailbox) != HAL_OK)
    {
        return 0U;
    }

    return 1U;
}

/**
 * @brief 发送一帧四路零电流
 */
void MotorSendZeroCurrents(void)
{
    static const int16_t zero_current[DJI_MOTOR_COUNT] =
    {
        0, 0, 0, 0
    };

    (void)MotorSetCurrents(zero_current);
}

/**
 * @brief 检查指定电机反馈是否在线
 */
uint8_t MotorIsOnline(DJI_Motor_e motor)
{
    uint32_t motor_index = (uint32_t)motor;

    if (motor_index >= DJI_MOTOR_COUNT)
    {
        return 0U;
    }

    if (motor_measure[motor_index].is_initialized == 0U)
    {
        return 0U;
    }

    return ((HAL_GetTick() -
             motor_measure[motor_index].last_feedback_ms) <
            DJI_MOTOR_ONLINE_TIMEOUT_MS) ? 1U : 0U;
}

/**
 * @brief 检查四个电机是否全部在线
 */
uint8_t MotorAllOnline(void)
{
    uint8_t motor_index;

    for (motor_index = 0U;
         motor_index < DJI_MOTOR_COUNT;
         ++motor_index)
    {
        if (MotorIsOnline((DJI_Motor_e)motor_index) == 0U)
        {
            return 0U;
        }
    }

    return 1U;
}

/**
 * @brief CAN1 RX0 中断对应的 HAL 回调
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    MotorCanFifoCallback(hcan, CAN_RX_FIFO0);
}

/**
 * @brief CAN1 RX1 中断对应的 HAL 回调
 *
 * C620 反馈被过滤器分配到 FIFO1，因此正常反馈从这里进入。
 */
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    MotorCanFifoCallback(hcan, CAN_RX_FIFO1);
}
