/**
 ******************************************************************************
 * @file    application/config/chassis_config.h
 * @brief   麦轮底盘机械、电机、CAN、遥控和安全参数
 ******************************************************************************
 *
 * 本文件是实车硬件参数的唯一配置入口。
 *
 * 这里只放“实车测量一次、确定后基本不改”的数据以及安全上限；
 * Kp、Ki、Kd 等需要反复调试的 PID 参数不放在这里。
 *
 * 修改后必须重新编译并烧录，STM32 不会运行时读取这个文件。
 */

#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

/* ==========================================================================
 * 1. 底盘机械参数
 * ========================================================================== */

/** 四个麦轮，结构上固定为左前、左后、右后、右前。 */
#define CHASSIS_CONFIG_WHEEL_COUNT              (4U)

/** 车轮半径，单位 m。 */
#define CHASSIS_CONFIG_WHEEL_RADIUS_M           (0.08f)

/**
 * 轮组中心到车辆中心的前后距离 a，单位 m。
 *
 * 如果左右轮中心距为 L、前后轮中心距为 W，则：
 *   a = W / 2
 */
#define CHASSIS_CONFIG_HALF_LENGTH_M            (0.17f)

/**
 * 轮组中心到车辆中心的左右距离 b，单位 m。
 *
 * 如果左右轮中心距为 L，则：
 *   b = L / 2
 */
#define CHASSIS_CONFIG_HALF_WIDTH_M             (0.20f)

/**
 * 每个轮子的电机正向系数，必须是 +1.0f 或 -1.0f。
 *
 * 作用位置：运动学算出“该轮逻辑正向目标”之后，在送入速度环以前
 * 乘上这个系数。+1.0f 表示 C620 上报的正 speed_rpm 与该轮逻辑正向
 * 一致；-1.0f 表示需要反向。
 *
 * 初始值全部为 +1.0f，必须架空后逐轮标定。
 */
#define CHASSIS_CONFIG_MOTOR_DIR_LEFT_FRONT     (+1.0f)
#define CHASSIS_CONFIG_MOTOR_DIR_LEFT_REAR      (+1.0f)
#define CHASSIS_CONFIG_MOTOR_DIR_RIGHT_REAR     (+1.0f)
#define CHASSIS_CONFIG_MOTOR_DIR_RIGHT_FRONT    (+1.0f)

/* ==========================================================================
 * 2. 摇杆满量程对应的底盘物理目标速度
 * ==========================================================================
 *
 * 这些是控制目标范围，不是 M3508 的机械极限。输入 vx/vy/omega 为
 * -1.0~+1.0 时会分别乘以以下数值。
 *
 * 当前是保守启动值，实验室按场地和安全距离确认后修改。
 */

#define CHASSIS_CONFIG_CMD_MAX_VX_MPS            (1.0f)
#define CHASSIS_CONFIG_CMD_MAX_VY_MPS            (1.0f)
#define CHASSIS_CONFIG_CMD_MAX_OMEGA_RADPS       (1.57079633f) /* 0.25 rps */

/* ==========================================================================
 * 3. M3508 / C620 减速与输出限制
 * ========================================================================== */

/** M3508 + C620 总减速比，默认 3591 / 187 ≈ 19.20。 */
#define CHASSIS_CONFIG_GEAR_RATIO               (3591.0f / 187.0f)

/** M3508 转子侧最大目标转速，单位 degree/s。 */
#define CHASSIS_CONFIG_MAX_MOTOR_SPEED_DPS      (14000.0f)

/** 速度环允许输出的最大转矩电流指令。任务书要求不要超过 10000。 */
#define CHASSIS_CONFIG_MAX_CURRENT_CMD          (8000.0f)

/** TIM6 底盘控制周期，必须与 CubeMX 中 TIM6 的 1 ms 配置一致。 */
#define CHASSIS_CONFIG_CONTROL_PERIOD_S         (0.001f)

/* ==========================================================================
 * 4. C620 / CAN 通信参数
 * ========================================================================== */

/**
 * 四个 C620 反馈 ID 与逻辑轮的对应关系。
 *
 * C620 接收 0x200 时，标准映射通常为：
 *   DATA[0..1] -> 0x201
 *   DATA[2..3] -> 0x202
 *   DATA[4..5] -> 0x203
 *   DATA[6..7] -> 0x204
 */
#define CHASSIS_CONFIG_MOTOR_RX_ID_LEFT_FRONT   (0x201U)
#define CHASSIS_CONFIG_MOTOR_RX_ID_LEFT_REAR    (0x203U)
#define CHASSIS_CONFIG_MOTOR_RX_ID_RIGHT_REAR   (0x204U)
#define CHASSIS_CONFIG_MOTOR_RX_ID_RIGHT_FRONT  (0x202U)

/** 1~4 号 C620 共用的电流控制帧 ID。 */
#define CHASSIS_CONFIG_MOTOR_TX_ID              (0x200U)

/** 单个电机反馈超过该时间未刷新，就判定该电机离线，单位 ms。 */
#define CHASSIS_CONFIG_MOTOR_OFFLINE_TIMEOUT_MS (20U)

/* ==========================================================================
 * 5. M3508 反馈换算与滤波
 * ========================================================================== */

/** M3508 转子编码器每圈计数。 */
#define CHASSIS_CONFIG_ENCODER_COUNTS_PER_REV   (8192.0f)

/** 转速一阶低通滤波系数，范围 0~1，越大越相信本次测量。 */
#define CHASSIS_CONFIG_SPEED_FILTER_ALPHA       (0.85f)

/** 实际转矩电流一阶低通滤波系数，范围 0~1。 */
#define CHASSIS_CONFIG_CURRENT_FILTER_ALPHA     (0.10f)

/* ==========================================================================
 * 6. FS-I6X / SBUS 遥控接口
 * ========================================================================== */

/** SBUS 固定一帧 25 字节，使用 CH1~CH12。 */
#define CHASSIS_CONFIG_SBUS_FRAME_SIZE          (25U)
#define CHASSIS_CONFIG_RC_CHANNEL_COUNT         (12U)

/** 连续超过该时间没有有效 SBUS 帧，就判定遥控器离线，单位 ms。 */
#define CHASSIS_CONFIG_RC_OFFLINE_TIMEOUT_MS    (100U)

/** SBUS 每通道 11 位，中位值 1024。 */
#define CHASSIS_CONFIG_SBUS_CHANNEL_MASK        (0x07FFU)
#define CHASSIS_CONFIG_SBUS_CHANNEL_CENTER      (1024)

/**
 * rc_data.channel[] 的数组下标，等于物理通道号减 1。
 *
 * 当前接收机顺序：
 *   CH1~CH4：两个摇杆
 *   CH5/CH6：VRA/VRB
 *   CH7~CH10：SWA~SWD
 */
#define CHASSIS_CONFIG_RC_RIGHT_HORIZONTAL_INDEX (0U)
#define CHASSIS_CONFIG_RC_RIGHT_VERTICAL_INDEX   (1U)
#define CHASSIS_CONFIG_RC_LEFT_VERTICAL_INDEX    (2U)
#define CHASSIS_CONFIG_RC_LEFT_HORIZONTAL_INDEX  (3U)
#define CHASSIS_CONFIG_RC_VRA_INDEX              (4U)
#define CHASSIS_CONFIG_RC_VRB_INDEX              (5U)
#define CHASSIS_CONFIG_RC_SWA_INDEX              (6U)
#define CHASSIS_CONFIG_RC_SWB_INDEX              (7U)
#define CHASSIS_CONFIG_RC_SWC_INDEX              (8U)
#define CHASSIS_CONFIG_RC_SWD_INDEX              (9U)

/** 遥控摇杆中位到满量程约 784，用于归一化。 */
#define CHASSIS_CONFIG_RC_STICK_SPAN             (784.0f)

/** 摇杆回中后的归一化死区，范围 0~1。 */
#define CHASSIS_CONFIG_RC_DEADBAND               (0.02f)

/**
 * 三轴遥控方向符号，必须是 +1.0f 或 -1.0f。
 *
 * 当前通道选择：
 *   右摇杆竖直 -> vx
 *   右摇杆水平 -> vy
 *   左摇杆水平 -> omega
 *
 * 架空后若某轴方向相反，只修改这里。
 */
#define CHASSIS_CONFIG_RC_FORWARD_SIGN           (-1.0f)
#define CHASSIS_CONFIG_RC_LEFT_SIGN              (+1.0f)
#define CHASSIS_CONFIG_RC_CCW_SIGN               (-1.0f)

/* ==========================================================================
 * 7. 急停与恢复
 * ==========================================================================
 *
 * 任务书没有指定急停开关和极性。当前临时约定使用 SWA：
 *   推高 -> 允许运行；
 *   回中或拉低 -> 急停。
 *
 * 到实验室确认遥控器通道和开关方向后，只需要修改本节。
 */

/** 急停开关在 rc_data.channel[] 中的下标，当前为 SWA。 */
#define CHASSIS_CONFIG_ESTOP_CHANNEL_INDEX       CHASSIS_CONFIG_RC_SWA_INDEX

/** 急停开关极性修正系数：若开关推高时原始值为负，设为 -1.0f。 */
#define CHASSIS_CONFIG_ESTOP_RUN_SIGN            (+1.0f)

/** 进入可恢复区所需的开关值；只有越过该值才允许退出急停。 */
#define CHASSIS_CONFIG_ESTOP_RUN_RAW             (400)

/** 低于该值立即重新进入急停；与 RUN_RAW 之间形成滞回区。 */
#define CHASSIS_CONFIG_ESTOP_STOP_RAW            (300)

/** 开关进入运行区后必须连续保持的时间，单位 ms。 */
#define CHASSIS_CONFIG_ESTOP_RECOVERY_MS         (100U)

/**
 * 急停输出模式：软件切电。
 *
 * 通过 0x200 让 C620 输出零转矩电流，不等于硬件切断 C620/电机电源。
 */
#define CHASSIS_CONFIG_ESTOP_MODE_CUT_POWER      (0U)

/** 急停输出模式：根据实测转速施加反向转矩电流。 */
#define CHASSIS_CONFIG_ESTOP_MODE_REVERSE_BRAKE  (1U)

/**
 * 当前选择的急停输出模式。
 *
 * 实验室确认前默认使用最保守的切电模式。
 */
#define CHASSIS_CONFIG_ESTOP_OUTPUT_MODE \
    CHASSIS_CONFIG_ESTOP_MODE_CUT_POWER

/**
 * 反向制动增益：制动电流 = -增益 × 转子角速度(°/s)。
 *
 * 该参数直接影响急停强度，必须在架空状态下从低速开始验证。
 */
#define CHASSIS_CONFIG_ESTOP_BRAKE_GAIN          (1.0f)

/** 反向制动允许使用的最大电流绝对值。 */
#define CHASSIS_CONFIG_ESTOP_BRAKE_MAX_CURRENT   (3000.0f)

/** 转速低于该值时不再施加制动电流，避免静止附近正反抖动。 */
#define CHASSIS_CONFIG_ESTOP_BRAKE_STOP_DPS      (20.0f)

/* ==========================================================================
 * 8. 分阶段安全开关
 * ========================================================================== */

/**
 * 四轮速度环接入开关。
 *
 * 0：TIM6 只采集反馈、更新三轴指令并发送四路零电流；
 * 1：允许四轮运动学目标和速度环进入实际输出。
 *
 * 完成 CAN、遥控和方向标定以前必须保持 0。
 */
#define CHASSIS_CONFIG_FOUR_WHEEL_CONTROL_READY (1U)

#if (CHASSIS_CONFIG_ESTOP_OUTPUT_MODE != \
     CHASSIS_CONFIG_ESTOP_MODE_CUT_POWER) && \
    (CHASSIS_CONFIG_ESTOP_OUTPUT_MODE != \
     CHASSIS_CONFIG_ESTOP_MODE_REVERSE_BRAKE)
#error "CHASSIS_CONFIG_ESTOP_OUTPUT_MODE 只能选择切电或反向制动"
#endif

#if (CHASSIS_CONFIG_WHEEL_COUNT != 4U)
#error "当前麦轮逆解和 C620 0x200 控制帧只支持四个轮子"
#endif

#endif /* CHASSIS_CONFIG_H */
