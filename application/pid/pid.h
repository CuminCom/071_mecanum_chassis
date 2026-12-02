#ifndef _PID_H
#define _PID_H

#include "main.h"

/* PID 实例：既保存参数，也保存运行过程中的历史状态。 */
typedef struct
{
    float Kp;
    float Ki;
    float Kd;
    float MaxOut;
    float IntegralLimit;

    float Measure;
    float Last_Measure;
    float Err;
    float Last_Err;
    float Last_ITerm;

    float Pout;
    float Iout;
    float Dout;
    float ITerm;

    float Output;
    float Last_Output;
    float Last_Dout;

    float Ref;
    float dt;
} PIDInstance;

/**
 * @brief PID 初始化参数
 *
 * 本结构体只保存可调参数，不保存积分、上一次误差等运行状态。
 * 运行状态位于 PIDInstance 中。
 */
typedef struct
{
    /**
     * 比例系数。
     *
     * 作用：根据当前误差立即产生控制量。
     * 增大 Kp 通常响应更快，但过大时会超调和振荡。
     */
    float Kp;

    /**
     * 积分系数。
     *
     * 作用：累积历史误差，消除长时间存在的小偏差。
     * 增大 Ki 能加快静差消除，但过大会造成积分过冲和低频摆动。
     */
    float Ki;

    /**
     * 微分系数。
     *
     * 作用：根据误差变化速度提供阻尼，抑制超调。
     * 本库对误差求微分，阶跃目标可能产生较大的瞬时 D 输出；
     * 速度环通常先设为 0，位置环也应从小值开始。
     */
    float Kd;

    /**
     * 输出绝对限幅。
     *
     * 最终控制量被限制在：
     *   -MaxOut ~ +MaxOut
     *
     * 速度环中通常表示 C620 电流指令的绝对上限；
     * 角度外环中通常表示目标角速度的绝对上限，单位为 °/s。
     */
    float MaxOut;

    /**
     * 累计积分输出 Iout 的绝对限幅。
     *
     * 积分输出 Iout 被限制在：
     *   -IntegralLimit ~ +IntegralLimit
     *
     * 用于防止输出饱和时积分不断累积，即抗积分饱和。
     * 该值也是正数；只需要比例控制时可将 Ki 和
     * IntegralLimit 都设为 0。
     */
    float IntegralLimit;
} PID_Init_Config_s;

void PIDInit(PIDInstance *pid, PID_Init_Config_s *config, float dt);
float PIDCalculate(PIDInstance *pid, float measure, float ref);
void PIDClear(PIDInstance *pid);

#endif /* _PID_H */
