#include "pid.h"

#include <math.h>
#include <stdint.h>

/**
 * @brief 对称输出限幅：-MaxOut ~ +MaxOut
 */
static void PIDOutputLimit(PIDInstance *pid)
{
    if (pid->Output > pid->MaxOut)
    {
        pid->Output = pid->MaxOut;
    }

    if (pid->Output < -(pid->MaxOut))
    {
        pid->Output = -(pid->MaxOut);
    }
}

/**
 * @brief 积分抗饱和和积分限幅
 */
static void PIDIntegralLimit(PIDInstance *pid)
{
    float temp_Output;
    float temp_Iout;

    temp_Iout = pid->Iout + pid->ITerm;
    temp_Output = pid->Pout + pid->Iout + pid->Dout;

    /*
     * 总输出已经饱和，而且误差方向仍在推动积分继续累积时，
     * 丢弃本次积分增量。
     */
    if (fabsf(temp_Output) > pid->MaxOut)
    {
        if (pid->Err * pid->Iout > 0.0f)
        {
            pid->ITerm = 0.0f;
        }
    }

    if (temp_Iout > pid->IntegralLimit)
    {
        pid->ITerm = 0.0f;
        pid->Iout = pid->IntegralLimit;
    }

    if (temp_Iout < -(pid->IntegralLimit))
    {
        pid->ITerm = 0.0f;
        pid->Iout = -(pid->IntegralLimit);
    }
}

/**
 * @brief 初始化 PID，并清空历史状态
 */
void PIDInit(PIDInstance *pid, PID_Init_Config_s *config, float dt)
{
    pid->Kp = config->Kp;
    pid->Ki = config->Ki;
    pid->Kd = config->Kd;
    pid->MaxOut = config->MaxOut;
    pid->IntegralLimit = config->IntegralLimit;

    pid->Measure = 0.0f;
    pid->Last_Measure = 0.0f;
    pid->Err = 0.0f;
    pid->Last_Err = 0.0f;
    pid->Last_ITerm = 0.0f;

    pid->Pout = 0.0f;
    pid->Iout = 0.0f;
    pid->Dout = 0.0f;
    pid->ITerm = 0.0f;

    pid->Output = 0.0f;
    pid->Last_Output = 0.0f;
    pid->Last_Dout = 0.0f;

    pid->Ref = 0.0f;
    pid->dt = dt;
}

/**
 * @brief 位置式 PID 计算
 *
 * 注意参数顺序：先测量值 measure，再目标值 ref。
 */
float PIDCalculate(PIDInstance *pid, float measure, float ref)
{
    pid->Measure = measure;
    pid->Ref = ref;
    pid->Err = pid->Ref - pid->Measure;

    pid->Pout = pid->Kp * pid->Err;
    pid->ITerm = pid->Ki * pid->Err * pid->dt;
    pid->Dout = pid->Kd *
        (pid->Err - pid->Last_Err) / pid->dt;

    PIDIntegralLimit(pid);
    pid->Iout += pid->ITerm;

    pid->Output = pid->Pout + pid->Iout + pid->Dout;
    PIDOutputLimit(pid);

    pid->Last_Measure = pid->Measure;
    pid->Last_Output = pid->Output;
    pid->Last_Dout = pid->Dout;
    pid->Last_Err = pid->Err;
    pid->Last_ITerm = pid->ITerm;

    return pid->Output;
}

/**
 * @brief 清空误差、积分和历史输出，保留 PID 参数与限幅
 */
void PIDClear(PIDInstance *pid)
{
    pid->Measure = 0.0f;
    pid->Last_Measure = 0.0f;
    pid->Err = 0.0f;
    pid->Last_Err = 0.0f;
    pid->Last_ITerm = 0.0f;

    pid->Pout = 0.0f;
    pid->Iout = 0.0f;
    pid->Dout = 0.0f;
    pid->ITerm = 0.0f;

    pid->Output = 0.0f;
    pid->Last_Output = 0.0f;
    pid->Last_Dout = 0.0f;

    pid->Ref = 0.0f;
}
