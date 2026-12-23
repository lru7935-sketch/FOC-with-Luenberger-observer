#ifndef MC_MATH_H
#define MC_MATH_H

#define M_TWOPI_F   6.28318530718f
#define M_PI_F		3.14159265359f

#include <stdint.h>

typedef struct{

    float A;
    float B;
    float C;

}ABC_Typedef;

typedef struct{

    float Alpha;
    float Beta;

}AlphaBeta_Typedef;

typedef struct{

    float D;
    float Q;

}DQ_Typedef;

typedef struct 
{
    float Bandwidth;
    float K;
    AlphaBeta_Typedef I_hat;
    AlphaBeta_Typedef Z;
    AlphaBeta_Typedef E;
}SlidingMode_Observer_Typedef;

typedef struct 
{
    float Bandwidth;
    float Bandwidth_default;
    AlphaBeta_Typedef I_hat;
    AlphaBeta_Typedef E;
}Luenberger_Observer_Typedef;

typedef struct
{
    float Bandwidth;
    float Integral;
    float Omega;
    float Angle_q_hat;
} PLL_Typedef;

typedef struct
{
    float A;
    float B;
    float C;
} Duty_Typedef;

typedef struct
{
    float Kp;
    float Ki;
    float Kd;

    float Err;
    float Inte;
    float Fbk_last;

    float Dt;
    float Out_max;
    float Out_min;
} Pid_Typedef;

/** @brief Clarke 变换。Data 为已去除零序分量的三相量，返回静止 αβ 分量。 */
AlphaBeta_Typedef Clark(ABC_Typedef Data);

/**
 * @brief 将静止 αβ 分量投影到旋转 dq 坐标系。
 * @param Data 静止坐标系下的电流或电压矢量。
 * @param sin_Angle_q q 轴相对 α 轴电角度的正弦值。
 * @param cos_Angle_q 同一电角度的余弦值。
 */
DQ_Typedef Park(AlphaBeta_Typedef Data, float sin_Angle_q, float cos_Angle_q);

/** @brief 逆 Park 变换。Data 为 dq 分量，角度约定与 Park() 一致，返回 αβ 分量。 */
AlphaBeta_Typedef Arc_Park(DQ_Typedef Data, float sin_Angle_q, float cos_Angle_q);

/**
 * @brief 更新滑模观测器，低通滤波后的反电动势写入 Observer->E。
 * @param[in,out] Observer 滑模观测器状态，Bandwidth 为低通滤波器角频率（rad/s）。
 * @param[in] U 上一控制周期的 αβ 电压指令（V）。
 * @param[in] I 当前采样的 αβ 电流（A）。
 */
void SlidingMode_Observer(SlidingMode_Observer_Typedef *Observer,
                          AlphaBeta_Typedef U, AlphaBeta_Typedef I);

/**
 * @brief 更新龙伯格观测器，将估算电流和反电动势写入 Observer->I_hat 和 Observer->E。
 * @param[in,out] Observer 龙伯格观测器状态，Bandwidth 为双重极点的角频率参数（rad/s）。
 * @param[in] U 上一控制周期的 αβ 电压指令（V）。
 * @param[in] I 当前采样的 αβ 电流（A）。
 */
void Luenberger_Observer(Luenberger_Observer_Typedef *Observer,
                         AlphaBeta_Typedef U, AlphaBeta_Typedef I);

/**
 * @brief 跟踪反电动势方向，更新 q 轴电角度和电角速度。
 * @param[in] Data 观测器估算的 αβ 反电动势（V）。
 * @param[in,out] pll 锁相环状态。Angle_q_hat 单位为 rad，Omega 单位为 rad/s。
 * @param[in] sin_Angle_q 更新前 q 轴电角度的正弦值。
 * @param[in] cos_Angle_q 更新前 q 轴电角度的余弦值。
 */
void PLL(AlphaBeta_Typedef Data, PLL_Typedef *pll, float sin_Angle_q, float cos_Angle_q);

/**
 * @brief 设置 PID 增益、周期和输出限幅，并清空运行状态。
 * @param[out] pid 待初始化的控制器。
 * @param kp 比例增益。
 * @param ki 积分增益。
 * @param kd 反馈变化率的增益。
 * @param dt 调用周期（s），必须大于零。PID() 内部已对积分乘以 dt。
 * @param out_max 输出上限。
 * @param out_min 输出下限。
 */
void PID_Init(Pid_Typedef *pid, float kp, float ki, float kd,
              float dt, float out_max, float out_min);

/** @brief 以 ref 为给定、fbk 为反馈更新 pid，返回限幅后的输出。 */
float PID(Pid_Typedef *pid, float ref, float fbk);

/**
 * @brief 居中调制，返回三相占空比。调用前需限制电压矢量幅值。
 * @param U 静止 αβ 电压指令（V）。
 * @param Vbus 直流母线电压（V），必须大于零。
 */
Duty_Typedef SVPWM(AlphaBeta_Typedef U, float Vbus);

/**
 * @brief 按相电流方向补偿死区后执行居中调制，返回未经钳位的三相占空比。
 * @param U 静止 αβ 电压指令（V）。
 * @param Vbus 直流母线电压（V），必须大于零。
 * @param I 三相瞬时电流（A），按 A、B、C 相排列。
 */
Duty_Typedef SVPWM_Cps(AlphaBeta_Typedef U, float Vbus, ABC_Typedef I);

/** @brief 清零三相分量。 */
void ABC_Reset(ABC_Typedef *Data);
/** @brief 清零静止 αβ 分量。 */
void AlphaBeta_Reset(AlphaBeta_Typedef *Data);
/** @brief 清零旋转 dq 分量。 */
void DQ_Reset(DQ_Typedef *Data);

/** @brief 清零滑模观测器的 I_hat、Z 和 E，保留增益与带宽。 */
void SlidingMode_Observer_Reset(SlidingMode_Observer_Typedef *Observer);
/** @brief 清零 I_hat 和 E，并将 Bandwidth 恢复为 Bandwidth_default。 */
void Luenberger_Observer_Reset(Luenberger_Observer_Typedef *Observer);
/** @brief 清零积分、角速度和角度，保留锁相环带宽。 */
void PLL_Reset(PLL_Typedef *pll);
/** @brief 清零误差、积分和上次反馈，保留增益、周期与输出限幅。 */
void PID_Reset(Pid_Typedef *pid);

#endif
