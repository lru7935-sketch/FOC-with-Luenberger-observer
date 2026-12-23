#include "mc_math.h"
#include <math.h>
#include "mc_ctrl.h"

extern Controller_Typedef FOC_Controller;
extern Motor_Typedef FOC_Motor;

AlphaBeta_Typedef Clark(ABC_Typedef Data)
{
    AlphaBeta_Typedef back;

    const float two_div_three = 2.0f/3.0f;

    back.Alpha = two_div_three * 1.5f * Data.A;
    back.Beta  = two_div_three * 0.8660254f * (Data.B - Data.C);

    return back;
}

DQ_Typedef Park(AlphaBeta_Typedef Data, float sin_Angle_q, float cos_Angle_q)
{
    DQ_Typedef back;

    back.Q = Data.Alpha * cos_Angle_q + Data.Beta * sin_Angle_q;
    back.D = Data.Alpha * sin_Angle_q - Data.Beta * cos_Angle_q;

    return back;
}

AlphaBeta_Typedef Arc_Park(DQ_Typedef Data, float sin_Angle_q, float cos_Angle_q)
{
    AlphaBeta_Typedef back;

    back.Alpha = Data.Q * cos_Angle_q + Data.D * sin_Angle_q;
    back.Beta  = Data.Q * sin_Angle_q - Data.D * cos_Angle_q;

    return back;
}

static float Sgn(float x)
{

    if(x>=0){
        return 1.0f;
    }
    else{
        return -1.0f;
    }

}

void SlidingMode_Observer(SlidingMode_Observer_Typedef* Observer, AlphaBeta_Typedef U, AlphaBeta_Typedef I)
{

    const float dt = FOC_Controller.In_dt;

    const float R  = FOC_Motor.R;
    const float L  = FOC_Motor.Lq;

    const float Ts = dt;
    const float lpf_a = (1 - 0.5f * Observer->Bandwidth * Ts) / (1 + 0.5f * Observer->Bandwidth * Ts);

    float err_alpha = Observer->I_hat.Alpha - I.Alpha;
    float err_beta  = Observer->I_hat.Beta  - I.Beta;

    Observer->I_hat.Alpha += ((U.Alpha - Observer->I_hat.Alpha * R - Observer->Z.Alpha) / L) * dt;
    Observer->I_hat.Beta  += ((U.Beta - Observer->I_hat.Beta * R - Observer->Z.Beta) / L) * dt;

    Observer->Z.Alpha = Observer->K * Sgn(err_alpha);
    Observer->Z.Beta  = Observer->K * Sgn(err_beta);

    Observer->E.Alpha = lpf_a * Observer->E.Alpha + (1.0f - lpf_a) * Observer->Z.Alpha;
    Observer->E.Beta  = lpf_a * Observer->E.Beta  + (1.0f - lpf_a) * Observer->Z.Beta;

}

void Luenberger_Observer(Luenberger_Observer_Typedef* Observer, AlphaBeta_Typedef U, AlphaBeta_Typedef I)
{

    const float dt = FOC_Controller.In_dt;

    const float R  = FOC_Motor.R;
    const float L  = FOC_Motor.Lq;

    const float k1 = 2.0f * Observer->Bandwidth - R / L;
    const float k2 = - L * Observer->Bandwidth * Observer->Bandwidth;

    float err_alpha = I.Alpha - Observer->I_hat.Alpha;
    float err_beta  = I.Beta  - Observer->I_hat.Beta;

    Observer->I_hat.Alpha += ((U.Alpha - R * Observer->I_hat.Alpha - Observer->E.Alpha) / L + k1 * err_alpha) * dt;
    Observer->I_hat.Beta  += ((U.Beta - R * Observer->I_hat.Beta - Observer->E.Beta) / L + k1 * err_beta) * dt;

    Observer->E.Alpha += k2 * err_alpha * dt;
    Observer->E.Beta  += k2 * err_beta  * dt;

}

void PLL(AlphaBeta_Typedef Data, PLL_Typedef *pll, float sin_Angle_q, float cos_Angle_q)
{

    const float dt = FOC_Controller.In_dt;

    const float kp = 2.0f * pll->Bandwidth * 0.95f;    //  kp = 2ζωn，ζ=0.95
    const float ki = pll->Bandwidth * pll->Bandwidth;         //  ki = ωn²

    float data_abs = sqrtf(Data.Alpha * Data.Alpha + Data.Beta * Data.Beta);
    if (data_abs < 0.001f) data_abs = 0.001f;

    float err = -(Data.Alpha * sin_Angle_q - Data.Beta * cos_Angle_q) / data_abs;

    pll->Integral += err * dt;

    const float Pll_p = kp * err;
    const float Pll_i = ki * pll->Integral;

    const float Pll_Omega = Pll_p + Pll_i;
    pll->Omega  = Pll_i;

    pll->Angle_q_hat += Pll_Omega * dt;

    if (pll->Angle_q_hat > M_TWOPI_F) pll->Angle_q_hat -= M_TWOPI_F;
    if (pll->Angle_q_hat < 0.0f)    pll->Angle_q_hat += M_TWOPI_F;

}

Duty_Typedef SVPWM(AlphaBeta_Typedef U, float Vbus)
{

    const float u_a = U.Alpha;
    const float u_b = (-0.5f * U.Alpha + 0.8660254f * U.Beta);
    const float u_c = (-0.5f * U.Alpha - 0.8660254f * U.Beta);

    const float max1 = (u_a > u_b) ? u_a : u_b;
    const float max = (max1 > u_c) ? max1 : u_c;
    const float min1 = (u_a < u_b) ? u_a : u_b;
    const float min = (min1 < u_c) ? min1 : u_c;
    const float offset = -0.5f * (max + min);

    Duty_Typedef duty;
    duty.A = 0.5f + (u_a + offset) / Vbus;
    duty.B = 0.5f + (u_b + offset) / Vbus;
    duty.C = 0.5f + (u_c + offset) / Vbus;

    return duty;

}

static float Dead_Gain(float i)//死区补偿
{
    /*渐进补偿*/
    {
    // const float I0 = 0.3f;   /* 死区最低阈值电流，低于该值不进行补偿，这两个参数需要自行调整，如果不需要死区补偿，可以忽略此函数*/
    // const float I1 = 0.8f;   /* 渐入结束，之后满补偿 */

    // const float a = fabsf(i);

    // if (a <= I0) return 0.0f;
    // if (a >= I1) return Sgn(i);

    // return Sgn(i) * (a - I0) / (I1 - I0);
    }
    /*根据符号直接补偿*/
    {
    return Sgn(i);
    }

}

Duty_Typedef SVPWM_Cps(AlphaBeta_Typedef U, float Vbus, ABC_Typedef I)
{

    const float u_alpha = U.Alpha;
    const float u_beta  = U.Beta;
    const float u_dead  = (FOC_Controller.Dead_time / FOC_Controller.PWM_period) * Vbus;

    const float u_a = u_alpha + u_dead*Dead_Gain(I.A);
    const float u_b = (-0.5f * u_alpha + 0.8660254f * u_beta)+u_dead*Dead_Gain(I.B);
    const float u_c = (-0.5f * u_alpha - 0.8660254f * u_beta)+u_dead*Dead_Gain(I.C);

    const float max1 = (u_a > u_b) ? u_a : u_b;
    const float max = (max1 > u_c) ? max1 : u_c;
    const float min1 = (u_a < u_b) ? u_a : u_b;
    const float min = (min1 < u_c) ? min1 : u_c;
    const float offset = -0.5f * (max + min);

    Duty_Typedef duty;
    duty.A = 0.5f + (u_a + offset) / Vbus;
    duty.B = 0.5f + (u_b + offset) / Vbus;
    duty.C = 0.5f + (u_c + offset) / Vbus;

    return duty;

}

float PID(Pid_Typedef *pid, float ref, float fbk)
{
    const float inte_buf = pid->Inte;

    pid->Err = ref - fbk;

    const float p = pid->Kp * pid->Err;
    
    pid->Inte += pid->Err * pid->Dt;
    const float i = pid->Ki * pid->Inte;

    const float d = pid->Kd * (fbk - pid->Fbk_last) / pid->Dt;
    pid->Fbk_last = fbk;

    float out = p + i + d;

    if (out > pid->Out_max)
    {
        out = pid->Out_max;
        pid->Inte = inte_buf;
    }

    if (out < pid->Out_min)
    {
        out = pid->Out_min;
        pid->Inte = inte_buf;
    }

    return out;
}

void PID_Init(Pid_Typedef *pid, float kp, float ki, float kd,
              float dt, float out_max, float out_min)
{
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;

    pid->Dt = dt;

    pid->Out_max = out_max;
    pid->Out_min = out_min;

    PID_Reset(pid);
}

void ABC_Reset(ABC_Typedef *Data)
{

    Data->A = 0.0f;
    Data->B = 0.0f;
    Data->C = 0.0f;

}

void AlphaBeta_Reset(AlphaBeta_Typedef *Data)
{

    Data->Alpha = 0.0f;
    Data->Beta = 0.0f;

}

void DQ_Reset(DQ_Typedef *Data)
{

    Data->D = 0.0f;
    Data->Q = 0.0f;

}

void SlidingMode_Observer_Reset(SlidingMode_Observer_Typedef *Observer)
{

    AlphaBeta_Reset(& (Observer->E));
    AlphaBeta_Reset(& (Observer->Z));
    AlphaBeta_Reset(& (Observer->I_hat));

}

void Luenberger_Observer_Reset(Luenberger_Observer_Typedef *Observer)
{
    
    Observer->Bandwidth = Observer->Bandwidth_default;
    AlphaBeta_Reset(& (Observer->E));
    AlphaBeta_Reset(& (Observer->I_hat));

}

void PLL_Reset(PLL_Typedef *pll)
{

    pll->Integral = 0.0f;
    pll->Omega = 0.0f;
    pll->Angle_q_hat = 0.0f;

}

void PID_Reset(Pid_Typedef *pid)
{
    pid->Err      = 0.0f;
    pid->Inte     = 0.0f;
    pid->Fbk_last = 0.0f;
}
