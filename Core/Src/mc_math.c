#include "mc_math.h"
#include <math.h>
#include "mc_ctrl.h"

extern Controller_Typedef FOC_Controller;
extern Motor_Typedef FOC_Motor;

AlphaBeta_Typedef Clark(ABC_Typedef Data_ABC)
{
    AlphaBeta_Typedef Data_AlphaBeta;

    const float two_div_three = 2.0f/3.0f;

    Data_AlphaBeta.Alpha = two_div_three * 1.5f * Data_ABC.A;
    Data_AlphaBeta.Beta  = two_div_three * 0.8660254f * (Data_ABC.B - Data_ABC.C);

    return Data_AlphaBeta;
}

DQ_Typedef Park(AlphaBeta_Typedef Data_AlphaBeta, float sin_Angle_q, float cos_Angle_q)
{
    DQ_Typedef Data_DQ;

    Data_DQ.Q = Data_AlphaBeta.Alpha * cos_Angle_q + Data_AlphaBeta.Beta * sin_Angle_q;
    Data_DQ.D = Data_AlphaBeta.Alpha * sin_Angle_q - Data_AlphaBeta.Beta * cos_Angle_q;

    return Data_DQ;
}

AlphaBeta_Typedef Arc_Park(DQ_Typedef Data_DQ, float sin_Angle_q, float cos_Angle_q)
{
    AlphaBeta_Typedef Data_AlphaBeta;

    Data_AlphaBeta.Alpha = Data_DQ.Q * cos_Angle_q + Data_DQ.D * sin_Angle_q;
    Data_AlphaBeta.Beta  = Data_DQ.Q * sin_Angle_q - Data_DQ.D * cos_Angle_q;

    return Data_AlphaBeta;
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

void SMO_Init(SMO_Typedef* smo, float BW)
{

    smo->BW = BW;
    SMO_Reset(smo);

}

void SMO(SMO_Typedef* smo, AlphaBeta_Typedef UAlphaBeta, AlphaBeta_Typedef IAlphaBeta)
{
    const float dt = FOC_Controller.In_dt;

    const float R  = FOC_Motor.R;
    const float L  = FOC_Motor.Lq;

    const float Ts = dt;
    const float lpf_a = (1 - 0.5f*smo->BW*Ts) / (1 + 0.5f*smo->BW*Ts);

    float err_alpha = smo->I_hat.Alpha-IAlphaBeta.Alpha;
    float err_beta  = smo->I_hat.Beta-IAlphaBeta.Beta;

    smo->I_hat.Alpha += dt * (UAlphaBeta.Alpha - smo->I_hat.Alpha * R - smo->Z.Alpha) / L;
    smo->I_hat.Beta  += dt * (UAlphaBeta.Beta - smo->I_hat.Beta * R - smo->Z.Beta) / L;

    smo->Z.Alpha = smo->K * Sgn(err_alpha);
    smo->Z.Beta  = smo->K * Sgn(err_beta);

    smo->E.Alpha = lpf_a * smo->E.Alpha + (1.0f - lpf_a) * smo->Z.Alpha;
    smo->E.Beta  = lpf_a * smo->E.Beta  + (1.0f - lpf_a) * smo->Z.Beta;

}

void LBG_Init(LBG_Typedef *lbg, float BW)
{

    lbg->BW = BW;
    LBG_Reset(lbg);

}

void LBG(LBG_Typedef* lbg, AlphaBeta_Typedef UAlphaBeta, AlphaBeta_Typedef IAlphaBeta)
{
    const float dt = FOC_Controller.In_dt;

    const float R  = FOC_Motor.R;
    const float L  = FOC_Motor.Lq;

    const float k1 = 2.0f*lbg->BW - R / L;
    const float k2 = - L * lbg->BW * lbg->BW;

    float err_alpha = IAlphaBeta.Alpha - lbg->I_hat.Alpha;
    float err_beta  = IAlphaBeta.Beta  - lbg->I_hat.Beta;

    float dI_alpha =
        (UAlphaBeta.Alpha - R * lbg->I_hat.Alpha - lbg->E.Alpha)
        / L
        + k1 * err_alpha;

    float dI_beta =
        (UAlphaBeta.Beta - R * lbg->I_hat.Beta - lbg->E.Beta)
        / L
        + k1 * err_beta;

    float dE_alpha = k2 * err_alpha;
    float dE_beta  = k2 * err_beta;

    lbg->I_hat.Alpha += dI_alpha * dt;
    lbg->I_hat.Beta  += dI_beta  * dt;

    lbg->E.Alpha += dE_alpha * dt;
    lbg->E.Beta  += dE_beta  * dt;

}

void PLL_Init(PLL_Typedef *pll, float BW)
{

    pll->BW = BW;
    PLL_Reset(pll);

}

void PLL(AlphaBeta_Typedef Data_AlphaBeta, PLL_Typedef *pll, float sin_Angle_q, float cos_Angle_q)
{
    const float dt = FOC_Controller.In_dt;

    const float kp = 2.0f * pll->BW * 0.95f;    //  kp = 2ζωn，ζ=0.95
    const float ki = pll->BW * pll->BW;         //  ki = ωn²

    float data_abs = sqrtf(Data_AlphaBeta.Alpha * Data_AlphaBeta.Alpha + Data_AlphaBeta.Beta * Data_AlphaBeta.Beta);
    if (data_abs < 0.001f) data_abs = 0.001f;

    float err = -(Data_AlphaBeta.Alpha*sin_Angle_q - Data_AlphaBeta.Beta *cos_Angle_q) / data_abs;

    pll->Integral += err * dt;

    const float Pll_p = kp * err;
    const float Pll_i = ki * pll->Integral;

    const float Pll_Omega = Pll_p + Pll_i;
    pll->Omega  = Pll_i;

    pll->Angle_q_hat += Pll_Omega * dt;

    if (pll->Angle_q_hat > M_TWOPI_F) pll->Angle_q_hat -= M_TWOPI_F;
    if (pll->Angle_q_hat < 0.0f)    pll->Angle_q_hat += M_TWOPI_F;

}

Duty_Typedef SVPWM(AlphaBeta_Typedef UAlphaBeta, float Vbus)
{

    const float u_a = UAlphaBeta.Alpha;
    const float u_b = (-0.5f * UAlphaBeta.Alpha + 0.8660254f * UAlphaBeta.Beta);
    const float u_c = (-0.5f * UAlphaBeta.Alpha - 0.8660254f * UAlphaBeta.Beta);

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

void ABC_Reset(ABC_Typedef *Data_ABC)
{

    Data_ABC->A = 0.0f;
    Data_ABC->B = 0.0f;
    Data_ABC->C = 0.0f;

}

void AlphaBeta_Reset(AlphaBeta_Typedef *Data_AlphaBeta)
{

    Data_AlphaBeta->Alpha = 0.0f;
    Data_AlphaBeta->Beta = 0.0f;

}

void DQ_Reset(DQ_Typedef *Data_DQ)
{

    Data_DQ->D = 0.0f;
    Data_DQ->Q = 0.0f;

}

void SMO_Reset(SMO_Typedef *smo)
{

    AlphaBeta_Reset(& (smo->E));
    AlphaBeta_Reset(& (smo->Z));
    AlphaBeta_Reset(& (smo->I_hat));

}

void LBG_Reset(LBG_Typedef *lbg)
{
    
    lbg->BW = lbg->BW_default;
    AlphaBeta_Reset(& (lbg->E));
    AlphaBeta_Reset(& (lbg->I_hat));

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
