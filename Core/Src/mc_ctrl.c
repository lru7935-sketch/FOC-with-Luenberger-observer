#include "mc_ctrl.h"
#include "drv8334.h"
#include "jf.h"
#include "mc_basic.h"
#include "mc_math.h"
#include "stm32g474xx.h"
#include <math.h>

Motor_Typedef FOC_Motor;
Controller_Typedef FOC_Controller;
Sampe_Typedef FOC_Sample;

static volatile StateMachine_Typedef MC_State;

static ABC_Typedef FOC_IABC;
static AlphaBeta_Typedef FOC_UAlphaBeta;
static AlphaBeta_Typedef FOC_IAlphaBeta;
static DQ_Typedef FOC_Idq;
static DQ_Typedef FOC_Udq;

static VF_Typedef FOC_VF;
static IF_Typedef FOC_IF;

static CL_Typedef FOC_CL;

static Luenberger_Observer_Typedef FOC_LBG;
static PLL_Typedef FOC_PLL;

static Pid_Typedef FOC_PID_Id;
static Pid_Typedef FOC_PID_Iq;

static Pid_Typedef FOC_PID_Speed;

static void FOC_Para_Calculation(void);
static void FOC_Para_Recognition(void);
static void FOC_Vari_Reset(void);

static void FOC_StateMachine(void);
static void FOC_StateMachine_Reset(void);

static void FOC_Run(void);

static void FOC_VF_Drv(void);
static void FOC_VF_Reset(void);

static void FOC_IF_Drv(void);
static void FOC_IF_Reset(void);

static void FOC_Internal_Loop(void);
static void FOC_External_Loop(void);
static void FOC_CL_Reset(void);

static void FOC_Para_Calculation(void)
{
    FOC_Motor.R                     = 2.55;
    FOC_Motor.Ld                    = 0.9e-3;
    FOC_Motor.Lq                    = 0.9e-3;
    FOC_Motor.Pole_Pairs            = 7;
    FOC_Motor.Lambda                = 3.5e-3;   //  不用磁链观测器可以不写

    FOC_Controller.In_fre           = 42.5e3;
    FOC_Controller.In_dt            = 1.0f / FOC_Controller.In_fre;
    FOC_Controller.In_ex_div        = 32;
    FOC_Controller.Ex_fre           = FOC_Controller.In_fre / FOC_Controller.In_ex_div;
    FOC_Controller.Ex_dt            = 1.0f / FOC_Controller.Ex_fre;
    FOC_Controller.PWM_fre          = 42.5e3;
    FOC_Controller.PWM_period       = 1.0f / FOC_Controller.PWM_fre;
    FOC_Controller.PWM_cmp_max      = (32000-1);
    FOC_Controller.PWM_cmp_min      = (40-1);
    FOC_Controller.Dead_time        = 300e-9;
    FOC_Controller.MOS_Rdson        = 2.1e-3;

    FOC_Sample.V_ref                = 3.3f;
    FOC_Sample.Resolution           = 12;
    FOC_Sample.ADC_full             = powf(2, FOC_Sample.Resolution) - 1;
    FOC_Sample.R_sense              = 0.1f;
    FOC_Sample.Amp_gain             = 5.0f;
    FOC_Sample.Vbus_div             = 8.25f;
    FOC_Sample.ADC_fre              = 42.5e6;
    FOC_Sample.Acquisition_cycle    = 24.5f;    /* 与 adc.c 的 24.5 cycles 一致 */
    FOC_Sample.Blank_time           = 500e-9;

    FOC_VF.VF_rate                  = 0.1f;
    FOC_VF.Acceleration             = 2.0f;

    FOC_IF.IF_rate                  = 0.0f;
    FOC_IF.Acceleration             = 0.0f;//要用自己改，并且把中断里面的VF改成IF

    FOC_CL.Speed_threshood          = 5.0f;
    FOC_CL.Acceleration             = 40.0f;

    const float current_loop_bw     = M_TWOPI_F * FOC_Controller.In_fre / 15.0f;
    const float Td                  = 1.5f * FOC_Controller.In_dt;
    const float psi                 = current_loop_bw * Td;
    float sin_psi, cos_psi;
    MC_Cordic_Sin_Cos(psi, &sin_psi, &cos_psi);
    const float omega_c             = (sqrtf(sin_psi * sin_psi + 1) - sin_psi) * current_loop_bw;
    const float kp                  = FOC_Motor.Lq * omega_c;
    const float ki                  = FOC_Motor.R * omega_c;

    const float max_speed           = 40.0f;    //rps
    FOC_LBG.Bandwidth_default       = max_speed * FOC_Motor.Pole_Pairs * M_TWOPI_F * 3.0f;
    FOC_LBG.Bandwidth               = FOC_LBG.Bandwidth_default;

    FOC_PLL.Bandwidth               = 800.0f;

    const float dead_time_ratio     = FOC_Controller.Dead_time / FOC_Controller.PWM_period;
    const float blank_time_ratio    = FOC_Sample.Blank_time / FOC_Controller.PWM_period;
    const float sample_time_ratio   = (FOC_Sample.Acquisition_cycle + (FOC_Sample.Resolution + 0.5f)) 
                                    / (FOC_Sample.ADC_fre * FOC_Controller.PWM_period);

    FOC_Controller.Avaiable_ratio   = (1.0f - 2.0f * (dead_time_ratio + blank_time_ratio + sample_time_ratio));

    PID_Init(&FOC_PID_Id, kp, ki, 0, FOC_Controller.In_dt, (sqrtf(3.0f) / 3.0f) * MC_Get_Vbus() * FOC_Controller.Avaiable_ratio, - (sqrtf(3.0f) / 3.0f) * MC_Get_Vbus() * FOC_Controller.Avaiable_ratio);
    PID_Init(&FOC_PID_Iq, kp, ki, 0, FOC_Controller.In_dt, (sqrtf(3.0f) / 3.0f) * MC_Get_Vbus() * FOC_Controller.Avaiable_ratio, - (sqrtf(3.0f) / 3.0f) * MC_Get_Vbus() * FOC_Controller.Avaiable_ratio);

    PID_Init(&FOC_IF.Id_pid, kp, ki, 0, FOC_Controller.In_dt, (sqrtf(3.0f) / 3.0f) * MC_Get_Vbus() * FOC_Controller.Avaiable_ratio, - (sqrtf(3.0f) / 3.0f) * MC_Get_Vbus() * FOC_Controller.Avaiable_ratio);
    PID_Init(&FOC_IF.Iq_pid, kp, ki, 0, FOC_Controller.In_dt, (sqrtf(3.0f) / 3.0f) * MC_Get_Vbus() * FOC_Controller.Avaiable_ratio, - (sqrtf(3.0f) / 3.0f) * MC_Get_Vbus() * FOC_Controller.Avaiable_ratio);

    PID_Init(&FOC_PID_Speed, 0.05f, 1.0f, 0.0f, FOC_Controller.Ex_dt, 1.8f, -1.8f);

}

void MC_Init(void)
{

    DRV_Init();

    MC_Basic_Init();

    FOC_Para_Calculation();

    FOC_Vari_Reset();

    MC_State.User_enable = false;

    MC_State.Init_cplt = true;

}

void MC_Main_Callback(void)
{

    FOC_StateMachine();

}

static void FOC_StateMachine(void)
{

    if(MC_State.Init_cplt == true)
    {
        //指令处理
        if(FOC_CL.Speed_ref == 0)
        {
            MC_State.User_enable = false;
        }
        else
        {
            MC_State.User_enable = true;
            MC_State.Was_Enabled = true;

            if(FOC_CL.Speed_ref  < FOC_CL.Speed_threshood)
            {
                FOC_CL.Speed_ref = FOC_CL.Speed_threshood;
            }
        }

        if(MC_State.User_enable == true)
        {
            //由主循环完成零点对齐
            if(MC_State.Find_zero_cplt == true)
            {
                FOC_Run();
            }
        }
        else if (MC_State.Was_Enabled == true)      /* 只在停机的下降沿做一次 */
        {
            MC_PWM_Stop();
            FOC_Vari_Reset();
            MC_State.Was_Enabled = false;
        }

    }

}

void MC_FindZero_Task(void)
{

    if (MC_State.Init_cplt && MC_State.User_enable && (! MC_State.Find_zero_cplt)) {

        MC_PWM_Start();

        FOC_UAlphaBeta.Alpha  = 1.0f;
        FOC_UAlphaBeta.Beta   = 0.0f;

        Duty_Typedef duty = SVPWM(FOC_UAlphaBeta, MC_Get_Vbus());

        MC_Set_CMP(duty);
        MC_Delay(500);

        MC_State.Find_zero_cplt = 1;
    }

}

void MC_Set_Speed(float speed)
{

    FOC_CL.Speed_ref = speed;

}

/**
 * @brief   该函数开始启动电机，从开环到闭环
 *
 */

static void FOC_Run(void)
{

    FOC_Internal_Loop();

    if(++FOC_Controller.Div_cnt < FOC_Controller.In_ex_div)
    {
        return;
    }
    else
    {
        FOC_External_Loop();
        FOC_Controller.Div_cnt = 0;
    }

}

static void FOC_Internal_Loop(void)
{

    MC_Get_Current(&FOC_IABC.A, &FOC_IABC.B, &FOC_IABC.C);

    FOC_IAlphaBeta = Clark(FOC_IABC);

    Luenberger_Observer(&FOC_LBG, FOC_UAlphaBeta, FOC_IAlphaBeta);

    PLL(FOC_LBG.E, &FOC_PLL, FOC_CL.Sin_Angle_q, FOC_CL.Cos_Angle_q);

    FOC_CL.Angle_q = FOC_PLL.Angle_q_hat;   FOC_CL.Speed = FOC_PLL.Omega / (M_TWOPI_F * FOC_Motor.Pole_Pairs);

    MC_Cordic_Sin_Cos(FOC_CL.Angle_q, &FOC_CL.Sin_Angle_q, &FOC_CL.Cos_Angle_q);

    FOC_Idq = Park(FOC_IAlphaBeta, FOC_CL.Sin_Angle_q, FOC_CL.Cos_Angle_q);

    if(MC_State.Open_loop_cplt == true)
    {
        FOC_Udq.D = PID(&FOC_PID_Id, FOC_CL.Id_ref, FOC_Idq.D);
        FOC_Udq.Q = PID(&FOC_PID_Iq, FOC_CL.Iq_ref, FOC_Idq.Q);

        const float V_max = (sqrtf(3.0f) / 3.0f) * MC_Get_Vbus() * FOC_Controller.Avaiable_ratio;
        const float V_abs = sqrtf(FOC_Udq.D * FOC_Udq.D + FOC_Udq.Q * FOC_Udq.Q);

        if(V_abs > V_max){

            FOC_Udq.D *= V_max / V_abs;
            FOC_Udq.Q *= V_max / V_abs;

        }

        float Angle_q_Cps = FOC_CL.Angle_q + FOC_PLL.Omega * 1.5f * FOC_Controller.In_dt;
        float sin_Angle_q_Cps;
        float cos_Angle_q_Cps;

        if(Angle_q_Cps > M_TWOPI_F) Angle_q_Cps -= M_TWOPI_F;
        if(Angle_q_Cps < 0.0f) Angle_q_Cps += M_TWOPI_F;

        MC_Cordic_Sin_Cos(Angle_q_Cps, &sin_Angle_q_Cps, &cos_Angle_q_Cps);

        FOC_UAlphaBeta = Arc_Park(FOC_Udq, sin_Angle_q_Cps, cos_Angle_q_Cps);
    }
    else
    {
        FOC_VF_Drv();

        if(FOC_CL.Speed >= FOC_CL.Speed_threshood)
        {
            // 接管时保持估算坐标系下的电流矢量，随后由外环逐步撤去 Id。
            {//使内环先跟踪一个相同的电流
                FOC_CL.Id_ref = FOC_Idq.D;
                FOC_CL.Iq_ref = FOC_Idq.Q;
                FOC_CL.Speed_ramp_ref = FOC_CL.Speed;
                FOC_PID_Speed.Inte = FOC_CL.Iq_ref / FOC_PID_Speed.Ki;
            }

            // 两轴初始电流误差均为零，积分项直接承接 VF 电压。
            {//通过积分预置使内环先输出相同的电压
                const DQ_Typedef Udq = Park(FOC_UAlphaBeta, FOC_CL.Sin_Angle_q, FOC_CL.Cos_Angle_q);
                FOC_PID_Id.Inte = Udq.D / FOC_PID_Id.Ki;
                FOC_PID_Iq.Inte = Udq.Q / FOC_PID_Iq.Ki;
            }

            FOC_Controller.Div_cnt = 0;  // 留出一个外环周期再调整参考值
            MC_State.Open_loop_cplt = true;
        }
    }

    Duty_Typedef duty = SVPWM(FOC_UAlphaBeta, MC_Get_Vbus());

    MC_Set_CMP(duty);

    float max1 = (duty.A > duty.B) ? duty.A : duty.B;
    float max = (max1 > duty.C) ? max1 : duty.C;
    float ADC_Sample_Point = 0.5f * (max + 1.0f);

    MC_Set_Sample_Point(ADC_Sample_Point);

    JF_Push(FOC_IABC.A, FOC_IABC.B, FOC_IABC.C,
            FOC_Idq.Q, FOC_CL.Speed, FOC_VF.Speed);

}

static void FOC_VF_Drv(void)
{

    FOC_VF.Speed += FOC_VF.Acceleration *FOC_Controller.In_dt;

    if(FOC_VF.Speed >= FOC_CL.Speed_threshood + 1.0f)   FOC_VF.Speed = FOC_CL.Speed_threshood + 1.0f;//改为阈值巡航

    FOC_VF.Angle_q += FOC_VF.Speed * M_TWOPI_F * FOC_Motor.Pole_Pairs * FOC_Controller.In_dt;

    if(FOC_VF.Angle_q > M_TWOPI_F)  FOC_VF.Angle_q -= M_TWOPI_F;
    if(FOC_VF.Angle_q < 0.0f)  FOC_VF.Angle_q += M_TWOPI_F;

    FOC_Udq.D = 0.0f;
    FOC_Udq.Q = 1.0f + FOC_VF.VF_rate * FOC_VF.Speed;

    float sin_Angle_q;
    float cos_Angle_q;
    MC_Cordic_Sin_Cos(FOC_VF.Angle_q, &sin_Angle_q, &cos_Angle_q);

    FOC_UAlphaBeta = Arc_Park(FOC_Udq, sin_Angle_q, cos_Angle_q);

}

static void FOC_External_Loop(void)
{

    if(MC_State.Open_loop_cplt == true){

        const float Id_step = 0.2f * FOC_Controller.Ex_dt;  // 0.2 A/s
        if (FOC_CL.Id_ref > 0.0f)
            FOC_CL.Id_ref = fmaxf(0.0f, FOC_CL.Id_ref - Id_step);
        else if (FOC_CL.Id_ref < 0.0f)
            FOC_CL.Id_ref = fminf(0.0f, FOC_CL.Id_ref + Id_step);

        const float Speed_step = FOC_CL.Acceleration * FOC_Controller.Ex_dt;

        if (FOC_CL.Speed_ramp_ref < FOC_CL.Speed_ref)      FOC_CL.Speed_ramp_ref = fminf(FOC_CL.Speed_ramp_ref + Speed_step, FOC_CL.Speed_ref);
        else if (FOC_CL.Speed_ramp_ref > FOC_CL.Speed_ref) FOC_CL.Speed_ramp_ref = fmaxf(FOC_CL.Speed_ramp_ref - Speed_step, FOC_CL.Speed_ref);

        FOC_CL.Iq_ref = PID(&FOC_PID_Speed, FOC_CL.Speed_ramp_ref, FOC_CL.Speed);

    }

}

static void FOC_StateMachine_Reset(void)
{

    MC_State.Was_Enabled    = false;
    MC_State.Find_zero_cplt = false;
    MC_State.Open_loop_cplt = false;

}

static void FOC_VF_Reset(void)
{

    FOC_VF.Speed   = 0.0f;
    FOC_VF.Angle_q = 0.0f;

}

static void FOC_IF_Reset(void)
{

    FOC_IF.Speed   = 0.0f;
    FOC_IF.Angle_q = 0.0f;
    PID_Reset(&FOC_IF.Id_pid);
    PID_Reset(&FOC_IF.Iq_pid);

}

static void FOC_CL_Reset(void)
{

    FOC_CL.Angle_q = 0.0f;
    FOC_CL.Sin_Angle_q = 0.0f;
    FOC_CL.Cos_Angle_q = 0.0f;
    FOC_CL.Speed = 0.0f;
    FOC_CL.Speed_ramp_ref = 0.0f;
    FOC_CL.Id_ref = 0.0f;
    FOC_CL.Iq_ref = 0.0f;

}

static void FOC_Vari_Reset(void)
{

    ABC_Reset(&FOC_IABC);
    AlphaBeta_Reset(&FOC_IAlphaBeta);
    AlphaBeta_Reset(&FOC_UAlphaBeta);
    DQ_Reset(&FOC_Idq);
    DQ_Reset(&FOC_Udq);
    Luenberger_Observer_Reset(&FOC_LBG);
    PLL_Reset(&FOC_PLL);
    FOC_StateMachine_Reset();
    FOC_VF_Reset();
    FOC_IF_Reset();
    FOC_CL_Reset();
    PID_Reset(&FOC_PID_Id);
    PID_Reset(&FOC_PID_Iq);
    PID_Reset(&FOC_PID_Speed);

}

/**
        @brief User Defined
*/

static void FOC_Para_Recognition(void)
{
    MC_PWM_Start_A();
    MC_PWM_Start_B();
    MC_PWM_Stop_C();

    Duty_Typedef duty;
    duty.A = 0.3f;
    duty.B = 0.1f;
    duty.C = 0.0f;

    const float duty_deta = 0.2f;
    const float sample_point = 0.5f + 0.5f * duty.A;

    const float Vbus = MC_Get_Vbus();

    const float duty_dead_time = FOC_Controller.Dead_time / FOC_Controller.PWM_period;
    const float V_line = (duty.A - duty.B - 2 * duty_dead_time) * Vbus;

    MC_Set_CMP(duty);

    const uint8_t len = 100;

    float sum = 0.0f;
    float ia, ib, ic;

    MC_Set_Sample_Point(sample_point - 0.5f *duty_deta);
    MC_Delay(500);

    for(uint8_t i = 0; i < len; i++)
    {
        MC_Get_Current(&ia, &ib, &ic);
        sum -= ib;
        MC_Delay(1);
    }
    const float i1 = sum / len;

    sum = 0;

    MC_Set_Sample_Point(sample_point + 0.5f *duty_deta);
    MC_Delay(500);

    for(uint8_t i = 0; i < len; i++)
    {
        MC_Get_Current(&ia, &ib, &ic);
        sum -= ib;
        MC_Delay(1);
    }
    const float i2 = sum / len;

    const float i  = 0.5f * (i1 + i2);
    const float di = i1 - i2 ;
    const float dt = FOC_Controller.PWM_period * duty_deta;

    FOC_Motor.R = (V_line / i - 2 * FOC_Controller.MOS_Rdson
                       - 2 * FOC_Sample.R_sense) / 2.0f;

    FOC_Motor.Ld = (V_line * dt / di) / 2.0f;

    MC_PWM_Stop();

}

static void FOC_IF_Drv(void)
{
    FOC_IF.Speed += FOC_IF.Acceleration *FOC_Controller.In_dt;

    if(FOC_IF.Speed >= FOC_CL.Speed_threshood + 0.1f)   FOC_IF.Speed = FOC_CL.Speed_threshood + 0.1f;//改为阈值巡航

    FOC_IF.Angle_q += FOC_IF.Speed * M_TWOPI_F * FOC_Motor.Pole_Pairs * FOC_Controller.In_dt;

    if(FOC_IF.Angle_q > M_TWOPI_F)  FOC_IF.Angle_q -= M_TWOPI_F;
    if(FOC_IF.Angle_q < 0)  FOC_IF.Angle_q += M_TWOPI_F;

    float sin_Angle_q;
    float cos_Angle_q;
    MC_Cordic_Sin_Cos(FOC_IF.Angle_q, &sin_Angle_q, &cos_Angle_q);

    DQ_Typedef Idq = Park(FOC_IAlphaBeta, sin_Angle_q, cos_Angle_q);

    const float Id_ref = 0.0f;
    const float Iq_ref = FOC_IF.IF_rate * FOC_IF.Speed;

    FOC_Udq.D = PID(&FOC_IF.Id_pid, Id_ref, Idq.D);
    FOC_Udq.Q = PID(&FOC_IF.Iq_pid, Iq_ref, Idq.Q);

    FOC_UAlphaBeta = Arc_Park(FOC_Udq, sin_Angle_q, cos_Angle_q);

}
