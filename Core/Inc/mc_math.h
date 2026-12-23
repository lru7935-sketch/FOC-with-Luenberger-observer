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

AlphaBeta_Typedef Clark(ABC_Typedef Data_ABC);
DQ_Typedef Park(AlphaBeta_Typedef Data_AlphaBeta, float sin_Angle_q, float cos_Angle_q);
AlphaBeta_Typedef Arc_Park(DQ_Typedef Data_DQ, float sin_Angle_q, float cos_Angle_q);

void SlidingMode_Observer(SlidingMode_Observer_Typedef* smo, AlphaBeta_Typedef U, AlphaBeta_Typedef I);
void Luenberger_Observer(Luenberger_Observer_Typedef* lbg, AlphaBeta_Typedef U, AlphaBeta_Typedef I);

void PLL(AlphaBeta_Typedef Data_AlphaBeta, PLL_Typedef *pll, float sin_Angle_q, float cos_Angle_q);

void PID_Init(Pid_Typedef *pid, float kp, float ki, float kd,float dt, float out_max, float out_min);
float PID(Pid_Typedef *pid, float ref, float fbk);

Duty_Typedef SVPWM(AlphaBeta_Typedef UAlphaBeta, float Vbus);
Duty_Typedef SVPWM_Cps(AlphaBeta_Typedef UAlphaBeta, float Vbus, ABC_Typedef Iabc);

void ABC_Reset(ABC_Typedef *Data_ABC);
void AlphaBeta_Reset(AlphaBeta_Typedef *Data_AlphaBeta);
void DQ_Reset(DQ_Typedef *Data_DQ);
void SlidingMode_Observer_Reset(SlidingMode_Observer_Typedef *smo);
void Luenberger_Observer_Reset(Luenberger_Observer_Typedef *lbg);
void PLL_Reset(PLL_Typedef *pll);
void PID_Reset(Pid_Typedef *pid);

#endif