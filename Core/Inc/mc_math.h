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
    float BW;
    float K;
    AlphaBeta_Typedef I_hat;
    AlphaBeta_Typedef Z;
    AlphaBeta_Typedef E;
}SMO_Typedef;

typedef struct 
{
    float BW;
    float BW_default;
    AlphaBeta_Typedef I_hat;
    AlphaBeta_Typedef E;
}LBG_Typedef;

typedef struct
{
    float BW;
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

void SMO_Init(SMO_Typedef* smo, float BW);
void SMO(SMO_Typedef* smo, AlphaBeta_Typedef UAlphaBeta, AlphaBeta_Typedef IAlphaBeta);

void LBG_Init(LBG_Typedef *lbg, float BW);
void LBG(LBG_Typedef* lbg, AlphaBeta_Typedef UAlphaBeta, AlphaBeta_Typedef IAlphaBeta);

void PLL_Init(PLL_Typedef *pll, float BW);
void PLL(AlphaBeta_Typedef Data_AlphaBeta, PLL_Typedef *pll, float sin_Angle_q, float cos_Angle_q);

void PID_Init(Pid_Typedef *pid, float kp, float ki, float kd,float dt, float out_max, float out_min);
float PID(Pid_Typedef *pid, float ref, float fbk);

Duty_Typedef SVPWM(AlphaBeta_Typedef UAlphaBeta, float Vbus);

void ABC_Reset(ABC_Typedef *Data_ABC);
void AlphaBeta_Reset(AlphaBeta_Typedef *Data_AlphaBeta);
void DQ_Reset(DQ_Typedef *Data_DQ);
void SMO_Reset(SMO_Typedef *smo);
void LBG_Reset(LBG_Typedef *lbg);
void PLL_Reset(PLL_Typedef *pll);
void PID_Reset(Pid_Typedef *pid);

#endif