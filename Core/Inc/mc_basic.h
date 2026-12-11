#ifndef MC_BASIC_H
#define MC_BASIC_H

#include <stdint.h>
#include "mc_math.h"

void MC_Basic_Init(void);

void MC_PWM_Start(void);
void MC_PWM_Start_A(void);
void MC_PWM_Start_B(void);
void MC_PWM_Start_C(void);

void MC_PWM_Stop(void);
void MC_PWM_Stop_A(void);
void MC_PWM_Stop_B(void);
void MC_PWM_Stop_C(void);

void MC_Set_CMP(Duty_Typedef duty);
void MC_Set_Sample_Point(float cmp);

float MC_Get_Vbus(void);
void MC_Get_Current(float* Ia, float* Ib, float* Ic);

void MC_Delay(uint32_t t);

void MC_Cordic_Sin_Cos(float cordic_angle, float* cordic_sin, float* cordic_cos);

#endif