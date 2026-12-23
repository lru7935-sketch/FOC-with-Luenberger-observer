#ifndef MC_CTRL_H
#define MC_CTRL_H

#include "mc_math.h"
#include <stdint.h>
#include <stdbool.h>

typedef struct {

    bool Init_cplt;

    bool User_enable;// 由用户指令唯一确定
    bool Was_Enabled;// 跟随User_enable，用于提取下降沿

    bool Find_zero_cplt;
    bool Open_loop_cplt;

}StateMachine_Typedef;

typedef struct {

    float VF_rate;  //    voltage/rps

    float Acceleration;    //   rps/s

    float Speed;    //  rps

    float Angle_q;

}VF_Typedef;

typedef struct {

    float IF_rate;  //    A/rps

    float Acceleration;    //   rps/s

    float Speed;    //  rps

    float Angle_q;

    Pid_Typedef Id_pid;
    Pid_Typedef Iq_pid;

}IF_Typedef;

typedef struct {

    float Speed_threshood;

    float Id_ref;
    float Iq_ref;

    float Speed_ref;
    float Acceleration;
    float Speed_ramp_ref;

    float Speed;

    float Angle_q;
    float Sin_Angle_q;
    float Cos_Angle_q;

}CL_Typedef;

typedef struct {

    float R;

    float Ld;
    float Lq;

    float Lambda;

    uint8_t Pole_Pairs;

}Motor_Typedef;

typedef struct {

    float In_fre;
    float In_dt;

    uint8_t In_ex_div;
    uint8_t Div_cnt;

    float Ex_fre;
    float Ex_dt;

    float PWM_fre;
    float PWM_period;
    uint32_t PWM_cmp_max;
    uint32_t PWM_cmp_min;
    float Dead_time;

    float Avaiable_ratio;

    float MOS_Rdson;

}Controller_Typedef;

typedef struct {

    float V_ref;

    uint8_t Resolution;
    uint32_t ADC_full;

    float Acquisition_cycle;

    float R_sense;
    float Amp_gain;

    float Vbus_div;

    float ADC_fre;
    float Blank_time;

}Sampe_Typedef;

void MC_Init(void);
void MC_Main_Callback(void);
void MC_FindZero_Task(void);
void MC_Set_Speed(float speed);

#endif