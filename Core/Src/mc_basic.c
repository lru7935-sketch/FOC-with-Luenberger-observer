#include "mc_basic.h"
#include "adc.h"
#include "hrtim.h"
#include "mc_ctrl.h"
#include "mc_math.h"
#include "opamp.h"
#include "cordic.h"
#include "stm32g4xx_hal.h"

#define ADC_BUF_LEN 1      /* 一个控制周期 = 1 个 PWM 周期 → 采一次（PWM 42.5 kHz，控制环 42.5 kHz） */

extern Controller_Typedef FOC_Controller;
extern Sampe_Typedef FOC_Sample;

static volatile uint16_t ADC_BUF_A[ADC_BUF_LEN];
static volatile uint16_t ADC_BUF_B[ADC_BUF_LEN];
static volatile uint16_t ADC_BUF_C[ADC_BUF_LEN];
static volatile uint16_t ADC_BUF_Vbus[ADC_BUF_LEN];

#define ADC_HANDLE_A  (&hadc3)
#define ADC_HANDLE_B  (&hadc1)
#define ADC_HANDLE_C  (&hadc2)

#define OPAMP_HANDLE_Vbus  (&hopamp5)
#define ADC_HANDLE_Vbus  (&hadc5)

#define PWM_HANDLE  (&hhrtim1)

#define PWM_TIMER_MASTER HRTIM_TIMERID_MASTER
#define PWM_CMP_TIMER_MASTER HRTIM_TIMERINDEX_MASTER

#define PWM_TIMER_A HRTIM_TIMERID_TIMER_A
#define PWM_TIMER_B HRTIM_TIMERID_TIMER_E
#define PWM_TIMER_C HRTIM_TIMERID_TIMER_F

#define PWM_CHANNEL_HA  HRTIM_OUTPUT_TA2
#define PWM_CHANNEL_LA  HRTIM_OUTPUT_TA1
#define PWM_CHANNEL_HB  HRTIM_OUTPUT_TE2
#define PWM_CHANNEL_LB  HRTIM_OUTPUT_TE1
#define PWM_CHANNEL_HC  HRTIM_OUTPUT_TF2
#define PWM_CHANNEL_LC  HRTIM_OUTPUT_TF1

#define PWM_Count_Start_A HAL_HRTIM_WaveformCountStart(PWM_HANDLE, PWM_TIMER_A)
#define PWM_Output_Start_A HAL_HRTIM_WaveformOutputStart(PWM_HANDLE, PWM_CHANNEL_HA | PWM_CHANNEL_LA)
#define PWM_Count_Stop_A HAL_HRTIM_WaveformCountStop(PWM_HANDLE, PWM_TIMER_A)
#define PWM_Output_Stop_A HAL_HRTIM_WaveformOutputStop(PWM_HANDLE, PWM_CHANNEL_HA | PWM_CHANNEL_LA)

#define PWM_Count_Start_B HAL_HRTIM_WaveformCountStart(PWM_HANDLE, PWM_TIMER_B)
#define PWM_Output_Start_B HAL_HRTIM_WaveformOutputStart(PWM_HANDLE, PWM_CHANNEL_HB | PWM_CHANNEL_LB)
#define PWM_Count_Stop_B HAL_HRTIM_WaveformCountStop(PWM_HANDLE, PWM_TIMER_B)
#define PWM_Output_Stop_B HAL_HRTIM_WaveformOutputStop(PWM_HANDLE, PWM_CHANNEL_HB | PWM_CHANNEL_LB)

#define PWM_Count_Start_C HAL_HRTIM_WaveformCountStart(PWM_HANDLE, PWM_TIMER_C)
#define PWM_Output_Start_C HAL_HRTIM_WaveformOutputStart(PWM_HANDLE, PWM_CHANNEL_HC | PWM_CHANNEL_LC)
#define PWM_Count_Stop_C HAL_HRTIM_WaveformCountStop(PWM_HANDLE, PWM_TIMER_C)
#define PWM_Output_Stop_C HAL_HRTIM_WaveformOutputStop(PWM_HANDLE, PWM_CHANNEL_HC | PWM_CHANNEL_LC)

#define PWM_TIMER_ALL (PWM_TIMER_MASTER | PWM_TIMER_A | PWM_TIMER_B | PWM_TIMER_C)
#define PWM_CHANNEL_ALL (PWM_CHANNEL_HA | PWM_CHANNEL_LA | PWM_CHANNEL_HB | PWM_CHANNEL_LB | PWM_CHANNEL_HC | PWM_CHANNEL_LC)

#define PWM_Count_Start_ALL HAL_HRTIM_WaveformCountStart_IT(PWM_HANDLE, PWM_TIMER_ALL)
#define PWM_Output_Start_ALL HAL_HRTIM_WaveformOutputStart(PWM_HANDLE, PWM_CHANNEL_ALL)

#define PWM_Count_Stop_ALL HAL_HRTIM_WaveformCountStop_IT(PWM_HANDLE, PWM_TIMER_ALL)
#define PWM_Output_Stop_ALL HAL_HRTIM_WaveformOutputStop(PWM_HANDLE, PWM_CHANNEL_ALL)

#define ADC_Calibration_A HAL_ADCEx_Calibration_Start(ADC_HANDLE_A, ADC_SINGLE_ENDED)
#define ADC_Calibration_B HAL_ADCEx_Calibration_Start(ADC_HANDLE_B, ADC_SINGLE_ENDED)
#define ADC_Calibration_C HAL_ADCEx_Calibration_Start(ADC_HANDLE_C, ADC_SINGLE_ENDED)

#define ADC_Start_A HAL_ADC_Start_DMA(ADC_HANDLE_A, (uint32_t *)ADC_BUF_A, ADC_BUF_LEN)
#define ADC_Start_B HAL_ADC_Start_DMA(ADC_HANDLE_B, (uint32_t *)ADC_BUF_B, ADC_BUF_LEN)
#define ADC_Start_C HAL_ADC_Start_DMA(ADC_HANDLE_C, (uint32_t *)ADC_BUF_C, ADC_BUF_LEN)

#define OPAMP_Start_Vbus HAL_OPAMP_Start(OPAMP_HANDLE_Vbus)
#define ADC_Start_Vbus HAL_ADC_Start_DMA(ADC_HANDLE_Vbus, (uint32_t *)ADC_BUF_Vbus, ADC_BUF_LEN)

static void Set_CMP_A(float cmp)
{

    const uint32_t max = FOC_Controller.PWM_cmp_max;
    const uint32_t min = FOC_Controller.PWM_cmp_min;

    cmp *= max;

    if (cmp > max)
    {
        cmp = max;
    }
    if (cmp < min)
    {
        cmp = min;
    }

    __HAL_HRTIM_SETCOMPARE(PWM_HANDLE, PWM_CMP_TIMER_MASTER, HRTIM_COMPAREUNIT_1, (uint16_t) cmp);

}

static void Set_CMP_B(float cmp)
{

    const uint32_t max = FOC_Controller.PWM_cmp_max;
    const uint32_t min = FOC_Controller.PWM_cmp_min;

    cmp *= max;

    if (cmp > max)
    {
        cmp = max;
    }
    if (cmp < min)
    {
        cmp = min;
    }

    __HAL_HRTIM_SETCOMPARE(PWM_HANDLE, PWM_CMP_TIMER_MASTER, HRTIM_COMPAREUNIT_2, (uint16_t) cmp);

}

static void Set_CMP_C(float cmp)
{

    const uint32_t max = FOC_Controller.PWM_cmp_max;
    const uint32_t min = FOC_Controller.PWM_cmp_min;

    cmp *= max;

    if (cmp > max)
    {
        cmp = max;
    }
    if (cmp < min)
    {
        cmp = min;
    }

    __HAL_HRTIM_SETCOMPARE(PWM_HANDLE, PWM_CMP_TIMER_MASTER, HRTIM_COMPAREUNIT_3, (uint16_t) cmp);

}

static uint16_t ADC_Get_Ia(void)
{
    uint16_t sum = 0U;

    for (uint8_t i = 0U; i < ADC_BUF_LEN; i++)
    {
        sum += ADC_BUF_A[i];
    }

    return sum / ADC_BUF_LEN;
}

static uint16_t ADC_Get_Ib(void)
{
    uint16_t sum = 0U;

    for (uint8_t i = 0U; i < ADC_BUF_LEN; i++)
    {
        sum += ADC_BUF_B[i];
    }

    return sum / ADC_BUF_LEN;
}

static uint16_t ADC_Get_Ic(void)
{
    uint16_t sum = 0U;

    for (uint8_t i = 0U; i < ADC_BUF_LEN; i++)
    {
        sum += ADC_BUF_C[i];
    }

    return sum / ADC_BUF_LEN;
}

static uint16_t ADC_Get_Vbus(void)
{
    uint16_t sum = 0U;

    for (uint8_t i = 0U; i < ADC_BUF_LEN; i++)
    {
        sum += ADC_BUF_Vbus[i];
    }

    return sum / ADC_BUF_LEN;
}

static void OPAMP_Start(void){

    OPAMP_Start_Vbus;

}

static void ADC_Calibration(void){

    ADC_Calibration_A;
    ADC_Calibration_B;
    ADC_Calibration_C;

}

static void ADC_Start(void){

    ADC_Start_A;
    ADC_Start_B;
    ADC_Start_C;
    ADC_Start_Vbus;

}

static void PWM_Count_Start(void)
{

    PWM_Count_Start_ALL;

}

static void PWM_Output_Start(void)
{

    PWM_Output_Start_ALL;

}

static void PWM_Count_Stop(void)
{

    PWM_Count_Stop_ALL;

}

static void PWM_Output_Stop(void)
{

    PWM_Output_Stop_ALL;

}

void MC_PWM_Start_A(void)
{

    PWM_Output_Start_A;

}

void MC_PWM_Start_B(void)
{

    PWM_Output_Start_B;

}

void MC_PWM_Start_C(void)
{

    PWM_Output_Start_C;

}

void MC_PWM_Stop_A(void)
{

    PWM_Output_Stop_A;

}

void MC_PWM_Stop_B(void)
{

    PWM_Output_Stop_B;

}

void MC_PWM_Stop_C(void)
{

    PWM_Output_Stop_C;

}

void MC_PWM_Start(void)
{

    PWM_Output_Start();

}

void MC_PWM_Stop(void)
{
    
    PWM_Output_Stop();

}

float MC_Get_Vbus(void)
{
    const uint16_t adc_vbus = ADC_Get_Vbus();

    const float gain = FOC_Sample.V_ref * FOC_Sample.Vbus_div / FOC_Sample.ADC_full;

    return adc_vbus * gain;
}

void MC_Get_Current(float* Ia, float* Ib, float* Ic)
{
    const int16_t adc_a = (int16_t)ADC_Get_Ia();
    const int16_t adc_b = (int16_t)ADC_Get_Ib();
    const int16_t adc_c = (int16_t)ADC_Get_Ic();

    const float gain = FOC_Sample.V_ref / (FOC_Sample.ADC_full * FOC_Sample.R_sense * FOC_Sample.Amp_gain);

    *Ia = -((2.0f * adc_a - adc_b - adc_c) / 3.0f) * gain;
    *Ib = -((2.0f * adc_b - adc_c - adc_a) / 3.0f) * gain;
    *Ic = -((2.0f * adc_c - adc_a - adc_b) / 3.0f) * gain;
}

void MC_Set_Sample_Point(float cmp)
{

    const uint32_t max = FOC_Controller.PWM_cmp_max;
    const uint32_t min = FOC_Controller.PWM_cmp_min;

    cmp *= max;

    if (cmp > max)
    {
        cmp = max;
    }
    if (cmp < min)
    {
        cmp = min;
    }

    __HAL_HRTIM_SETCOMPARE(PWM_HANDLE, PWM_CMP_TIMER_MASTER, HRTIM_COMPAREUNIT_4, cmp);

}

void MC_Set_CMP(Duty_Typedef duty)
{

    Set_CMP_A(duty.A);
    Set_CMP_B(duty.B);
    Set_CMP_C(duty.C);

}

void MC_Basic_Init(void){

    OPAMP_Start();
    ADC_Calibration();

    ADC_Start();

    PWM_Count_Start();      /* 计数器先跑：ADC5(HRTIM 触发) 与 FOC 中断都依赖它 */
    HAL_Delay(10);          /* 等几个 PWM 周期，让母线采样有效 */

}

void MC_Cordic_Sin_Cos(float cordic_angle, float* cordic_sin, float* cordic_cos)
{

    float a = cordic_angle;
    if (a > 3.14159265f)  a -= 6.28318531f;
    if (a < -3.14159265f) a += 6.28318531f;

    int32_t in  = (int32_t)(a * (2147483648.0f / 3.14159265f));
    int32_t out[2] = {0, 0};

    HAL_CORDIC_CalculateZO(&hcordic, &in, out, 1, 1);

    *cordic_cos = (float)out[0] * (1.0f / 2147483648.0f);
    *cordic_sin = (float)out[1] * (1.0f / 2147483648.0f);

}

void MC_Delay(uint32_t t)
{

    HAL_Delay(t);

}

void HAL_HRTIM_RepetitionEventCallback(HRTIM_HandleTypeDef *hhrtim, uint32_t timer_idx)
{
    if (timer_idx == HRTIM_TIMERINDEX_MASTER)
    {
        MC_Main_Callback();
    }
}
