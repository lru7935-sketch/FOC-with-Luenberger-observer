#include "rgb.h"
#include "stm32g4xx_hal.h"
#include <math.h>
#include <stdint.h>

static volatile uint8_t RGB_Buf[RGB_BUF_LEN];

static void RGB_Encode_Byte(uint8_t value, uint16_t offset)
{
    for (uint8_t i = 0U; i < 8U; i++)
    {
        if ((value & (0x80U >> i)) != 0U)
        {
            RGB_Buf[offset + i] = 6U;
        }
        else
        {
            RGB_Buf[offset + i] = 3U;
        }
    }
}

static float Angle_Wrap(float angle)
{
    angle = fmodf(angle, 2.0f * RGB_PI);

    if (angle > RGB_PI)
    {
        angle -= 2.0f * RGB_PI;
    }

    if (angle < -RGB_PI)
    {
        angle += 2.0f * RGB_PI;
    }

    return angle;
}

void RGB_Init(void)
{
    for (uint16_t i = 0U; i < RGB_BUF_LEN; i++)
    {
        RGB_Buf[i] = 0U;
    }

    RGB_Set_Color(0U, 0U, 0U);
}

HAL_StatusTypeDef RGB_Set_Color(uint8_t r, uint8_t g, uint8_t b)
{
    RGB_Encode_Byte(g, 0U);
    RGB_Encode_Byte(r, 8U);
    RGB_Encode_Byte(b, 16U);

    return HAL_TIM_PWM_Start_DMA(&RGB_TIM, RGB_CHANNEL,
                                 (const uint32_t *)RGB_Buf, RGB_BUF_LEN);
}

void RGB_Set_Red(uint8_t brightness)
{
    RGB_Set_Color(brightness, 0U, 0U);
}

void RGB_Set_Green(uint8_t brightness)
{
    RGB_Set_Color(0U, brightness, 0U);
}

void RGB_Set_Blue(uint8_t brightness)
{
    RGB_Set_Color(0U, 0U, brightness);
}

void RGB_Show(uint8_t brightness)
{
    static float hue = 0.0f;

    const float phase_r = Angle_Wrap(hue);
    const float phase_g = Angle_Wrap(hue + 0.667f * RGB_PI);
    const float phase_b = Angle_Wrap(hue - 0.667f * RGB_PI);

    const uint8_t r = brightness / 2 + (brightness / 2 - 1) * sinf(phase_r);
    const uint8_t g = brightness / 2 + (brightness / 2 - 1) * sinf(phase_g);
    const uint8_t b = brightness / 2 + (brightness / 2 - 1) * sinf(phase_b);

    RGB_Set_Color(r, g, b);

    hue += RGB_PI / 180.0f;

    HAL_Delay(10);
}

void RGB_Close(void)
{
    RGB_Set_Color(0U, 0U, 0U);
}

void RGB_Blink(RGB_Color_Typedef color, uint8_t brightness, uint32_t interval)
{
    switch (color)
    {
        case RGB_RED:
            RGB_Set_Red(brightness);
            break;

        case RGB_GREEN:
            RGB_Set_Green(brightness);
            break;

        case RGB_BLUE:
            RGB_Set_Blue(brightness);
            break;

        default:
            RGB_Close();
            break;
    }

    HAL_Delay(interval / 2U);
    RGB_Close();
    HAL_Delay(interval / 2U);
}
