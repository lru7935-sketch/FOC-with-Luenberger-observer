/**
  ******************************************************************************
  * @file    drv8334.c
  * @brief   DRV8334 三相智能栅极驱动器（SPI 读写 + 上电时序）
  * @note    1) 帧格式、CRC 见 drv8334.h 头部说明（手册 6.5.1 / 6.5.2）
  *          2) 上电顺序按手册 6.4.2「器件上电序列」和图 6-23：
  *             nSLEEP 拉高 -> 内部 LDO -> GVDD -> VCP -> 自举预充电
  *             -> nFAULT 释放（t_WAKE 结束）-> 才能配置和使用
  *          3) 所有等待都带超时，不允许出现无超时的 while（会卡死主循环）
  ******************************************************************************
  */

/*============================================================================*/
/*                                   头文件                                   */
/*============================================================================*/
#include "drv8334.h"
#include "rgb.h"

/* SDO 校验开关：
   - 地址回显：手册 6.5.2 明确写了 SDO 会回送本次地址 → 可以判错
   - CRC8    ：手册没写 SDO 的 CRC 覆盖范围 → 默认只统计，不判错 */
#define DRV_CHECK_ECHO      1U
#define DRV_CHECK_CRC       1U
#define DRV_CRC_FATAL       0U     /* 你确认 SDO CRC 规则后可改成 1 */
#define DRV_CHECK_RESPONSE  (DRV_CHECK_ECHO || DRV_CHECK_CRC)

volatile uint32_t DRV_Rsp_Err = 0U;   /* 地址回显不符次数 */
volatile uint32_t DRV_Crc_Err = 0U;   /* SDO CRC 不符次数（默认只统计） */

#include <stddef.h>

/*============================================================================*/
/*                                  内部函数                                  */
/*============================================================================*/

/**
  * @brief  CRC-8：初值 0xFF、多项式 0x2F、高位先行
  * @param  buf 数据
  * @param  len 字节数
  * @retval CRC 结果
  * @note   覆盖一帧的前 3 字节（命令 + 数据高 + 数据低）。
  *         手册示例：0x38 / 0x00 / 0x09 -> 0x6E，可用作自检。
  */
static uint8_t DRV_Crc8(const uint8_t *buf, uint32_t len)
{
    uint8_t crc = DRV_CRC_INIT;

    for (uint32_t i = 0U; i < len; i++)
    {
        crc ^= buf[i];

        for (uint8_t bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x80U) != 0U)
            {
                crc = (uint8_t)((uint8_t)(crc << 1U) ^ DRV_CRC_POLY);
            }
            else
            {
                crc = (uint8_t)(crc << 1U);
            }
        }
    }

    return crc;
}

/**
  * @brief  发一帧（32 bit = 2 个 16 bit 半字），同时把 SDO 收回来
  * @param  reg     寄存器地址（7 位）
  * @param  read    true = 读，false = 写
  * @param  tx_data 写入数据（读的时候填 0）
  * @param  rx_data 读出的 16 位数据，可为 NULL
  * @param  fault   SDO 的 F 故障位，可为 NULL
  * @retval HAL 状态
  */
static HAL_StatusTypeDef DRV_Transfer(uint8_t reg, bool read, uint16_t tx_data,
                                      uint16_t *rx_data, bool *fault)
{
    const uint8_t cmd = (uint8_t)(((uint8_t)(reg & 0x7FU) << 1U) |
                                  (read ? DRV_CMD_READ_BIT : DRV_CMD_WRITE_BIT));

    uint8_t  raw[3];
    uint16_t tx[DRV_SPI_FRAME_WORDS];
    uint16_t rx[DRV_SPI_FRAME_WORDS] = {0U, 0U};
    HAL_StatusTypeDef status;

    raw[0] = cmd;
    raw[1] = (uint8_t)(tx_data >> 8U);
    raw[2] = (uint8_t)(tx_data & 0x00FFU);

    /* SDI: | 命令 | 数据高 | 数据低 | CRC | */
    tx[0] = (uint16_t)(((uint16_t)raw[0] << 8U) | raw[1]);
    tx[1] = (uint16_t)(((uint16_t)raw[2] << 8U) | DRV_Crc8(raw, 3U));

    HAL_GPIO_WritePin(DRV_CS_PORT, DRV_CS_PIN, GPIO_PIN_RESET);

    status = HAL_SPI_TransmitReceive(&DRV_SPI, (uint8_t *)tx, (uint8_t *)rx,
                                     DRV_SPI_FRAME_WORDS, DRV_SPI_TIMEOUT_MS);

    HAL_GPIO_WritePin(DRV_CS_PORT, DRV_CS_PIN, GPIO_PIN_SET);

    /* SDO: | F | A6..A0 | D15..D8 | D7..D0 | CRC | */
    if (fault != NULL)
    {
        *fault = ((rx[0] & 0x8000U) != 0U);
    }

    if (rx_data != NULL)
    {
        *rx_data = (uint16_t)(((uint16_t)(rx[0] & 0x00FFU) << 8U) |
                              (uint16_t)((rx[1] >> 8U) & 0x00FFU));
    }

    if (status != HAL_OK)
    {
        return status;
    }

#if DRV_CHECK_RESPONSE
    {
        const uint8_t rsp[3] =
        {
            (uint8_t)(rx[0] >> 8U),          /* F + A6..A0 */
            (uint8_t)(rx[0] & 0x00FFU),      /* D15..D8     */
            (uint8_t)(rx[1] >> 8U)           /* D7..D0      */
        };

#if DRV_CHECK_ECHO
        /* 地址回显：器件把收到的 7 位地址原样回送（手册 6.5.2） */
        if ((uint8_t)(rsp[0] & 0x7FU) != (uint8_t)(reg & 0x7FU))
        {
            DRV_Rsp_Err++;
            return HAL_ERROR;
        }
#endif

#if DRV_CHECK_CRC
        /* SDO 的 CRC 覆盖范围手册没有明写，默认只统计不判错，
           否则一旦假设不成立，DRV_Init() 会一路返回 false（表现为"初始化卡死"）。 */
        if (DRV_Crc8(rsp, 3U) != (uint8_t)(rx[1] & 0x00FFU))
        {
            DRV_Crc_Err++;
#if DRV_CRC_FATAL
            return HAL_ERROR;
#endif
        }
#endif
    }
#endif

    return status;
}

/**
  * @brief  等器件完成上电序列（nFAULT 释放为高）
  * @param  timeout_ms 限时
  * @retval true = 就绪
  * @note   nFAULT 是开漏输出，板上必须有上拉；没有上拉会一直读低
  */
static bool DRV_WaitReady(uint32_t timeout_ms)
{
    const uint32_t tick_start = HAL_GetTick();

    while (HAL_GPIO_ReadPin(DRV_FAULT_PORT, DRV_FAULT_PIN) == GPIO_PIN_RESET)
    {
        if ((HAL_GetTick() - tick_start) > timeout_ms)
        {
            return false;
        }

        HAL_Delay(1U);
    }

    return true;
}

/*============================================================================*/
/*                                  对外 API                                  */
/*============================================================================*/

bool DRV_Init(void)
{
    /* 0) 先摆到安全态：CS 高、nSLEEP 低、DRVOFF 高（栅极输出关断）。
          CubeMX 生成的 MX_GPIO_Init 已经是这个电平，这里再显式写一遍。 */
    HAL_GPIO_WritePin(DRV_CS_PORT, DRV_CS_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DRV_SLEEP_PORT, DRV_SLEEP_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DRV_DRVOFF_PORT, DRV_DRVOFF_PIN, DRV_DRVOFF_DISABLE_LEVEL);

    HAL_Delay(DRV_T_SLEEP_MS);

    /* 1) 唤醒。nSLEEP 拉高后芯片依次建内部 LDO -> GVDD -> VCP -> 自举预充电，
          这一段总时长就是 t_WAKE；结束时 nFAULT 由低变高（见手册图 6-23）。
          所以这里等 nFAULT 释放，等价于等 t_WAKE 走完，不用写死延时。 */
    HAL_GPIO_WritePin(DRV_SLEEP_PORT, DRV_SLEEP_PIN, GPIO_PIN_SET);

    /* 1.5) 先给内部 LDO/GVDD/VCP 一点建立时间；SPI 在 t_WAKE 之后才可靠 */
    HAL_Delay(DRV_T_WAKE_MS);

    /* 1.6) 上电会锁存 VCP_UV 等故障、nFAULT 一直为低，必须 CLR_FLT 清掉
            （IC_CTRL2 bit0，自清零）。手册 7.2.2：CLR_FLT 和 ENABLE_DRV 不能同帧。
            多发几次，兼容"SPI 还没就绪时那次写被忽略"的情况。 */
    {
        uint8_t ready = 0U;

        for (uint8_t retry = 0U; (retry < 3U) && (ready == 0U); retry++)
        {
            (void)DRV_WriteReg(DRV_REG_IC_CTRL2, (uint16_t)(DRV_CFG_IC_CTRL2 | 0x0001U));
            HAL_Delay(2U);
            ready = DRV_WaitReady(DRV_T_WAKE_TIMEOUT_MS) ? 1U : 0U;
        }

        if (ready == 0U)
        {
            /* 母线没建立 / 芯片没接上 / 真的报故障 */
            return false;
        }
    }

    /* 2) 自举电容预充电还要一点时间，之后才能切高侧栅极。
          预充电状态也可以读寄存器的 BST_UVx 位确认（配置环节再补）。 */
    HAL_Delay(DRV_T_BST_PRECHARGE_MS);

    /* 2.5) 必须先释放 DRVOFF（拉低），否则 IC_CTRL2 的 ENABLE_DRV 会被硬件
            自动清零（手册 7.2.2：DRVOFF 为高时 ENABLE_DRV 保持 0），
            后面写 ENABLE_DRV=1 会读回失败。 */
    DRV_SetOutputEnable(true);

    /* 3) 寄存器配置 */
    if (!DRV_Config_Default())
    {
        return false;
    }

    return true;
}

HAL_StatusTypeDef DRV_WriteReg(uint8_t reg, uint16_t data)
{
    return DRV_Transfer(reg, false, data, NULL, NULL);
}

HAL_StatusTypeDef DRV_ReadReg(uint8_t reg, uint16_t *data)
{
    if (data == NULL)
    {
        return HAL_ERROR;
    }

    return DRV_Transfer(reg, true, 0x0000U, data, NULL);
}

bool DRV_IsFaultFromSpi(void)
{
    bool fault = false;

    /* F 位在每一帧的 SDO 最高位，读哪个寄存器都会带回来 */
    (void)DRV_Transfer(DRV_REG_IC_STAT1, true, 0x0000U, NULL, &fault);

    return fault;
}

bool DRV_IsFaultPin(void)
{
    return (HAL_GPIO_ReadPin(DRV_FAULT_PORT, DRV_FAULT_PIN) == GPIO_PIN_RESET);
}

void DRV_SetOutputEnable(bool enable)
{
    HAL_GPIO_WritePin(DRV_DRVOFF_PORT, DRV_DRVOFF_PIN,
                      enable ? DRV_DRVOFF_ENABLE_LEVEL : DRV_DRVOFF_DISABLE_LEVEL);
}

void DRV_SetSleep(bool sleep)
{
    HAL_GPIO_WritePin(DRV_SLEEP_PORT, DRV_SLEEP_PIN,
                      sleep ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

bool DRV_ClearFault(void)
{
    /* CLR_FLT = IC_CTRL2 bit0，自清零；这一帧里 ENABLE_DRV 必须保持 0
       （手册 7.2.2：同帧时 CLR_FLT 优先，ENABLE_DRV 不会被置上）。 */
    const HAL_StatusTypeDef st = DRV_WriteReg(DRV_REG_IC_CTRL2,
                                              (uint16_t)(DRV_CFG_IC_CTRL2 | 0x0001U));
    HAL_Delay(1U);

    return ((st == HAL_OK) && (!DRV_IsFaultPin()));
}

bool DRV_Config_Default(void)
{
    uint16_t reg = 0U;

    /* 1) 使能 CSA、关掉 GVDD 软启动限制（TI 建议原型阶段置 1） */
    if (DRV_WriteReg(DRV_REG_IC_CTRL2, DRV_CFG_IC_CTRL2) != HAL_OK)
    {
        return false;
    }

    /* 2) 栅极驱动时序：动态峰值电流控制、死区 200ns、
          死区按栅极输出监测、6xPWM 下开启保护但不向 nFAULT 报告 */
    if (DRV_WriteReg(DRV_REG_GD_CTRL1, DRV_CFG_GD_CTRL1) != HAL_OK)
    {
        return false;
    }

    /* 3) IDRVP 由 GD_CTRL6 直接给值，不走 IDRVN 比例 */
    if (DRV_WriteReg(DRV_REG_GD_CTRL4, DRV_CFG_GD_CTRL4) != HAL_OK)
    {
        return false;
    }

    /* 4) 栅极驱动电流：IDRVP = 100111b，IDRVN = 100100b（高/低侧同值） */
    if (DRV_WriteReg(DRV_REG_GD_CTRL6, DRV_CFG_GD_CTRL6) != HAL_OK)
    {
        return false;
    }

    if (DRV_WriteReg(DRV_REG_GD_CTRL7, DRV_CFG_GD_CTRL7) != HAL_OK)
    {
        return false;
    }

    /* 5) 三路 CSA 增益都设 5 V/V（CSA_CTRL = 0x0000） */
    if (DRV_WriteReg(DRV_REG_CSA_CTRL, DRV_CFG_CSA_CTRL) != HAL_OK)
    {
        return false;
    }

    /* 6) 采样电阻过流：故障模式（关断驱动 + nFAULT）、300 mV（100 mΩ → 3 A）、10 µs */
    if (DRV_WriteReg(DRV_REG_MON_CTRL3, DRV_CFG_MON_CTRL3) != HAL_OK)
    {
        return false;
    }

    /* CSA 使能后，手册要求至少等 100 µs 才能采信输出 */
    HAL_Delay(1U);

    /* 7) 回读校验（写进去的是不是真的生效） */
    if ((DRV_ReadReg(DRV_REG_GD_CTRL1, &reg) != HAL_OK) ||
        (reg != DRV_CFG_GD_CTRL1))
    {
        return false;
    }

    if ((DRV_ReadReg(DRV_REG_GD_CTRL6, &reg) != HAL_OK) ||
        (reg != DRV_CFG_GD_CTRL6))
    {
        return false;
    }

    if ((DRV_ReadReg(DRV_REG_CSA_CTRL, &reg) != HAL_OK) ||
        (reg != DRV_CFG_CSA_CTRL))
    {
        return false;
    }

    /* 8) 最后一步：放行栅极输出 */
    if (DRV_WriteReg(DRV_REG_IC_CTRL2, DRV_CFG_IC_CTRL2_EN) != HAL_OK)
    {
        return false;
    }

    /* 9) 确认 ENABLE_DRV 真的置上了（IC_STAT1 的 DRV_STAT 位） */
    if ((DRV_ReadReg(DRV_REG_IC_STAT1, &reg) != HAL_OK) ||
        ((reg & 0x0001U) == 0U))
    {
        return false;
    }

    return true;
}

void    HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){

    if(GPIO_Pin == GPIO_PIN_10){

        RGB_Set_Red(20);
        
    }

}
