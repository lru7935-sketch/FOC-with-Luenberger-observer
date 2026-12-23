/**
  ******************************************************************************
  * @file    drv8334.h
  * @brief   DRV8334 三相智能栅极驱动器（SPI 读写 + 上电时序）
  *
  * @note    SPI 帧格式（默认 32 bit，含 CRC；见数据手册 6.5.1 / 6.5.2）：
  *
  *            SDI: | A6..A0 | W0 | D15..D0 | CRC8 |
  *            SDO: | F | A6..A0 | D15..D0 | CRC8 |
  *
  *          - A6..A0：7 位寄存器地址；W0 = 0 写，W0 = 1 读
  *          - F：故障标志，等同 IC_STAT1 的故障位
  *          - CRC8：初值 0xFF，多项式 0x2F，高位先行，覆盖前 3 字节
  *            （手册示例 0x38 0x00 0x09 -> CRC 0x6E，本驱动已按此校验）
  *          - SCLK 空闲低电平，下降沿采样、上升沿移位
  *            → STM32 SPI 用 CPOL = Low、CPHA = 2Edge
  *
  * @note    时序：nSCS 低电平期间 SCLK 才能翻转；两次传输之间 nSCS 必须拉高
  *          至少 450 ns（目前 10.625 MHz 下用 GPIO 拉 CS，天然远大于该值）。
  *
  * @note    SPI 实际速率 10.625 MHz，手册 t_SCLK 最小 100 ns（≈10 MHz），
  *          略微超限，按需求暂不处理。
  ******************************************************************************
  */

#ifndef __DRV8334_H_
#define __DRV8334_H_

/*============================================================================*/
/*                                   头文件                                   */
/*============================================================================*/
#include <stdbool.h>
#include <stdint.h>

#include "main.h"
#include "spi.h"

/*============================================================================*/
/*                                  引脚 / 外设                              */
/*============================================================================*/
#define DRV_SPI             hspi2           /* 配置与诊断所用 SPI 句柄 */
#define DRV_CS_PORT         SPI2_nSCS_GPIO_Port
#define DRV_CS_PIN          SPI2_nSCS_Pin
#define DRV_SLEEP_PORT      nSLEEP_GPIO_Port
#define DRV_SLEEP_PIN       nSLEEP_Pin
#define DRV_FAULT_PORT      nFAULT_GPIO_Port
#define DRV_FAULT_PIN       nFAULT_Pin
#define DRV_DRVOFF_PORT     DRVOFF_GPIO_Port
#define DRV_DRVOFF_PIN      DRVOFF_Pin

/* DRVOFF 高电平 = 关断输出（栅极驱动 Hi-Z），低电平 = 允许输出 */
#define DRV_DRVOFF_DISABLE_LEVEL    GPIO_PIN_SET
#define DRV_DRVOFF_ENABLE_LEVEL     GPIO_PIN_RESET

/*============================================================================*/
/*                                  SPI 帧参数                                */
/*============================================================================*/
#define DRV_SPI_FRAME_WORDS 2U              /* 32 bit 帧 = 2 个 16 bit 半字 */
#define DRV_SPI_TIMEOUT_MS  2U              /* 单帧超时 */
#define DRV_CRC_INIT        0xFFU           /* CRC 初值 */
#define DRV_CRC_POLY        0x2FU           /* CRC 多项式 */
#define DRV_CMD_READ_BIT    0x01U           /* W0：1 = 读 */
#define DRV_CMD_WRITE_BIT   0x00U           /* W0：0 = 写 */

/*============================================================================*/
/*                                  时间参数                                  */
/*============================================================================*/
/* 以下两个是保守值，正式上板后按数据手册 5.5 节的 t_SLEEP / t_WAKE 核实 */
#define DRV_T_SLEEP_MS          1U          /* 拉低 nSLEEP 后确认进入睡眠 */
#define DRV_T_WAKE_MS           5U          /* nSLEEP 拉高后等内部电源建立，再发 SPI */
#define DRV_T_WAKE_TIMEOUT_MS   50U         /* 等 nFAULT 释放的限时（覆盖 t_WAKE） */
#define DRV_T_BST_PRECHARGE_MS  2U          /* 自举电容预充电，之后再切高侧 */

/*============================================================================*/
/*                                  寄存器                                   */
/*============================================================================*/
/* 地址见数据手册第 7 章（P45 起），字段定义见各寄存器小节 */
#define DRV_REG_IC_STAT1    0x00U   /* 状态 1：SPI_OK/FAULT/.../DRV_STAT */
#define DRV_REG_IC_CTRL2    0x1BU   /* ENABLE_DRV / CSA_EN / DIS_GVDD_SS ... */
#define DRV_REG_IC_CTRL3    0x1CU   /* SPI_CRC_EN / DRVOFF 下拉选择 ... */
#define DRV_REG_GD_CTRL1    0x1EU   /* PWM_MODE / SGD_MODE / DEADT ... */
#define DRV_REG_GD_CTRL4    0x23U   /* IDRVP_CFG / IHOLD_SEL / SPI 驱动位 */
#define DRV_REG_GD_CTRL6    0x25U   /* IDRVP_H / IDRVP_L */
#define DRV_REG_GD_CTRL7    0x26U   /* IDRV_RATIO / IDRVN_H / IDRVN_L */
#define DRV_REG_CSA_CTRL    0x29U   /* AREF_DIV / CSA_GAIN_A/B/C */
#define DRV_REG_MON_CTRL3   0x2DU   /* VGS_LVL / SNS_OCP_MODE/LVL/DEG */

/*--------------------------------------------------------------------------*/
/* 本次初始化写入的值（其余位保持复位值）                                    */
/*--------------------------------------------------------------------------*/
/* IC_CTRL2: CSA_EN=1 (bit11)、DIS_GVDD_SS=1 (bit9)、LOCK 保持 011b          */
#define DRV_CFG_IC_CTRL2        0x0A06U
/* 同上 + ENABLE_DRV=1 (bit15)，最后一步写                                   */
#define DRV_CFG_IC_CTRL2_EN     0x8A06U

/* GD_CTRL1: PWM_MODE=000b(6x)、SGD_MODE=01b (bit10:9)、SGD_TMP_EN=1 (bit8)、*/
/*           DEADT=001b (bit5:3，200ns)、                                   */
/*           DEADT_MODE=0 (bit2，按 INHx/INLx 边沿插死区，比 HRTIM 死区小)、*/
/*           DEADT_MODE_6X=01b (bit1:0，保护使能但不报故障)                 */
#define DRV_CFG_GD_CTRL1        0x0304U   /* DEADT=70ns, 监测栅极, 死区违例=故障+报nFAULT */

/* GD_CTRL4: IDRVP_CFG=1 (bit9)，IDRVP 由 GD_CTRL6 决定，IDRV_RATIO 无效    */
#define DRV_CFG_GD_CTRL4        0x0200U

/* GD_CTRL6: IDRVP_H=100111b、IDRVP_L=100111b                               */
#define DRV_CFG_GD_CTRL6        0x2C2CU

/* GD_CTRL7: IDRVN_H=100100b、IDRVN_L=100100b（RATIO 保持 00b）             */
#define DRV_CFG_GD_CTRL7        0x2C2CU

/* CSA_CTRL: CSA_GAIN_A/B/C 都是 0000b（5 V/V），AREF_DIV 保持 1/2           */
/*           100 mΩ 分流 × 5 V/V = 0.5 V/A，偏置 1.65 V，满量程约 3.3 A       */
#define DRV_CFG_CSA_CTRL        0x0000U

/* MON_CTRL3: SNS_OCP_MODE=01b（故障模式：关断驱动 + 拉低 nFAULT）、           */
/*            SNS_OCP_LVL=110b（300 mV）、SNS_OCP_DEG=11b（10 µs）             */
#define DRV_CFG_MON_CTRL3       0x0073U   /* SNS_OCP: 故障模式 + 300mV(3.0A @100mΩ) + 10us 消隐 */

/*============================================================================*/
/*                                  对外 API                                  */
/*============================================================================*/

/**
  * @brief  上电时序 + 初始化
  * @retval true  芯片进入工作模式且配置完成
  * @retval false 上电超时（母线没建立 / 器件报故障 / 没接上）
  * @note   顺序：安全态 -> nSLEEP 拉高 -> 等 nFAULT 释放（即 t_WAKE 走完）
  *         -> 等自举预充电 -> 写寄存器配置
  */
bool DRV_Init(void);

/**
  * @brief  写一个寄存器
  * @param  reg  寄存器地址（7 位）
  * @param  data 16 位数据
  * @retval HAL 状态
  */
HAL_StatusTypeDef DRV_WriteReg(uint8_t reg, uint16_t data);

/**
  * @brief  读一个寄存器
  * @param  reg  寄存器地址（7 位）
  * @param  data 读出数据
  * @retval HAL 状态
  */
HAL_StatusTypeDef DRV_ReadReg(uint8_t reg, uint16_t *data);

/**
  * @brief  读回 SDO 上的故障标志位 F
  * @retval true = 有故障
  */
bool DRV_IsFaultFromSpi(void);

/**
  * @brief  直接看 nFAULT 引脚电平
  * @retval true = 有故障（nFAULT 低）
  */
bool DRV_IsFaultPin(void);

/**
  * @brief  单独控制 DRVOFF，用于上电后决定是否放行栅极输出
  */
void DRV_SetOutputEnable(bool enable);

/**
  * @brief  单独控制 nSLEEP
  */
void DRV_SetSleep(bool sleep);

/**
  * @brief  清除已锁存的故障
  * @note   具体写哪个寄存器、写什么，等寄存器配置环节再补（第 7 章）
  */
bool DRV_ClearFault(void);

/**
  * @brief  寄存器初始化配置（上电时序的最后一步）
  * @retval true  全部写入并回读校验通过，ENABLE_DRV 已置 1
  * @retval false 某次写入/校验失败
  * @note   写入顺序：IC_CTRL2(CSA/GVDD) -> GD_CTRL1(死区/时序) -> GD_CTRL4(IDRV 模式)
  *         -> GD_CTRL6/7(IDRVP/IDRVN) -> CSA_CTRL(增益) -> MON_CTRL3(SNS_OCP)
  *         -> 回读校验 -> 最后 ENABLE_DRV 置 1
  */
bool DRV_Config_Default(void);

#endif /* __DRV8334_H_ */
