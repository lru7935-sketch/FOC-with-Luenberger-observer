/**
  ******************************************************************************
  * @file    usb.c
  * @brief   printf 重定向到 USB CDC（发送 FIFO + 手动 flush）
  * @note    __io_putchar() 只往环形 FIFO 里塞，不阻塞；
  *          USB_Printf_Flush() 负责往 CDC 端点搬，忙就下次再搬。
  *          注意：工程里目前没有调用 USB_Printf_Flush()，printf 内容会一直留在 FIFO。
  ******************************************************************************
  */

/*============================================================================*/
/*                                   头文件                                   */
/*============================================================================*/
#include <stdint.h>
#include "usbd_cdc_if.h"
#include "usb.h"
#include <stdlib.h>
#include "main.h"

/*============================================================================*/
/*                                  配置参数                                  */
/*============================================================================*/
#define USB_TX_FIFO_SIZE    512U            /* 发送缓冲大小 */

/*============================================================================*/
/*                                  内部变量                                  */
/*============================================================================*/
static uint8_t           Usb_Tx_Fifo[USB_TX_FIFO_SIZE];
static volatile uint16_t Fifo_Head = 0U;    /* 写指针（printf 里改） */
static volatile uint16_t Fifo_Tail = 0U;    /* 读指针（flush 里改） */

/**
  * @brief  空转延时（主频 170 MHz）
  * @param  num 空转次数
  */
static void Delay_Nop(uint32_t num)
{
    volatile uint32_t i;

    for (i = 0U; i < num; i++)
    {
        __NOP();
    }
}

/**
  * @brief  printf 重定向：把字符塞进 FIFO
  * @param  ch 待发送字符
  * @retval 原样返回 ch
  * @note   FIFO 满了直接丢弃，不会阻塞
  */
int __io_putchar(int ch)
{
    const uint16_t next_head = (Fifo_Head + 1U) % USB_TX_FIFO_SIZE;

    if (next_head != Fifo_Tail)
    {
        Usb_Tx_Fifo[Fifo_Head] = (uint8_t)ch;
        Fifo_Head = next_head;
    }

    return ch;
}

/**
  * @brief  把 FIFO 里的数据搬上 USB
  * @param  nop 每次发送后附加的空转次数，用于控制发送节奏
  * @note   可以几个 printf 之后调用一次；CDC 忙时保留 tail 下次重试
  */
void USB_Printf_Flush(uint64_t nop)
{
    uint16_t send_len;

    if (Fifo_Head == Fifo_Tail)
    {
        return;
    }

    if (Fifo_Head > Fifo_Tail)
    {
        send_len = Fifo_Head - Fifo_Tail;
    }
    else
    {
        send_len = USB_TX_FIFO_SIZE - Fifo_Tail;
    }

    /* 全速 USB 最大包 64 字节 */
    if (send_len > 64U)
    {
        send_len = 64U;
    }

    if (CDC_Transmit_FS(&Usb_Tx_Fifo[Fifo_Tail], send_len) == USBD_OK)
    {
        Fifo_Tail = (Fifo_Tail + send_len) % USB_TX_FIFO_SIZE;
    }
    /* BUSY：不移动 tail，下一轮自动重试 */

    Delay_Nop((uint32_t)nop);
}

/*============================================================================*/
/*                    接收：上位机命令（ASCII，可跨工程复用）                  */
/*============================================================================*/
#define USB_RX_LINE_SIZE    32U     /* 一行最多 31 个字符 */
#define USB_RX_IDLE_MS      20U     /* 没发换行符时，空闲这么久就当作一帧结束 */

static char              Usb_Rx_Line[USB_RX_LINE_SIZE];
static volatile uint16_t Usb_Rx_Len      = 0U;
static volatile uint32_t Usb_Rx_Tick     = 0U;
static volatile uint8_t  Usb_Rx_Ready    = 0U;
static USB_Rx_Callback_t Usb_Rx_Callback = 0;

/**
  * @brief  注册"收到一个数值"的回调
  * @param  callback 回调函数（传 0 表示只收不解析）
  */
void USB_Rx_Init(USB_Rx_Callback_t callback)
{
    Usb_Rx_Callback = callback;
    Usb_Rx_Len      = 0U;
    Usb_Rx_Ready    = 0U;
}

/**
  * @brief  CDC 接收回调里调用：只做缓存，不做浮点解析（中断里越短越好）
  * @param  buf 收到的数据
  * @param  len 长度
  */
void USB_Rx_Handle(uint8_t *buf, uint32_t len)
{
    uint32_t i;

    if (buf == 0)
    {
        return;
    }

    for (i = 0U; i < len; i++)
    {
        const char ch = (char)buf[i];

        if (Usb_Rx_Ready != 0U)          /* 上一帧还没处理，后面的先丢掉 */
        {
            break;
        }

        if ((ch == '\r') || (ch == '\n'))
        {
            if (Usb_Rx_Len != 0U)
            {
                Usb_Rx_Line[Usb_Rx_Len] = '\0';
                Usb_Rx_Ready = 1U;
            }
        }
        else if (Usb_Rx_Len < (USB_RX_LINE_SIZE - 1U))
        {
            Usb_Rx_Line[Usb_Rx_Len++] = ch;
        }
        else
        {
            Usb_Rx_Len = 0U;             /* 溢出：整行丢弃 */
        }
    }

    Usb_Rx_Tick = HAL_GetTick();
}

/**
  * @brief  主循环里调用：解析一行里的所有数值，每个数值回调一次
  * @note   支持 "12.5"、"10,2"、"1.5 0.2"，非数字字符自动跳过
  */
void USB_Rx_Task(void)
{
    char *p;

    if (Usb_Rx_Ready == 0U)
    {
        /* 没有换行符的发送（串口助手常见）：空闲超过 USB_RX_IDLE_MS 就当一帧结束 */
        if ((Usb_Rx_Len == 0U) || ((HAL_GetTick() - Usb_Rx_Tick) < USB_RX_IDLE_MS))
        {
            return;
        }

        Usb_Rx_Line[Usb_Rx_Len] = '\0';
    }

    if (Usb_Rx_Callback != 0)
    {
        p = Usb_Rx_Line;

        while (*p != '\0')
        {
            char *end;
            const float value = strtof(p, &end);

            if (end == p)                /* 不是数字，跳过这个字符 */
            {
                p++;
                continue;
            }

            Usb_Rx_Callback(value);
            p = end;
        }
    }

    Usb_Rx_Len   = 0U;
    Usb_Rx_Ready = 0U;
}
