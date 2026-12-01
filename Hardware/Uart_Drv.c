/*
 * 模块说明：Uart_Drv.c
 * 主要职责：该文件实现本模块的核心逻辑与对外函数�?
 * 维护提示：修改行为逻辑时优先在该实现文件内保持接口语义一致�?
 */

#include "Uart_Drv.h"
#include "Bluetooth.h"
#include "App_Config.h"

/* 函数说明：完�?UART_InitCommon 相关模块的初始化配置�?*/
static void UART_InitCommon(USART_TypeDef *USARTx, uint32_t baudrate)
{
    USART_InitTypeDef USART_InitStructure;

    USART_InitStructure.USART_BaudRate = baudrate;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_Init(USARTx, &USART_InitStructure);

    USART_ITConfig(USARTx, USART_IT_RXNE, ENABLE);
    USART_Cmd(USARTx, ENABLE);
}

/* 函数说明：完�?UART2_Bluetooth_Init 相关模块的初始化配置�?*/
void UART2_Bluetooth_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(BLUETOOTH_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(BLUETOOTH_USART_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Pin = BLUETOOTH_TX_PIN;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BLUETOOTH_TX_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Pin = BLUETOOTH_RX_PIN;
    GPIO_Init(BLUETOOTH_RX_PORT, &GPIO_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_Init(&NVIC_InitStructure);

    UART_InitCommon(BLUETOOTH_USART, baudrate);
}

