#include "stm32f10x.h"                  // Device header
#include "Serial.h"
#include "Bluetooth.h"
#include "App_Config.h"
#include "Uart_Drv.h"
#include <stdio.h>
#include <stdarg.h>


#define SERIAL_RX_BUFFER_SIZE 64
static volatile uint16_t Serial_RxHead = 0;
static volatile uint16_t Serial_RxTail = 0;
static uint8_t Serial_RxBuffer[SERIAL_RX_BUFFER_SIZE];

/**
  * 函    数：串口初始化
  * 参    数：无
  * 返 回 值：无
  */
static volatile Serial_Use_t serialUse;

void Serial_Init(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    UART2_Bluetooth_Init(BLUETOOTH_BAUDRATE);
}

void Serial_Select(Serial_Use_t use)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    serialUse = use;
    Serial_RxHead = Serial_RxTail = 0;
    Bluetooth_Init();
    if (USART_GetFlagStatus(BLUETOOTH_USART, USART_FLAG_RXNE) != RESET)
        (void)USART_ReceiveData(BLUETOOTH_USART);
    __set_PRIMASK(mask);
}

/**
  * 函    数：串口发送一个字节
  * 参    数：Byte 要发送的一个字节
  * 返 回 值：无
  */
void Serial_SendByte(uint8_t Byte)
{
	USART_SendData(BLUETOOTH_USART, Byte);		//将字节数据写入数据寄存器，写入后USART自动生成时序波形
	while (USART_GetFlagStatus(BLUETOOTH_USART, USART_FLAG_TXE) == RESET);	//等待发送完成
	/*下次写入数据寄存器会自动清除发送完成标志位，故此循环后，无需清除标志位*/
}

/**
  * 函    数：串口发送一个数组
  * 参    数：Array 要发送数组的首地址
  * 参    数：Length 要发送数组的长度
  * 返 回 值：无
  */
void Serial_SendArray(uint8_t *Array, uint16_t Length)
{
	uint16_t i;
	for (i = 0; i < Length; i ++)		//遍历数组
	{
		Serial_SendByte(Array[i]);		//依次调用Serial_SendByte发送每个字节数据
	}
}

/**
  * 函    数：串口发送一个字符串
  * 参    数：String 要发送字符串的首地址
  * 返 回 值：无
  */
void Serial_SendString(char *String)
{
	uint8_t i;
	for (i = 0; String[i] != '\0'; i ++)//遍历字符数组（字符串），遇到字符串结束标志位后停止
	{
		Serial_SendByte(String[i]);		//依次调用Serial_SendByte发送每个字节数据
	}
}

/**
  * 函    数：次方函数（内部使用）
  * 返 回 值：返回值等于X的Y次方
  */
uint32_t Serial_Pow(uint32_t X, uint32_t Y)
{
	uint32_t Result = 1;	//设置结果初值为1
	while (Y --)			//执行Y次
	{
		Result *= X;		//将X累乘到结果
	}
	return Result;
}

/**
  * 函    数：串口发送数字
  * 参    数：Number 要发送的数字，范围：0~4294967295
  * 参    数：Length 要发送数字的长度，范围：0~10
  * 返 回 值：无
  */
void Serial_SendNumber(uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i ++)		//根据数字长度遍历数字的每一位
	{
		Serial_SendByte(Number / Serial_Pow(10, Length - i - 1) % 10 + '0');	//依次调用Serial_SendByte发送每位数字
	}
}

/**
  * 函    数：使用printf需要重定向的底层函数
  * 参    数：保持原始格式即可，无需变动
  * 返 回 值：保持原始格式即可，无需变动
  */
int fputc(int ch, FILE *f)
{
	Serial_SendByte(ch);			//将printf的底层重定向到自己的发送字节函数
	return ch;
}

/**
  * 函    数：自己封装的prinf函数
  * 参    数：format 格式化字符串
  * 参    数：... 可变的参数列表
  * 返 回 值：无
  */
void Serial_Printf(char *format, ...)
{
	char String[100];				//定义字符数组
	va_list arg;					//定义可变参数列表数据类型的变量arg
	va_start(arg, format);			//从format开始，接收参数列表到arg变量
	vsprintf(String, format, arg);	//使用vsprintf打印格式化字符串和参数列表到字符数组中
	va_end(arg);					//结束变量arg
	Serial_SendString(String);		//串口发送字符数组（字符串）
}

/**
  * 函    数：获取串口接收标志位
  * 参    数：无
  * 返 回 值：串口接收标志位，范围：0~1，接收缓冲区非空时返回1
  */
uint8_t Serial_GetRxFlag(void)
{
	return (Serial_RxHead != Serial_RxTail) ? 1 : 0;
}

/**
  * 函    数：获取串口接收的数据
  * 参    数：无
  * 返 回 值：接收的数据，范围：0~255
  */
uint8_t Serial_GetRxData(void)
{
	uint8_t Data = 0;

	if (Serial_RxHead != Serial_RxTail)
	{
		Data = Serial_RxBuffer[Serial_RxTail];
		Serial_RxTail = (Serial_RxTail + 1) % SERIAL_RX_BUFFER_SIZE;
	}

	return Data;
}

void USART3_IRQHandler(void)
{
    uint16_t next;
    uint8_t data;
    if (USART_GetITStatus(BLUETOOTH_USART, USART_IT_RXNE) == RESET) return;
    data = (uint8_t)USART_ReceiveData(BLUETOOTH_USART);
    if (serialUse == SERIAL_CAR) {
        Bluetooth_ParseByte(data);
    } else if (serialUse == SERIAL_INFO) {
        next = (Serial_RxHead + 1U) % SERIAL_RX_BUFFER_SIZE;
        if (next != Serial_RxTail) {
            Serial_RxBuffer[Serial_RxHead] = data;
            Serial_RxHead = next;
        }
    }
}
