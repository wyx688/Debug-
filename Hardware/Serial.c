#include "stm32f10x.h"                  // Device header
#include "Serial.h"
#include "Bluetooth.h"
#include "App_Config.h"
#include "Uart_Drv.h"

/* USART3 只负责蓝牙。离开巡线界面后仍读取数据寄存器以清除 RXNE。 */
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
    Bluetooth_Init();
    if (USART_GetFlagStatus(BLUETOOTH_USART, USART_FLAG_RXNE) != RESET)
        (void)USART_ReceiveData(BLUETOOTH_USART);
    __set_PRIMASK(mask);
}

void Serial_SendByte(uint8_t byte)
{
    USART_SendData(BLUETOOTH_USART, byte);
    while (USART_GetFlagStatus(BLUETOOTH_USART, USART_FLAG_TXE) == RESET) { }
}

void Serial_SendString(const char *text)
{
    while (*text) Serial_SendByte((uint8_t)*text++);
}

void USART3_IRQHandler(void)
{
    uint8_t data;
    if (USART_GetITStatus(BLUETOOTH_USART, USART_IT_RXNE) == RESET) return;
    data = (uint8_t)USART_ReceiveData(BLUETOOTH_USART);
    if (serialUse == SERIAL_CAR) Bluetooth_ParseByte(data);
}
