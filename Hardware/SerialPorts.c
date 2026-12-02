/*
 * 模块说明：SerialPorts.c
 * 主要职责：该文件实现本模块的核心逻辑与对外函数。
 * 维护提示：修改行为逻辑时优先在该实现文件内保持接口语义一致。
 */

#include "SerialPorts.h"
#include "App_Config.h"
#include "Uart_Drv.h"

void USART3_IRQHandler(void);

/* 函数说明：完成 SerialPorts_Init 相关模块的初始化配置。 */
void SerialPorts_Init(void)
{
    UART2_Bluetooth_Init(BLUETOOTH_BAUDRATE);


}



/* 函数说明：实现 SerialPorts_HandleUsart3Irq 的核心业务处理流程。 */
void SerialPorts_HandleUsart3Irq(void)
{
    USART3_IRQHandler();
}

/* 函数说明：读取并返回 SerialPorts_GetTickMs 对应状态数据。 */
uint32_t SerialPorts_GetTickMs(void)
{
    return 0U;
}

/* 函数说明：实现 SerialPorts_Tick1ms 的核心业务处理流程。 */
void SerialPorts_Tick1ms(void)
{
}
