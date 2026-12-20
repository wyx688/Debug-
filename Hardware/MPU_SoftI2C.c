/*
 * 模块说明：MPU_SoftI2C.c
 * 主要职责：该文件实现本模块的核心逻辑与对外函数。
 * 
 */

#include "MPU_SoftI2C.h"
#include "Delay.h"

#define MPU_SCL_PORT GPIOB
#define MPU_SDA_PORT GPIOB

/* The panel uses PB8/PB9. A foreground client on separate pins
   restores the default selection before returning. */
static uint16_t sclPin = GPIO_Pin_8;
static uint16_t sdaPin = GPIO_Pin_9;

void MPU_IIC_SelectPins(uint16_t scl, uint16_t sda)
{
    sclPin = scl;
    sdaPin = sda;
}

/* 函数说明：实现 MPU_IIC_SDA_Out 的核心业务处理流程。 */
static void MPU_IIC_SDA_Out(void)
{
    GPIO_InitTypeDef gpioInit;
    gpioInit.GPIO_Pin = sdaPin;
    gpioInit.GPIO_Mode = GPIO_Mode_Out_OD;
    gpioInit.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MPU_SDA_PORT, &gpioInit);
}

/* 函数说明：实现 MPU_IIC_SDA_In 的核心业务处理流程。 */
static void MPU_IIC_SDA_In(void)
{
    GPIO_InitTypeDef gpioInit;
    gpioInit.GPIO_Pin = sdaPin;
    gpioInit.GPIO_Mode = GPIO_Mode_IPU;
    gpioInit.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MPU_SDA_PORT, &gpioInit);
}

/* 函数说明：执行 MPU_IIC_WriteSCL 写操作并返回执行结果。 */
static void MPU_IIC_WriteSCL(uint8_t value)
{
    GPIO_WriteBit(MPU_SCL_PORT, sclPin, (BitAction)value);
    Delay_us(4);
}

/* 函数说明：执行 MPU_IIC_WriteSDA 写操作并返回执行结果。 */
static void MPU_IIC_WriteSDA(uint8_t value)
{
    GPIO_WriteBit(MPU_SDA_PORT, sdaPin, (BitAction)value);
    Delay_us(4);
}

/* 函数说明：完成 MPU_IIC_Init 相关模块的初始化配置。 */
void MPU_IIC_Init(void)
{
    GPIO_InitTypeDef gpioInit;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_SetBits(GPIOB, sclPin | sdaPin);
    gpioInit.GPIO_Pin = sclPin | sdaPin;
    gpioInit.GPIO_Mode = GPIO_Mode_Out_OD;
    gpioInit.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpioInit);

    MPU_IIC_WriteSCL(1);
    MPU_IIC_WriteSDA(1);
}

/* 函数说明：实现 MPU_IIC_Start 的核心业务处理流程。 */
uint8_t MPU_IIC_Idle(void)
{
    return GPIO_ReadInputDataBit(MPU_SCL_PORT, sclPin) &&
           GPIO_ReadInputDataBit(MPU_SDA_PORT, sdaPin);
}

void MPU_IIC_Start(void)
{
    MPU_IIC_SDA_Out();
    MPU_IIC_WriteSDA(1);
    MPU_IIC_WriteSCL(1);
    MPU_IIC_WriteSDA(0);
    MPU_IIC_WriteSCL(0);
}

/* 函数说明：实现 MPU_IIC_Stop 的核心业务处理流程。 */
void MPU_IIC_Stop(void)
{
    MPU_IIC_SDA_Out();
    MPU_IIC_WriteSCL(0);
    MPU_IIC_WriteSDA(0);
    MPU_IIC_WriteSCL(1);
    MPU_IIC_WriteSDA(1);
}

/* 函数说明：实现 MPU_IIC_WaitAck 的核心业务处理流程。 */
uint8_t MPU_IIC_WaitAck(void)
{
    uint16_t timeout = 0;
    MPU_IIC_SDA_In();
    MPU_IIC_WriteSDA(1);
    MPU_IIC_WriteSCL(1);
    while (GPIO_ReadInputDataBit(MPU_SDA_PORT, sdaPin) != Bit_RESET)
    {
        timeout++;
        if (timeout > 250)
        {
            MPU_IIC_Stop();
            return 1;
        }
    }
    MPU_IIC_WriteSCL(0);
    return 0;
}

/* 函数说明：实现 MPU_IIC_Ack 的核心业务处理流程。 */
void MPU_IIC_Ack(void)
{
    MPU_IIC_WriteSCL(0);
    MPU_IIC_SDA_Out();
    MPU_IIC_WriteSDA(0);
    MPU_IIC_WriteSCL(1);
    MPU_IIC_WriteSCL(0);
}

/* 函数说明：实现 MPU_IIC_NAck 的核心业务处理流程。 */
void MPU_IIC_NAck(void)
{
    MPU_IIC_WriteSCL(0);
    MPU_IIC_SDA_Out();
    MPU_IIC_WriteSDA(1);
    MPU_IIC_WriteSCL(1);
    MPU_IIC_WriteSCL(0);
}

/* 函数说明：实现 MPU_IIC_SendByte 的核心业务处理流程。 */
void MPU_IIC_SendByte(uint8_t data)
{
    uint8_t i;
    MPU_IIC_SDA_Out();
    MPU_IIC_WriteSCL(0);
    for (i = 0; i < 8; i++)
    {
        MPU_IIC_WriteSDA((uint8_t)((data & 0x80U) != 0U));
        data <<= 1;
        MPU_IIC_WriteSCL(1);
        MPU_IIC_WriteSCL(0);
    }
}

/* 函数说明：执行 MPU_IIC_ReadByte 读操作并返回采样或寄存器数据。 */
uint8_t MPU_IIC_ReadByte(uint8_t ack)
{
    uint8_t i;
    uint8_t receive = 0;
    MPU_IIC_SDA_In();
    for (i = 0; i < 8; i++)
    {
        MPU_IIC_WriteSCL(0);
        MPU_IIC_WriteSCL(1);
        receive <<= 1;
        if (GPIO_ReadInputDataBit(MPU_SDA_PORT, sdaPin) != Bit_RESET)
            receive++;
    }

    if (ack != 0U)
        MPU_IIC_Ack();
    else
        MPU_IIC_NAck();

    return receive;
}
