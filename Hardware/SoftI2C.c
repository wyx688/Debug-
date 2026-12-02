#include "SoftI2C.h"
#include "Delay.h"

#define SOFT_I2C_RCC (SOFT_I2C_GPIO_CLK | RCC_APB2Periph_AFIO)
#define SOFT_I2C_SCL_H() GPIO_SetBits(SOFT_I2C_PORT, SOFT_I2C_SCL_PIN)
#define SOFT_I2C_SCL_L() GPIO_ResetBits(SOFT_I2C_PORT, SOFT_I2C_SCL_PIN)
#define SOFT_I2C_SDA_H() GPIO_SetBits(SOFT_I2C_PORT, SOFT_I2C_SDA_PIN)
#define SOFT_I2C_SDA_L() GPIO_ResetBits(SOFT_I2C_PORT, SOFT_I2C_SDA_PIN)
#define SOFT_I2C_READ_SDA() GPIO_ReadInputDataBit(SOFT_I2C_PORT, SOFT_I2C_SDA_PIN)

static void SOFT_I2C_SDA_Out(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = SOFT_I2C_SDA_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(SOFT_I2C_PORT, &GPIO_InitStructure);
}

static void SOFT_I2C_SDA_In(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = SOFT_I2C_SDA_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(SOFT_I2C_PORT, &GPIO_InitStructure);
}

static void SOFT_I2C_Delay(void)
{
    Delay_us(2);
}

void IIC_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(SOFT_I2C_RCC, ENABLE);

    GPIO_InitStructure.GPIO_Pin = SOFT_I2C_SCL_PIN | SOFT_I2C_SDA_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(SOFT_I2C_PORT, &GPIO_InitStructure);

    SOFT_I2C_SCL_H();
    SOFT_I2C_SDA_H();
}

void IIC_Start(void)
{
    SOFT_I2C_SDA_Out();
    SOFT_I2C_SDA_H();
    SOFT_I2C_SCL_H();
    SOFT_I2C_Delay();
    SOFT_I2C_SDA_L();
    SOFT_I2C_Delay();
    SOFT_I2C_SCL_L();
}

void IIC_Stop(void)
{
    SOFT_I2C_SDA_Out();
    SOFT_I2C_SCL_L();
    SOFT_I2C_SDA_L();
    SOFT_I2C_Delay();
    SOFT_I2C_SCL_H();
    SOFT_I2C_SDA_H();
    SOFT_I2C_Delay();
}

uint8_t IIC_Wait_Ack(void)
{
    uint8_t ucErrTime = 0;

    SOFT_I2C_SDA_In();
    SOFT_I2C_SDA_H();
    SOFT_I2C_Delay();
    SOFT_I2C_SCL_H();
    SOFT_I2C_Delay();

    while (SOFT_I2C_READ_SDA())
    {
        ucErrTime++;
        if (ucErrTime > 250)
        {
            IIC_Stop();
            return 1;
        }
    }

    SOFT_I2C_SCL_L();
    return 0;
}

void IIC_Ack(void)
{
    SOFT_I2C_SCL_L();
    SOFT_I2C_SDA_Out();
    SOFT_I2C_SDA_L();
    SOFT_I2C_Delay();
    SOFT_I2C_SCL_H();
    SOFT_I2C_Delay();
    SOFT_I2C_SCL_L();
}

void IIC_NAck(void)
{
    SOFT_I2C_SCL_L();
    SOFT_I2C_SDA_Out();
    SOFT_I2C_SDA_H();
    SOFT_I2C_Delay();
    SOFT_I2C_SCL_H();
    SOFT_I2C_Delay();
    SOFT_I2C_SCL_L();
}

void IIC_Send_Byte(uint8_t txd)
{
    uint8_t t;

    SOFT_I2C_SDA_Out();
    SOFT_I2C_SCL_L();

    for (t = 0; t < 8; t++)
    {
        if ((txd & 0x80U) != 0U)
        {
            SOFT_I2C_SDA_H();
        }
        else
        {
            SOFT_I2C_SDA_L();
        }
        txd <<= 1;
        SOFT_I2C_Delay();
        SOFT_I2C_SCL_H();
        SOFT_I2C_Delay();
        SOFT_I2C_SCL_L();
        SOFT_I2C_Delay();
    }
}

uint8_t IIC_Read_Byte(uint8_t ack)
{
    uint8_t i;
    uint8_t receive = 0;

    SOFT_I2C_SDA_In();
    for (i = 0; i < 8; i++)
    {
        SOFT_I2C_SCL_L();
        SOFT_I2C_Delay();
        SOFT_I2C_SCL_H();
        receive <<= 1;
        if (SOFT_I2C_READ_SDA())
        {
            receive++;
        }
        SOFT_I2C_Delay();
    }

    if (ack != 0U)
    {
        IIC_Ack();
    }
    else
    {
        IIC_NAck();
    }

    return receive;
}

