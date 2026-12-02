#ifndef __APP_CONFIG_H
#define __APP_CONFIG_H

#include "stm32f10x.h"


#define BLUETOOTH_USART                 USART3
#define BLUETOOTH_USART_CLK             RCC_APB1Periph_USART3
#define BLUETOOTH_GPIO_CLK              RCC_APB2Periph_GPIOB
#define BLUETOOTH_TX_PORT               GPIOB
#define BLUETOOTH_TX_PIN                GPIO_Pin_10
#define BLUETOOTH_RX_PORT               GPIOB
#define BLUETOOTH_RX_PIN                GPIO_Pin_11
#define BLUETOOTH_BAUDRATE              9600U



#define MOTOR_PWM_TIM                   TIM1
#define MOTOR_PWM_TIM_CLK               RCC_APB2Periph_TIM1
#define MOTOR_GPIO_CLK                  (RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB)

#define MOTOR_LEFT_IN1_PORT             GPIOB
#define MOTOR_LEFT_IN1_PIN              GPIO_Pin_14
#define MOTOR_LEFT_IN2_PORT             GPIOB
#define MOTOR_LEFT_IN2_PIN              GPIO_Pin_15
#define MOTOR_RIGHT_IN1_PORT            GPIOB
#define MOTOR_RIGHT_IN1_PIN             GPIO_Pin_13
#define MOTOR_RIGHT_IN2_PORT            GPIOB
#define MOTOR_RIGHT_IN2_PIN             GPIO_Pin_12

#define MOTOR_LEFT_PWM_PIN              GPIO_Pin_8
#define MOTOR_RIGHT_PWM_PIN             GPIO_Pin_11

#define MOTOR_PWM_PERIOD                999U
#define MOTOR_PWM_PRESCALER             71U
#define MOTOR_LEFT_PWM_MAX              999U
#define MOTOR_RIGHT_PWM_MAX             999U


#define TRACK_BASE_SPEED                260U

#define TRACK_ACTIVE_LEVEL                Bit_SET
#define TRACK_LEFT_PORT                 GPIOA
#define TRACK_LEFT_PIN                  GPIO_Pin_4
#define TRACK_MID_LEFT_PORT             GPIOA
#define TRACK_MID_LEFT_PIN              GPIO_Pin_5
#define TRACK_CENTER_PORT               GPIOA
#define TRACK_CENTER_PIN                GPIO_Pin_12
#define TRACK_MID_RIGHT_PORT            GPIOB
#define TRACK_MID_RIGHT_PIN             GPIO_Pin_0
#define TRACK_RIGHT_PORT                GPIOB
#define TRACK_RIGHT_PIN                 GPIO_Pin_1

#define ENCODER_LEFT_A_PORT             GPIOA
#define ENCODER_LEFT_A_PIN              GPIO_Pin_6
#define ENCODER_LEFT_A_PORT_SOURCE      GPIO_PortSourceGPIOA
#define ENCODER_LEFT_A_PIN_SOURCE       GPIO_PinSource6
#define ENCODER_LEFT_A_EXTI_LINE        EXTI_Line6

#define ENCODER_LEFT_B_PORT             GPIOA
#define ENCODER_LEFT_B_PIN              GPIO_Pin_7
#define ENCODER_LEFT_B_PORT_SOURCE      GPIO_PortSourceGPIOA
#define ENCODER_LEFT_B_PIN_SOURCE       GPIO_PinSource7
#define ENCODER_LEFT_B_EXTI_LINE        EXTI_Line7

#define ENCODER_RIGHT_A_PORT            GPIOB
#define ENCODER_RIGHT_A_PIN             GPIO_Pin_7
#define ENCODER_RIGHT_A_PORT_SOURCE     GPIO_PortSourceGPIOB
#define ENCODER_RIGHT_A_PIN_SOURCE      GPIO_PinSource7
#define ENCODER_RIGHT_A_EXTI_LINE       EXTI_Line7

#define ENCODER_RIGHT_B_PORT            GPIOB
#define ENCODER_RIGHT_B_PIN             GPIO_Pin_6
#define ENCODER_RIGHT_B_PORT_SOURCE     GPIO_PortSourceGPIOB
#define ENCODER_RIGHT_B_PIN_SOURCE      GPIO_PinSource6
#define ENCODER_RIGHT_B_EXTI_LINE       EXTI_Line6




#define BUZZER_GPIO_CLK                 RCC_APB2Periph_GPIOA
#define BUZZER_GPIO_PORT                GPIOA
#define BUZZER_GPIO_PIN                 GPIO_Pin_3


#define SOFT_I2C_GPIO_CLK            RCC_APB2Periph_GPIOB
#define SOFT_I2C_PORT                GPIOB
#define SOFT_I2C_SCL_PIN             GPIO_Pin_8
#define SOFT_I2C_SDA_PIN             GPIO_Pin_9

#endif
