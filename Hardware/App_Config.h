/* STM32F103C8 双排巡线板。传感器方向以车身朝前为准。 */
#ifndef __APP_CONFIG_H
#define __APP_CONFIG_H

#include "stm32f10x.h"

/* -------------------- UART / communication -------------------- */
#define BLUETOOTH_USART                 USART3
#define BLUETOOTH_USART_CLK             RCC_APB1Periph_USART3
#define BLUETOOTH_GPIO_CLK              RCC_APB2Periph_GPIOB
#define BLUETOOTH_TX_PORT               GPIOB
#define BLUETOOTH_TX_PIN                GPIO_Pin_10
#define BLUETOOTH_RX_PORT               GPIOB
#define BLUETOOTH_RX_PIN                GPIO_Pin_11
#define BLUETOOTH_BAUDRATE              9600U


/* -------------------- Motor (TB6612 + TIM1 PWM) -------------------- */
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
/* PWM1 stays high for the full cycle when CCR = ARR + 1. */
#define MOTOR_LEFT_PWM_MAX              (MOTOR_PWM_PERIOD + 1U)
#define MOTOR_RIGHT_PWM_MAX             (MOTOR_PWM_PERIOD + 1U)

/* -------------------- Track sensors -------------------- */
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
/* -------------------- Encoder -------------------- */
#define ENCODER_LEFT_A_PORT             GPIOA
#define ENCODER_LEFT_A_PIN              GPIO_Pin_7
#define ENCODER_LEFT_A_PORT_SOURCE      GPIO_PortSourceGPIOA
#define ENCODER_LEFT_A_PIN_SOURCE       GPIO_PinSource7
#define ENCODER_LEFT_A_EXTI_LINE        EXTI_Line7

#define ENCODER_LEFT_B_PORT             GPIOA
#define ENCODER_LEFT_B_PIN              GPIO_Pin_6
#define ENCODER_LEFT_B_PORT_SOURCE      GPIO_PortSourceGPIOA
#define ENCODER_LEFT_B_PIN_SOURCE       GPIO_PinSource6
#define ENCODER_LEFT_B_EXTI_LINE        EXTI_Line6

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

/* -------------------- Mode keys -------------------- */
#define MODE_KEY_NEXT_PORT              GPIOA
#define MODE_KEY_NEXT_PIN               GPIO_Pin_0
#define MODE_KEY_CONFIRM_PORT           GPIOA
#define MODE_KEY_CONFIRM_PIN            GPIO_Pin_1

/* 后排 YB-MVX01 V1.2，以 3.3 V 供电，黑线低。
 * 从车尾向前看，按实车逐路检查重排 X4 / X3 / X2 / X1。
 * 只在这里关联物理引脚，显示和控制共用同一位序。PA15 释放 JTAG，保留 SWD。 */
#define REAR_LEFT_PIN          GPIO_Pin_9    /* X4 左外  H4-15 */
#define REAR_MID_LEFT_PIN      GPIO_Pin_2    /* X3 左内  H2-14 */
#define REAR_MID_RIGHT_PIN     GPIO_Pin_10   /* X2 右内  H4-14 */
#define REAR_RIGHT_PIN         GPIO_Pin_15   /* X1 右外  H4-11 */
#define REAR_ACTIVE_LEVEL      Bit_RESET
#define REAR_GPIO_PINS         (REAR_LEFT_PIN | REAR_MID_LEFT_PIN | REAR_MID_RIGHT_PIN | REAR_RIGHT_PIN)

/* -------------------- Active buzzer (active-low) -------------------- */
#define BUZZER_GPIO_CLK                 RCC_APB2Periph_GPIOA
#define BUZZER_GPIO_PORT                GPIOA
#define BUZZER_GPIO_PIN                 GPIO_Pin_3

/* -------------------- MPU6050 software I2C -------------------- */
#define MPU6050_IIC_GPIO_CLK            RCC_APB2Periph_GPIOB
#define MPU6050_IIC_PORT                GPIOB
#define MPU6050_IIC_SCL_PIN             GPIO_Pin_4
#define MPU6050_IIC_SDA_PIN             GPIO_Pin_3

#endif
