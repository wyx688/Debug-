/*
 * 模块说明：App_Config.h
 * 主要职责：该文件声明本模块的公共接口、类型与配置�? * 维护提示：新增功能时先补充声明，再在同名实现文件中完成定义�? */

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
#define MOTOR_LEFT_PWM_MAX              999U
#define MOTOR_RIGHT_PWM_MAX             999U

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

/* -------------------- Ultrasonic -------------------- */
#define ULTRASONIC_GPIO_CLK             RCC_APB2Periph_GPIOA
#define ULTRASONIC_TRIG_PORT            GPIOA
#define ULTRASONIC_TRIG_PIN             GPIO_Pin_9
#define ULTRASONIC_ECHO_PORT            GPIOA
#define ULTRASONIC_ECHO_PIN             GPIO_Pin_10
#define ULTRASONIC_TIMEOUT_US           12000U
#define ULTRASONIC_STOP_DISTANCE_CM     15U
#define ULTRASONIC_TURN_DISTANCE_CM     10U

/* -------------------- Ultrasonic servo (TIM2_CH3) -------------------- */
#define SERVO_GPIO_CLK                  RCC_APB2Periph_GPIOA
#define SERVO_GPIO_PORT                 GPIOA
#define SERVO_GPIO_PIN                  GPIO_Pin_2
#define SERVO_TIM                       TIM2
#define SERVO_TIM_CLK                   RCC_APB1Periph_TIM2
#define SERVO_TIM_CHANNEL               TIM_Channel_3
#define SERVO_TIMER_HZ                  1000000U
#define SERVO_TIMER_PERIOD_US           20000U
#define SERVO_MIN_PULSE_US              500U
#define SERVO_MAX_PULSE_US              2400U

/* -------------------- Active buzzer (active-low) -------------------- */
#define BUZZER_GPIO_CLK                 RCC_APB2Periph_GPIOA
#define BUZZER_GPIO_PORT                GPIOA
#define BUZZER_GPIO_PIN                 GPIO_Pin_3

/* -------------------- MPU6050 software I2C -------------------- */
#define MPU6050_IIC_GPIO_CLK            RCC_APB2Periph_GPIOB
#define MPU6050_IIC_PORT                GPIOB
#define MPU6050_IIC_SCL_PIN             GPIO_Pin_8
#define MPU6050_IIC_SDA_PIN             GPIO_Pin_9

/* -------------------- Ring island entry direction --------------------
   A hexagon/octagon island leaves the main line as a symmetric V. The car
   always turns the same way to drive the island clockwise:
     -1 = turn right   (correct for a clockwise lap: top line runs left to
                        right, bottom line runs right to left)
     +1 = turn left    (use this if the car drives the field anticlockwise)
   If the car enters an island but comes back out and stalls at the same
   vertex, flip this. */
#define RING_ENTRY_SIDE                 (-1)

/* -------------------- 防丢线搜索（全白时停下摆头找线） --------------------
   全白持续 TRACK_SEEK_DELAY_MS 后先停车 TRACK_SEEK_SETTLE_MS，然后原地左右
   摆头：每条腿 TRACK_SEEK_LEG_MS，之后每摆完一轮加 TRACK_SEEK_LEG_GROW，
   最多 TRACK_SEEK_LEG_MAX；每摆两轮向前挪一次（PWM 150）。中间探头连续 2 次
   见黑就交回正常巡线；TRACK_SEEK_TIMEOUT_MS 还找不到就停车。
   摆得太猛会打滑：把 TRACK_SEEK_PWM 降到 260~280，LEG_MS 加到 160。 */
#define TRACK_SEEK_DELAY_MS            70U
#define TRACK_SEEK_SETTLE_MS          120U
#define TRACK_SEEK_PWM                 330
#define TRACK_SEEK_LEG_MS             130U
#define TRACK_SEEK_LEG_GROW            70U
#define TRACK_SEEK_LEG_MAX            430U
#define TRACK_SEEK_FORWARD_EVERY        2U
#define TRACK_SEEK_FORWARD_MS         160U
#define TRACK_SEEK_FORWARD_PWM         150
#define TRACK_SEEK_TIMEOUT_MS       14000U

/* -------------------- 计圈停车 --------------------
   LAP_HOME_RADIUS_MM：跑完一圈时车允许离起点多远就算到家（里程计会漂）。
   LAP_HOME_HEADING_RAD：车头方向容差（弧度，1.2 约 69 度）。
   LAP_FALLBACK_MM：兜底通路——里程超过这个数后，任何一次合格的横向标记
   都算跑完一圈。最稳的做法：先跑一次不要停，读 OLED 第二行的 Dxxxxcm
   总里程，再把这里设成略小于它的值（比如 13800）。
   LAP_ABORT_MM：安全上限，超过就停车，防止丢线后一直跑。 */
#define LAP_HOME_RADIUS_MM          600.0f
#define LAP_HOME_HEADING_RAD          1.2f
#define LAP_FALLBACK_MM           16000.0f
#define LAP_ABORT_MM              40000.0f
#define LAP_RESUME_MS                180U


#endif
