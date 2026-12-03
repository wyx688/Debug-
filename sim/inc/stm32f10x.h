#ifndef STM32F10X_STUB_H
#define STM32F10X_STUB_H
#include <stdint.h>
typedef struct { int dummy; } GPIO_TypeDef;
typedef struct { int dummy; } USART_TypeDef;
typedef struct { int dummy; } TIM_TypeDef;
typedef enum { Bit_RESET = 0, Bit_SET = 1 } BitAction;
typedef enum { DISABLE = 0, ENABLE = 1 } FunctionalState;
#define GPIOA ((GPIO_TypeDef *)0)
#define GPIOB ((GPIO_TypeDef *)0)
#define USART3 ((USART_TypeDef *)0)
#endif
