#ifndef __PARAM_H
#define __PARAM_H

#include "stm32f10x.h"

/* 掉电保存的可调参数（赛题 6.2）。这里的上下限同时也是 OLED 菜单里的调节边界。 */
#define PARAM_SPEED_DEFAULT   260U
#define PARAM_SPEED_MIN        80U
#define PARAM_SPEED_MAX       400U
#define PARAM_SPEED_STEP       20U

#define PARAM_LAPS_DEFAULT      1U
#define PARAM_LAPS_MIN          1U
#define PARAM_LAPS_MAX          3U

/* 上电时调用：从 Flash 读回上次保存的值，内容无效就退回默认值。 */
void Param_Load(void);

/* 把当前值写进 Flash，返回 1 表示写入并校验成功，0 表示失败。 */
uint8_t Param_Save(void);

/* 内存里恢复默认值（不立即写 Flash）。 */
void Param_Reset(void);

uint16_t Param_GetSpeed(void);
void     Param_SetSpeed(uint16_t Speed);

uint8_t  Param_GetLaps(void);
void     Param_SetLaps(uint8_t Laps);

/* 1 = 内存里的值还没有存进 Flash。 */
uint8_t  Param_IsDirty(void);

#endif
