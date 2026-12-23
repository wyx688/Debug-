/*
 * 模块说明：Manual_Control.h
 * 主要职责：该文件声明本模块的公共接口、类型与配置。
 * 维护提示：新增功能时先补充声明，再在同名实现文件中完成定义。
 */

#ifndef __MANUAL_CONTROL_H
#define __MANUAL_CONTROL_H

#include "Car_Control.h"

/*
 * 手动模式运行入口。
 * 当前逻辑比较直接：只根据 Manual.DriveSpeed 维持两轮等速前进/后退，
 * 转向动作由更高层命令直接调用 Motor_SetSpeed() 完成。
 */
void Manual_Control_Run(Car_ControlState_t *state);

#endif
