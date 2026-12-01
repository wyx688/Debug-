/*
 * 模块说明：Auto_Control.h
 * 主要职责：该文件声明本模块的公共接口、类型与配置。
 * 维护提示：新增功能时先补充声明，再在同名实现文件中完成定义。
 */

#ifndef __AUTO_CONTROL_H
#define __AUTO_CONTROL_H

#include "Car_Control.h"

/**
 * @brief 自动避障模式主控函数（预留）
 * @param state 小车控制状态指针
 * @note 当前版本未实现，预留接口供后续扩展
 */
void Auto_Control_Run(Car_ControlState_t *state);

#endif
