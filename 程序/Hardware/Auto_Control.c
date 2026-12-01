/*
 * 模块说明：Auto_Control.c
 * 主要职责：该文件实现本模块的核心逻辑与对外函数。
 * 维护提示：修改行为逻辑时优先在该实现文件内保持接口语义一致。
 */

#include "Auto_Control.h"

/*
 * 避障模式 control：
 * 当前版本避障主逻辑仍在 Car_Control.c 内，
 * 该文件作为独立模块入口预留，后续可继续把超声波避障细节迁移到这里。
 */
void Auto_Control_Run(Car_ControlState_t *state)
{
    (void)state;
}
