/*
 * 模块说明：ModeKeys.h
 * 主要职责：该文件声明本模块的公共接口、类型与配置。
 * 维护提示：新增功能时先补充声明，再在同名实现文件中完成定义。
 */

#ifndef __MODE_KEYS_H
#define __MODE_KEYS_H

typedef enum
{
    MODE_KEY_EVENT_NONE = 0,
    MODE_KEY_EVENT_NEXT,
    MODE_KEY_EVENT_CONFIRM,
    MODE_KEY_EVENT_PREV,
    MODE_KEY_EVENT_BACK
} ModeKeyEvent_t;

void ModeKeys_Init(void);
ModeKeyEvent_t ModeKeys_Scan(void);

#endif
