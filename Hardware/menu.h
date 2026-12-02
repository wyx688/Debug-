#ifndef ACCEPTANCE_MENU_H
#define ACCEPTANCE_MENU_H

#include "Car_Control.h"
#include "ModeKeys.h"

typedef enum
{
    MENU_HOME, MENU_LED, MENU_INFO, MENU_EXTENSION, MENU_RUNNING
} Menu_Page_t;

void Menu_Open(Menu_Page_t page);
Car_Mode_t Menu_HandleKey(ModeKeyEvent_t key, uint32_t nowUs);
void Menu_ShowModePicker(Car_Mode_t current);
void Menu_Update(const Car_ControlState_t *state, uint32_t nowUs);
int32_t Menu_GetSerialValue(void);
void Menu_SetSerialValue(int32_t value);

#endif
