#include "menu.h"
#include "OLED.h"
#include "Serial.h"
#include "LED.h"
#include "App_Config.h"
#include "Obstacle_Avoidance.h"

static int32_t Menu_SerialValue = 0;
static uint32_t Menu_SerialNumber = 0;
static uint8_t Menu_SerialActive = 0;
static uint8_t Menu_SerialNegative = 0;
static uint8_t Menu_CmdIndex = 0;
static uint8_t Menu_ResponsePending = 0;

int32_t Menu_GetSerialValue(void)
{
    return Menu_SerialValue;
}

void Menu_SetSerialValue(int32_t value)
{
    Menu_SerialValue = value;
}

//get a 配置
static uint8_t Menu_CheckCommand(uint8_t Byte)
{
	uint8_t Result = 0;
	switch (Menu_CmdIndex)
	{
		case 0:
			if (Byte == 'G' || Byte == 'g')
			{
				Menu_CmdIndex = 1;
			}
			break;
		case 1:
			if (Byte == 'E' || Byte == 'e')
			{
				Menu_CmdIndex = 2;
			}
			else
			{
				Menu_CmdIndex = (Byte == 'G' || Byte == 'g') ? 1 : 0;
			}
			break;
		case 2:
			if (Byte == 'T' || Byte == 't')
			{
				Menu_CmdIndex = 3;
			}
			else
			{
				Menu_CmdIndex = (Byte == 'G' || Byte == 'g') ? 1 : 0;
			}
			break;
		case 3:
			if (Byte == ' ')
			{
				Menu_CmdIndex = 4;
			}
			else
			{
				Menu_CmdIndex = (Byte == 'G' || Byte == 'g') ? 1 : 0;
			}
			break;
		case 4:
			if (Byte == 'A' || Byte == 'a')
			{
				Menu_CmdIndex = 0;
				Result = 1;
			}
			else
			{
				Menu_CmdIndex = (Byte == 'G' || Byte == 'g') ? 1 : 0;
			}
			break;
		default:
			Menu_CmdIndex = 0;
			break;
	}
	return Result;
}

static void Menu_ParseByte(uint8_t Byte)
{
	uint8_t Digit;
	uint32_t Limit;

	if (Menu_CheckCommand(Byte))
	{
		Menu_ResponsePending = 1;
	}

	if (Byte == '-')
	{
		Menu_SerialActive = 1;
		Menu_SerialNegative = 1;
		Menu_SerialNumber = 0;
	}
	else if (Byte >= '0' && Byte <= '9')
	{
		Digit = Byte - '0';
		if (Menu_SerialActive == 0)
		{
			Menu_SerialActive = 1;
			Menu_SerialNegative = 0;
			Menu_SerialNumber = 0;
		}
		Limit = Menu_SerialNegative ? 2147483648UL : 2147483647UL;
		if (Menu_SerialNumber <= (Limit - Digit) / 10)
		{
			Menu_SerialNumber = Menu_SerialNumber * 10 + Digit;
		}
		else
		{
			Menu_SerialNumber = Limit;
		}
		if (Menu_SerialNegative)
		{
			if (Menu_SerialNumber == 2147483648UL)
			{
				Menu_SerialValue = -2147483647L - 1;
			}
			else
			{
				Menu_SerialValue = -(int32_t)Menu_SerialNumber;
			}
		}
		else
		{
			Menu_SerialValue = (int32_t)Menu_SerialNumber;
		}
	}
	else
	{
		Menu_SerialActive = 0;
		Menu_SerialNegative = 0;
		Menu_SerialNumber = 0;
	}
}

static void Menu_SerialTask(void)
{
	uint8_t Byte;

	while (Serial_GetRxFlag() == 1)
	{
		Byte = Serial_GetRxData();
		Menu_ParseByte(Byte);
	}
	if (Menu_ResponsePending)
	{
		Menu_ResponsePending = 0;
		Serial_Printf((char *)"%d\r\n", Menu_SerialValue);
	}
}

static Menu_Page_t page = MENU_HOME;
static uint8_t selectedRow;
static Car_Mode_t selectedMode = CAR_MODE_MANUAL;
static uint8_t redraw = 1U;
static uint8_t led1, led2, alternating;
static uint32_t lastFlashUs, lastDisplayUs;
static int32_t displayedValue;

void Menu_Open(Menu_Page_t next)
{
    if (page == MENU_LED || next == MENU_LED)
    {
        alternating = led1 = led2 = 0U;
        LED_Set(0, 0);
    }
    page = next;
    redraw = 1U;
    if (next == MENU_HOME) selectedRow = 0U;
    if (next == MENU_EXTENSION) selectedMode = CAR_MODE_MANUAL;
}

void Menu_ShowModePicker(Car_Mode_t current)
{
    Menu_Open(MENU_EXTENSION);
    if (current != CAR_MODE_IDLE) selectedMode = current;
}

/* 返回要启动的模式，普通菜单操作返回 IDLE。运行页的停车由主循环处理。 */
Car_Mode_t Menu_HandleKey(ModeKeyEvent_t key, uint32_t nowUs)
{
    if (key == MODE_KEY_EVENT_NONE) return CAR_MODE_IDLE;
    if (key == MODE_KEY_EVENT_BACK)
    {
        Menu_Open(MENU_HOME);
        return CAR_MODE_IDLE;
    }
    switch (page)
    {
        case MENU_HOME:
            if (key == MODE_KEY_EVENT_NEXT) selectedRow = (selectedRow + 1U) % 4U;
            if (key == MODE_KEY_EVENT_PREV) selectedRow = (selectedRow + 3U) % 4U;
            if (key == MODE_KEY_EVENT_CONFIRM)
            {
                switch (selectedRow)
                {
                    case 0: Menu_Open(MENU_LED); break;
                    case 1: Menu_Open(MENU_INFO); break;
                    case 2: return CAR_MODE_TRACK;
                    case 3: Menu_Open(MENU_EXTENSION); break;
                }
            }
            break;
        case MENU_LED:
            if (key == MODE_KEY_EVENT_NEXT)
            {
                alternating = 1U;
                led1 = 1U;
                led2 = 0U;
                lastFlashUs = nowUs;
            }
            else if (key == MODE_KEY_EVENT_PREV || key == MODE_KEY_EVENT_CONFIRM)
            {
                alternating = 0U;
                led1 = !led1;
                led2 = led1;
            }
            LED_Set(led1, led2);
            break;
        case MENU_EXTENSION:
            if (key == MODE_KEY_EVENT_CONFIRM) return selectedMode;
            if (key == MODE_KEY_EVENT_NEXT)
                selectedMode = selectedMode == CAR_MODE_OBSTACLE ? CAR_MODE_MANUAL : (Car_Mode_t)(selectedMode + 1);
            if (key == MODE_KEY_EVENT_PREV)
                selectedMode = selectedMode == CAR_MODE_MANUAL ? CAR_MODE_OBSTACLE : (Car_Mode_t)(selectedMode - 1);
            break;
        default:
            break;
    }
    redraw = 1U;
    return CAR_MODE_IDLE;
}

static char *Menu_ModeName(Car_Mode_t mode)
{
    switch (mode)
    {
        case CAR_MODE_MANUAL:   return "手动";
        case CAR_MODE_TRACK:    return "巡线";
        case CAR_MODE_OBSTACLE: return "避障";
        default:                return "待机";
    }
}

static char *Menu_TrackName(Track_State_t track)
{
    switch (track)
    {
        case TRACK_STATE_CENTER:     return "直行";
        case TRACK_STATE_TURN_LEFT:  return "左转";
        case TRACK_STATE_TURN_RIGHT: return "右转";
        case TRACK_STATE_CROSSROAD:  return "路口";
        case TRACK_STATE_LOST:       return "丢线";
        default:                     return "--";
    }
}

static void Menu_DrawRun(const Car_ControlState_t *state)
{
    uint16_t distance;
    const Track_SensorFrame_t *frame = &state->TrackFrame;
    OLED_ShowString(0, 0, "模式", OLED_8X16);
    OLED_ShowString(40, 0, Menu_ModeName(state->Mode), OLED_8X16);
    OLED_ShowString(0, 16, "状态", OLED_8X16);
    if (state->Mode == CAR_MODE_TRACK)
    {
        OLED_ShowString(40, 16, Menu_TrackName(state->TrackState), OLED_8X16);
        OLED_Printf(0, 32, OLED_6X8, "L>R: %u %u %u %u %u",
                    (unsigned)(frame->Left == TRACK_ACTIVE_LEVEL),
                    (unsigned)(frame->MidLeft == TRACK_ACTIVE_LEVEL),
                    (unsigned)(frame->Center == TRACK_ACTIVE_LEVEL),
                    (unsigned)(frame->MidRight == TRACK_ACTIVE_LEVEL),
                    (unsigned)(frame->Right == TRACK_ACTIVE_LEVEL));
    }
    else if (state->Mode == CAR_MODE_OBSTACLE)
    {
        OLED_ShowString(40, 16, "自动运行", OLED_8X16);
        OLED_ShowString(0, 32, "前方距离", OLED_8X16);
        if (Obstacle_Avoidance_GetFrontDistance(&distance))
            OLED_Printf(68, 36, OLED_6X8, "%u cm", (unsigned)distance);
        else
            OLED_ShowString(68, 36, "-- cm", OLED_6X8);
    }
    else
    {
        OLED_Printf(40, 16, OLED_8X16, "%u", (unsigned)state->TrackState);
    }
    if (state->Mode == CAR_MODE_OBSTACLE)
    {
        OLED_Printf(0, 48, OLED_6X8, "ENC:%ld/%ld", (long)state->Encoder.LeftTotal, (long)state->Encoder.RightTotal);
    }
    else
    {
        OLED_Printf(0, 48, OLED_6X8, "ENC:%d/%d", (int)state->SpeedLoop.LeftSpeed, (int)state->SpeedLoop.RightSpeed);
    }
    OLED_Printf(0, 56, OLED_6X8, "PWM:%d/%d", (int)state->SpeedLoop.LeftTarget, (int)state->SpeedLoop.RightTarget);
}

void Menu_Update(const Car_ControlState_t *state, uint32_t nowUs)
{
    static char *const rows[] = {"LED控制", "信息显示", "巡线功能", "拓展功能"};
    uint8_t i;
    if (page == MENU_LED && alternating && (uint32_t)(nowUs - lastFlashUs) >= 500000U)
    {
        lastFlashUs = nowUs;
        led1 = !led1;
        led2 = !led1;
        LED_Set(led1, led2);
        redraw = 1U;
    }
    if (page == MENU_INFO)
    {
        Menu_SerialTask();
        if (!redraw && displayedValue != Menu_SerialValue)
        {
            displayedValue = Menu_SerialValue;
            OLED_ClearArea(0, 32, 128, 16);
            OLED_Printf(0, 32, OLED_8X16, "%ld", (long)displayedValue);
            OLED_UpdateArea(0, 32, 128, 16);
        }
    }
    if (page == MENU_RUNNING && (uint32_t)(nowUs - lastDisplayUs) >= 100000U)
        redraw = 1U;
    if (!redraw) return;
    redraw = 0U;
    lastDisplayUs = nowUs;
    OLED_Clear();
    switch (page)
    {
        case MENU_HOME:
            for (i = 0U; i < 4U; i++) OLED_ShowString(0, 16*i, rows[i], OLED_8X16);
            OLED_ReverseArea(0, 16*selectedRow, 128, 16);
            break;
        case MENU_LED:
            OLED_Printf(0, 0, OLED_8X16, "LED1:%s", led1 ? "ON" : "OFF");
            OLED_Printf(0, 16, OLED_8X16, "LED2:%s", led2 ? "ON" : "OFF");
            break;
        case MENU_INFO:
            OLED_ShowString(0, 0, "姓名:wangyuxi", OLED_8X16);
            OLED_ShowString(0, 16, "学号:32602198", OLED_8X16);
            displayedValue = Menu_SerialValue;
            OLED_Printf(0, 32, OLED_8X16, "%ld", (long)displayedValue);
            break;
        case MENU_EXTENSION:
            OLED_ShowString(0, 0, "王豫熙", OLED_8X16);
            OLED_ShowString(0, 16, "32602198", OLED_8X16);
            OLED_ShowString(0, 32, "模式", OLED_8X16);
            OLED_ShowString(48, 32, Menu_ModeName(selectedMode), OLED_8X16);
            OLED_ShowString(0, 48, "K2选择 K3确认", OLED_8X16);
            break;
        case MENU_RUNNING:
            Menu_DrawRun(state);
            break;
    }
    OLED_Update();
}

