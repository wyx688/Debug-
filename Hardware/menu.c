#include "stm32f10x.h"                  // Device header
#include "Key.h"
#include "OLED.h"
#include "LED.h"
#include "PanelIO.h"
#include "Delay.h"
#include "Serial.h"
#include "CarBoard.h"
#include "TrackSettings.h"

uint8_t KeyNum;//用于存储键码值

/* 两级菜单共用行选择。先更新箭头，再反显整行。 */
static void drawRow(char *label, int row, int selected)
{
    int y = row * 16;
    OLED_ClearArea(0, y, 128, 16);
    OLED_ShowString(12, y, label, OLED_8X16);
    if (selected) {
        OLED_ShowChar(0, y, '>', OLED_8X16);
        OLED_ReverseArea(0, y, 128, 16);
    }
}

static void drawChoices(char *const items[], int count, int selected)
{
    int row, first = selected / 4 * 4;
    OLED_Clear();
    for (row = 0; row < 4 && first + row < count; ++row)
        drawRow(items[first + row], row, first + row == selected);
    OLED_Update();
}

static int selectItem(char *const items[], int count, int selected, int allowBack)
{
    int previous;
    drawChoices(items, count, selected);
    for (;;) {
        previous = selected;
        switch (Key_GetNum()) {
        case 1: selected = (selected + count - 1) % count; break;
        case 2: selected = (selected + 1) % count; break;
        case 3: return selected;
        case 4: if (allowBack) return -1; continue;
        default: continue;
        }
        if (previous / 4 != selected / 4) {
            drawChoices(items, count, selected);
        } else {
            drawRow(items[previous], previous % 4, 0);
            drawRow(items[selected], selected % 4, 1);
            OLED_UpdateArea(0, previous % 4 * 16, 128, 16);
            OLED_UpdateArea(0, selected % 4 * 16, 128, 16);
        }
    }
}

int menu1(void)
{
    static char *const items[] = {"LED控制", "信息显示", "巡线功能", "拓展功能"};
    return 1 + selectItem(items, 4, 0, 0);
}

static void editParameter(char *title, TrackSettingId id, char *unit)
{
    TrackParameters edited = *TrackSettings_Get();
    const TrackSettingSpec *spec = TrackSettings_Spec(id);
    char *status = "当前值";
    uint8_t key;
    uint16_t value;
    OLED_Clear();
    for (;;) {
        value = TrackSettings_Read(&edited, id);
        OLED_ClearArea(0, 0, 128, 32);
        OLED_ShowString(0, 0, title, OLED_8X16);
        if (id >= TRACK_PARAM_KP && id <= TRACK_PARAM_KD)
            OLED_Printf(80, 0, OLED_8X16, "%u.%02u", (unsigned)(value / 100U), (unsigned)(value % 100U));
        else
            OLED_Printf(80, 0, OLED_8X16, "%u", (unsigned)value);
        OLED_ShowString(0, 16, status, OLED_8X16);
        OLED_ShowString(80, 16, unit, OLED_8X16);
        OLED_ShowString(0, 32, id == TRACK_PARAM_TARGET_LAPS ? "1 -      2 +" : "1- 2+ TEST ONLY", OLED_8X16);
        OLED_ShowString(0, 48, "3 SAVE   4 BACK", OLED_8X16);
        OLED_Update();
        do { key = Key_GetNum(); } while (!key);
        if (key == 4) return;
        if (key == 3) status = TrackSettings_SaveAll(&edited) ? "已保存" : "保存失败";
        if (key == 1 && value > spec->minimum) {
            TrackSettings_Set(&edited, id, value - spec->step);
            status = "已修改";
        }
        if (key == 2 && value < spec->maximum) {
            TrackSettings_Set(&edited, id, value + spec->step);
            status = "已修改";
        }
    }
}

static void speedSettings(void)
{
    static char *const items[] = {"基础速度", "测试速度"};
    int selected = 0;
    for (;;) {
        selected = selectItem(items, 2, selected, 1);
        if (selected < 0) return;
        editParameter(items[selected], selected ? TRACK_PARAM_SPEED_TEST : TRACK_PARAM_BASE_SPEED, selected ? "LEVEL" : "CMD");
    }
}

static void lineSettings(void)
{
    static char *const items[] = {"弯道速度", "转向限幅", "转弯力度"};
    int selected = 0;
    for (;;) {
        selected = selectItem(items, 3, selected, 1);
        if (selected < 0) return;
        if (selected == 2) editParameter(items[selected], TRACK_PARAM_TURN_STRENGTH, "PCT");
        else editParameter(items[selected], selected ? TRACK_PARAM_STEER_LIMIT : TRACK_PARAM_CORNER_SPEED, "CMD");
    }
}

static void pidSettings(void)
{
    static char *const items[] = {"Kp", "Ki", "Kd"};
    int selected = 0;
    for (;;) {
        selected = selectItem(items, 3, selected, 1);
        if (selected < 0) return;
        editParameter(items[selected], (TrackSettingId)(TRACK_PARAM_KP + selected), "GAIN");
    }
}

static void recommendedSettings(void)
{
    TrackParameters parameters = *TrackSettings_Get();
    uint8_t key;
    parameters.baseSpeed = 320;
    parameters.speedTest = 540;
    parameters.cornerSpeed = 240;
    parameters.steerLimit = 265;
    parameters.turnStrength = 90;
    parameters.kp100 = 250;
    parameters.ki100 = 0;
    parameters.kd100 = 200;
    parameters.boostConfirmMs = 48;
    OLED_Clear();
    OLED_ShowString(0, 0, "TEST PRESET", OLED_8X16);
    OLED_ShowString(0, 16, "B320 T540 C240", OLED_6X8);
    OLED_ShowString(0, 24, "P2.50 D2.00 I0.00", OLED_6X8);
    OLED_ShowString(0, 32, "L265 TURN90%", OLED_6X8);
    OLED_ShowString(0, 48, "3 SAVE   4 BACK", OLED_8X16);
    OLED_Update();
    for (;;) {
        key = Key_GetNum();
        if (key == 4) return;
        if (key == 3) {
            OLED_ClearArea(0, 40, 128, 8);
            OLED_ShowString(0, 40, TrackSettings_SaveAll(&parameters) ? "SAVED" : "SAVE ERROR", OLED_6X8);
            OLED_Update();
        }
    }
}


static void otherSettings(void)
{
    static char *const items[] = {"寻线超时", "加速确认", "推荐参数"};
    int selected = 0;
    for (;;) {
        selected = selectItem(items, 3, selected, 1);
        if (selected < 0) return;
        if (selected == 2) recommendedSettings();
        else editParameter(items[selected], selected ? TRACK_PARAM_BOOST_CONFIRM_MS : TRACK_PARAM_LOST_LINE_MS, "MS");
    }
}

void menu2_line(void)
{
    static char *const items[] = {"定圈巡线", "随机巡线", "速度测试", "蓝牙遥控"};
    int selected = 0;
    for (;;) {
        selected = selectItem(items, 4, selected, 1);
        if (selected < 0) return;
        switch (selected) {
        case 0: CarMenu_RunLine(); break;
        case 1: CarMenu_RunTrack("RANDOM", (uint8_t)TrackSettings_Get()->targetLaps); break;
        case 2: CarMenu_RunSpeedTest(); break;
        case 3: CarMenu_Remote(); break;
        }
    }
}

void menu2_func(void)
{
    static char *const items[] = {"基础速度", "目标圈数", "巡线参数", "PID参数", "其他参数", "蓝牙遥控"};
    int selected = 0;
    for (;;) {
        selected = selectItem(items, 6, selected, 1);
        if (selected < 0) return;
        switch (selected) {
        case 0: speedSettings(); break;
        case 1: editParameter(items[1], TRACK_PARAM_TARGET_LAPS, "LAPS"); break;
        case 2: lineSettings(); break;
        case 3: pidSettings(); break;
        case 4: otherSettings(); break;
        case 5: CarMenu_Remote(); break;
        }
    }
}

//实践时发现，在LED的循环的时候只用阻塞，会导致按键扫描不及时，按键响应慢，所以在LED循环中加入了按键扫描函数Key_WaitScan()，在等待时间内持续扫描按键,期间按下的键码立即返回(0=超时无按键)
/*在等待时间内持续扫描按键,期间按下的键码立即返回(0=超时无按键)*/
static uint8_t Key_WaitScan(uint16_t wait_ms)
{
	uint16_t t;
	for(t = 0; t < wait_ms; t += 10)
	{
		KeyNum = Key_GetNum();
		if(KeyNum != 0)
		{
			return KeyNum;
		}
		Delay_ms(10);
	}
	return 0;
}

/* 0=常灭,1=常亮 */
void LED_SyncDisplay(uint8_t state)
{
	if (!Panel_Present()) OLED_ShowString(0,48,"Preview: no LED board",OLED_6X8);
	if(state)	//常亮
	{
		LED_On();
		OLED_ShowString(0,0,"LED1:ON ",OLED_8X16);
		OLED_ShowString(0,16,"LED2:ON ",OLED_8X16);
	}
	else		//常灭
	{
		LED_Off();
		OLED_ShowString(0,0,"LED1:OFF",OLED_8X16);
		OLED_ShowString(0,16,"LED2:OFF",OLED_8X16);
	}
	OLED_Update();	//统一刷新显存到屏幕
}

void menu2_LED(void)
{
	uint8_t led_state = 0;	//LED状态标志,0=常灭,1=常亮
	LED_Off();				//进入子菜单时默认两灯常灭
	/*初始显示*/
	OLED_Clear();
	OLED_Update();
	LED_SyncDisplay(led_state);
	while(1)
	{
		KeyNum = Key_GetNum();
		if(KeyNum == 1)//切换LED亮灭
		{
			led_state = !led_state;		//翻转状态
			LED_SyncDisplay(led_state);	//硬件与屏幕同步
		}
		if(KeyNum == 2)//LED交替闪烁
		{
			OLED_Clear();
			OLED_Update();
			while(1)
			{
				/*LED1亮,LED2灭,屏幕与硬件同步显示*/
				LED_Alternate(1);
				if (!Panel_Present()) OLED_ShowString(0,48,"Preview: no LED board",OLED_6X8);
				OLED_ShowString(0,0,"LED1:ON ",OLED_8X16);
				OLED_ShowString(0,16,"LED2:OFF",OLED_8X16);
				OLED_Update();
				if(Key_WaitScan(500) == 4)//返回键,两灯常灭后回主菜单
				{
					LED_Off();
					OLED_Clear();
					OLED_Update();
					break;
				}
				/*LED1灭,LED2亮,屏幕与硬件同步显示*/
				LED_Alternate(0);
				OLED_ShowString(0,0,"LED1:OFF",OLED_8X16);
				OLED_ShowString(0,16,"LED2:ON ",OLED_8X16);
				OLED_Update();
				if(Key_WaitScan(500) == 4)//返回键,两灯常灭后回主菜单
				{
					LED_Off();
					OLED_Clear();
					OLED_Update();
					break;
				}
			}
		}
			if(KeyNum == 4)//返回键,回到主菜单
			{
				LED_Off();	//返回前熄灭LED
				OLED_Clear();
				OLED_Update();
				return;
		}
	}
}

static int32_t Menu_SerialValue = 0;
static uint32_t Menu_SerialNumber = 0;
static uint8_t Menu_SerialActive = 0;
static uint8_t Menu_SerialNegative = 0;
static uint8_t Menu_CmdIndex = 0;
static uint8_t Menu_ResponsePending = 0;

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

void menu2_message(const char *title)
{
	int32_t CurrentValue;
	int32_t LastValue;
	Menu_CmdIndex = Menu_SerialActive = Menu_SerialNegative = Menu_ResponsePending = 0;
	Menu_SerialNumber = 0;
	Serial_Select(SERIAL_INFO);
	
	OLED_Clear();
	OLED_Update();
	/*显示二级菜单内容
	*姓名:wangyuxi
	*学号:32602198
	*a = 0
	*/
	

	OLED_ShowString(0,0,(char *)"姓名:wangyuxi",OLED_8X16);
	OLED_ShowString(0,16,"学号:32602198",OLED_8X16);
	CurrentValue = Menu_SerialValue;
	LastValue = CurrentValue;
	OLED_Printf(0,32,OLED_8X16,(char *)"%d",CurrentValue);
 
	OLED_Update();
	while(1)
	{
		Menu_SerialTask();
		CurrentValue = Menu_SerialValue;
		if(CurrentValue != LastValue)
		{
			LastValue = CurrentValue;
			OLED_ClearArea(0,32,128,16);
			OLED_Printf(0,32,OLED_8X16,(char *)"%d",CurrentValue);
			OLED_UpdateArea(0,32,128,16);
		}
		KeyNum = Key_GetNum();
		if(KeyNum == 4)//返回键,回到主菜单
		{
			OLED_Clear();
			OLED_Update();
			Serial_Select(SERIAL_IDLE);
			return;
		}
	}
}
