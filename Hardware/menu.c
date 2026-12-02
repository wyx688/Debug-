#include "stm32f10x.h"                  // Device header
#include "Key.h"
#include "OLED.h"
#include "LED.h"
#include "PanelIO.h"
#include "Delay.h"
#include "Serial.h"
#include "CarBoard.h"
#include "Param.h"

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

static int selectItem(char *const items[], int selected, int allowBack)
{
    int row, previous;
    OLED_Clear();
    for (row = 0; row < 4; ++row) drawRow(items[row], row, row == selected);
    OLED_Update();
    for (;;) {
        previous = selected;
        switch (Key_GetNum()) {
        case 1: selected = (selected + 3) % 4; break;
        case 2: selected = (selected + 1) % 4; break;
        case 3: return selected;
        case 4: if (allowBack) return -1; continue;
        default: continue;
        }
        drawRow(items[previous], previous, 0);
        drawRow(items[selected], selected, 1);
        OLED_UpdateArea(0, previous * 16, 128, 16);
        OLED_UpdateArea(0, selected * 16, 128, 16);
    }
}

int menu1(void)
{
    static char *const items[] = {"LED控制", "信息显示", "巡线功能", "拓展功能"};
    return 1 + selectItem(items, 0, 0);
}

/* 参数行：左边标题，右边数值；选中时画箭头并整行反显。 */
static void drawParamRow(uint8_t row, uint8_t selected, char *label, unsigned value)
{
    int y = row * 16;
    OLED_ClearArea(0, y, 128, 16);
    OLED_ShowString(12, y, label, OLED_8X16);
    OLED_Printf(52, y, OLED_8X16, "%u", value);
    if (selected) {
        OLED_ShowChar(0, y, '>', OLED_8X16);
        OLED_ReverseArea(0, y, 128, 16);
    }
    OLED_UpdateArea(0, y, 128, 16);
}

static void drawParamPage(char *title, uint8_t sel)
{
    OLED_ClearArea(0, 0, 128, 16);
    OLED_ShowString(0, 0, title, OLED_8X16);
    OLED_UpdateArea(0, 0, 128, 16);
    drawParamRow(1, sel == 0, "速度", Param_GetSpeed());
    drawParamRow(2, sel == 1, "圈数", Param_GetLaps());
}

/* 拓展功能：参数掉电保存（赛题 6.2）。
   K1 切换参数项，K2 改值，K3 存进 Flash，K4 返回。 */
void menu2_func(const char *title)
{
    uint8_t sel = 0;
    uint8_t key;
    uint32_t now;
    uint32_t hintUntil = 0;

    Serial_Select(SERIAL_IDLE);
    OLED_Clear();
    OLED_ShowString(0, 48, "2改 3存 4退出", OLED_8X16);
    OLED_Update();
    drawParamPage((char *)title, sel);

    for (;;)
    {
        now = CarBoard_Millis();
        if (hintUntil != 0U && (int32_t)(now - hintUntil) >= 0)
        {
            hintUntil = 0;
            OLED_ClearArea(0, 48, 128, 16);
            OLED_ShowString(0, 48, "2改 3存 4退出", OLED_8X16);
            OLED_UpdateArea(0, 48, 128, 16);
        }
        key = Key_GetNum();
        if (key == 1)
        {
            sel = (uint8_t)(sel ^ 1U);
            drawParamPage((char *)title, sel);
        }
        else if (key == 2)
        {
            if (sel == 0)
            {
                uint16_t speed = (uint16_t)(Param_GetSpeed() + PARAM_SPEED_STEP);
                if (speed > PARAM_SPEED_MAX) speed = PARAM_SPEED_MIN;
                Param_SetSpeed(speed);
            }
            else
            {
                uint8_t laps = (uint8_t)(Param_GetLaps() + 1U);
                if (laps > PARAM_LAPS_MAX) laps = PARAM_LAPS_MIN;
                Param_SetLaps(laps);
            }
            drawParamPage((char *)title, sel);
        }
        else if (key == 3)
        {
            OLED_ClearArea(0, 48, 128, 16);
            OLED_ShowString(0, 48, Param_Save() ? "已保存 断电不丢" : "保存失败", OLED_8X16);
            OLED_UpdateArea(0, 48, 128, 16);
            hintUntil = CarBoard_Millis() + 1500U;
            if (hintUntil == 0U) hintUntil = 1U;
        }
        else if (key == 4)
        {
            OLED_Clear();
            OLED_Update();
            return;
        }
    }
}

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
