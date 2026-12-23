#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "Key.h"
#include "menu.h"
#include "CarBoard.h"
#include "TrackSettings.h"
#include "LED.h"
#include "Serial.h"
/*
 * 巡线功能只用一页，先静置到 MPU 显示 OK。K1 松手发车，行驶中按 K2 停车。
 * 只有两键时，长按 K1 为 K3 确认，长按 K2 为 K4 返回。
 * 从起点横线或其前约 40 mm 发车，便于计圈。无起点横线时用 K2 手动停。
 *
 * 默认速度和入环延后见 Hardware/TrackSettings.h，可在拓展功能内修改。
 * 底盘与探头的安装尺寸见 Hardware/ChassisConfig.h。
 * Control/Pilot.c 根据当前传感器决定转向，Control/Drive.c 负责双轮闭环。
 */

int main(void)
{
    Serial_Init();
    CarBoard_Init();
    TrackSettings_Init();
    OLED_Init();
    Key_Init();
    LED_Init();

    /* 各项考试共用同一份固件，上电停在四项主菜单。 */
    Menu_Run();
    for (;;) { }
}
