#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "Key.h"
#include "menu.h"
#include "CarBoard.h"
#include "TrackSettings.h"
#include "PanelIO.h"
#include "Serial.h"
/*
 * 巡线功能只用一页，先静置到 MPU 显示 OK。K1 松手发车，行驶中按 K2 停车。
 * 只有两键时，长按 K1 为 K3 确认，长按 K2 为 K4 返回。
 * 五路探头压在起点横线上发车。X 记录十字穿越次数，R 记录出环次数，停车后 G 记录通过断路的次数。
 *
 * 拓展功能保留速度档位、目标圈数和恢复默认。K3 确认保存，K4 取消。
 * 默认提速档，稳行档保留低速版的巡线参数。MPU 无有效数据时自动限速。
 * 速度表见 Hardware/TrackSettings.c，LINE_DEFAULTS 在同名头文件。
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
    Panel_Init();

    /* 上电选中巡线，K3 进入。只有按 K1 发车后才启动车轮。 */
    Menu_Run();
    for (;;) { }
}
