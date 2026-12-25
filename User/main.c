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
 * 操作
 * K1 / K2 上下选择或减加数值，K3 确认，K4 返回。双键板长按 K1 / K2 对应 K3 / K4。
 * 进入巡线后保持静止，等 MPU 显示 OK。探头压起点线，短按 K1 松手发车。
 * 待机按 K2 校准，K3 切换蓝牙手控。行驶时 K2 急停。X / R / G 表示十字、出环、断路次数。
 *
 * 拓展功能中可单独设档位和圈数。自定义调节中 K3 暂存单项，K4 取消本项。
 * 改完回到上一级，选“保存并启用”再按 K3。掉电记忆，切换预设不会覆盖自定义值。
 * 速度单位 mm/s，占空上限为正向 PWM 上限。Kp、Kd 为巡线基准系数的百分比，
 * Ki 为积分强度，设为 0 即关闭。转弯力度只改变折弯时的转向请求。
 * 蓝牙遥控请在停车时再按 K3，手机选择遥控。松手即刹车，K2 停车退出。
 * 前进且没有明显手动转向时才辅助纠偏，倒车及原地转向由手机控制。
 * 出厂提速档一圈。MPU 数据失效时自动限速。速度表见 Hardware/TrackSettings.c 和 .h。
 *
 * TIM2 内部比较和更新事件每 0.5 ms 采集一次，系统时基仍为 1 ms。
 * 五路数字输出按见黑时间比例估计窄线位置，不采集 ADC 电压。见 Control/LineRun.c。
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
