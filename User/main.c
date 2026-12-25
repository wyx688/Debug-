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
 * 蓝牙遥控请在停车时再按 K3，手机选择遥控页的摇杆或方向键。回中或松手即刹车，K2 停车退出。
 * 前进且没有明显手动转向时才辅助纠偏，倒车及原地转向由手机控制。
 * 出厂提速档一圈。MPU 数据失效时自动限速。速度表见 Hardware/TrackSettings.c 和 .h。
 *
 * TIM2 内部比较和更新事件每 0.5 ms 采集一次，系统时基仍为 1 ms。
 * 前五路离驱动轴 95 mm，前中路先判是否有延伸线，两侧观察分支和折角。
 * 后四路离轴 40 mm，从左到右 X4/X3/X2/X1 = PA9/PA2/PA10/PA15，模块用 3.3 V。
 * 后排黑线低，待机 F、R 实心均为黑，直道对中通常为 00100 / 0110。
 * 两排数字输出分别按见黑时间比例加权。见 Control/LineRun.c。
 * 双排初次试车建议在“拓展功能”中先选“速度档位”里的“稳行”，“目标圈数”选“一圈”。
 * 先架空驱动轮待机查线。逐个只让 X4、X3、X2、X1 见黑，R 应依次为 1000、0100、0010、0001。
 * 发车时前排压横线，后排压纵线，车头朝行驶方向。后排不要也压在横线上。
 * 遥控和遥测协议保持不变，手机灰度位仍是前五路。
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

    /* 上电选中巡线，K3 进入。按 K1 自动发车，或再按 K3 后通过手机手动操作。 */
    Menu_Run();
    for (;;) { }
}
