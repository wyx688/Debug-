#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "Key.h"
#include "menu.h"
#include "CarBoard.h"
#include "LED.h"
#include "Serial.h"
#include "Imu.h"
/**
  * 坐标轴定义：
  * 左上角为(0, 0)点
  * 横向向右为X轴，取值范围：0~127
  * 纵向向下为Y轴，取值范围：0~63
  * 
  *       0             X轴           127 
  *      .------------------------------->
  *    0 |
  *      |
  *      |
  *      |
  *  Y轴 |
  *      |
  *      |
  *      |
  *   63 |
  *      v
  * 
  */


int main(void)
{
	int menu1_flag;
	Serial_Init();
	CarBoard_Init();
	OLED_Init();
	Imu_Init();                 /* MPU6050 静止标定，失败也不影响跑车（自动退回编码器） */
	Key_Init();
	LED_Init();

	while (1)
	{
		menu1_flag = menu1();//进入一级菜单,返回选中的行号(1~4)
		switch (menu1_flag)//根据选中的行号进入对应的二级菜单
		{
        case 1: menu2_LED(); break;
        case 2: menu2_message("信息显示"); break; 
        case 3: menu2_track(); break;
        case 4: menu2_func("拓展功能"); break;
		}
		//二级菜单中按下按键4返回后,回到循环开头重新进入一级菜单
	}
}
