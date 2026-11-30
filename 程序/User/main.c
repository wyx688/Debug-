/*
 * 模块说明：main.c
 * 主要职责：该文件实现本模块的核心逻辑与对外函数�? * 维护提示：修改行为逻辑时优先在该实现文件内保持接口语义一致�? */

#include "stm32f10x.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_tim.h"
#include "Delay.h"
#include "OLED.h"
#include "Car_Control.h"
#include "ModeKeys.h"
#include "Bluetooth.h"
#include "Track_Control.h"
#include "Manual_Control.h"
#include "y_mpu6050.h"
#include "Encoder.h"
#include "Motor.h"
#include "Servo.h"
#include "Ultrasonic.h"
#include "Obstacle_Avoidance.h"
#include "App_Config.h"
#include "Uart_Drv.h"
#include <stdio.h>

/*
 * Interview map for this file:
 * - STM32 owns mode switching and shared runtime state.
 * - The main loop refreshes inputs first, then dispatches per-mode control.
 */

/* OLED 显示字符串统一使用 UTF-8 直写，便于后续文本维护�?*/
/* 手动模式速度参数：前后保持同速，转向通过左右轮差速实现�?*/
#define MANUAL_FORWARD_SPEED     680
#define MANUAL_BACKWARD_SPEED    680
#define MANUAL_LEFT_L            (-204)
#define MANUAL_LEFT_R            306
#define MANUAL_RIGHT_L           306
#define MANUAL_RIGHT_R           (-204)
#define APP_BT_MOTION_TIMEOUT_TICKS 30U
static uint8_t g_BtMotionTimeoutTicks = 0U;

static uint32_t g_AttitudeTimerLastUs = 0U;

static void App_AttitudeTimerInit(void)
{
    Servo_Init();
    g_AttitudeTimerLastUs = Servo_GetTimeUs();
}

static float App_GetAttitudeDt(void)
{
    uint32_t nowUs = Servo_GetTimeUs();
    uint32_t elapsedUs = nowUs - g_AttitudeTimerLastUs;

    g_AttitudeTimerLastUs = nowUs;
    if (elapsedUs == 0U)
    {
        elapsedUs = 1U;
    }
    if (elapsedUs > 500000U)
    {
        elapsedUs = 500000U;
    }

    return (float)elapsedUs / 1000000.0f;
}



static void App_BluetoothSendByte(uint8_t data)
{
    uint32_t timeout = 100000U;

    while ((USART_GetFlagStatus(BLUETOOTH_USART, USART_FLAG_TXE) == RESET) && (timeout > 0U))
    {
        timeout--;
    }

    if (timeout == 0U)
    {
        return;
    }

    USART_SendData(BLUETOOTH_USART, data);
}

static void App_BluetoothSendText(const char *text)
{
    while ((text != 0) && (*text != '\0'))
    {
        App_BluetoothSendByte((uint8_t)*text);
        text++;
    }
}

static const char *App_GetModeLabel(Car_Mode_t mode)
{
    switch (mode)
    {
        case CAR_MODE_MANUAL:        return "手动";

        case CAR_MODE_TRACK:         return "巡线";

        case CAR_MODE_OBSTACLE:      return "AUTO";

        default:                     return "待机";
    }
}

/* 函数说明：读取并返回 App_GetNextMode 对应状态数据�?*/
static Car_Mode_t App_GetNextMode(Car_Mode_t mode)
{
    switch (mode)
    {
        case CAR_MODE_MANUAL:       return CAR_MODE_TRACK;
        case CAR_MODE_TRACK:        return CAR_MODE_OBSTACLE;
        case CAR_MODE_OBSTACLE:     return CAR_MODE_MANUAL;


        case CAR_MODE_IDLE:
        default:                   return CAR_MODE_MANUAL;
    }
}

/* 函数说明：设�?App_ResetModeRuntime 对应参数并立即生效�?*/
static void App_ResetModeRuntime(Car_ControlState_t *state, Car_Mode_t nextMode)
{
    /*
     * 模式切换统一复位入口�?     * 1) 清空各控制器累计量，避免跨模式状态串扰；
     * 2) 归零速度与里程统计并停车，确保切换瞬间安全；
     * 3) 同步当前模式/候选模式并退出菜单�?     */
    if (state == 0)
    {
        return;
    }

    g_BtMotionTimeoutTicks = 0U;
    state->Manual.DriveSpeed = 0;
    state->Manual.DirectLeftSpeed = 0;
    state->Manual.DirectRightSpeed = 0;
    state->Track.ErrorLast = 0;
    state->Track.ErrorIntegral = 0;
    state->Track.LastDirection = 1;
    state->Track.LostRecoverCounter = 0U;
    state->TrackState = TRACK_STATE_UNKNOWN;
    state->AttitudeAssist.YawRate = 0.0f;
    state->AttitudeAssist.RollAngle = 0.0f;
    state->AttitudeAssist.PitchAngle = 0.0f;
    state->AttitudeAssist.TurnCorrection = 0;
    state->AttitudeAssist.StabilitySuppressed = 0U;
    state->AttitudeAssist.Stage = ATT_STAGE_STOP_BRAKE;
    state->SpeedLoop.LeftSpeed = 0;
    state->SpeedLoop.RightSpeed = 0;
    state->SpeedLoop.LeftTarget = 0;
    state->SpeedLoop.RightTarget = 0;
    state->SpeedLoop.BalanceCorrection = 0;
    state->Encoder.LeftDelta = 0;
    state->Encoder.RightDelta = 0;
    state->Encoder.LeftTotal = 0;
    state->Encoder.RightTotal = 0;
    /* ͳһģʽ�л���ڣ�����״̬������ģʽ�����ͣ���������ģʽ���š�?*/
    state->Mode = nextMode;
    state->SelectedMode = nextMode;
    state->ModeConfirmed = 1U;
    state->MenuActive = 0U;

    if (nextMode == CAR_MODE_TRACK)
    {
        Track_Control_Reset(state);
    }

    Encoder_Clear();
    Motor_Stop();
    Obstacle_Avoidance_Reset();
}

/* 函数说明：实�?App_HandleBluetooth 的核心业务处理流程�?*/
static void App_HandleBluetooth(Car_ControlState_t *state, Bluetooth_Command_t cmd)
{
    state->BtCommand = cmd;
    switch (cmd)
    {
        case BT_CMD_FORWARD:
            if (state->Mode != CAR_MODE_MANUAL) App_ResetModeRuntime(state, CAR_MODE_MANUAL);
            MPU6050_ResetYaw(0.0f);
            state->Manual.DriveSpeed = MANUAL_FORWARD_SPEED;
            state->Manual.DirectLeftSpeed = 0;
            state->Manual.DirectRightSpeed = 0;
            g_BtMotionTimeoutTicks = APP_BT_MOTION_TIMEOUT_TICKS;
            break;
        case BT_CMD_BACKWARD:
            if (state->Mode != CAR_MODE_MANUAL) App_ResetModeRuntime(state, CAR_MODE_MANUAL);
            MPU6050_ResetYaw(0.0f);
            state->Manual.DriveSpeed = -MANUAL_BACKWARD_SPEED;
            state->Manual.DirectLeftSpeed = 0;
            state->Manual.DirectRightSpeed = 0;
            g_BtMotionTimeoutTicks = APP_BT_MOTION_TIMEOUT_TICKS;
            break;
        case BT_CMD_LEFT:
            if (state->Mode != CAR_MODE_MANUAL) App_ResetModeRuntime(state, CAR_MODE_MANUAL);
            state->Manual.DriveSpeed = 0;
            state->Manual.DirectLeftSpeed = MANUAL_LEFT_L;
            state->Manual.DirectRightSpeed = MANUAL_LEFT_R;
            g_BtMotionTimeoutTicks = APP_BT_MOTION_TIMEOUT_TICKS;
            break;
        case BT_CMD_RIGHT:
            if (state->Mode != CAR_MODE_MANUAL) App_ResetModeRuntime(state, CAR_MODE_MANUAL);
            state->Manual.DriveSpeed = 0;
            state->Manual.DirectLeftSpeed = MANUAL_RIGHT_L;
            state->Manual.DirectRightSpeed = MANUAL_RIGHT_R;
            g_BtMotionTimeoutTicks = APP_BT_MOTION_TIMEOUT_TICKS;
            break;
        case BT_CMD_STOP:
            App_ResetModeRuntime(state, CAR_MODE_IDLE);
            break;
        case BT_CMD_TRACK_MODE:
            App_ResetModeRuntime(state, CAR_MODE_TRACK);
            App_BluetoothSendText("BT:TRACK\r\n");
            break;
        case BT_CMD_OBSTACLE_TRACK_MODE:
            App_ResetModeRuntime(state, CAR_MODE_OBSTACLE);
            App_BluetoothSendText("BT:OBSTACLE\r\n");
            break;
        case BT_CMD_MANUAL_MODE:
            App_ResetModeRuntime(state, CAR_MODE_MANUAL);
            App_BluetoothSendText("BT:MANUAL\r\n");
            break;
        default:
            break;
    }
}
/* 函数说明：实�?App_ShowBootScreen 的核心业务处理流程�?*/
static void App_ShowBootScreen(void)
{
    /* 开机欢迎页：使用中文短语，避免再出现坏引号 */
    OLED_Clear();
    OLED_ShowString(24, 8,  "小车", OLED_8X16);
    OLED_ShowString(56, 8,  "菜单", OLED_8X16);
    OLED_ShowString(16, 28, "上电进入", OLED_8X16);
    OLED_ShowString(16, 48, "模式选择", OLED_8X16);
    OLED_Update();
}

/* 函数说明：实�?App_DrawMenuScreen 的核心业务处理流程�?*/
static void App_DrawMenuScreen(Car_ControlState_t *state)
{
    /* 菜单页：显示当前待进入模�?*/
    OLED_Clear();
    OLED_ShowString(0, 0,   "菜单", OLED_8X16);
    OLED_ShowString(48, 0,  "模式", OLED_8X16);
    OLED_ShowString(0, 20,  "当前", OLED_8X16);
    OLED_ShowString(48, 20, (char *)App_GetModeLabel(state->SelectedMode), OLED_8X16);
    OLED_ShowString(0, 40,  "进入", OLED_8X16);
    OLED_ShowString(48, 40, "确认", OLED_8X16);
    OLED_Update();
}

/* 函数说明：执�?App_DrawRunScreen 控制逻辑并输出控制量�?*/
static void App_DrawRunScreen(Car_ControlState_t *state)
{
    uint16_t frontDistance;
    uint8_t frontDistanceValid;

    if (state->Mode == CAR_MODE_OBSTACLE)
    {
        OLED_Clear();
        OLED_ShowString(0, 0, "模式", OLED_8X16);
        OLED_ShowString(40, 0, "避障", OLED_8X16);
        OLED_ShowString(0, 16, "状态", OLED_8X16);
        OLED_ShowString(40, 16, "自动运行", OLED_8X16);
        OLED_ShowString(0, 32, "前方距离", OLED_8X16);
        frontDistanceValid = Obstacle_Avoidance_GetFrontDistance(&frontDistance);
        if (frontDistanceValid != 0U)
        {
            OLED_Printf(64, 36, OLED_6X8, "%u cm", (unsigned int)frontDistance);
        }
        else
        {
            OLED_Printf(64, 36, OLED_6X8, "-- cm");
        }
        OLED_Printf(0, 48, OLED_6X8, "ENC:%d/%d",
                    (int)state->Encoder.LeftTotal,
                    (int)state->Encoder.RightTotal);
        OLED_Printf(0, 56, OLED_6X8, "PWM:%d/%d",
                    (int)state->SpeedLoop.LeftTarget,
                    (int)state->SpeedLoop.RightTarget);
    }
    else
    {
        OLED_Clear();
        OLED_ShowString(0, 0,   "模式", OLED_8X16);
        OLED_ShowString(40, 0,  (char *)App_GetModeLabel(state->Mode), OLED_8X16);
        OLED_ShowString(0, 16, "状态", OLED_8X16);
        OLED_Printf(40, 16, OLED_8X16, "%u", (unsigned int)state->TrackState);
        OLED_Printf(0, 32, OLED_6X8, "PWM:%d/%d",
                    (int)state->SpeedLoop.LeftTarget,
                    (int)state->SpeedLoop.RightTarget);
        OLED_Printf(0, 40, OLED_6X8, "ENC:%d/%d",
                    (int)state->SpeedLoop.LeftSpeed,
                    (int)state->SpeedLoop.RightSpeed);
    }
    OLED_Update();
}
static void App_UpdateScreen(void)
{
    Car_ControlState_t *state = Car_Control_GetStatePtr();
    if (state->MenuActive != 0U) App_DrawMenuScreen(state);
    else App_DrawRunScreen(state);
}

/* 函数说明：程序主入口，负责初始化并循环调度各模块任务�?*/
int main(void)
{
    Car_ControlState_t *state;
    Bluetooth_Command_t btCmd;

    ModeKeyEvent_t keyEvent;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    Obstacle_Avoidance_BuzzerInit();
    App_AttitudeTimerInit();

    UART2_Bluetooth_Init(BLUETOOTH_BAUDRATE);
    App_BluetoothSendText("AICAR,BT,USART3_PB10_PB11_OK\r\n");
    OLED_Init();
    App_BluetoothSendText("AICAR,BT,OLED_OK\r\n");




    Bluetooth_Init();

    Motor_Init();
    Track_Init();
    Encoder_Init();
    Ultrasonic_Init();
    Obstacle_Avoidance_Init();


    App_BluetoothSendText("AICAR,BT,MPU_INIT\r\n");
    MPU_Init();
    App_BluetoothSendText("AICAR,BT,MPU_OK\r\n");
    ModeKeys_Init();
    Car_Control_Init();
    App_ShowBootScreen();
    App_BluetoothSendText("AICAR,BT,READY\r\n");
    Delay_ms(1200);

    while (1)
    {
        state = Car_Control_GetStatePtr();

        Bluetooth_Task();



        /*
         * 菜单逻辑�?         * - NEXT：首次按下进入菜单，再次按下轮询切换候选模式；
         * - CONFIRM：确认当前候选模式并执行统一复位切换�?         */
        keyEvent = ModeKeys_Scan();
        if (keyEvent == MODE_KEY_EVENT_NEXT)
        {
            if (state->MenuActive == 0U)
            {
                state->MenuActive = 1U;
                state->SelectedMode = state->Mode;
                state->ModeConfirmed = 0U;
                Motor_Stop();
                Obstacle_Avoidance_Reset();
            }
            else
            {
                state->SelectedMode = App_GetNextMode(state->SelectedMode);
                state->ModeConfirmed = (uint8_t)(state->SelectedMode == state->Mode);
            }
        }
        else if (keyEvent == MODE_KEY_EVENT_CONFIRM)
        {
            App_ResetModeRuntime(state, state->SelectedMode);
        }

        /* 蓝牙控制优先级最高，在任意状态收到指令都会立即响应�?*/
        btCmd = Bluetooth_GetCommand();
        if (btCmd != BT_CMD_NONE)
        {
            App_HandleBluetooth(state, btCmd);
            Bluetooth_ClearCommand();
        }


        /* 每周期刷新感知数据快照，用于控制决策与屏幕显示�?*/
        /* Refresh the shared perception snapshot before dispatching mode logic. */

        if ((state->Mode == CAR_MODE_MANUAL) &&
            ((state->Manual.DriveSpeed != 0) || (state->Manual.DirectLeftSpeed != 0) ||
             (state->Manual.DirectRightSpeed != 0)))
        {
            if (g_BtMotionTimeoutTicks > 0U) g_BtMotionTimeoutTicks--;
            if (g_BtMotionTimeoutTicks == 0U)
            {
                App_ResetModeRuntime(state, CAR_MODE_IDLE);
                App_BluetoothSendText("BT:TIMEOUT_STOP\r\n");
            }
        }
        else
        {
            g_BtMotionTimeoutTicks = 0U;
        }

        state->TrackState = Track_GetState();

        if (state->MenuActive == 0U)        if (state->MenuActive == 0U)
        {
            /* 非菜单状态下，根据当前模式执行对应控制逻辑�?*/
            /* Main scheduler: one mode selected here, one runner executed below. */
            switch (state->Mode)
            {
                case CAR_MODE_TRACK:
                    Track_Control_Run(state);
                    break;

                case CAR_MODE_OBSTACLE:
                    /* Autonomous obstacle mode drives forward between avoidance maneuvers. */
                    (void)Obstacle_Avoidance_Run(state);
                    break;

                case CAR_MODE_MANUAL:
                case CAR_MODE_IDLE:
                default:
                    MPU6050_UpdateAttitude(App_GetAttitudeDt());
                    MPU6050_ReadAll(&state->Mpu6050);
                    state->MpuAttitude = MPU6050_GetAttitude();
                    state->Encoder = Encoder_GetSampleAndClear();
                    Manual_Control_Run(state);
                    break;
            }
        }
        else
        {
            Motor_Stop();
        }


        App_UpdateScreen();
        Delay_ms(20);
    }
}
