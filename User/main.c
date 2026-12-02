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
#include "menu.h"
#include "LED.h"
#include "Serial.h"
#include <stdio.h>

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

static void App_ResetModeRuntime(Car_ControlState_t *state, Car_Mode_t nextMode)
{
    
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
            UART_BluetoothSendText("BT:STOP\r\n");
            break;
        case BT_CMD_TRACK_MODE:
            App_ResetModeRuntime(state, CAR_MODE_TRACK);
            UART_BluetoothSendText("BT:TRACK\r\n");
            break;
        case BT_CMD_OBSTACLE_TRACK_MODE:
            App_ResetModeRuntime(state, CAR_MODE_OBSTACLE);
            UART_BluetoothSendText("BT:OBSTACLE\r\n");
            break;
        case BT_CMD_MANUAL_MODE:
            App_ResetModeRuntime(state, CAR_MODE_MANUAL);
            UART_BluetoothSendText("BT:MANUAL\r\n");
            break;
        default:
            break;
    }
}

static void App_DispatchBluetooth(Car_ControlState_t *state, Bluetooth_Message_t message)
{
    char reply[72];
    Car_Mode_t previousMode = state->Mode;
    uint8_t wasMenu = state->MenuActive;
    switch (message.command)
    {
        case BT_CMD_PING:
            UART_BluetoothSendText("PONG\r\n");
            return;
        case BT_CMD_STATUS:
        {
            static const char *const modes[] = {"IDLE", "MANUAL", "TRACK", "OBSTACLE"};
            Track_SensorFrame_t f = Track_ReadSensors();
            snprintf(reply, sizeof reply, "MODE=%s MENU=%u LINE=%u%u%u%u%u PWM=%d/%d\r\n",
                     modes[state->Mode], (unsigned)state->MenuActive,
                     (unsigned)(f.Left == TRACK_ACTIVE_LEVEL), (unsigned)(f.MidLeft == TRACK_ACTIVE_LEVEL),
                     (unsigned)(f.Center == TRACK_ACTIVE_LEVEL), (unsigned)(f.MidRight == TRACK_ACTIVE_LEVEL),
                     (unsigned)(f.Right == TRACK_ACTIVE_LEVEL),
                     (int)state->SpeedLoop.LeftTarget, (int)state->SpeedLoop.RightTarget);
            UART_BluetoothSendText(reply);
            return;
        }
        case BT_CMD_SET_A:
        case BT_CMD_GET_A:
            if (message.command == BT_CMD_SET_A) Menu_SetSerialValue(message.value);
            snprintf(reply, sizeof reply, "%ld\r\n", (long)Menu_GetSerialValue());
            UART_BluetoothSendText(reply);
            return;
        case BT_CMD_UNKNOWN:
            UART_BluetoothSendText("ERR:COMMAND\r\n");
            return;
        default:
            App_HandleBluetooth(state, message.command);
            if (wasMenu || previousMode != state->Mode) Menu_Open(MENU_RUNNING);
            return;
    }
}

static void App_ShowBootScreen(void)
{
    
    OLED_Clear();
    OLED_ShowString(24, 8,  "小车", OLED_8X16);
    OLED_ShowString(56, 8,  "菜单", OLED_8X16);
    OLED_ShowString(16, 28, "上电进入", OLED_8X16);
    OLED_ShowString(16, 48, "模式选择", OLED_8X16);
    OLED_Update();
}

static void App_HandleKey(Car_ControlState_t *state, ModeKeyEvent_t key, uint32_t nowUs)
{
    Car_Mode_t requested;
    if (key == MODE_KEY_EVENT_NONE) return;
    if (!state->MenuActive)
    {
        if (key == MODE_KEY_EVENT_BACK || key == MODE_KEY_EVENT_NEXT)
        {
            Car_Mode_t previous = state->Mode;
            App_ResetModeRuntime(state, CAR_MODE_IDLE);
            state->MenuActive = 1U;
            if (key == MODE_KEY_EVENT_BACK) Menu_Open(MENU_HOME);
            else Menu_ShowModePicker(previous);
        }
        else if (key == MODE_KEY_EVENT_CONFIRM)
        {
            App_ResetModeRuntime(state, state->Mode);
        }
        return;
    }
    requested = Menu_HandleKey(key, nowUs);
    if (requested != CAR_MODE_IDLE)
    {
        App_ResetModeRuntime(state, requested);
        Menu_Open(MENU_RUNNING);
    }
}

static void App_RunCar(Car_ControlState_t *state)
{
    if (state->Mode == CAR_MODE_MANUAL && g_BtMotionTimeoutTicks > 0U)
    {
        if (--g_BtMotionTimeoutTicks == 0U)
        {
            App_ResetModeRuntime(state, CAR_MODE_IDLE);
            UART_BluetoothSendText("BT:TIMEOUT_STOP\r\n");
        }
    }
    switch (state->Mode)
    {
        case CAR_MODE_TRACK:
            Track_Control_Run(state);
            break;
        case CAR_MODE_OBSTACLE:
            (void)Obstacle_Avoidance_Run(state);
            break;
        case CAR_MODE_MANUAL:
        case CAR_MODE_IDLE:
        default:
            state->TrackState = Track_GetState();
            MPU6050_UpdateAttitude(App_GetAttitudeDt());
            MPU6050_ReadAll(&state->Mpu6050);
            state->MpuAttitude = MPU6050_GetAttitude();
            state->Encoder = Encoder_GetSampleAndClear();
            Manual_Control_Run(state);
            break;
    }
}

int main(void)
{
    Car_ControlState_t *state;
    Bluetooth_Message_t message;
    uint32_t startUs, elapsedUs;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    Obstacle_Avoidance_BuzzerInit();
    App_AttitudeTimerInit();
    Bluetooth_Init();
    UART2_Bluetooth_Init(BLUETOOTH_BAUDRATE);
    UART_BluetoothSendText("AICAR,BT,USART3_PB10_PB11_OK\r\n");
    OLED_Init();
    UART_BluetoothSendText("AICAR,BT,OLED_OK\r\n");
    Motor_Init();
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
    LED_Init();
    ModeKeys_Init();
    Serial_Init();
    Track_Init();
    Encoder_Init();
    Ultrasonic_Init();
    Obstacle_Avoidance_Init();
    UART_BluetoothSendText("AICAR,BT,MPU_INIT\r\n");
    MPU_Init();
    UART_BluetoothSendText("AICAR,BT,MPU_OK\r\n");
    Car_Control_Init();
    state = Car_Control_GetStatePtr();
    App_ShowBootScreen();
    UART_BluetoothSendText("AICAR,BT,READY\r\n");
    Delay_ms(1200);
    Menu_Open(MENU_HOME);
    while (1)
    {
        startUs = Servo_GetTimeUs();
        Bluetooth_Task();
        App_HandleKey(state, ModeKeys_Scan(), startUs);
        while ((message = Bluetooth_Take()).command != BT_CMD_NONE)
        {
            App_DispatchBluetooth(state, message);
        }
        if (!state->MenuActive) App_RunCar(state);
        Menu_Update(state, Servo_GetTimeUs());
        elapsedUs = Servo_GetTimeUs() - startUs;
        if (elapsedUs < 20000U) Delay_us(20000U - elapsedUs);
    }
}
