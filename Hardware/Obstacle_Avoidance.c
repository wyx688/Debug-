#include "Obstacle_Avoidance.h"
#include "Encoder.h"
#include "Motor.h"
#include "Servo.h"
#include "Ultrasonic.h"
#include "App_Config.h"

#define OBSTACLE_FRONT_PERIOD_US       150000U
#define OBSTACLE_FRONT_CONFIRM_COUNT   3U
#define OBSTACLE_ALARM_PULSE_US        150000U
#define OBSTACLE_SERVO_DWELL_US        1000000U
#define OBSTACLE_SERVO_CENTER_DEG      180U
#define OBSTACLE_SERVO_MAX_DEG         360U
#define OBSTACLE_NO_ECHO_CLEAR_CM      200U
#define OBSTACLE_REVERSE_TIME_US       350000U
#define OBSTACLE_REVERSE_PWM           220
#define OBSTACLE_TURN_TIMEOUT_US       3600000U
#define OBSTACLE_BYPASS_MAX_US         3000000U
#define OBSTACLE_BYPASS_MIN_DISTANCE_TENTHS_MM 2500U
#define OBSTACLE_RECOVER_SETTLE_US     200000U
#define OBSTACLE_BLOCKED_RESCAN_US     350000U
#define OBSTACLE_FRONT_CLEAR_CM        45U
#define OBSTACLE_CRUISE_PWM             230
#define OBSTACLE_TURN_PWM              240
#define OBSTACLE_BYPASS_PWM            250
#define OBSTACLE_ENCODER_PPR            13U
#define OBSTACLE_MOTOR_GEAR_RATIO       20U
#define OBSTACLE_ENCODER_EDGE_COUNT     2U
#define OBSTACLE_WHEEL_DIAMETER_TENTHS_MM 480U
#define OBSTACLE_WHEEL_TRACK_TENTHS_MM  1449U
#define OBSTACLE_ENCODER_COUNTS_PER_WHEEL_REV \
    (OBSTACLE_ENCODER_PPR * OBSTACLE_MOTOR_GEAR_RATIO * OBSTACLE_ENCODER_EDGE_COUNT)
#define OBSTACLE_BYPASS_TARGET_TICKS \
    ((OBSTACLE_ENCODER_COUNTS_PER_WHEEL_REV * OBSTACLE_BYPASS_MIN_DISTANCE_TENTHS_MM * 113U + \
      (355U * OBSTACLE_WHEEL_DIAMETER_TENTHS_MM) / 2U) / \
     (355U * OBSTACLE_WHEEL_DIAMETER_TENTHS_MM))
/* Field calibration: the theoretical 90-degree count produced about 45 degrees on this car. */
#define OBSTACLE_TURN_EMPIRICAL_SCALE   2U
#define OBSTACLE_TURN_TARGET_TICKS_PER_WHEEL \
    (OBSTACLE_TURN_EMPIRICAL_SCALE * \
     ((OBSTACLE_ENCODER_COUNTS_PER_WHEEL_REV * OBSTACLE_WHEEL_TRACK_TENTHS_MM + \
      (4U * OBSTACLE_WHEEL_DIAMETER_TENTHS_MM) / 2U) / \
     (4U * OBSTACLE_WHEEL_DIAMETER_TENTHS_MM)))
#define OBSTACLE_TURN_TARGET_TICKS_TOTAL \
    (2U * OBSTACLE_TURN_TARGET_TICKS_PER_WHEEL)

typedef enum
{
    OA_STATE_IDLE = 0,
    OA_STATE_REVERSE,
    OA_STATE_SCAN_SWEEP,
    OA_STATE_SCAN_DECIDE,
    OA_STATE_SCAN_RETURN_FRONT,
    OA_STATE_TURN_AWAY,
    OA_STATE_BYPASS,
    OA_STATE_TURN_BACK,
    OA_STATE_RECOVER,
    OA_STATE_COMPLETE_STOP,
    OA_STATE_BLOCKED
} Obstacle_State_t;

static Obstacle_State_t g_ObstacleState = OA_STATE_IDLE;
static int8_t g_ObstacleDirection = 0;
static int8_t g_CurrentTurnDirection = 0;
static uint8_t g_ObstacleClearCount = 0U;
static uint16_t g_LeftDistanceCm = 0U;
static uint16_t g_RightDistanceCm = 0U;
static uint16_t g_FrontDistanceCm = 999U;
static uint8_t g_FrontDistanceValid = 0U;
static uint8_t g_FrontObstacleCount = 0U;
static uint32_t g_ObstacleDeadlineUs = 0U;
static uint32_t g_NextFrontReadUs = 0U;
static uint16_t g_ScanAngleDeg = 0U;
static uint32_t g_BuzzerAlarmUntilUs = 0U;
static uint8_t g_HasFrontReadDeadline = 0U;
static uint8_t g_BuzzerAlarmActive = 0U;
static uint8_t g_ObstacleAlarmLatched = 0U;

static uint8_t Obstacle_ReadDistance(uint16_t *distanceCm);

void Obstacle_Avoidance_BuzzerInit(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(BUZZER_GPIO_CLK, ENABLE);
    /* Preload inactive-high before switching PA3 to push-pull output. */
    GPIO_SetBits(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN);
    gpio.GPIO_Pin = BUZZER_GPIO_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(BUZZER_GPIO_PORT, &gpio);
    GPIO_SetBits(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN);
}

static void Obstacle_BuzzerOn(void)
{
    GPIO_ResetBits(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN);
}

static void Obstacle_BuzzerOff(void)
{
    GPIO_SetBits(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN);
}

static uint8_t Obstacle_TimeReached(uint32_t nowUs, uint32_t deadlineUs)
{
    return ((int32_t)(nowUs - deadlineUs) >= 0) ? 1U : 0U;
}

static void Obstacle_ScanSample(void)
{
    uint16_t distanceCm;
    Ultrasonic_Result_t result;

    (void)Ultrasonic_GetDistance();
    result = Ultrasonic_GetResult();
    distanceCm = (result.Valid != 0U) ?
                 result.Distance : OBSTACLE_NO_ECHO_CLEAR_CM;
    /* Servo mounting is reversed: 360 deg points left, 0 deg points right. */
    if (g_ScanAngleDeg > OBSTACLE_SERVO_CENTER_DEG)
    {
        if (distanceCm > g_LeftDistanceCm)
        {
            g_LeftDistanceCm = distanceCm;
        }
    }
    else if (g_ScanAngleDeg < OBSTACLE_SERVO_CENTER_DEG)
    {
        if (distanceCm > g_RightDistanceCm)
        {
            g_RightDistanceCm = distanceCm;
        }
    }
    else
    {
        g_FrontDistanceValid = result.Valid;
        g_FrontDistanceCm = (result.Valid != 0U) ? result.Distance : 999U;
    }
}

static uint8_t Obstacle_ReadDistance(uint16_t *distanceCm)
{
    Ultrasonic_Result_t result;

    (void)Ultrasonic_GetDistance();
    result = Ultrasonic_GetResult();
    if ((result.Valid == 0U) || (distanceCm == 0))
    {
        return 0U;
    }
    *distanceCm = result.Distance;
    return 1U;
}

static void Obstacle_SetDrive(Car_ControlState_t *state, int16_t left, int16_t right)
{
    Encoder_Sample_t sample;

    sample = Encoder_GetSampleAndClear();
    state->Encoder = sample;
    state->SpeedLoop.LeftSpeed = (sample.LeftDelta < 0) ? (int16_t)(-sample.LeftDelta) : sample.LeftDelta;
    state->SpeedLoop.RightSpeed = (sample.RightDelta < 0) ? (int16_t)(-sample.RightDelta) : sample.RightDelta;
    state->SpeedLoop.LeftTarget = left;
    state->SpeedLoop.RightTarget = right;
    state->SpeedLoop.BalanceCorrection = 0;
    Motor_SetSpeed(left, right);
}

static void Obstacle_Stop(Car_ControlState_t *state)
{
    Obstacle_SetDrive(state, 0, 0);
    Motor_Stop();
}

static void Obstacle_StartScan(Car_ControlState_t *state, uint32_t nowUs)
{
    Obstacle_Stop(state);
    g_ObstacleState = OA_STATE_SCAN_SWEEP;
    g_ScanAngleDeg = OBSTACLE_SERVO_MAX_DEG;
    g_ObstacleDeadlineUs = nowUs + OBSTACLE_SERVO_DWELL_US;
    g_LeftDistanceCm = 0U;
    g_RightDistanceCm = 0U;
    g_ObstacleDirection = 0;
    g_FrontObstacleCount = 0U;
    Servo_SetAngle((int16_t)g_ScanAngleDeg);
}

static void Obstacle_StartReverse(Car_ControlState_t *state, uint32_t nowUs)
{
    g_LeftDistanceCm = 0U;
    g_ObstacleState = OA_STATE_REVERSE;
    g_ObstacleDeadlineUs = nowUs + OBSTACLE_REVERSE_TIME_US;
    Obstacle_SetDrive(state, -OBSTACLE_REVERSE_PWM, -OBSTACLE_REVERSE_PWM);
}

static void Obstacle_ApplyPivot(Car_ControlState_t *state, int8_t direction)
{
    if (direction < 0)
    {
        Obstacle_SetDrive(state, -OBSTACLE_TURN_PWM, OBSTACLE_TURN_PWM);
    }
    else
    {
        Obstacle_SetDrive(state, OBSTACLE_TURN_PWM, -OBSTACLE_TURN_PWM);
    }
}

static void Obstacle_StartPivot(Car_ControlState_t *state, int8_t direction, uint32_t nowUs)
{
    g_CurrentTurnDirection = direction;
    Encoder_Clear();
    state->Encoder.LeftDelta = 0;
    state->Encoder.RightDelta = 0;
    state->Encoder.LeftTotal = 0;
    state->Encoder.RightTotal = 0;
    g_ObstacleDeadlineUs = nowUs + OBSTACLE_TURN_TIMEOUT_US;
    Obstacle_ApplyPivot(state, direction);
}

/* 0=still turning, 1=relative encoder angle reached, 2=encoder turn timed out. */
static uint8_t Obstacle_PivotStep(Car_ControlState_t *state, uint32_t nowUs)
{
    Encoder_Sample_t sample;
    int32_t leftTicks;
    int32_t rightTicks;

    sample = Encoder_GetSampleAndClear();
    state->Encoder = sample;
    state->SpeedLoop.LeftSpeed = (sample.LeftDelta < 0) ?
                                 (int16_t)(-sample.LeftDelta) : sample.LeftDelta;
    state->SpeedLoop.RightSpeed = (sample.RightDelta < 0) ?
                                  (int16_t)(-sample.RightDelta) : sample.RightDelta;
    leftTicks = sample.LeftTotal;
    rightTicks = sample.RightTotal;
    if (leftTicks < 0) leftTicks = -leftTicks;
    if (rightTicks < 0) rightTicks = -rightTicks;

    if ((leftTicks >= (int32_t)((OBSTACLE_TURN_TARGET_TICKS_PER_WHEEL * 3U) / 4U)) &&
        (rightTicks >= (int32_t)((OBSTACLE_TURN_TARGET_TICKS_PER_WHEEL * 3U) / 4U)) &&
        ((leftTicks + rightTicks) >= (int32_t)OBSTACLE_TURN_TARGET_TICKS_TOTAL))
    {
        return 1U;
    }

    if (Obstacle_TimeReached(nowUs, g_ObstacleDeadlineUs) != 0U)
    {
        return 2U;
    }

    Obstacle_ApplyPivot(state, g_CurrentTurnDirection);
    return 0U;
}

void Obstacle_Avoidance_Init(void)
{
    Obstacle_BuzzerOff();
    g_ObstacleState = OA_STATE_IDLE;
    g_ObstacleDirection = 0;
    g_CurrentTurnDirection = 0;
    g_ObstacleClearCount = 0U;
    g_LeftDistanceCm = 0U;
    g_RightDistanceCm = 0U;
    g_FrontDistanceCm = 999U;
    g_FrontDistanceValid = 0U;
    g_FrontObstacleCount = 0U;
    g_BuzzerAlarmUntilUs = 0U;
    g_BuzzerAlarmActive = 0U;
    g_ObstacleAlarmLatched = 0U;
    g_ObstacleDeadlineUs = 0U;
    g_NextFrontReadUs = 0U;
    g_HasFrontReadDeadline = 0U;
    Servo_SetAngle(OBSTACLE_SERVO_CENTER_DEG);
}

void Obstacle_Avoidance_Reset(void)
{
    Obstacle_BuzzerOff();
    g_ObstacleState = OA_STATE_IDLE;
    g_ObstacleDirection = 0;
    g_CurrentTurnDirection = 0;
    g_ObstacleClearCount = 0U;
    g_LeftDistanceCm = 0U;
    g_RightDistanceCm = 0U;
    g_FrontDistanceCm = 999U;
    g_FrontDistanceValid = 0U;
    g_FrontObstacleCount = 0U;
    g_BuzzerAlarmUntilUs = 0U;
    g_BuzzerAlarmActive = 0U;
    g_ObstacleAlarmLatched = 0U;
    g_ObstacleDeadlineUs = 0U;
    g_NextFrontReadUs = 0U;
    g_HasFrontReadDeadline = 0U;
    Servo_SetAngle(OBSTACLE_SERVO_CENTER_DEG);
}

uint8_t Obstacle_Avoidance_GetFrontDistance(uint16_t *distanceCm)
{
    if ((distanceCm == 0) || (g_FrontDistanceValid == 0U))
    {
        return 0U;
    }
    *distanceCm = g_FrontDistanceCm;
    return 1U;
}

uint8_t Obstacle_Avoidance_Run(Car_ControlState_t *state)
{
    uint32_t nowUs;
    uint16_t distanceCm;
    uint8_t valid;
    int32_t bypassLeftTicks;
    int32_t bypassRightTicks;
    uint8_t bypassDistanceReached;

    if ((state == 0) || (state->Mode != CAR_MODE_OBSTACLE))
    {
        return 0U;
    }

    nowUs = Servo_GetTimeUs();
    if ((g_BuzzerAlarmActive != 0U) &&
        (Obstacle_TimeReached(nowUs, g_BuzzerAlarmUntilUs) != 0U))
    {
        Obstacle_BuzzerOff();
        g_BuzzerAlarmActive = 0U;
    }

    switch (g_ObstacleState)
    {
        case OA_STATE_IDLE:
            if ((g_HasFrontReadDeadline != 0U) &&
                (Obstacle_TimeReached(nowUs, g_NextFrontReadUs) == 0U))
            {
                Obstacle_Stop(state);
                return 1U;
            }
            Servo_SetAngle(OBSTACLE_SERVO_CENTER_DEG);
            valid = Obstacle_ReadDistance(&distanceCm);
            g_FrontDistanceValid = valid;
            g_FrontDistanceCm = (valid != 0U) ? distanceCm : 999U;
            g_HasFrontReadDeadline = 1U;
            g_NextFrontReadUs = Servo_GetTimeUs() + OBSTACLE_FRONT_PERIOD_US;
            if ((valid != 0U) && (distanceCm <= ULTRASONIC_TURN_DISTANCE_CM))
            {
                if (g_FrontObstacleCount < OBSTACLE_FRONT_CONFIRM_COUNT)
                {
                    g_FrontObstacleCount++;
                }
                if (g_FrontObstacleCount >= OBSTACLE_FRONT_CONFIRM_COUNT)
                {
                    g_FrontObstacleCount = 0U;
                    if (g_ObstacleAlarmLatched == 0U)
                    {
                        Obstacle_BuzzerOn();
                        g_BuzzerAlarmActive = 1U;
                        g_BuzzerAlarmUntilUs = Servo_GetTimeUs() + OBSTACLE_ALARM_PULSE_US;
                        g_ObstacleAlarmLatched = 1U;
                    }
                    Obstacle_StartReverse(state, Servo_GetTimeUs());
                    state->TrackState = TRACK_STATE_LOST;
                    return 1U;
                }
            }
            else
            {
                g_FrontObstacleCount = 0U;
                g_ObstacleAlarmLatched = 0U;
            }
            Obstacle_Stop(state);
            return 1U;

        case OA_STATE_REVERSE:
            if (Obstacle_TimeReached(nowUs, g_ObstacleDeadlineUs) == 0U)
            {
                Obstacle_SetDrive(state, -OBSTACLE_REVERSE_PWM, -OBSTACLE_REVERSE_PWM);
                return 1U;
            }
            Obstacle_Stop(state);
            Obstacle_StartScan(state, Servo_GetTimeUs());
            return 1U;

        case OA_STATE_SCAN_SWEEP:
            Obstacle_Stop(state);
            if (Obstacle_TimeReached(nowUs, g_ObstacleDeadlineUs) == 0U)
            {
                return 1U;
            }
            Obstacle_ScanSample();
            if (g_ScanAngleDeg == OBSTACLE_SERVO_MAX_DEG)
            {
                g_ScanAngleDeg = OBSTACLE_SERVO_CENTER_DEG;
                Servo_SetAngle((int16_t)g_ScanAngleDeg);
                g_ObstacleDeadlineUs = Servo_GetTimeUs() + OBSTACLE_SERVO_DWELL_US;
                return 1U;
            }
            if (g_ScanAngleDeg == OBSTACLE_SERVO_CENTER_DEG)
            {
                g_ScanAngleDeg = 0U;
                Servo_SetAngle((int16_t)g_ScanAngleDeg);
                g_ObstacleDeadlineUs = Servo_GetTimeUs() + OBSTACLE_SERVO_DWELL_US;
                return 1U;
            }
            g_ObstacleState = OA_STATE_SCAN_DECIDE;
            return 1U;

        case OA_STATE_SCAN_DECIDE:
            Obstacle_Stop(state);
            if ((g_LeftDistanceCm == 0U) && (g_RightDistanceCm == 0U))
            {
                g_ObstacleDirection = 0;
            }
            else
            {
                g_ObstacleDirection = (g_LeftDistanceCm > g_RightDistanceCm) ? -1 : 1;
            }
            Servo_SetAngle(OBSTACLE_SERVO_CENTER_DEG);
            g_ObstacleState = OA_STATE_SCAN_RETURN_FRONT;
            g_ObstacleDeadlineUs = Servo_GetTimeUs() + OBSTACLE_SERVO_DWELL_US;
            return 1U;

        case OA_STATE_SCAN_RETURN_FRONT:
            Obstacle_Stop(state);
            if (Obstacle_TimeReached(nowUs, g_ObstacleDeadlineUs) == 0U)
            {
                return 1U;
            }
            if (g_ObstacleDirection == 0)
            {
                g_ObstacleState = OA_STATE_BLOCKED;
                g_ObstacleDeadlineUs = Servo_GetTimeUs() + OBSTACLE_BLOCKED_RESCAN_US;
                return 1U;
            }
            Obstacle_StartPivot(state, g_ObstacleDirection, Servo_GetTimeUs());
            g_ObstacleState = OA_STATE_TURN_AWAY;
            return 1U;

        case OA_STATE_TURN_AWAY:
            valid = Obstacle_PivotStep(state, nowUs);
            if (valid == 0U)
            {
                return 1U;
            }
            Obstacle_Stop(state);
            if (valid == 2U)
            {
                g_ObstacleState = OA_STATE_BLOCKED;
                g_ObstacleDeadlineUs = Servo_GetTimeUs() + OBSTACLE_BLOCKED_RESCAN_US;
                return 1U;
            }
            g_ObstacleState = OA_STATE_BYPASS;
            g_ObstacleDeadlineUs = Servo_GetTimeUs() + OBSTACLE_BYPASS_MAX_US;
            g_NextFrontReadUs = Servo_GetTimeUs();
            g_ObstacleClearCount = 0U;
            Encoder_Clear();
            state->Encoder.LeftDelta = 0;
            state->Encoder.RightDelta = 0;
            state->Encoder.LeftTotal = 0;
            state->Encoder.RightTotal = 0;
            return 1U;

        case OA_STATE_BYPASS:
            Obstacle_SetDrive(state, OBSTACLE_BYPASS_PWM, OBSTACLE_BYPASS_PWM);
            bypassLeftTicks = state->Encoder.LeftTotal;
            bypassRightTicks = state->Encoder.RightTotal;
            if (bypassLeftTicks < 0) bypassLeftTicks = -bypassLeftTicks;
            if (bypassRightTicks < 0) bypassRightTicks = -bypassRightTicks;
            bypassDistanceReached =
                ((bypassLeftTicks + bypassRightTicks) >= (int32_t)(2U * OBSTACLE_BYPASS_TARGET_TICKS)) ? 1U : 0U;
            if (Obstacle_TimeReached(nowUs, g_NextFrontReadUs) != 0U)
            {
                valid = Obstacle_ReadDistance(&distanceCm);
                g_NextFrontReadUs = Servo_GetTimeUs() + OBSTACLE_FRONT_PERIOD_US;
                if ((bypassDistanceReached != 0U) &&
                    (valid != 0U) && (distanceCm >= OBSTACLE_FRONT_CLEAR_CM))
                {
                    if (g_ObstacleClearCount < 2U)
                    {
                        g_ObstacleClearCount++;
                    }
                }
                else
                {
                    g_ObstacleClearCount = 0U;
                }
                g_FrontDistanceValid = valid;
                g_FrontDistanceCm = (valid != 0U) ? distanceCm : 999U;
            }
            if (g_ObstacleClearCount >= 2U)
            {
                Obstacle_Stop(state);
                Obstacle_StartPivot(state, (int8_t)-g_ObstacleDirection, Servo_GetTimeUs());
                g_ObstacleState = OA_STATE_TURN_BACK;
            }
            else if (Obstacle_TimeReached(nowUs, g_ObstacleDeadlineUs) != 0U)
            {
                Obstacle_Stop(state);
                g_ObstacleState = OA_STATE_BLOCKED;
                g_ObstacleDeadlineUs = Servo_GetTimeUs() + OBSTACLE_BLOCKED_RESCAN_US;
            }
            return 1U;

        case OA_STATE_TURN_BACK:
            valid = Obstacle_PivotStep(state, nowUs);
            if (valid == 0U)
            {
                return 1U;
            }
            Obstacle_Stop(state);
            if (valid == 2U)
            {
                g_ObstacleState = OA_STATE_BLOCKED;
                g_ObstacleDeadlineUs = Servo_GetTimeUs() + OBSTACLE_BLOCKED_RESCAN_US;
                return 1U;
            }
            g_ObstacleState = OA_STATE_RECOVER;
            g_ObstacleDeadlineUs = Servo_GetTimeUs() + OBSTACLE_RECOVER_SETTLE_US;
            return 1U;

        case OA_STATE_RECOVER:
            Obstacle_Stop(state);
            Servo_SetAngle(OBSTACLE_SERVO_CENTER_DEG);
            if (Obstacle_TimeReached(nowUs, g_ObstacleDeadlineUs) != 0U)
            {
                g_ObstacleState = OA_STATE_COMPLETE_STOP;
                Obstacle_BuzzerOff();
            }
            return 1U;

        case OA_STATE_COMPLETE_STOP:
            Obstacle_Stop(state);
            Servo_SetAngle(OBSTACLE_SERVO_CENTER_DEG);
            Obstacle_BuzzerOff();
            return 1U;

        case OA_STATE_BLOCKED:
            Obstacle_Stop(state);
            if (Obstacle_TimeReached(nowUs, g_ObstacleDeadlineUs) != 0U)
            {
                Servo_SetAngle(OBSTACLE_SERVO_CENTER_DEG);
                valid = Obstacle_ReadDistance(&distanceCm);
                g_FrontDistanceValid = valid;
                g_FrontDistanceCm = (valid != 0U) ? distanceCm : 999U;
                if ((valid != 0U) && (distanceCm > ULTRASONIC_TURN_DISTANCE_CM))
                {
                    g_ObstacleState = OA_STATE_IDLE;
                    g_FrontObstacleCount = 0U;
                    g_ObstacleAlarmLatched = 0U;
                    Obstacle_BuzzerOff();
                    g_NextFrontReadUs = Servo_GetTimeUs() + OBSTACLE_FRONT_PERIOD_US;
                    g_HasFrontReadDeadline = 1U;
                }
                else
                {
                    g_ObstacleDeadlineUs = Servo_GetTimeUs() + OBSTACLE_BLOCKED_RESCAN_US;
                }
                return 1U;
            }
            return 1U;

        default:
            g_ObstacleState = OA_STATE_IDLE;
            g_ObstacleDirection = 0;
            return 0U;
    }
}
