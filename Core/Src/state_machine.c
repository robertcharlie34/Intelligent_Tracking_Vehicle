#include "state_machine.h"
#include "pid_speed.h"
#include "pid_line.h"
#include "pid_angle.h"
#include "Gray_Sensor.h"
#include "vision.h"
#include "buzzer.h"
#include <math.h>

/* 外部变量 */
extern float current_yaw;

/* ===== 巡线参数 ===== */
#define BASE_SPEED          25.0f   /* 巡线基础速度 */
#define ALIGN_SPEED         12.0f   /* 对齐时慢速 */
#define ALIGN_TICKS         50      /* 起步慢速对齐周期数 */
#define LINE_CENTER_BIAS    0.0f    /* 巡线中心补偿 */

/* ===== 停止线确认 ===== */
#define STOP_CONFIRM_TICKS  10      /* 连续检测到停止线的周期数 */

/* ===== 计时巡线参数 ===== */
#define TIME_MIN_MS         5000U   /* 最短 5 秒 */
#define TIME_MAX_MS         10000U  /* 最长 10 秒 */
#define TIME_STEP_MS        500U    /* 每次按键调整 0.5 秒 */
#define TIME_DEFAULT_MS     7500U   /* 默认 7.5 秒 */

/* ===== 追球参数 ===== */
#define BALL_SEARCH_SPEED   10.0f   /* 搜索球时原地旋转速度 */
#define BALL_APPROACH_SPEED 15.0f   /* 接近球时前进速度 */
#define BALL_CENTER_DEAD    20      /* 球心 X 偏差死区（像素） */
#define BALL_STOP_RADIUS    50      /* 停车时球半径阈值（对应约 10cm） */
#define BALL_KP             0.1f    /* 追球转向比例系数 */
#define BALL_STOP_CONFIRM   20      /* 连续检测到球在停车距离的周期数 */

/* ===== 舵机参数（如需摄像头转向） ===== */
/* 本方案 K230 固定安装，不需要舵机 */

/* ===== 当前状态函数指针 ===== */
void (*Current_State)(void);

/* ===== 按键事件 ===== */
static uint8_t k1_event;
static uint8_t k2_event;
static uint8_t k3_event;

/* ===== 比赛上下文 ===== */
static struct {
    uint8_t  mode;              /* 当前模式 1~5 */
    uint8_t  app_state;         /* 应用状态 */
    uint16_t time_setting_ms;   /* 计时模式设定时间（ms） */
    uint32_t start_tick;        /* 启动时的系统时间 */
    uint32_t elapsed_ms;        /* 已用时间 */
    int      stop_confirm;      /* 停止线确认计数 */
    int      align_timer;       /* 对齐计时器 */
    int      ball_stop_confirm; /* 追球停车确认计数 */
} car;

/* ===== 状态函数声明 ===== */
void State_Idle(void);
static void State_FollowLine(void);
static void State_TimedFollow(void);
static void State_DebugSensors(void);
static void State_SearchBall(void);
static void State_ApproachBall(void);
static void State_BallReached(void);

/* ===== 状态机初始化 ===== */
void State_Machine_Init(void)
{
    PID_Speed_Init();
    PID_Line_Init();
    PID_Angle_Init();

    car.mode = MODE_BASIC_LINE;
    car.app_state = APP_IDLE;
    car.time_setting_ms = TIME_DEFAULT_MS;
    car.start_tick = 0;
    car.elapsed_ms = 0;
    car.stop_confirm = 0;
    car.align_timer = 0;
    car.ball_stop_confirm = 0;

    Current_State = State_Idle;
}

/* ===== 紧急停止 ===== */
void State_Emergency_Stop(void)
{
    PID_Speed_SetTarget(0, 0);
    car.app_state = APP_IDLE;
    car.stop_confirm = 0;
    car.align_timer = 0;
    car.ball_stop_confirm = 0;
    Current_State = State_Idle;
}

/* ===== 按键扫描（10ms 周期调用） ===== */
void State_Machine_ScanKeys10ms(void)
{
    static uint8_t k1_last = 1U, k2_last = 1U, k3_last = 1U;

    uint8_t k1_now = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0);
    uint8_t k2_now = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_1);
    uint8_t k3_now = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_2);

    if (k1_last == 1U && k1_now == 0U) k1_event = 1U;
    if (k2_last == 1U && k2_now == 0U) k2_event = 1U;
    if (k3_last == 1U && k3_now == 0U) k3_event = 1U;

    k1_last = k1_now;
    k2_last = k2_now;
    k3_last = k3_now;
}

static uint8_t TakeK1Press(void) { uint8_t e = k1_event; k1_event = 0; return e; }
static uint8_t TakeK2Press(void) { uint8_t e = k2_event; k2_event = 0; return e; }
static uint8_t TakeK3Press(void) { uint8_t e = k3_event; k3_event = 0; return e; }

/* ===== 空闲状态 ===== */
void State_Idle(void)
{
    PID_Speed_SetTarget(0, 0);

    /* K1 切换模式 */
    if (TakeK1Press()) {
        car.mode++;
        if (car.mode > MODE_MAX) car.mode = MODE_BASIC_LINE;
    }

    /* K3 在计时模式下调整时间 */
    if (car.mode == MODE_TIMED_LINE) {
        if (TakeK3Press()) {
            car.time_setting_ms += TIME_STEP_MS;
            if (car.time_setting_ms > TIME_MAX_MS) {
                car.time_setting_ms = TIME_MIN_MS;
            }
        }
    }

    /* K2 启动 */
    if (TakeK2Press()) {
        car.app_state = APP_RUNNING;
        car.start_tick = HAL_GetTick();
        car.elapsed_ms = 0;
        car.stop_confirm = 0;
        car.align_timer = 0;
        car.ball_stop_confirm = 0;

        switch (car.mode) {
        case MODE_BASIC_LINE:
            Current_State = State_FollowLine;
            break;
        case MODE_TIMED_LINE:
            Current_State = State_TimedFollow;
            break;
        case MODE_GROUND_BALL:
            Vision_SetTask(TASK_GROUND_TRACK);
            Current_State = State_SearchBall;
            break;
        case MODE_AIR_BALL:
            Vision_SetTask(TASK_AIR_TRACK);
            Current_State = State_SearchBall;
            break;
        case MODE_DYNAMIC_BALL:
            Vision_SetTask(TASK_DYNAMIC_TRACK);
            Current_State = State_SearchBall;
            break;
        case MODE_DEBUG:
            Current_State = State_DebugSensors;
            break;
        default:
            car.mode = MODE_BASIC_LINE;
            car.app_state = APP_IDLE;
            Current_State = State_Idle;
            break;
        }
    }
}

/* ===== 通用巡线逻辑（基本模式和计时模式共用） ===== */
static uint8_t FollowLineStep(void)
{
    float err = Get_Grayscale_Error();

    /* 检测到停止线 */
    if (err == 888.0f) {
        car.stop_confirm++;
        if (car.stop_confirm >= STOP_CONFIRM_TICKS) {
            return 1U;  /* 确认到达停止线 */
        }
        PID_Speed_SetTarget(ALIGN_SPEED, ALIGN_SPEED);
        return 0U;
    }

    /* 完全脱轨 */
    if (err == 999.0f) {
        PID_Speed_SetTarget(ALIGN_SPEED, ALIGN_SPEED);
        car.stop_confirm = 0;
        return 0U;
    }

    /* 正常巡线 */
    car.stop_confirm = 0;
    err -= LINE_CENTER_BIAS;

    float turn = PID_Line_GetTurn(err);
    float speed = (car.align_timer < ALIGN_TICKS) ? ALIGN_SPEED : BASE_SPEED;
    car.align_timer++;

    PID_Speed_SetTarget(speed + turn, speed - turn);
    return 0U;
}

/* ===== 基本巡线状态 ===== */
static void State_FollowLine(void)
{
    if (FollowLineStep()) {
        /* 到达停止线 */
        PID_Speed_SetTarget(0, 0);
        Buzzer_Beep(500);
        car.app_state = APP_FINISHED;
        Current_State = State_Idle;
    }
}

/* ===== 计时巡线状态 ===== */
static void State_TimedFollow(void)
{
    car.elapsed_ms = HAL_GetTick() - car.start_tick;

    /* 检查是否到达停止线 */
    if (FollowLineStep()) {
        PID_Speed_SetTarget(0, 0);
        Buzzer_Beep(500);
        car.app_state = APP_FINISHED;
        Current_State = State_Idle;
        return;
    }

    /* 计时模式：根据设定时间调整速度 */
    /* 剩余距离 / 剩余时间 = 目标速度 */
    /* 简化：使用固定速度，速度 = TRACK_LENGTH / TIME */
    /* TRACK_LENGTH = 1000mm, TIME = time_setting_ms */
    /* 速度单位是编码器脉冲/10ms，需要根据实际标定 */
    /* 这里使用比例控制：如果时间快到了还没走完就加速 */
    /* 如果时间还多就减速 */
    /* 暂时使用基础速度，后续可以根据编码器里程精确控制 */
}

/* ===== 传感器调试状态 ===== */
static void State_DebugSensors(void)
{
    PID_Speed_SetTarget(0, 0);

    if (TakeK2Press()) {
        car.app_state = APP_IDLE;
        Current_State = State_Idle;
    }
}

/* ===== 搜索球状态 ===== */
static void State_SearchBall(void)
{
    /* 原地旋转搜索球 */
    if (Vision_IsBallDetected()) {
        /* 找到球，切换到接近状态 */
        car.ball_stop_confirm = 0;
        Current_State = State_ApproachBall;
        return;
    }

    /* 未检测到球，原地慢速旋转 */
    PID_Speed_SetTarget(BALL_SEARCH_SPEED, -BALL_SEARCH_SPEED);
}

/* ===== 接近球状态 ===== */
static void State_ApproachBall(void)
{
    if (!Vision_IsBallDetected()) {
        /* 丢失球，回到搜索状态 */
        PID_Speed_SetTarget(0, 0);
        Current_State = State_SearchBall;
        return;
    }

    int16_t ball_x = Vision_GetBallX();
    uint16_t ball_r = Vision_GetBallRadius();

    /* 检查是否到达停车距离 */
    if (ball_r >= BALL_STOP_RADIUS) {
        car.ball_stop_confirm++;
        if (car.ball_stop_confirm >= BALL_STOP_CONFIRM) {
            PID_Speed_SetTarget(0, 0);
            Buzzer_Beep(500);
            car.app_state = APP_FINISHED;
            Current_State = State_BallReached;
            return;
        }
    } else {
        car.ball_stop_confirm = 0;
    }

    /* 计算转向：球在右边(正X)则右转，在左边(负X)则左转 */
    float turn = 0.0f;
    if (ball_x > BALL_CENTER_DEAD) {
        turn = BALL_KP * (ball_x - BALL_CENTER_DEAD);
    } else if (ball_x < -BALL_CENTER_DEAD) {
        turn = BALL_KP * (ball_x + BALL_CENTER_DEAD);
    }

    /* 限制转向幅度 */
    if (turn > 15.0f) turn = 15.0f;
    if (turn < -15.0f) turn = -15.0f;

    /* 前进 + 转向 */
    PID_Speed_SetTarget(BALL_APPROACH_SPEED + turn, BALL_APPROACH_SPEED - turn);
}

/* ===== 球到达状态 ===== */
static void State_BallReached(void)
{
    PID_Speed_SetTarget(0, 0);

    /* 等待 K2 重新启动 */
    if (TakeK2Press()) {
        car.app_state = APP_IDLE;
        car.ball_stop_confirm = 0;
        Current_State = State_Idle;
    }
}

/* ===== 状态机主运行函数 ===== */
void State_Machine_Run(void)
{
    if (Current_State != 0) {
        Current_State();
    }
}

/* ===== 调试转向（蓝牙调试用） ===== */
static float debug_target_yaw = 0.0f;
static void State_Debug_Turn(void)
{
    float turn_out = PID_Angle_GetTurn(current_yaw);
    PID_Speed_SetTarget(-turn_out, turn_out);
    if (PID_Angle_IsSettled()) {
        Current_State = State_Idle;
    }
}

void Exec_Debug_Turn(float angle_offset)
{
    if (Current_State == State_Debug_Turn) return;
    debug_target_yaw = current_yaw + angle_offset;
    while (debug_target_yaw > 180.0f) debug_target_yaw -= 360.0f;
    while (debug_target_yaw < -180.0f) debug_target_yaw += 360.0f;
    PID_Angle_StartTurn(debug_target_yaw);
    Current_State = State_Debug_Turn;
}

/* ===== 查询接口 ===== */
uint8_t State_GetMode(void) { return car.mode; }
uint8_t State_GetAppState(void) { return car.app_state; }
uint8_t State_IsIdle(void) { return (Current_State == State_Idle); }
uint16_t State_GetTimeSetting(void) { return car.time_setting_ms; }
uint16_t State_GetElapsedTime(void) { return (uint16_t)car.elapsed_ms; }
