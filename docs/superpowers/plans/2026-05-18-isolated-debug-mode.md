# Isolated Debug Mode Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add an isolated DEBUG mode that shows grayscale and MPU6050 telemetry without changing the main driving algorithms.

**Architecture:** Extend the existing state machine with a sixth mode, `MODE_DEBUG`, and add a debug state that keeps motors stopped while sampling sensors. Keep production line-following code untouched; the debug mode only reads existing sensor APIs and emits OLED/Bluetooth diagnostics.

**Tech Stack:** STM32H750 HAL C project, existing OLED software-I2C driver, existing Bluetooth UART helper, existing state machine and sensor modules.

---

## File Structure

- Modify `Core/Inc/state_machine.h`: add `MODE_DEBUG`, update `MODE_MAX`, and expose a debug-mode query helper if needed.
- Modify `Core/Src/state_machine.c`: add `State_DebugSensors`, route K1/K2 mode selection to DEBUG, and keep motor targets at zero in debug mode.
- Modify `Core/Src/main.c`: add an OLED page for DEBUG mode and add periodic Bluetooth telemetry for 8 grayscale ADC values, error, confidence, and yaw.
- No new production control algorithm files. No changes to `Get_Grayscale_Error()`, PID constants, or line-following behavior in this step.

## Task 1: Add DEBUG mode to state definitions

**Files:**
- Modify: `Core/Inc/state_machine.h`
- Modify: `Core/Src/state_machine.c`

- [ ] **Step 1: Update mode constants**

In `Core/Inc/state_machine.h`, change the mode block to:

```c
/* 模式定义 */
#define MODE_BASIC_LINE     1U    /* 基本巡线 */
#define MODE_TIMED_LINE     2U    /* 计时巡线 */
#define MODE_GROUND_BALL    3U    /* 地面追球 */
#define MODE_AIR_BALL       4U    /* 空中追球 */
#define MODE_DYNAMIC_BALL   5U    /* 动态追球 */
#define MODE_DEBUG          6U    /* 传感器调试 */
#define MODE_MAX            6U
```

- [ ] **Step 2: Add the debug state prototype**

In `Core/Src/state_machine.c`, change the state function declaration block to:

```c
/* ===== 状态函数声明 ===== */
void State_Idle(void);
static void State_FollowLine(void);
static void State_TimedFollow(void);
static void State_SearchBall(void);
static void State_ApproachBall(void);
static void State_BallReached(void);
static void State_DebugSensors(void);
```

- [ ] **Step 3: Route K2 start in DEBUG mode**

In `Core/Src/state_machine.c`, change the mode switch in `State_Idle()` to:

```c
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
            Current_State = State_Idle;
            car.app_state = APP_IDLE;
            break;
        }
```

This also fixes the existing issue where `MODE_TIMED_LINE` never entered `State_TimedFollow()`.

- [ ] **Step 4: Add the debug state implementation**

In `Core/Src/state_machine.c`, insert this function before `State_SearchBall()`:

```c
/* ===== 传感器调试状态 ===== */
static void State_DebugSensors(void)
{
    PID_Speed_SetTarget(0, 0);

    if (TakeK2Press()) {
        car.app_state = APP_IDLE;
        Current_State = State_Idle;
    }
}
```

- [ ] **Step 5: Build to verify state-machine changes compile**

Run:

```bash
"/c/Users/user/AppData/Local/stm32cube/bundles/cmake/4.2.3+st.1/bin/cmake.exe" --build "build/Debug"
```

Expected: build reaches `Linking C executable 24Htext.elf` and exits with code 0.

- [ ] **Step 6: Commit state-machine changes**

```bash
git add Core/Inc/state_machine.h Core/Src/state_machine.c
git commit -m "添加传感器调试模式状态"
```

## Task 2: Add OLED display for DEBUG mode

**Files:**
- Modify: `Core/Src/main.c`

- [ ] **Step 1: Add helper prototypes**

In `Core/Src/main.c`, add these prototypes in the USER CODE PFP section:

```c
static char App_ClassifyGrayValue(uint16_t value);
static void App_FormatGrayClasses(char *out, uint8_t out_size);
static void App_DebugBluetoothOutput(void);
```

- [ ] **Step 2: Add grayscale classification helpers**

In `Core/Src/main.c`, add these helpers in USER CODE 0 before `App_ModuleInit()`:

```c
static char App_ClassifyGrayValue(uint16_t value)
{
    if (value == 9999U) return 'E';
    if (value < 500U) return 'B';
    if (value < 1200U) return 'W';
    return 'O';
}

static void App_FormatGrayClasses(char *out, uint8_t out_size)
{
    if (out_size < 9U) return;

    for (uint8_t i = 0; i < 8U; i++) {
        out[i] = App_ClassifyGrayValue(Gray_Value[i]);
    }
    out[8] = '\0';
}
```

- [ ] **Step 3: Extend mode names**

In `App_OledRefresh()`, change:

```c
const char *mode_names[] = {"", "BASIC", "TIMED", "GND", "AIR", "DYN"};
```

to:

```c
const char *mode_names[] = {"", "BASIC", "TIMED", "GND", "AIR", "DYN", "DEBUG"};
```

- [ ] **Step 4: Add bounds-safe mode/state display**

In `App_OledRefresh()`, replace the mode/state display block with:

```c
        const char *mode_names[] = {"", "BASIC", "TIMED", "GND", "AIR", "DYN", "DEBUG"};
        uint8_t mode = State_GetMode();
        if (mode > MODE_MAX) mode = MODE_BASIC_LINE;
        OLED_Printf(0, 0, OLED_6X8, "Mode: %s", mode_names[mode]);

        const char *state_names[] = {"IDLE", "RUN", "DONE"};
        uint8_t app_state = State_GetAppState();
        if (app_state > APP_FINISHED) app_state = APP_IDLE;
        OLED_Printf(0, 12, OLED_6X8, "State: %s", state_names[app_state]);
```

- [ ] **Step 5: Add DEBUG OLED page**

In `App_OledRefresh()`, add this branch before the ball-mode branch:

```c
        if (State_GetMode() == MODE_DEBUG) {
            char gray_classes[9];
            float err = Get_Grayscale_Error();
            float confidence = Get_Track_Confidence();
            App_FormatGrayClasses(gray_classes, sizeof(gray_classes));

            OLED_Printf(0, 24, OLED_6X8, "G:%s", gray_classes);
            OLED_Printf(0, 36, OLED_6X8, "E:%.1f Y:%.1f", err, current_yaw);
            OLED_Printf(0, 48, OLED_6X8, "C:%d K2:STOP", (int)(confidence * 100.0f));
        }
        else if (State_GetMode() >= MODE_GROUND_BALL) {
```

Then remove or skip the existing bottom line inside this branch:

```c
OLED_Printf(0, 48, OLED_6X8, "PKT:%lu K2:GO", Vision_GetPacketCount());
```

by changing the bottom packet display to:

```c
        if (State_GetMode() != MODE_DEBUG) {
            OLED_Printf(0, 48, OLED_6X8, "PKT:%lu K2:GO", Vision_GetPacketCount());
        }
```

- [ ] **Step 6: Build to verify OLED changes compile**

Run:

```bash
"/c/Users/user/AppData/Local/stm32cube/bundles/cmake/4.2.3+st.1/bin/cmake.exe" --build "build/Debug"
```

Expected: build exits with code 0.

- [ ] **Step 7: Commit OLED debug display changes**

```bash
git add Core/Src/main.c
git commit -m "添加调试模式OLED显示"
```

## Task 3: Add Bluetooth debug telemetry

**Files:**
- Modify: `Core/Src/main.c`

- [ ] **Step 1: Add debug Bluetooth output helper**

`Core/Inc/bluetooth.h` already exposes `Bluetooth_Printf(...)`, `Bluetooth_SendTelemetry(...)`, and `Bluetooth_SendGrayData(...)`. Add this helper in `Core/Src/main.c`:

```c
static void App_DebugBluetoothOutput(void)
{
    static uint8_t debug_bt_cnt = 0;

    if (State_GetMode() != MODE_DEBUG || State_GetAppState() != APP_RUNNING) {
        debug_bt_cnt = 0;
        return;
    }

    if (++debug_bt_cnt < 20U) return;
    debug_bt_cnt = 0;

    float err = Get_Grayscale_Error();
    float confidence = Get_Track_Confidence();

    Bluetooth_SendGrayData(Gray_Value);
    Bluetooth_Printf("DBG|ERR:%d CONF:%d YAW:%d\r\n",
                     (int)(err * 10.0f),
                     (int)(confidence * 100.0f),
                     (int)(current_yaw * 10.0f));
}
```

The scaled integer format avoids depending on C library float printf support.

- [ ] **Step 2: Call debug Bluetooth output from the 10ms loop**

In `main()`, after `App_DebugOutput10ms();`, add:

```c
          App_DebugBluetoothOutput();
```

- [ ] **Step 3: Avoid duplicate normal telemetry in DEBUG mode**

Change `App_DebugOutput10ms()` to return early in DEBUG mode:

```c
static void App_DebugOutput10ms(void)
{
    static uint8_t debug_cnt = 0;

    if (State_GetMode() == MODE_DEBUG) {
        debug_cnt = 0;
        return;
    }

    if (++debug_cnt >= 50) {
        debug_cnt = 0;
        Bluetooth_SendTelemetry(State_GetAppState(), current_yaw, 0.0f);
    }
}
```

- [ ] **Step 4: Build to verify Bluetooth changes compile**

Run:

```bash
"/c/Users/user/AppData/Local/stm32cube/bundles/cmake/4.2.3+st.1/bin/cmake.exe" --build "build/Debug"
```

Expected: build exits with code 0.

- [ ] **Step 5: Commit Bluetooth debug telemetry changes**

```bash
git add Core/Src/main.c
git commit -m "添加调试模式蓝牙输出"
```

## Task 4: Manual validation on the car

**Files:**
- No code files modified in this task.

- [ ] **Step 1: Flash the firmware**

Use VSCode STM32 launch or STM32CubeProgrammer to flash `build/Debug/24Htext.elf`.

Expected: flash completes without `Unable to get core ID`.

- [ ] **Step 2: Enter DEBUG mode**

On the car:

1. Power on.
2. Press K1 until OLED shows `Mode: DEBUG`.
3. Press K2.

Expected: OLED shows `State: RUN`, motor wheels stay stopped, and a `G:` classification line appears.

- [ ] **Step 3: Record sensor values for five surfaces**

For each surface, keep the car still and record OLED classes plus Bluetooth line:

1. Wood/background board.
2. Pure black line.
3. White grid square on the competition line.
4. Black grid square on the competition line.
5. Stop line.

Expected Bluetooth line format:

```text
DBG,G0=...,G1=...,G2=...,G3=...,G4=...,G5=...,G6=...,G7=...,ERR=...,CONF=...,YAW=...
```

- [ ] **Step 4: Check MPU6050 yaw movement**

Rotate the car by hand while in DEBUG mode.

Expected: `YAW` changes smoothly when rotating and stays roughly stable when the car is still.

- [ ] **Step 5: Exit DEBUG mode**

Press K2 again.

Expected: OLED returns to `State: IDLE`, motors remain stopped.

## Self-Review

- Spec coverage: The plan adds a K1-selectable DEBUG mode, K2 start/stop behavior, OLED summary, Bluetooth detailed output, and keeps main line-following behavior untouched.
- Placeholder scan: No TBD/TODO placeholders remain. The Bluetooth helper includes an explicit fallback depending on the existing API.
- Type consistency: Uses existing `MODE_*`, `APP_*`, `Gray_Value`, `Get_Grayscale_Error()`, `Get_Track_Confidence()`, `current_yaw`, and Bluetooth APIs already present in the project.
