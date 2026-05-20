# First Question Gray Line Following Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Stabilize the first-question black-white taped track following and stop at the final black stop mark.

**Architecture:** Keep grayscale as the primary control source. Upgrade grayscale processing from single-threshold classification to structured black/white/background classification, contiguous track-run selection, and final black-line confirmation. Reuse the existing `Gray_Sensor_Read()`, `Gray_Value[8]`, `PID_Line_GetTurn()`, `PID_Speed_SetTarget()`, and state-machine flow; do not make MPU6050 the main line-following source in this step.

**Tech Stack:** STM32H750 HAL C project, ADC3 grayscale mux, existing motor/encoder speed loop, existing line PID, existing OLED/Bluetooth debug output.

---

## File Structure

- Modify `Core/Inc/Gray_Sensor.h`: expose shared gray thresholds and add explicit query helpers for line error, confidence, final black stop detection, and track width if needed by the state machine/debug display.
- Modify `Core/Src/Gray_Sensor.c`: implement black/white/background classification, contiguous run selection, isolated-noise rejection, and final black-line detection using current `Gray_Value`.
- Modify `Core/Src/state_machine.c`: adjust first-question `FollowLineStep()` to use the improved gray result, slower recovery on lost line, curve-friendly speed selection, and final stop confirmation.
- Modify `Core/Src/main.c`: keep DEBUG display aligned with the shared gray classification and expose useful values for tuning.
- Keep `pid_line.c` unchanged initially unless testing shows turn output is too weak or too aggressive.

## Task 1: Make grayscale classification explicit and shared

**Files:**
- Modify: `Core/Inc/Gray_Sensor.h`
- Modify: `Core/Src/Gray_Sensor.c`
- Modify: `Core/Src/main.c`

- [ ] **Step 1: Add shared class definitions and helper declarations**

In `Core/Inc/Gray_Sensor.h`, keep the existing include and `Gray_Value` declaration, and ensure the threshold block and helper declarations look like this:

```c
/* 黑格阈值，ADC低于此值认为是黑格 */
#define GRAY_BLACK_THRESHOLD        1100U

/* 低于此值仍按黑格候选处理 */
#define GRAY_BLACK_MAX_THRESHOLD    1200U

/* 白格阈值，ADC高于此值认为是白格 */
#define GRAY_WHITE_THRESHOLD        1900U

#define GRAY_CLASS_BACKGROUND       0U
#define GRAY_CLASS_BLACK            1U
#define GRAY_CLASS_WHITE            2U
#define GRAY_CLASS_ERROR            3U

/* 8路灰度传感器原始ADC值 */
extern uint16_t Gray_Value[8];

/* 初始化灰度传感器ADC */
void Gray_Sensor_Init(void);

/* 读取8路灰度原始值到Gray_Value数组 */
void Gray_Sensor_Read(void);

/* 对单路灰度值进行黑/白/背景分类 */
uint8_t Gray_Sensor_Classify(uint16_t value);

/* 获取巡线误差，正常返回偏差值，888表示停止线，999表示脱轨 */
float Get_Grayscale_Error(void);

/* 用当前灰度数据计算巡线误差，不重新采样 */
float Gray_Sensor_CalcError(void);

/* 判断当前灰度快照是否为末端黑色停车线 */
uint8_t Gray_Sensor_IsStopLine(void);

/* 获取轨道置信度，返回在轨道上的传感器比例0.0~1.0 */
float Get_Track_Confidence(void);
```

- [ ] **Step 2: Implement the shared classification helper**

In `Core/Src/Gray_Sensor.c`, add this helper after `Gray_Sensor_Read()`:

```c
uint8_t Gray_Sensor_Classify(uint16_t value)
{
    if (value == 9999U) return GRAY_CLASS_ERROR;
    if (value < GRAY_BLACK_MAX_THRESHOLD) return GRAY_CLASS_BLACK;
    if (value > GRAY_WHITE_THRESHOLD) return GRAY_CLASS_WHITE;
    return GRAY_CLASS_BACKGROUND;
}
```

- [ ] **Step 3: Replace local classification checks in `Gray_Sensor_CalcError()`**

In `Core/Src/Gray_Sensor.c`, replace the current direct `raw < ... || raw > ...` classification inside `Gray_Sensor_CalcError()` with:

```c
        uint8_t gray_class = Gray_Sensor_Classify(raw);
        if (gray_class == GRAY_CLASS_BLACK || gray_class == GRAY_CLASS_WHITE) {
            track_mask[i] = 1U;
            if (gray_class == GRAY_CLASS_BLACK && raw < GRAY_BLACK_THRESHOLD) {
                black_count++;
            }
        }
```

- [ ] **Step 4: Replace local classification in `Get_Track_Confidence()`**

In `Core/Src/Gray_Sensor.c`, replace the current `is_track` calculation in `Get_Track_Confidence()` with:

```c
        uint8_t gray_class = Gray_Sensor_Classify(raw);
        uint8_t is_track = (gray_class == GRAY_CLASS_BLACK || gray_class == GRAY_CLASS_WHITE);
```

- [ ] **Step 5: Use the shared classifier in OLED DEBUG class formatting**

In `Core/Src/main.c`, change `App_ClassifyGrayValue()` to:

```c
static char App_ClassifyGrayValue(uint16_t value)
{
    uint8_t gray_class = Gray_Sensor_Classify(value);
    if (gray_class == GRAY_CLASS_ERROR) return 'E';
    if (gray_class == GRAY_CLASS_BLACK) return 'B';
    if (gray_class == GRAY_CLASS_WHITE) return 'W';
    return 'O';
}
```

- [ ] **Step 6: Build to verify shared classification compiles**

Run:

```bash
"/c/Users/user/AppData/Local/stm32cube/bundles/cmake/4.2.3+st.1/bin/cmake.exe" --build "build/Debug"
```

Expected: build exits with code 0.

## Task 2: Separate normal line detection from final black stop detection

**Files:**
- Modify: `Core/Src/Gray_Sensor.c`
- Modify: `Core/Src/state_machine.c`

- [ ] **Step 1: Add final stop-line helper**

In `Core/Src/Gray_Sensor.c`, add this function before `Get_Track_Confidence()`:

```c
uint8_t Gray_Sensor_IsStopLine(void)
{
    uint8_t black_count = 0U;
    uint8_t best_black_run = 0U;
    uint8_t black_run = 0U;

    for (uint8_t i = 0; i < 8U; i++) {
        uint8_t is_black = (Gray_Sensor_Classify(Gray_Value[i]) == GRAY_CLASS_BLACK &&
                            Gray_Value[i] < GRAY_BLACK_THRESHOLD);
        if (is_black) {
            black_count++;
            black_run++;
            if (black_run > best_black_run) best_black_run = black_run;
        } else {
            black_run = 0U;
        }
    }

    return (black_count >= 5U && best_black_run >= 4U) ? 1U : 0U;
}
```

This makes the final stop stricter than ordinary black-white track detection so scattered black squares on the route do not stop the car early.

- [ ] **Step 2: Remove stop return from `Gray_Sensor_CalcError()`**

In `Core/Src/Gray_Sensor.c`, remove this block from `Gray_Sensor_CalcError()`:

```c
    /* 停止线检测：中间区域至少连续3路压黑，且总黑格数量足够 */
    if (black_count >= STOP_LINE_COUNT) {
        int black_run = 0;
        int max_black_run = 0;
        for (int i = 2; i <= 5; i++) {
            if (Gray_Value[i] < GRAY_BLACK_THRESHOLD) {
                black_run++;
                if (black_run > max_black_run) max_black_run = black_run;
            } else {
                black_run = 0;
            }
        }
        if (max_black_run >= 3) {
            return 888.0f;
        }
    }
```

After this change, `Gray_Sensor_CalcError()` returns only normal line offset or `999.0f` for lost line. Final stop is decided by `Gray_Sensor_IsStopLine()`.

- [ ] **Step 3: Update `FollowLineStep()` to check stop line separately**

In `Core/Src/state_machine.c`, replace the first part of `FollowLineStep()` with:

```c
static uint8_t FollowLineStep(void)
{
    float err = Get_Grayscale_Error();

    if (Gray_Sensor_IsStopLine()) {
        car.stop_confirm++;
        if (car.stop_confirm >= STOP_CONFIRM_TICKS) {
            return 1U;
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
```

Keep the existing normal line-following section after this block.

- [ ] **Step 4: Build to verify stop detection split compiles**

Run:

```bash
"/c/Users/user/AppData/Local/stm32cube/bundles/cmake/4.2.3+st.1/bin/cmake.exe" --build "build/Debug"
```

Expected: build exits with code 0.

## Task 3: Make first-question line following more curve-friendly

**Files:**
- Modify: `Core/Src/state_machine.c`

- [ ] **Step 1: Add curve speed constants**

In `Core/Src/state_machine.c`, replace the line-following speed constants near the top with:

```c
/* 巡线参数 */
#define BASE_SPEED          22.0f   /* 巡线基础速度 */
#define CURVE_SPEED         14.0f   /* 弯道和大误差时降速 */
#define LOST_SPEED          10.0f   /* 丢线时低速保持 */
#define ALIGN_SPEED         12.0f   /* 起步/停车确认时慢速 */
#define ALIGN_TICKS         50      /* 起步慢速对齐周期数 */
#define LINE_CENTER_BIAS    0.0f    /* 巡线中心补偿 */
#define CURVE_ERR_LIMIT     1.5f    /* 超过该误差认为进入弯道 */
```

- [ ] **Step 2: Use curve speed in normal following**

In `FollowLineStep()`, replace:

```c
    float speed = (car.align_timer < ALIGN_TICKS) ? ALIGN_SPEED : BASE_SPEED;
```

with:

```c
    float speed = BASE_SPEED;
    if (car.align_timer < ALIGN_TICKS) {
        speed = ALIGN_SPEED;
    } else if (fabsf(err) >= CURVE_ERR_LIMIT) {
        speed = CURVE_SPEED;
    }
```

- [ ] **Step 3: Use lost-line speed in the lost-line branch**

In `FollowLineStep()`, replace:

```c
        PID_Speed_SetTarget(ALIGN_SPEED, ALIGN_SPEED);
```

inside the `err == 999.0f` branch with:

```c
        PID_Speed_SetTarget(LOST_SPEED, LOST_SPEED);
```

Do not change the stop-confirmation branch; it should continue using `ALIGN_SPEED`.

- [ ] **Step 4: Build to verify speed changes compile**

Run:

```bash
"/c/Users/user/AppData/Local/stm32cube/bundles/cmake/4.2.3+st.1/bin/cmake.exe" --build "build/Debug"
```

Expected: build exits with code 0.

## Task 4: Improve DEBUG evidence for on-car tuning

**Files:**
- Modify: `Core/Src/main.c`

- [ ] **Step 1: Show classification and confidence already present**

Confirm `App_OledRefresh()` DEBUG branch still prints:

```c
OLED_Printf(0, 24, OLED_6X8, "G:%s", gray_classes);
OLED_Printf(0, 36, OLED_6X8, "E:%.1f Y:%.1f", debug_gray_error, current_yaw);
OLED_Printf(0, 48, OLED_6X8, "C:%d K2:STOP", (int)(debug_gray_confidence * 100.0f));
```

If it already matches, make no code change for this step.

- [ ] **Step 2: Keep Bluetooth debug raw values unchanged**

Confirm `App_DebugBluetoothOutput()` still sends raw `Gray_Value`, scaled `debug_gray_error`, confidence, and yaw through `Bluetooth_SendDebugData(...)`.

If it already matches, make no code change for this step.

- [ ] **Step 3: Build if any code changed**

If Step 1 or Step 2 required code changes, run:

```bash
"/c/Users/user/AppData/Local/stm32cube/bundles/cmake/4.2.3+st.1/bin/cmake.exe" --build "build/Debug"
```

Expected: build exits with code 0.

## Task 5: Manual validation on the first-question track

**Files:**
- No code files modified in this task.

- [ ] **Step 1: Flash the firmware**

Use VSCode STM32 launch or STM32CubeProgrammer to flash:

```text
build/Debug/24Htext.elf
```

Expected: flash completes successfully and OLED starts normally.

- [ ] **Step 2: Validate DEBUG classification on the physical track**

In DEBUG mode, slowly move the sensor array over:

1. Plain smooth plywood.
2. Transparent-taped white part of the track.
3. Transparent-taped black squares.
4. Curve entrance.
5. Curve exit / white-paper exit.
6. Final black stop line.

Expected:
- Plain plywood should mostly show `O`, not stable full `W`.
- Black track squares should show continuous `B` on the channels over the line.
- White track squares should show `W` only on channels over the line.
- Stop line should show at least four continuous `B` or five total `B` depending on placement.

- [ ] **Step 3: Validate BASIC mode slow run**

Select BASIC mode and press K2.

Expected:
- Car starts at slow alignment speed.
- Car follows the black-white curve without immediately losing line.
- In the curve, the car slows when error is large.
- At the final black line, it confirms and stops.

- [ ] **Step 4: Record failures if still unstable**

If the car loses the line, record:

```text
location: straight / curve entrance / curve exit / white-paper exit / final stop
G line: <8-character OLED G string>
Bluetooth raw: <DBG packet>
E: <OLED or Bluetooth error>
behavior: left overshoot / right overshoot / stopped early / did not stop
```

Use these values for the next threshold or PID tuning pass.

## Self-Review

- Spec coverage: The plan addresses first-question gray-line following, black-white taped track classification, smooth plywood false positives, curve speed handling, and final black stop-line confirmation.
- Placeholder scan: No TBD/TODO placeholders remain. Steps specify exact files, code blocks, commands, and expected outputs.
- Type consistency: Uses existing `Gray_Value`, `Gray_Sensor_Read()`, `Gray_Sensor_CalcError()`, `Get_Grayscale_Error()`, `Get_Track_Confidence()`, `PID_Line_GetTurn()`, and `PID_Speed_SetTarget()`. New declarations are `Gray_Sensor_Classify()` and `Gray_Sensor_IsStopLine()`.
