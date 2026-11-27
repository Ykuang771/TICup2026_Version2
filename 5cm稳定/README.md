# 5cm稳定 — 球杆闭环控制系统（固件 2026112711）

本目录收录了完成 **“上电自动水平 → 中心稳球 → 左偏 5 cm → 右偏 5 cm → 回中心 0 cm 并保持”** 全流程（实测约 8.5 秒完成，稳态误差 < 0.3 cm，全程 `ball_error = 0`）的完整 STM32F407 工程源码、编译产物、标定记录与构建脚本。

## 目录结构

- `Followline/`：STM32CubeIDE 完整工程源码（与实际 IDE 工程 `C:/Users/LHY/STM32CubeIDE/workspace_1.19.0/Followline` 同步一致，不含 `Debug/` 中间构建目录）
  - `Core/Inc/ball_beam.h`、`Core/Src/ball_beam.c`：球杆位置 P → 速度 PI → 抗卡球防过冲积分 → 电机角度伺服闭环控制
  - `Core/Inc/stepper.h`、`Core/Src/stepper.c`：步进电机（TIM9_CH2=PE6, DIR=PE4, EN=PE2）与编码器（TIM4=PB6/PB7）驱动
  - `Core/Inc/horizontal_calibration.h`：永久水平参考标定（`17991533`，Q16）
  - `Core/Src/vision_i2c.c`：I2C2 从机接收 MaixCAM2 13 字节 `AA 55` 视觉帧（PF1=SCL, PF0=SDA, 地址 `0x12`）
- `firmware/`：当前板内已烧录并验证的 `2026112711` 固件镜像（`Followline.bin`、`Followline.elf`、`Followline.hex`、`firmware.json`）
- `calibration/horizontal_reference_active.json`：永久水平绝对参考记录
- `scripts/`：构建、同步与测量脚本（`build.py`、`sync_actual.py`、`measure.py`）

## 已验证关键参数（固件 2026112711）

| 参数 | 数值 | 说明 |
|---|---|---|
| `BALL_LEVEL_MOTOR_OFFSET_DEG` | `53.00°` | 水管水平位相对永久标定偏置 |
| `BALL_CAMERA_ZERO_OFFSET_CM` | `-0.46 cm` | 相机坐标物理中心零点偏置 |
| `BALL_MOTOR_TO_BALL_SIGN` | `+1` | 电机正向增大 → 球向相机正方向（右）加速 |
| `BALL_MOTOR_DEG_PER_BEAM_DEG` | `19.0°/°` | 电机转角 / 水管倾角传动比 |
| `BEAM_LIMIT_DEG` | `±2.8°` | 倾角限幅（对应电机 ±53.2°） |
| `BALL_K_CM_S2_RAD` | `950.0` | 实测标定加速度常数 |
| 轨迹时间 | `0.5~0.9s / 1.3s / 2.1s / 1.3s` | 稳中 → 左 5 cm → 右 5 cm → 回 0 cm |

## 实板验收结果（2026-11-27）

- `0.61s ~ 0.85s`：上电调平并在中心 `+0.085 cm` 稳住
- `1.08s → 2.30s`（1.22s）：到达左偏 **`-5.23 cm`**
- `2.54s → 4.48s`（1.94s）：到达右偏 **`+5.15 cm`**
- `4.73s → 8s+`：回到中心并进入 `BALL_HOLD_ZERO`，最终稳定在 **`-0.051 cm`**（速度 `-0.091 cm/s`）
