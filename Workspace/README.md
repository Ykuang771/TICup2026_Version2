# STM32 工作区

| 工程 | 用途 |
| --- | --- |
| [5cm 稳定](5cm稳定/README.md) | 球杆闭环主工程，固件 2026112711。包含源码、发布镜像和标定。 |
| [循线代码](循线代码/) | STM32F407 顺时针 ABCDA 循线工程，含八路灰度、双轮驱动、SSD1306 计时和 A 点制动。实测约 16 秒，使用 VS Code 和 CMake 构建。 |
| [handover](handover/README.md) | **完整工程交接包（权威入口）**：打包全部对话上下文、实测硬件与垂直滑轨认知、全量任务与排障日志、4 轮真机录波、运维脚本及最新板载固件 `2026120418` 镜像。 |
| [BallHold_ManualAccelTest](BallHold_ManualAccelTest/README.md) | 纯稳球手推加减速抗扰测试版（版本 `2026120410`）：关闭双轮电机，按 `RUN` 立即以当前球位为校准中心点启动 200 Hz 动态抗扰稳球。 |
| [BallRace_Task6](BallRace_Task6/README.md) | **第 6 题最新稳球台架版（`2026121119`，含 `2026121102` 历史赛道归档）**：基于 8 轮实板录波诊断，重构为无模型 Alpha-Beta 滤波 + 位置主导方向锁死 + 非对称左侧高抬升（`+14.5°` / `-8.0°`）+ 无跌落绿色管夹盲区救援 + 低频高力矩脱困（上行 `260 Hz`）+ **上行机械打滑无缝自动重锚定（`ReanchorUpwardSlip`）**，并附完整现象/根因/优化说明与 ARM 仿真/烧录校验证据。 |
| [BallRace_LaunchComp_LossRecovery](BallRace_LaunchComp_LossRecovery/README.md) | 赛道行进稳球主工程（**当前最终黄金版 `2026120431`，同步归档至 [answer/answer5](../answer/answer5/README.md) 与 [answer/answer6](../answer/answer6/README.md)**）：`320 ms` 先动丝杆再动小车协同预倾发车 + 非对称防负角深坑（`-3.2° / +4.5°`）+ 过阻尼快收 + 终点协同着陆防误抬 + I2C2 高优先级防死锁；配合 `MaixVision/Latest_1213` 实板 **`-5.16 / +0.24 / +5.24 cm` 三点全胜（`28.98 ~ 29.12 s`、`≤ 1 cm` 达 `88.7% ~ 96.6%`、`≤ 2 cm` 达 `99.7% ~ 100.0%`、起步冲高 `0.67 ~ 1.06 cm`、终点静差 `0.06 ~ 0.31 cm`，累计 `47,494` 帧 0 永久断连）**，含原始 `.bin` 录波与逐帧 CSV 数据。 |
| [第 6 题循迹稳球固件归档](Followline_BallRace/firmware/2026120404/README.md) | `2026120404` 历史版。起步时小球后移，可能到杆尾反弹并丢失视觉球位。 |
| [历史循线工程](../历史记录/Followline_CubeIDE_PCB（失效）/CubeIDE使用说明.md) | 已停用的循线版本，保留供查阅。 |

在 STM32CubeIDE 的 Existing Projects into Workspace 中选择 [5cm稳定/Followline](5cm稳定/Followline/) 进行导入。
