# STM32 工作区

| 工程 | 用途 |
| --- | --- |
| [5cm 稳定](5cm稳定/README.md) | 球杆闭环主工程，固件 2026112711。包含源码、发布镜像和标定。 |
| [循线代码](循线代码/) | STM32F407 顺时针 ABCDA 循线工程，含八路灰度、双轮驱动、SSD1306 计时和 A 点制动。实测约 16 秒，使用 VS Code 和 CMake 构建。 |
| [handover](handover/README.md) | **完整工程交接包（权威入口）**：打包全部对话上下文、实测硬件与垂直滑轨认知、全量任务与排障日志、4 轮真机录波、运维脚本及最新板载固件 `2026120418` 镜像。 |
| [BallHold_ManualAccelTest](BallHold_ManualAccelTest/README.md) | 纯稳球手推加减速抗扰测试版（版本 `2026120410`）：关闭双轮电机，按 `RUN` 立即以当前球位为校准中心点启动 200 Hz 动态抗扰稳球。 |
| [BallRace_Task6](BallRace_Task6/README.md) | **第 6 题最新融合版（`2026121102`）**：扩大水管调节权威（`plant_gain=8.0`、`±9.0°` 常规 / `±11.5°` 救援）、修正加减速前馈与终点零延迟刹车预倾、取消运行中 `BERR2` 丢球急停改为持续主动救援与高速重捕。 |
| [BallRace_LaunchComp_LossRecovery](BallRace_LaunchComp_LossRecovery/README.md) | 第 6 题融合基线工程（`2026120418`）：I2C2 防拉死自愈（万帧零错误）、起步底速与转向解耦防左偏、按实测垂直同步带行程放宽控制（`±8.5°`/`±11.0°`、防倒拍）与 28 s Flash 录波。 |
| [第 6 题循迹稳球固件归档](Followline_BallRace/firmware/2026120404/README.md) | `2026120404` 历史版。起步时小球后移，可能到杆尾反弹并丢失视觉球位。 |
| [历史循线工程](../历史记录/Followline_CubeIDE_PCB（失效）/CubeIDE使用说明.md) | 已停用的循线版本，保留供查阅。 |

在 STM32CubeIDE 的 Existing Projects into Workspace 中选择 [5cm稳定/Followline](5cm稳定/Followline/) 进行导入。
