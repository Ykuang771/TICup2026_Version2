# STM32 工作区

## 现场调试版本

本轮试车使用 [BallRace_LaunchComp_LossRecovery](BallRace_LaunchComp_LossRecovery/README.md) 工程。调试源码维护在 [ballrace-field-tuning](https://github.com/Ykuang771/TICup2026_Version2/tree/ballrace-field-tuning) 分支，各固件版本用标签固定。

| 版本 | 主要内容 | 验证状态 |
| --- | --- | --- |
| [2026120421 说明](https://github.com/Ykuang771/TICup2026_Version2/blob/ballrace-2026120421/Workspace/BallRace_LaunchComp_LossRecovery/README.md#2026120421-弯道降速与快速恢复) | 弯道慢速、步进快速响应、端头提前回拉 | 有实车录波，为调参对照基线 |
| [2026120422 说明](https://github.com/Ykuang771/TICup2026_Version2/blob/ballrace-2026120422/Workspace/BallRace_LaunchComp_LossRecovery/README.md#2026120422-提前制动与端头重捕过渡) | 提前制动、重捕后保留回拉角并平滑退出 | 已编译并通过 ARM 离线检查，待实车验证 |
| [2026121103 说明](https://github.com/Ykuang771/TICup2026_Version2/blob/ballrace-2026121103/Workspace/BallRace_LaunchComp_LossRecovery/README.md#2026121103-步进反馈恢复与停动诊断) | 丝杆编码器短时掉帧自动恢复，OLED 显示 STEP 频率，录波保留故障码 | 已编译并通过 ARM 离线检查，待实车验证 |
| [2026121104 说明](BallRace_LaunchComp_LossRecovery/README.md#2026121104-编码器暂停录波) | 编码器等待期间连续录波，记录暂停次数，增加 ST-Link 状态读取 | 已编译并通过 ARM 离线检查，待烧录和实车验证 |
| [2026121105 说明](BallRace_LaunchComp_LossRecovery/README.md#2026121105-起步纠偏与持续端头回拉) | 前馈服从球位反馈，向外滚时更早用快速档，端头失球继续按已确认方向回拉 | 已烧录并通过 ARM 离线对照。带球台架记录到 BERR9 和 BERR8 |
| [2026121106 说明](BallRace_LaunchComp_LossRecovery/README.md#2026121106-st-link-台架点动) | 停机时通过 ST-Link 有界正反点动，保留运动数据 | 已通过低速双向点动实板校验，待赛道验证 |

首次试车请看[现场调参指南](BallRace_LaunchComp_LossRecovery/FIELD_TUNING_GUIDE.md)。在 VS Code 打开融合工程目录，运行 `STM32: Flash and run (no debugger)`。用 `0 cm` 锁点对比第一次过中心的球速，以及第一次重新入镜后是否再次掉出视野。

## 工程索引

| 工程 | 用途 |
| --- | --- |
| [5cm 稳定](5cm稳定/README.md) | 球杆闭环主工程，固件 2026112711。包含源码、发布镜像和标定。 |
| [循线代码](循线代码/) | STM32F407 顺时针 ABCDA 循线工程，含八路灰度、双轮驱动、SSD1306 计时和 A 点制动。实测约 16 秒，使用 VS Code 和 CMake 构建。 |
| [handover](handover/README.md) | 完整工程交接包，含机械和硬件实测、排障日志、4 轮真机录波、运维脚本及 `2026120418` 归档镜像。 |
| [BallHold_ManualAccelTest](BallHold_ManualAccelTest/README.md) | 纯稳球手推加减速抗扰测试版（版本 `2026120410`）：关闭双轮电机，按 `RUN` 立即以当前球位为校准中心点启动 200 Hz 动态抗扰稳球。 |
| [BallRace_Task6](BallRace_Task6/README.md) | 第 6 题独立融合工程（`2026121102`），含更大调节幅度、终点刹车预倾和持续端头救援。 |
| [BallRace_LaunchComp_LossRecovery](BallRace_LaunchComp_LossRecovery/README.md) | 第 6 题现场调试工程（最新现场调试版 `2026121106`），含弯道降速、稳球与端头重捕、28 s Flash 录波。 |
| [第 6 题循迹稳球固件归档](Followline_BallRace/firmware/2026120404/README.md) | `2026120404` 历史版。起步时小球后移，可能到杆尾反弹并丢失视觉球位。 |
| [历史循线工程](../历史记录/Followline_CubeIDE_PCB（失效）/CubeIDE使用说明.md) | 已停用的循线版本，保留供查阅。 |

在 STM32CubeIDE 的 Existing Projects into Workspace 中选择 [5cm稳定/Followline](5cm稳定/Followline/) 进行导入。
