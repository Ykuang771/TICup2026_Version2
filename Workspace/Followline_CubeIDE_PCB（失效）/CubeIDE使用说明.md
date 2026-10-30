# CubeIDE 工程使用与核对（2026-10-30）

> 更新：当前默认八路巡线，上电初始化后 3 秒自动启动，黑线暂按低电平判断；详见 [八路巡线使用说明](./八路巡线使用说明.md)。下文自动双轮测试为历史行为。

本目录由用户提供的 Followline_VSCode.zip 解压整理，原压缩包未修改。源码保留原双轮测试与迁移内容；仅将 IOC 工具链改为 STM32CubeIDE，并移除原电脑固件包和工具链的绝对路径。原包中的旧 README 可能包含历史接线和 VS Code 操作，以本文和 README_PIN_MIGRATION.md 的最新部分为准。

## 打开

在 STM32CubeIDE 中选择 File → Import → General → Existing Projects into Workspace，选择本目录，导入 Followline。若已有同名工程，请选择另一个 workspace 或先关闭并移除旧工程的 workspace 引用（不要删除旧文件）。Build Project 可重新编译。IDE 1.19.0 已用独立 workspace 导入并 clean build Debug 成功，0 错误 0 警告；未烧录。

IOC 用于查看配置。重新生成代码可能覆盖自定义初始化或工程设置，先备份并对比差异，再重新编译。固件包版本为 STM32Cube FW_F4 V1.28.3；如需生成，请确保本机安装对应包。

## PCB 引脚核对

依据项目 docs/GPIO资源与接线方案.md 和 2026-10-16 板网表；IOC 的 32 个应用引脚及 main.h 宏逐项一致。左轮 PE9/PD0/PD1、右轮 PE11/PD2/PD3、共用 PD4；编码器 PA0/PA1 和 PB4/PB5；步进 PE6/PE4/PE2、反馈 PB6/PB7/PC6/PG5；灰度 PF3/PF5/PF6/PF4；视觉 PF1/PF0；OLED PB8/PB9；按键 PG0/PG1、限位 PG3/PG4、USART6 PG14/PG9。SWD 为 PA13/PA14。PG3/PG4/PG14/PG9 没有载板专用端子。引脚对应不代表电平或实物运行已验证。

## 运行行为

默认复位后等待 3 秒，两轮自动测试约 3 秒再停；左轮峰值 30%，右轮 28.5%，右轮方向取反。该程序是开环补偿，并没有速度闭环；新的 PCB 接线、编码器方向和直行效果未实测。上电前架空轮子并确保可以断开动力，先验证方向与停止，再测试地面表现。不要把构建通过当作烧录或实物验收。
