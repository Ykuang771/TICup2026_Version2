# 车载平衡滚球运动控制系统

2026 年全国大学生电子设计竞赛 H 题项目，包含 STM32F407 控制固件、MaixCAM 视觉识别、PCB 工程与接线资料。项目仍在开发与硬件验收中。

## 从这里开始

1. 阅读 [项目总览和当前状态](PROJECT_HUB.md)。
2. 接线前阅读 [总配置](docs/总配置_不要轻易更改.md) 和 [PCB 引脚分配与接线方案](docs/GPIO资源与接线方案.md)。
3. 根据 [任务表](docs/总任务表.md) 认领与记录工作。

| 目录 | 内容 |
| --- | --- |
| [Followline_CubeIDE_PCB](Workspace/Followline_CubeIDE_PCB（失效）/) | 标记为失效的 STM32CubeIDE 固件工程与循线说明 |
| [MaixVision](MaixVision/) | 相机程序、模型与通信说明 |
| [PCB](PCB/) | 现存无美化版立创 EDA 工程 |
| [docs](docs/) | 配置、接线、任务与电源资料 |
| [使用手册](使用手册/) | 模块手册 |
| [题目资料](题目资料/) | 竞赛题目原文 |
| [历史记录](历史记录/) | 历史验证与修改记录，不含当时的源码备份 |
| [历史构建日志](历史构建日志/) | 旧工程构建证据，不能代表当前固件 |

## 快速开始

- 固件：该目录现标记为失效，请先确认工程状态；如需检查，可使用 STM32CubeIDE 导入 [Followline_CubeIDE_PCB](Workspace/Followline_CubeIDE_PCB（失效）/)，详见 [CubeIDE 使用说明](Workspace/Followline_CubeIDE_PCB（失效）/CubeIDE使用说明.md)。Debug 目录不随仓库上传，需本机重新构建。当前固件初始化后约 3 秒自动巡线，首次上电请先架空车轮并确保能切断动力。
- 视觉：在 MaixVision 打开 [MaixVision](MaixVision/) 并运行全部文件，模型已包含在目录中；接线与协议见 [视觉说明](MaixVision/README.md)。
- PCB：使用支持 epro2 的立创 EDA 打开 [无美化.epro2](PCB/无美化.epro2)。美化版设计工程未在此次整理范围内找到，切勿把旧板当作已验证的最终板。

上传前请自行检查分享范围：竞赛题目及厂商手册可能有版权限制，模型与第三方代码的授权需核对；不要将账号、凭证或采购报销信息加入公开仓库。
