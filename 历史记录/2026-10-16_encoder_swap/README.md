# 编码器接口交换记录

> 此互换方案已按用户更正撤回，不再作为当前接线依据。当前方案：右轮PB4/PB5、TIM3；步进PB6/PB7、TIM4。见[恢复记录](../2026-10-16_encoder_restore/README.md)。

日期：2026-10-16。按用户要求，在上一轮右轮PB4/PB5候选方案基础上，交换右轮和MS42CG步进编码器的A/B分配。当前有效分配如下。

| 对象 | A | B | 定时器 |
|---|---|---|---|
| 左轮 | PA0 | PA1 | TIM2，32位，保持 |
| 右轮 | PB6 | PB7 | TIM4，16位 |
| MS42CG步进反馈 | PB4 | PB5 | TIM3，16位 |

## 原理图需要手工同步

本地未找到用户截图对应的可编辑PCB工程，本轮只修改F407工程与文档，未操作EDA软件或网表。

- 右轮P5：1=BO1、2=GND、3=PB7（B）、4=PB6（A）、5=编码器允许的5V电源、6=BO2。电源和实际电机插头线序仍按实物规格核对。
- 步进编码器P1：1=3.3V、2=PB4（A）、3=PB5（B）、4=PC6（PWM）、5=PG5（Z）、6=GND。沿用用户截图的板端针号，配合面须另核对。
- 左轮P4保持：1=AO1、2=GND、3=PA1（B）、4=PA0（A）、5=编码器允许的5V电源、6=AO2。
- PB4/PB5均为AF2、TIM3_CH1/CH2；PB6/PB7均为AF2、TIM4_CH1/CH2。保留PA13/PA14的SWD，不启用完整JTAG占用PB4。引脚复用来源：[ST官方数据手册](https://www.st.com/resource/en/datasheet/stm32f405rg.pdf)。芯片复用成立不等于所有板载负载已检查。
- 用户截图中电池正端与开发板3V3的60/115脚均标为VCC，存在同网误接；应在EDA工程中分开电池网与+3.3V，再高亮网络检查。本轮没有修改或消除截图中的该问题。

## 工程变更

- Followline.ioc：移除PA6/PA7分配，新增PB4/PB5步进反馈；PB6/PB7标签改为右轮，物理分配仍无重复。
- Core/Inc/main.h：同步ENC_R与ENC_STEP的GPIO宏。
- Core/Src/tim.c：TIM3初始化/反初始化改用GPIOB的步进A/B；TIM4改用右轮A/B。
- 接线总表、GPIO方案、任务表、工程README和PROJECT_HUB已同步。右轮读取句柄今后用htim4，步进A/B用htim3；现有main.c只启动左轮TIM2，不存在正在运行的右轮/步进编码器读取逻辑。
- TIM3/TIM4的PSC=0、ARR=65535、TI12和滤波4保持。PC6/TIM8、PG5、TIM9步进脉冲、PE9/PE11两轮PWM、I2C1/I2C2等配置保持。

## 验证与证据

- [配置校验](./validation.json)：33个应用GPIO、2个SWD脚、6个虚拟项，共41项，无重复；除相关编码器引脚项和两个引脚列表位置外，其余.ioc属性全部不变。
- 已核验源码初始化和反初始化的GPIO端口、针号、AF与用途对应；定时器初始化参数未变。
- 使用原CubeIDE GNU Tools for STM32 13.3.rel1，在独立build目录完整编译33个C/汇编源并链接通过，0错误0警告。见[日志](./build.log)、[构建结果](./build-result.json)及[构建脚本](./build.py)。
- 新ELF为build/Followline_encoder_swap.elf；原Debug/Followline.elf保持原SHA-256：a30df311c66064529a1aaed2d5ef7c151d38556e1112edbe36c3c957c0b2b30e。没有覆盖当前ST-Link读回依赖的ELF。
- 修改前文件保存在before/；[逐文件差异](./changes.diff)以项目相对路径记录。

## 验证边界与下一步

未运行CubeMX再生成，.ioc与源码手工同步；未烧录、复位或访问ST-Link，没有新增硬件验收。新引脚的板载占用、电平、计数方向、CPR和干扰表现仍待实物验证，不能把构建通过当成编码器已验收。

先在原理图按上述P1/P5针号换网络名，修复VCC混网，运行ERC/DRC并检查完整网表。之后单独验证两组编码器，读取右轮htim4和步进htim3，手转轴观察计数和正负方向，再进行动力测试。仍须处理当前固件复位后自动左轮测试的既有行为。
