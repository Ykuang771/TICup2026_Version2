# 步进驱动控制口迁移至PE6/PE4/PE5

日期：2026-10-16。用户明确要求将步进驱动控制口改为PE6、PE4、PE5和GND，并同步所有配置表。

## 当前有效映射

| 功能 | 修改前 | 修改后 | MCU配置 |
|---|---|---|---|
| STEP | PA2/TIM9_CH1 | PE6/TIM9_CH2 | AF3、PWM输出，PSC=167、ARR=999、预设1kHz、CCR2=0 |
| DIR | PE7 | PE4 | GPIO推挽输出，初始低 |
| EN | PE8 | PE5 | GPIO推挽输出，初始低；有效电平仍须按D36A核实 |
| 信号地 | GND | GND | 共地 |

[ST官方数据手册](https://www.st.com.cn/resource/en/datasheet/stm32f405rg.pdf)确认PE6支持TIM9_CH2、AF3；PE4/PE5可用作普通GPIO。PE5本身兼有TIM9_CH1功能，但本方案设普通GPIO EN，不同时输出CH1。

原PA2/PE7/PE8释放，当前仍为33应用GPIO+2SWD。步进编码器PB6/PB7→TIM4、PC6/PWM→TIM8、PG5/Z及两轮、循迹、视觉等保持。以后启动/设置STEP占空比须使用htim9和TIM_CHANNEL_2，当前应用没有启动步进。

## 同步范围

- Followline.ioc：针脚与Mcu.Pin列表、STEP复用、TIM9 PWM共享信号与通道元数据均改CH2。
- main.h：STEP_PULSE/STEP_DIR/STEP_EN宏改为PE6/PE4/PE5。
- tim.c：PWM ConfigChannel改CH2，PostInit改GPIOE时钟、PE6 AF3；其余定时器代码完全不变。
- gpio.c无需改正文：原代码已通过STEP_DIR/STEP_EN宏在GPIOE设置初始低和推挽输出，宏更新后即对应PE4/PE5。
- 总配置、GPIO资源、总任务表、电源与PCB建议、PCB补图与资源盘点、工程README及PROJECT_HUB全部同步；TFT备用复位脚改建议PE1以避开PE4/DIR。
- 空闲资源表同步：PA2加入TIM5_CH3候选，TIM9备用变为CH1/PA2；PE4/PE5/PE6移出空闲表，PE7/PE8加入。可新增PWM输出由6路增为7路，仍是5组独立频率，数量取决于后续SPI等复用选择。

## 验证

- [配置校验](./validation.json)：41项引脚列表无重复；除三组控制脚及TIM9通道元数据外，其余.ioc属性全部不变；编码器与其余TIM源码逐字保持。
- [构建日志](./build.log)：用现有CubeIDE GNU Tools for STM32 13.3.rel1完整编译链接33个源文件成功，0错误0警告。[构建结果](./build-result.json)。
- 新ELF：build/Followline_step_pe645.elf。既有Debug/Followline.elf保持原校验值，不影响旧固件SWD读回。
- before/保存变更前文件；[差异](./changes.diff)记录10个实际修改文件。历史run与备份中的旧表保留为历史证据，不作当前接线依据。

## 边界

未运行CubeMX再生成，.ioc与代码手工同步；未修改EDA工程、烧录、复位或访问ST-Link，无新增运动验收。此处只是D36A信号功能分配，不等于原厂端子接法或3.3V电气兼容性已确认。低电平EN能否禁用仍待资料/实测。
