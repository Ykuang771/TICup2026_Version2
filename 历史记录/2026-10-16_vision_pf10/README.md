# 视觉I2C2迁移至PF1/PF0

日期：2026-10-16。用户选择PF1/PF0方案并要求同步各文件、重新盘点空闲资源。

## 当前接线

| 信号 | 原F407脚 | 新F407脚 | MaixCAM2端 |
|---|---|---|---|
| SCL | PB10 | PF1 | A8/I2C7_SCL |
| SDA | PB11 | PF0 | A9/I2C7_SDA |
| GND | GND | GND | GND |

F407仍用I2C2从机、AF4开漏、100kHz、7位地址0x12、原13字节协议。信号上拉至3.3V。相机端代码及I2C7/A8/A9保持，不连接两板电源正输出。ST引脚依据：[数据手册Table9](https://www.st.com.cn/resource/en/datasheet/stm32f405rg.pdf)。

## 修改范围

- .ioc把PB10/PB11的视觉信号迁至PF1/PF0，Mcu.Pin列表同步；其余属性全部一致。
- main.h把VISION_I2C_SCL/SDA改为GPIOF的1/0脚。
- i2c.c只修改I2C2的GPIOF时钟、引脚注释、初始化和反初始化端口；I2C1/OLED、IRQ、接收地址和其他代码保持。
- 已同步工程README、总配置、GPIO资源、任务表、电源建议、相机README、资源盘点和项目枢纽；修正旧说明中“无需重烧F407”和A1/A0当前接法的过期内容。旧接法验证记录保留历史标注，不能作为PF新脚验收。
- MaixVision/main.py未修改且逐字核对保持。

## 验证

- [配置校验](./validation.json)：41项无重复，33应用+2SWD+6虚拟；除视觉两脚及列表项外其他.ioc完全一致；I2C除GPIO迁移外逐字保持。
- [构建日志](./build.log)：完整编译链接33个源文件，0错误0警告。[构建结果](./build-result.json)。新固件build/Followline_vision_pf10.elf。
- 原Debug/Followline.elf保持原校验值，未覆盖旧固件SWD读取依赖的ELF。before/为本轮11个文件的修改前备份；[差异](./changes.diff)。

## 最新空闲资源

详见[资源盘点](../../docs/PCB补图与空闲GPIO资源盘点.md)和[快照](./resource-snapshot.json)。已分配35脚，未被工程分配79脚（含晶振/USB/启动等受限脚，不能等同全部可直接使用）。

- 可新增7路PWM：TIM5_CH3/CH4=PA2/PA3；TIM11_CH1=PF7；TIM12_CH1/CH2=PB14/PB15；TIM13_CH1=PA6或PF8；TIM14_CH1=PA7或PF9。5组时基，同定时器共享频率，各“或”只算同一路。
- 独立空闲I2C3：PA8/SCL、PC9/SDA。I2C1 PB8/9已给OLED，可按地址/电平条件共用；I2C2 PF1/0已给相机，PB10/11只是其替代脚，不是额外总线。
- PB10/11释放，可选USART3 TX/RX；也可用PB10/SPI2_SCK配PC2/MISO、PC3/MOSI，避免占用TIM12的PB14/15及CAN2的PB12/13。
- USART2 PD5/6或PA2/3、UART4 PC10/11、SPI1 PA5/6/7、SPI3 PC10/11/12等仍未配置；选择时排除同脚复用冲突。TIM10两候选PB8/PF6仍被OLED/循迹占用。

## 边界与下一步

未修改EDA工程、未烧录、复位或访问ST-Link，没有新增硬件通信验收。新引脚需F407烧录本次新固件后才会工作；现板仍是原固件。断电后按A8→PF1、A9→PF0换线，再安排独立烧录和连续收帧验收，核对计数、时间戳和坏帧。烧录前考虑当前自动左轮测试；ST-Link读回工具应使用与实际已烧录固件一致的ELF。
