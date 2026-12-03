# PCB引脚迁移记录（2026-10-30）

> 2026-10-30巡线模式更新：当前默认已切换到上电待机的灰度巡线模式，旧自动3秒双轮测试保留但不是默认运行入口。先全白底按PG1/MODE标定，再居中黑线按PG0/RUN启动；再次按RUN停止。详见[巡线实操](./README_LINE_FOLLOW.md)。以下自动双轮流程仅适用于切回APP_TEST_WHEELS=1后。


依据：组长发送的2026-10-23《GPIO资源与接线方案.md》，原文快照保存在 `backups/pin-migration-20261030/leader-pin-plan.md`。只迁移当前VS Code工程；原CubeIDE工程保留作历史参考。未修改PCB文件，也未执行烧录。

## 引脚变更

| 功能 | 原接线 | 新接线/配置 |
|---|---|---|
| 右轮编码器A/B | PA6/PA7 | PB4/PB5，TIM3_CH1/CH2，AF2 |
| 步进STEP | PA2，TIM9_CH1 | PE6，TIM9_CH2，AF3 |
| 步进DIR/EN | PE7/PE8 | PE4/PE2 |
| 视觉通信 | PB10/PB11，USART3 RX DMA | PF1=SCL、PF0=SDA，I2C2从机，7位地址0x12 |
| 循迹 | PF3～PF10八路独立输入 | PF3数字OUT，PF5/PF6/PF4分别为AD0/AD1/AD2 |
| 电池采样 | PC0 ADC1_IN10 | 取消，PC0为备用焊盘，无分压保护 |
| PD5/PD6 | USART2 | 备用，不初始化 |

保持原配置：左轮PE9/TIM1_CH1、右轮PE11/TIM1_CH2、方向PD0～PD3、共享STBY=PD4；左编码器PA0/PA1；步进反馈PB6/PB7、PC6、PG5；OLED PB8/PB9；按键PG0/PG1；限位PG3/PG4；调试串口USART6 PG14/PG9；SWD PA13/PA14。U1编号是组长核心板接口编号，不是裸芯片管脚号。

## 同步修改

- `.ioc`：32个应用GPIO、2个SWD。移除ADC1/USART2/USART3及其DMA，加入I2C2及事件/错误中断，保留HAL F4 V1.28.3。
- CubeMX 6.18.1在备份下的隔离目录生成新初始化，导入main.h、gpio/tim/i2c/usart、IRQ、HAL配置和生成的CMake清单；保留原USER CODE。寄存器/AF依据本机CubeMX数据库及其实际生成结果交叉检查。
- `stepper_test.c`：TIM9比较、启动、停止全部改为CH2；预装载改OC2PE。不改变TIM1、原步进控制算法及模式选择。
- `gray_mux.c`：按地址0～7轮询PF3，切地址后至少等待1ms，不阻塞主循环。`gray_raw[8]`是原始电平，`gray_raw_bits`在一轮完成后发布，`gray_scan_count`累计整轮次数。通道物理左右顺序、黑白极性待标定，不输出循迹控制命令。
- `vision_i2c.c`：地址监听中断接收13字节，STOP后检查帧头、XOR、valid和quality范围；短帧/总线错误恢复，超300ms无有效协议帧则置online/valid为0。不阻塞双轮任务；不直接闭环控制步进或底盘。
- `main.c`：取消旧初始化，加入I2C2和两个新任务；默认仍为双轮测试。

## 运行行为保留

每次上电或复位等待3秒，两轮同时执行3秒测试（500ms加速、2秒保持、500ms减速），然后关闭驱动，不循环。左轮峰值30%，右轮28.5%；电机方向左+1、右-1；补偿系数左1000、右950。编码器方向参数尚未验收，保留原值，不自动修改以掩盖计数问题。

执行VS Code任务 `STM32: Flash and run (no debugger)`，加载的仍是 `build/Debug/Followline.elf`。下载前架空两轮。当前没有RUN整机启动逻辑、速度PI/PID和循迹闭环，不应把本次引脚迁移理解为这些功能已完成。

## 相机协议

相机需使用新版I2C发送程序：MaixCAM2 I2C7主机，A8/SCL→PF1、A9/SDA→PF0，共地，100kHz，目标7位地址0x12。F407 HAL的OwnAddress1为0x24，不要让相机也重复左移地址。每次写事务直接发送完整13字节，不发送寄存器前缀。旧的本地MaixVision/main.py仍用UART，本次未改相机端应用。

| 字节 | 内容 |
|---|---|
| 0/1 | AA/55 |
| 2 | valid 0或1 |
| 3/4 | 小端int16，位置cm×100 |
| 5/6 | 小端int16，速度pixel/s×10 |
| 7 | quality 0～100 |
| 8～11 | 小端uint32，相机毫秒时间戳 |
| 12 | 前12字节XOR |

接收观察变量：`vision_frame_count`、`vision_bad_frames`、`vision_bus_errors`、`vision_restarts`、`vision_online`、`vision_valid`、`vision_position_cmx100`。有正确无球帧时online可为1、valid为0；online只表示近期收到合法协议帧。异常物理总线（持续拉低/缺上拉）需要修正接线，软件重启不保证恢复。

## 验证与边界

- `python tools/check_pin_config.py`：32个应用引脚、SWD、备用脚、头文件/IOC对应、TIM3端口/AF、TIM9_CH2、地址与双轮参数通过。
- 默认Debug全量构建：0错误、0警告。
- 独立目录 `build/PinCheckStepper` 的步进模式构建：0错误、0警告；该模式仅用于编译检查，默认下载任务仍指向双轮版本。
- CubeMX生成与构建日志：`backups/pin-migration-20261030/`。
- 软件验证不代表新PCB实测通过。未在硬件上验证I2C中断、短帧恢复、灰度时序或换脚后编码器方向。

## 接线后回归顺序

1. 两轮架空，烧录双轮版，检查等待、同向旋转、自动停止。
2. 让CPU持续运行，手转左右轮，再在停止后查看累计计数；右轮现在应接PB4/PB5。
3. 灰度OUT接PF3，AD0/1/2接PF5/PF6/PF4；移动黑白线逐通道观察原始值，先不接入电机控制。
4. 相机接PF1/PF0并使用I2C发送；观察frame_count增加、断开后online/valid失效、重连后恢复。确认SCL/SDA外部上拉到3.3V。
5. 单独切换步进模式后验证PE6脉冲及PE4/PE2方向使能。初始TIM9为1MHz计数时基；步进模式会为低速调频切到50kHz，这是原算法行为。

修改前Core、IOC、CMake和共享文档都在备份目录；不要直接将旧PA6/PA7、PA2/PE7/PE8的固件烧到新接线后宣称验收通过。
