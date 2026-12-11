# 当前VS Code工程外设配置

> 2026-10-30巡线模式更新：当前默认已切换到上电待机的灰度巡线模式，旧自动3秒双轮测试保留但不是默认运行入口。先全白底按PG1/MODE标定，再居中黑线按PG0/RUN启动；再次按RUN停止。详见[巡线实操](./README_LINE_FOLLOW.md)。以下自动双轮流程仅适用于切回APP_TEST_WHEELS=1后。


更新：2026-10-30，STM32F407ZGT6，HAL F4 V1.28.3，CubeMX 6.18.1，CMake。

当前有效接口以[引脚迁移记录](./README_PIN_MIGRATION.md)、[总配置](../../电子系统设计/docs/总配置_不要轻易更改.md)及本目录Followline.ioc为准。旧CubeIDE目录保留作历史基线。

| 功能 | 当前接口 |
|---|---|
| 双轮PWM | PE9/TIM1_CH1、PE11/TIM1_CH2，20kHz |
| 双轮方向、共用STBY | PD0/PD1、PD2/PD3，PD4 |
| 左/右轮编码器 | PA0/PA1 TIM2、PB4/PB5 TIM3 |
| 步进STEP/DIR/EN | PE6 TIM9_CH2、PE4、PE2 |
| 步进反馈 | PB6/PB7 TIM4、PC6 TIM8、PG5 Z |
| 灰度OUT/AD0/AD1/AD2 | PF3/PF5/PF6/PF4 |
| 相机I2C | PF1 SCL、PF0 SDA，F407从机0x12 |
| OLED | PB8 SCL、PB9 SDA，I2C1 |
| RUN/MODE、限位 | PG0/PG1、PG3/PG4 |
| 调试串口、SWD | USART6 PG14/PG9、PA13/PA14 |

默认是双轮单次自动测试：复位后等待3秒，最高左30%、右28.5% PWM运行3秒后关闭输出。尚无速度闭环和循迹控制。操作见[双轮说明](./README_WHEEL_TEST.md)。

执行“STM32: Flash and run (no debugger)”会编译、下载、校验并复位。只编译则执行CMake Build。当前已通过引脚交叉检查和双轮/步进两种构建；未执行本轮硬件烧录或验收。
