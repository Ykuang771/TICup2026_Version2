# 双轮接线与开环验收

> 2026-10-30巡线模式更新：当前默认已切换到上电待机的灰度巡线模式，旧自动3秒双轮测试保留但不是默认运行入口。先全白底按PG1/MODE标定，再居中黑线按PG0/RUN启动；再次按RUN停止。详见[巡线实操](./README_LINE_FOLLOW.md)。以下自动双轮流程仅适用于切回APP_TEST_WHEELS=1后。


> 2026-10-30：当前接线按组长新版PCB迁移，右轮编码器改为PB4/PB5；其余变更与回归步骤见[引脚迁移记录](./README_PIN_MIGRATION.md)。双轮自动测试、方向及左右1000/950补偿保留。旧CubeIDE工程未迁移，不能混用。

> 当前微调值：上一轮970仍有向左偏移，按用户要求小幅继续补偿，右轮系数改为950、左轮保持1000。公共PWM为300时，左右峰值分别30%和28.5%。时间和方向不变，此轮效果待实测；下方970说明为前一轮记录。

> 直行微调：用户确认两轮方向已一致，运行3秒向左偏约一个轮宽。先试开环补偿：`wheel_left_pwm_trim_permille=1000`、`wheel_right_pwm_trim_permille=970`，左轮峰值30%，右轮峰值29.1%（相对减3%，并非降低3个百分点）。3秒时长、斜坡与方向不变。系数在每次启动时锁存，允许1～1000，超范围报故障4；停止后再改，作用于下一次测试。`wheel_right_pwm` 的负号表示接线方向反转，绝对值是实际PWM千分比。此微调是经验初值，尚无本轮实测；在同一路面、相近电量及相同起点姿态下至少测试3次。仍左偏可试960，若右偏可回调980，避免同时修改两侧。编码器方向/CPR和速度环尚未验收，不能保证换电量、换路面后仍直行。

> 2026-10-16 双轮与方向更新：用户已确认两轮均转动，但左轮前进、右轮反向。因此右轮电机方向默认值改为-1，左轮保持+1；编码器方向仍需实测。自动命令为5（双轮正向），初始化后等待3秒，两轮同时用500ms升至30% PWM、保持2秒、500ms降至零，再共同关闭STBY。右轮使用PE11/TIM1_CH2及PD2/PD3，与总配置一致。反向修正后的实物结果待验证，此版本不保证整车直行。以下“左轮自动”说明是上一版历史记录，当前行为以本段为准。

> 2026-10-16 更新：用户要求独立自动运行。当前固件初始化后等待3秒，自动执行一次左轮测试：500ms升至30% PWM、保持2秒、500ms降至零，共3秒，然后STBY=0，持续停机。每次上电/复位重复一次；右轮不启动。默认 `wheels_interface_confirmed=1` 为用户授权的预设，不表示已测量接口电压。
>
> 推荐运行入口：结束调试，两轮架空，Ctrl+Shift+P → Tasks: Run Task（任务:运行任务）→ `STM32: Flash and run (no debugger)`。任务依次配置、编译、下载校验、复位，不启动GDB。无需WATCH命令。以终端下载/校验结果确认烧录，轮子实物动作仍需现场验证。
>
> `wheels_trial_started=1` 表示程序启动过测试，`wheels_trial_done=1` 表示测试结束或取消/故障；须结合 `wheels_fault=0`、`wheels_elapsed_ms>=3000` 判断正常完成，不代表轮子确实转动。下面的调试变量操作保留作手动排查参考，默认值以本更新为准。

本版本在 Followline_VSCode 中开发，原 CubeIDE 工程没有改动。只用于两轮架空的接线、方向和编码器验证；没有速度 PI/PID，也没有地面直行控制。当前仅完成软件构建，实物结果待记录。

## 代码与模式

- `Core/Src/main.c`：默认 `APP_TEST_WHEELS=1`、`APP_TEST_STEPPER=0`，初始化调用 `Wheel_TestInit()`，主循环调用 `Wheel_TestTask()`。
- `Core/Src/wheel_test.c` 与 `Core/Inc/wheel_test.h`：双轮命令、共同 STBY、两路 PWM、编码器采样、短时斜坡测试。
- `CMakeLists.txt`：加入 wheel_test.c；步进文件继续保留。
- `Core/Src/stm32f4xx_it.c`：CPU 异常处理入口先关闭双轮输出。
- `backups/before-wheels-20261009/`：修改前的 main.c、CMakeLists.txt、stm32f4xx_it.c。
- 恢复步进测试：把 `APP_TEST_WHEELS` 改为 0、`APP_TEST_STEPPER` 改为 1，重新编译烧录。两者不能同时为 1。两者均为 0 会进入旧的左轮上电自动测试，不用于整车正常运行。

## 接线

| STM32 | TB6612 / 编码器 |
|---|---|
| PE9 | PWMA，左轮 TIM1_CH1 |
| PD0 / PD1 | AIN1 / AIN2 |
| PE11 | PWMB，右轮 TIM1_CH2 |
| PD2 / PD3 | BIN1 / BIN2 |
| PD4 | STBY，两轮共用 |
| PA0 / PA1 | 左编码器 A / B，TIM2 |
| PB4 / PB5 | 右编码器 A / B，TIM3（2026-10-30新版PCB） |

AO1/AO2 接左电机动力线，BO1/BO2 接右电机动力线。TB6612 VCC=3.3 V；VM 按电机额定电压核对；编码器电源与 A/B 输出电平必须按实物资料核对。信号共地。不能由截图引脚表推断电机额定电压、堵转电流或编码器供电。

## 烧录与第一次测试

1. 两轮架空，保持可立即断开动力电源。停止旧调试会话，不在运动中直接重新烧录。
2. VS Code：选择 Debug，执行 CMake Configure、Build，使用 `build/Debug/Followline.elf` 启动 ST-Link 调试。
3. 调试配置已移除runEntry，不再主动设置main入口断点；手工断点仍由VS Code管理。初始化后3秒将自动启动左轮测试，测试前两路占空比为0，没有步进STEP脉冲。
4. 等待后暂停，添加 WATCH 变量：`wheels_state`、`wheels_fault`、`wheels_stby`、`wheels_pwm_permille`、`wheels_command`、`wheel_left_position`、`wheel_right_position`、`wheel_left_encoder_delta`、`wheel_right_encoder_delta`。
5. 当前自动版预置 `wheels_interface_confirmed=1`。该标志不会自动检测电压或过流，接通动力前仍需核对电源。
6. 默认 `wheels_pwm_permille=300`（30%）、`wheels_run_ms=3000`（3秒）。左轮从零用500ms升至30%，保持，最后500ms减速；启动测试3秒时关闭STBY。右轮不启动。手动重测仍可使用命令1。
7. 至少等待4秒再暂停查看，正常应 `wheels_state=0`、`wheels_fault=0`、`wheels_stby=0`。
8. 按命令表分别测试，命令被消费后自动归零，每次都要重新写入。

调试控制台显示可以用 `>` 发送 GDB 命令时，可输入：

```text
>set variable wheels_interface_confirmed = 1
>set variable wheels_pwm_permille = 200
>set variable wheels_run_ms = 3000
>set variable wheels_command = 1
```

写入后按 F5。也可在 WATCH 对变量右键选择设置值。

## 命令与参数

| wheels_command | 动作 |
|---|---|
| 0 | 无命令 |
| 1 / 2 | 左轮正向 / 反向 |
| 3 / 4 | 右轮正向 / 反向 |
| 5 / 6 | 两轮正向 / 反向，仅在两侧方向已核对后使用 |
| 7 | 两轮立即关闭输出 |
| 8 | 待机时清零两侧软件累计位置；不修改硬件计数器 |
| 9 | 关闭输出、清除可恢复的命令故障；初始化失败需修复后复位 |

`wheels_pwm_permille` 允许1～500；200为20%，500为50%，不是转速百分比。初测不转时先检查供电、STBY、PWM和摩擦，再以50（5%）为步长逐步增加，不在堵转状态持续通电。`wheels_run_ms` 允许1200～10000，包含起停斜坡。两者在启动时锁存，中途更改仅作用于下一次测试。

`wheel_left_motor_sign=+1`、`wheel_right_motor_sign=-1`。右轮已根据用户反馈反向修正，无需交换接线。命令5现在请求两轮向整车前方驱动，命令6请求两轮向后驱动；效果待重新烧录验证。

`wheel_left_encoder_sign` / `wheel_right_encoder_sign` 默认+1。若向前时累计位置减少，停机后将该侧改为-1，重新清零并验收。四个方向参数仅允许+1/-1，复位会恢复源文件默认值；实测确认后再写进源码。

## 状态与故障

| wheels_state | 状态 |
|---|---|
| 0 | 待机 |
| 1 | 加速 |
| 2 | 保持 |
| 3 | 减速 |
| 4 | 故障 |

| wheels_fault | 原因 / 处理 |
|---|---|
| 0 | 无故障 |
| 1 | 接口未确认；核对后置确认标志为1，再发9清故障 |
| 2 | HAL启动失败；检查后复位，不用命令9恢复 |
| 3 | 定时器配置不符；核对TIM1 PSC=0/ARR=8399、TIM2 ARR=0xffffffff、TIM3 ARR=65535后重新构建 |
| 4 | 命令、占空比、时长或方向参数非法；修正后发9 |
| 5 | 运行时收到新的启动/清零命令；已经停机，发9后重新测试 |

## 编码器检查与后续标定

默认两侧编码器一直采样，不必使能动力就能手动检查。STBY=0时，待机发命令8，继续运行后缓慢手转某轮5～10圈，停止手转、等50ms再暂停，查看累计位置。分别测正转、反转和每圈计数，不套用步进电机4096。

- `wheel_*_encoder_raw`：硬件原始计数，无方向修正。
- `wheel_*_encoder_delta`：本次实际采样间隔内的增量，有方向修正。
- `wheel_*_position`：软件累计计数，有方向修正。
- `wheel_*_counts_per_second`：计数/秒，未标定CPR前不能称为RPM或m/s。
- `wheels_sample_ms`：实际采样间隔，正常约20ms。

TIM2按32位、TIM3按16位模差分处理回绕；每次采样净增量必须小于各计数器半量程。调试长时间暂停期间手转轮子可能超过这个范围，尤其是右轮；测圈时让CPU持续运行。

## 调试暂停的边界

自动停止依赖主循环执行。运动时暂停CPU、停止调试、断开USB或卡死主循环，并不能保证电机自动停止；定时器PWM可能继续输出。正常测试等待自动停止后再暂停。若已经在运动中暂停，先断开动力电源；或在暂停时通过GDB写 `>set variable GPIOD->BSRR = 0x00100000` 立即拉低PD4（板上STBY确实由PD4控制时），再检查。仅写command=7要恢复CPU执行后才能生效。

此版本没有按键启动/停止、过流检测、硬件看门狗和速度闭环。STOP为关闭驱动后的滑行，不能保证立即机械静止。

## 实测记录

每次记录：轮子、命令、实际转动方向、PWM、累计计数、电池与VM电压、是否自动停机。先完成左右轮各自正反转与编码器CPR，再实现20ms速度计算和两侧独立PI，最后落地测试1m直行。
