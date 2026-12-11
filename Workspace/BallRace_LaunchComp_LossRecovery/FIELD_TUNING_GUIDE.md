# H 题循线稳球现场调参指南

适用固件 **`2026121103` 至 `2026121106`**。核对日期 **2026-12-11**。源码位置以仓库的 `Workspace/BallRace_LaunchComp_LossRecovery` 为基准。各版沿用表中的 0422 调参默认值，现场已经热改的值以板上读回为准。

实车反馈是 A→B 勉强能稳住，减速后约 **25 s** 跑一圈，弯道仍可能把球送入端头盲区。第 4 问测 A→B 中心稳球，应 `≤8 s`；第 5 问测中心整圈，第 6 问测指定点整圈，均应实际通过 A 且 `≤30 s`。三问都要核对球心相对目标的最大绝对偏差是否 `≤1 cm`。25 s 是先前试跑反馈，验收仍要看 A 点录像、球位和丢检段。

## 1. 开始前怎么操作

1. 使用当前源码时，运行 **STM32: Flash and run (no debugger)**。1106 沿用 1105 的稳球控制，并支持 [ST-Link 独立点动](README.md#2026121106-st-link-台架点动)。需要复测旧基线时，可用下方命令烧录本地归档的 `2026121103` ELF。若 `-l st-link` 查不到探头，先恢复 USB 枚举，再执行烧录。
2. 停机设 `line_bench_mode=1`，手调水平并将球静置在中心，按 RUN 锁点。车头与车尾各轻拨约 **2 cm**。记录 OLED 球位、STEP、丝杆位移和哪一端升高。车头读负坐标，应相对抬高车头端，稳住球后再测另一侧。车尾读正坐标，应相对抬高车尾端。每侧记录从拨球到首次有效动作、回到 ±1 cm 的时间和第一次过冲。两侧方向确认后再上赛道。
3. 不动或慢时，保持同一次 RUN 读状态。若现场停在 `ENC WAIT` 或 `BERR`，先拍下 OLED，停车后保存录波。每次静车录波建议 RUN 至少 1 秒。预备下赛道时，停机并等步进释放，再将 `line_bench_mode` 写回 `0` 并读回。

```powershell
$cli = Join-Path $env:LOCALAPPDATA 'stm32cube/bundles/programmer/2.23.0/bin/STM32_Programmer_CLI.exe'
& $cli -l st-link
# 使用 1103 ELF/Map 归档时运行这一组命令。
$base = './build/2026121103'
& $cli -c port=SWD -w "$base/Followline.elf" -v -rst
.\tools\tune_ball.ps1 -CliPath $cli -FirmwareVersion 2026121103 -MapPath "$base/Followline.map" -Name line_bench_mode -Value 1
.\tools\read_ball_state.ps1 -CliPath $cli -FirmwareVersion 2026121103 -MapPath "$base/Followline.map"
# 拨球、记录并停车后执行。
.\tools\tune_ball.ps1 -CliPath $cli -FirmwareVersion 2026121103 -MapPath "$base/Followline.map" -Name line_bench_mode -Value 0
```

读取和调参脚本默认使用 `2026121106` 与 `build/Debug/Followline.map`。ST-Link 热连接读的是一次连续的 SRAM 区间，运行中可重复读取以核对转瞬即逝的状态。

| 现场读数 | 判断和下一步 |
| --- | --- |
| `vision_online=1`，但 `vision_valid=0`、质量低于 30，或帧计数停住 | 当前球样本不可用。查相机的有效标志、质量、更新率和反光。在可见控制中，距最近可信样本还须 ≤100 ms。 |
| `ball_stage=6` 或 `ball_error≠0` | 按故障码定位。`3` 是绝对编码器不可用，`4` 是行程限位，`7` 是步进驱动错误，`8` 是电机反馈反向，`9` 是电机没有进展，`12` 是编码器角度跳变。 |
| `ball_stage=5`、`ball_encoder_waiting=1` 或暂停计数增长 | 编码器保护停止出脉冲。查 MT6816 PWM、供电和共地。持续无有效反馈达到 100 ms 时出现 `BERR3`。 |
| `ball_stage=5`、视觉和编码器都有效，球持续偏约 2 cm，但 `ball_tilt_target_deg` 和 `ball_motor_target_deg` 接近零 | 确认 `line_bench_active=1`、锁点和球速，核对控制分支。默认参数下，近静止的 2 cm 偏差应产生约 1.3° 名义杆角和 24° 电机目标角。 |
| 电机目标角与实际角差持续大于 `1.3°`，`stepper_actual_hz` 却一直为 0 | 查步进使能、状态、等待和故障。若指令稳定且电机误差进入到位滞回区，维持扭矩时可以读到 0 Hz。 |
| `stepper_actual_hz>0` 持续出现，电机角或丝杆仍不走 | 示波器对照 STM32 STEP 和驱动器 STEP 输入，同时查 DIR、EN、供电和机构。这个 Hz 值来自定时器配置。 |

0421 的实车录波在 RUN 后 2.952 s 已见车头偏移约 `−2.06 cm`，当时 `cmd=+2.73°`、`act=+2.66°`、`hz=139`。6.408 s 时已进入车头端回拉，`cmd=+8.50°`、`act=+8.43°`、`hz=0`，差约 1.25° 电机角，处于 1.3° 重启阈值内。这段先用视频和实物量清杆子的升降方向、实际坡度与端头阻力。原始 Flash 头记录 7 次丢球，18.290 s 时以循线故障结束。

### 调参通用操作

1. 用同一套源码、固件、ELF 和 Map。在 VS Code 打开融合工程目录，修改源码后通过 **Tasks: Run Task → STM32: Flash and run (no debugger)** 编译和烧录，再核对版本。若队友手里只有旧 handover 镜像，应另外取得对应的 `0421` 源码和调试文件。 [VS Code 任务](.vscode/tasks.json#L26) · [固件版本定义](Core/Src/main.c#L76)
2. 保持同一赛道、电池、相机位置和管子水平参考。先用 `0 cm` 锁点做对照，问题解决后再试 `+2 cm`、`−2 cm`。按 `RUN` 时同时锁住当前球位和手调的杆水平参考。OLED 应有可信的球位读数，球在按下前应基本静止。 [锁点及参考角](Core/Src/ball_beam.c#L248)
3. 每轮只改一个量。保存旧值、试值、起点、发生问题的路段和结果。若出现来回猛摆、内轮频繁停转、脱线或滑块逼近端点，按 `RUN` 或 `MODE` 停车，恢复上次可用值。

表中的调整方式有三种。

| 标记 | 操作 |
| --- | --- |
| **脚本** | 停机且步进释放后，通过 `tools/tune_ball.ps1` 用 ST-Link 热连接写入并读回。 |
| **表达式** | 可在 CubeIDE 的 Expressions 中改 RAM。使用板上固件对应的 ELF/Map。也可以改默认值并重新烧录。 |
| **重烧** | 该量属于宏、构建参数或公式常数，改源码或构建配置后重新烧录。 |

热调值在复位后恢复默认。确认有效后才改源码默认值。热调时先关闭占用 ST-Link 的其他调试会话。

在融合工程目录打开 PowerShell。将下面的 `$cli` 改成现场实际安装的 STM32CubeProgrammer CLI 路径。脚本默认使用 `build/Debug/Followline.map`，也可通过 `-MapPath` 指定同一次构建的 Map。

```powershell
$cli = Join-Path $env:LOCALAPPDATA 'stm32cube\bundles\programmer\2.23.0\bin\STM32_Programmer_CLI.exe'

# 先读当前值，再按排查结论写入。示例只用于已确认丢球方向正确的情况。
.\tools\tune_ball.ps1 -CliPath $cli -Name ball_loss_rescue_tilt_deg
.\tools\tune_ball.ps1 -CliPath $cli -Name ball_loss_rescue_tilt_deg -Value 4.5

# 台架试验前设 1。停机后改回 0 才能跑圈。
.\tools\tune_ball.ps1 -CliPath $cli -Name line_bench_mode -Value 1
```

[调参脚本及可写参数清单](tools/tune_ball.ps1#L10)

## 2. 先用现场现象选参数

按静车、A→B、全圈逐级复测，每轮只改一个量。静车先排除故障并确认两个方向，再用默认值跑 A→B。如果 `act` 跟得上、有效视觉下回位仍慢且角度未触限，先做 `ball_kp: 2.2 → 2.4` 对照。若 `cmd` 已产生而 `act` 落后、步频还有余量，则优先单试 `ball_motor_servo_gain: 46 → 52`。全圈先复测默认弯速，结合视频按下表区分入弯前、弯中和端头。连续复测时记录回位速度、第一次过冲、丢球路段和过 A 时间。第 6 问验收用实际指定锁点，录像核对全程 `±1 cm` 及实际过 A `≤30 s`。

1105 台架在两侧拨球回位通过后，各补一趟靠近可见端头并向外滚的测试。确认车头失球出现 `vl=2`、正回拉角，车尾出现 `vl=1`、负回拉角。看 `cmd` 是否持续保持回拉方向、`act` 是否跟上，以及球重新入镜后能否在锁点附近刹住。上车测 A→B 时同步记录首次偏移方向、杆的实际运动和 `ball_total_ff_deg`，判断早期动作是球反馈还是叠加的前馈。

| 看到什么 | 先处理什么 | 本轮看什么 |
| --- | --- | --- |
| A→B 起步时，管子把球继续往车头送 | 核对相机正负端、实际抬升端、台架反馈和起步前馈方向。 | 球朝哪边滚、哪端相对抬高、`ball_total_ff_deg` 的符号。 |
| 刚进 B 或 D 就甩球 | 先看是否已在弯前完成减速。只提前减速时机，再比较。 | 轮速下降时刻、过 B/D 时刻、球开始偏移时刻。 |
| 入弯平稳，弯中逐渐滑向端头 | 查看是哪一段，再决定是否微降该弯底速。如果已丢检，先查端头恢复是否触发。 | BC 与 DA 各自的球位峰值、`vv`、`vl` 和实际圈时。 |
| 丢检后持续 `vl=3` | 方向尚未确认。查最后几帧球位和球速、相机是否连续发帧，再考虑端头判定。 | `vv=1` 的最后球位和运动方向，实物是否已到端头。 |
| `vl=1/2`，`cmd` 已朝正确方向但 `act` 落后 | 查 `hz` 和机械响应。只有步频还有余量时才试提高位置环增益。 | `cmd` 与 `act` 的差、步频爬升以及滑块是否顺畅。 |
| `vl=1/2`，`act` 能跟上，球仍在端头 | 先试初始救球角，再考虑救球斜率或上限。 | 球何时重新入镜，是否卡住，回来后是否冲过锁点。 |
| 球回到视野后冲过目标 | 用实测球速和杆角判断是否制动过晚，再调回程制动提前量。 | 从重捕到第一次过零的速度和随后两次摆幅。 |

## 3. 循线、弯速和 A 点停车

PWM 以千分比表示。公共 PWM 是左右轮叠加循线差速之前的目标，实际速度受转向修正、电池和路面影响。标准赛道约 `6.14 m`，整圈里程的 `10‰` 约为 `6 cm`。

| 参数 | 代码位置 | 0422 默认值 | 作用及调整参考 | 方式 |
| --- | --- | --- | --- | --- |
| `line_bench_mode` | [line_follow.c:65](Core/Src/line_follow.c#L65)，分支在 [第 451 行](Core/Src/line_follow.c#L451) | `0` | `0` 为正常跑车，`1` 为台架，仅稳球且关闭底盘前馈。停机后设值，下一次按 RUN 生效。方向试验先用 `1`，下赛道前改回 `0`。 | 脚本 |
| `line_race_first_pwm` | [line_follow.c:81](Core/Src/line_follow.c#L81) | `320‰` | A→B 直线且循线误差较小时的目标。现阶段 A→B 勉强达标，先保留。只有确认问题集中在直道巡航，才单独试 `320→310`，并复核 AB 时间。 | 表达式 |
| `line_race_fast_pwm` | [line_follow.c:78](Core/Src/line_follow.c#L78) | `330‰` | 常规快段底速，主要影响 C→D 稳定直线段及部分直道切换。弯中掉球优先调弯速。这项改变后也要核对进入 D 前的速度。 | 表达式 |
| `line_race_curve_pwm` | [line_follow.c:78](Core/Src/line_follow.c#L78) | `215‰` | BC 弯底速，覆盖 B 前减速和 C 后的缓升起点。只在 BC 弯中持续偏球时试 `215→205`。内轮低速停转或失线时恢复。 | 脚本 |
| `line_race_return_curve_pwm` | [line_follow.c:79](Core/Src/line_follow.c#L79) | `205‰` | DA 弯底速，也约束回 A 的进站底速。只在 DA 弯中持续偏球时试 `205→195`，复核实际过 A 时间。 | 脚本 |
| `line_race_curve_lead_permille` | [line_follow.c:80](Core/Src/line_follow.c#L80)，速度分段在 [第 156 行](Core/Src/line_follow.c#L156) | `55‰` | B、D 前约 `34 cm` 开始渐降，到弯前约 `6 cm` 达到弯速。刚进弯就甩球，且轮速确实降晚时，试 `55→65`，两处同时提前约 `6 cm`。弯中偏球主要看该弯 PWM。 | 脚本 |
| `LAUNCH_PRELOAD_PWM`、`LAUNCH_BASE_STEP`、`LAUNCH_SOFT_MS` | [line_follow.c:11](Core/Src/line_follow.c#L11) | `130‰`、每控制步 `3‰`、`2400 ms` | 起步公共底速斜坡，与转向纠偏分开。确认两轮能同步起步且倾角方向正确后，若起步仍太急，可单独试 `LAUNCH_BASE_STEP: 3→2`，复核能否离开 A 及 AB 用时。 | 重烧 |
| `line_kp`、`line_kd` | [line_follow.c:72](Core/Src/line_follow.c#L72) | `18`、`0` | 灰度误差到左右轮差速的增益。无球或台上用独立底盘试跑确认转向问题后再调。直道蛇形可单试 `line_kp: 18→16`，转弯跟不住线可单试 `18→20`。先保留 `line_kd=0`。 | 表达式 |
| `line_race_finish_pwm` | [line_follow.c:82](Core/Src/line_follow.c#L82)，进站限值在 [第 348 行](Core/Src/line_follow.c#L348) | `240‰` | 进站请求还受 DA 弯速限制。默认实质上取 `min(240,205)=205‰`，把 `240` 改成 `220` 不会降速。只在最后急刹甩球时，可试 `195`，并核对是否实际到 A。 | 表达式 |
| `line_race_stop_advance_counts` | [line_follow.c:88](Core/Src/line_follow.c#L88)，里程制动在 [第 403 行](Core/Src/line_follow.c#L403) | `4900 counts` | 已标定圈长下提前触发里程制动，触发时 OLED 显示 `ODO`。若录像确认停在 A 前，用 `0` 做一次对照可以关闭这条提前制动分支，保留 A 横线识别和已有超限保护。记录停车位置，跑错线或漏认 A 时先校准灰度和里程。 | 表达式 |
| `line_race_lap_reference_counts` | [line_follow.c:76](Core/Src/line_follow.c#L76)，构建配置 [CMakeLists.txt:67](CMakeLists.txt#L67) | `46935 counts` | 圈内进度和弯道速度窗口的参照。换赛道、轮径或轮胎后，用实际经过 A 的多圈编码器读数重新标定。若修改构建默认值，重新配置 CMake 并核对缓存中的值。 | 表达式／重烧 |

## 4. 起步前馈和管子方向

**先把车头、车尾和相机坐标对应起来。** 将球从中心移到车头附近，记下 OLED 是正还是负。球向车头滚时，正确的动作是**管子车头端相对车尾端升高**。如果步进控制的是车尾端，降低车尾端也是同样的纠偏方向。台架模式轻拨球朝车头、车尾各一次，确认两边都能把球拉回，再去测起步。

| 参数 | 代码位置 | 0422 默认值 | 作用及调整参考 | 方式 |
| --- | --- | --- | --- | --- |
| `ball_launch_comp_enable` | [ball_beam.c:70](Core/Src/ball_beam.c#L70)，判断在 [第 561 行](Core/Src/ball_beam.c#L561) | `1` | 起步预倾和车速变化前馈的总开关。台架回拉正确但上车刚起步就送错方向时，可用 `1→0` 跑一趟短 A→B 做对照。关掉时刹车前馈也关闭。 | 脚本 |
| `ball_launch_sign` | [ball_beam.c](Core/Src/ball_beam.c) | `−1.0` | 决定起步预倾和加减速前馈的符号。首轮沿用实车的 `−1.0`。双向闭环方向用台架模式验证，台架会关闭底盘前馈。若方向正确且上车后仅起步送错方向，先关闭前馈跑一次短 A→B 对照，再根据起步及刹车录波评估符号。 | 表达式 |
| `ball_launch_kick_deg` | [ball_beam.c:72](Core/Src/ball_beam.c#L72) | `2.2°` | 轮速起转后给的起步预倾幅度。只有方向正确、杆跟得上、球仍向扰动侧滑时，才试 `2.2→2.4°`。若起步马上向另一侧滚，试 `2.2→1.8°`。代码取绝对值，输入负数不会反向。 | 脚本 |
| `ball_launch_ramp_ms`、`ball_launch_hold_ms`、`ball_launch_decay_ms` | [ball_beam.c:73](Core/Src/ball_beam.c#L73) | `80/900/600 ms` | 从轮速达到起转阈值开始，依次渐增、保持、渐退。若车已度过起步但管子还长期保持预倾，先单独试保持时间 `900→750 ms`。若关掉前馈后的对照仍向同一侧慢慢滚，先查水管水平和路面。 | 表达式 |
| `ball_accel_ff_gain` | [ball_beam.c:76](Core/Src/ball_beam.c#L76) | `1.45` | 按轮速变化估计的正加速度补偿。若预倾阶段正常，但后续再次加速才偏球，方向和时序核对后单试 `1.45→1.55`。进入匀速仍偏球时先看水平和相机零位。 | 表达式 |
| `ball_brake_ff_gain` | [ball_beam.c:77](Core/Src/ball_beam.c#L77) | `1.35` | 减速前馈增益。只在制动阶段偏球且补偿方向正确时，先核对进站速度，再试 `1.35→1.45`。如果补偿后球反向冲过目标，恢复旧值。 | 脚本 |
| `ball_accel_ff_deadband_cm_s2`、`ball_accel_ff_max_deg` | [ball_beam.c:78](Core/Src/ball_beam.c#L78) | `6 cm/s²`、`4.0°` | 前者阻止微小轮速抖动进入前馈，后者限制加减速分量的幅度。如果匀速时前馈随着编码器噪声来回摆，可单试死区 `6→8 cm/s²`。上限保持原值，除非记录明确显示补偿持续触顶且方向、时序和机构都已核对。 | 表达式 |
| `BALL_MOTOR_TO_BALL_SIGN` | [ball_beam.h:8](Core/Inc/ball_beam.h#L8)，换算在 [ball_beam.c:621](Core/Src/ball_beam.c#L621) | `+1` | 全局倾角指令到电机角的符号，影响正常反馈、前馈和救球。只有台架左右轻拨都证实反馈把球往外送，且编码器方向与实际电机动作一致时，才重新标定并考虑改为 `−1`。改完需重做两侧台架试验。 | 重烧 |

## 5. 正常稳球和步进跟踪

控制链是 **相机球位和球速 → 目标回滚速度 → 名义杆角 → 目标电机角 → STEP 脉冲**。台架用 `0 cm` 锁点，左右各轻拨 `0.5～1 cm`。先确认偏差峰值能逐次缩小，再调更大的动态扰动。C 代码中的杆角和电机角量纲不同，`1°` 名义杆角按当前比例折算成 `19°` 电机角。

| 参数 | 代码位置 | 0422 默认值 | 作用及调整参考 | 方式 |
| --- | --- | --- | --- | --- |
| `ball_kp` | [ball_beam.c:52](Core/Src/ball_beam.c#L52)，控制计算在 [第 682 行](Core/Src/ball_beam.c#L682) | `2.2` | 位置误差决定回滚速度。正常可见时，若小偏差反复过零且倾角没触限，试 `2.2→1.9`。球速平滑、回正太慢时可小试 `2.2→2.4`。 | 脚本 |
| `ball_kv` | [ball_beam.c:53](Core/Src/ball_beam.c#L53) | `5.2` | 回滚目标速度与估计球速的差决定纠偏力度。球速可信、收杆仍不够时可试 `5.2→5.6`。若球速本身在静止时跳变，先查视觉再动增益。 | 脚本 |
| `ball_vel_limit_cm_s` | [ball_beam.c:54](Core/Src/ball_beam.c#L54) | `16 cm/s` | 可见状态目标回滚速度上限。只有远距离回滚持续过快才试 `16→15`。接近目标才冲过头时，先试制动提前量。 | 脚本 |
| `ball_ki_dist`、`ball_ki_limit_cm_s2` | [ball_beam.c:55](Core/Src/ball_beam.c#L55) | `3.5`、`26 cm/s²` | 慢积分补偿轻微不水平和持续偏置，在低速等条件下才更新。球稳定停偏、已复核水平时，先试 `3.5→4.5`。只有 `ball_integral_cm_s2` 已长期触顶时再单试上限 `26→32`。 | 脚本 |
| `ball_near_tilt_deg` | [ball_beam.c:61](Core/Src/ball_beam.c#L61) | `1.8°` | 小偏差、低球速时位置与速度纠偏的近点幅度上限。积分和底盘前馈另计。球在目标附近来回动且小幅纠偏已触限时，试 `1.8→1.4°`，回位变慢则恢复。 | 脚本 |
| `ball_beam_limit_deg` | [ball_beam.c:57](Core/Src/ball_beam.c#L57) | `7.0°` | 正常可见阶段总倾角上限。只有球仍可见、`cmd` 和 `act` 都持续顶到约 `7°`，且实际机构仍有余量时，才单试 `7.0→7.5°`。已经进入端头救球时看救球上限。 | 脚本 |
| `ball_brake_lead_s` | [ball_beam.c:62](Core/Src/ball_beam.c#L62)，计算在 [第 689 行](Core/Src/ball_beam.c#L689) | `0.22 s` | 球在向目标回滚时，提前降低目标速度。`0421` 的 `0.18 s` 可作为对照。若 `0422` 仍明显带速过中心，可单试 `0.22→0.24 s`；若过早刹住，恢复上一次可用值。 | 脚本 |
| `ball_beam_slew_deg_s` | [ball_beam.c:58](Core/Src/ball_beam.c#L58) | `50°/s` | 普通状态的名义杆角指令变化率。低速时 `act` 能跟住但动作太急，可试 `50→40`，若收杆反而滞后就恢复。 | 脚本 |
| `ball_fast_slew_deg_s` | [ball_beam.c:59](Core/Src/ball_beam.c#L59)，生效在 [第 913 行](Core/Src/ball_beam.c#L913) | `85°/s` | 大偏差、快球或救球时允许的较快指令变化率。球仍可见、`cmd` 反向慢且 `act` 能跟上，才试 `85→95`。机构乱摆时可试 `85→70`。救球目标本身涨得慢时，改第 6 节的救球斜率。 | 脚本 |
| `ball_motor_servo_gain` | [ball_beam.c:63](Core/Src/ball_beam.c#L63)，步频计算在 [第 655 行](Core/Src/ball_beam.c#L655) | `46` | 电机目标角误差越大，所请求步频越高。若 `cmd` 动了、`act` 落后且实际 `hz` 未接近上限，可试 `46→52`。频率已到顶时先查执行机构。 | 脚本 |
| `ball_motor_restart_deg` | [ball_beam.c:64](Core/Src/ball_beam.c#L64)，滞回在 [第 636 行](Core/Src/ball_beam.c#L636) | `1.3°` 电机轴角 | 步进停住或需反向时，要超过这个电机角误差才走步。正常到位停止阈值是 `0.65°`。目标附近频繁启停可试 `1.3→1.6`；只在确认机构无卡滞且小误差长期不动作时试 `1.3→1.0`。 | 脚本 |
| `ball_fast_step_hz` | [ball_beam.c:60](Core/Src/ball_beam.c#L60)，硬上限 [ball_beam.h:12](Core/Inc/ball_beam.h#L12) | `1250 Hz` | 快速动作时的脉冲频率上限，常规上限为 `1000 Hz`。如果加速动作出现换向震荡或丢步，可试 `1250→1100`。现有 `1250 Hz` 已是固件标定上限，脚本会拒绝更高值。 | 脚本 |
| `STEPPER_ACCEL_HZ_PER_S`、`STEPPER_MAX_ACCEL_HZ_PER_S` | [stepper.h:16](Core/Inc/stepper.h#L16)，驱动限幅 [stepper.c:179](Core/Src/stepper.c#L179) | `3600 / 6000 Hz/s` | 步进脉冲频率爬升下、上限。若实际 `hz` 已到上限而滑块仍跟不上，先查换向、卡滞、同步带和驱动配置。该组保持默认，需依据空载和带载的实测能力再重新定标。 | 重烧 |

## 6. 端头丢球恢复

相机仍有新帧时，需要至少两帧无效且距最后有效帧 `≥55 ms` 才能早期确认端头。1105 在确认后维持方向，对于断流，持续到距最后接收帧 1.5 s 或球重新入镜。断流前若本次 RUN 的最后可信球位已指向端头，且向外速度至少 12 cm/s、趋势位移至少 0.8 cm，也可触发限时回拉。无明确方向时，到 `180 ms` 进入中段或未知丢失状态。重捕后保留约 90% 的回拉角作为下限，通常要连续 3 帧有效且向内移动 1 cm 才开始渐退。接近目标制动区时立即由正常反馈接手。

| 参数 | 代码位置 | 0422 默认值 | 作用及调整参考 | 方式 |
| --- | --- | --- | --- | --- |
| `ball_edge_loss_cm` | [ball_beam.c:84](Core/Src/ball_beam.c#L84)，方向判定在 [第 376 行](Core/Src/ball_beam.c#L376) | `8.0 cm` | 最后可信球位已靠近端头，且没有明显回滚时，作为端头判定依据。录像确认球还向外滚、最后可见值常落在 `±7.5～8 cm`、`vl` 却为 `3` 时，试 `8.0→7.5 cm`。若总在 `±4.5 cm` 左右漏检，先查反光、遮挡或视窗。 | 表达式 |
| `ball_edge_hint_cm` | [ball_beam.c:85](Core/Src/ball_beam.c#L85)，预测在 [第 380 行](Core/Src/ball_beam.c#L380) | `9.0 cm` | 有明确向外速度和趋势时使用的预测端头阈值。这条分支还要求最后球位绝对值至少 `5 cm`、向外速度至少 `12 cm/s`。这些条件满足、预测位置常差一点才到阈值时，可单试 `9.0→8.5 cm`。 | 表达式 |
| `BALL_EDGE_LOSS_MS`、`BALL_LOSS_GRACE_MS` | [ball_beam.c:18](Core/Src/ball_beam.c#L18)，相机状态逻辑在 [第 462 行](Core/Src/ball_beam.c#L462) | `55 / 180 ms` | 端头证据充分时的最早切换时间，以及一般视觉丢失超时。保持默认。先确认有连续两帧无效且方向确实可判，单纯缩短时间无法解决断流或方向未知。70 ms 档录波也不足以精确量这两个判定时刻。 | 重烧 |
| `ball_loss_rescue_tilt_deg` | [ball_beam.c:86](Core/Src/ball_beam.c#L86) | `3.8°` | **初始回拉角的幅度**。已进入 `vl=1/2`、方向正确但初始回拉偏弱时，第一档试 `3.8→4.5°`。球回来了却被拉得过头，可试 `4.1°`。方向错误时保持原值。 | 脚本 |
| `4.5f * lost_s` | [ball_beam.c:884](Core/Src/ball_beam.c#L884) | `4.5°/s` | 回拉目标角随丢球时长增长的速率。在初始回拉已正常、`act` 能跟住，而 `cmd` 仍要等约 1 秒才接近上限时，可单试 `4.5f→5.5f`。它和快速杆角变化率是两个独立限制。 | 重烧 |
| `ball_loss_rescue_max_deg` | [ball_beam.c:87](Core/Src/ball_beam.c#L87)，限幅在 [第 873 行](Core/Src/ball_beam.c#L873) | `8.5°` | 端头回拉最大角，保留球能回到视野的余量。只有 `cmd` 和 `act` 都达到约 `8.5°`、方向正确、滑块尚有余量且球未物理卡住时，才先在静车试 `8.5→9.0°`。 | 表达式 |
| `BALL_MOTOR_DEG_PER_BEAM_DEG`、`BALL_MOTOR_LIMIT_DEG` | [ball_beam.h:9](Core/Inc/ball_beam.h#L9) | `19.0°/°`、`260°` 电机轴角 | 名义换算和电机软行程。当前机械限位输入未启用。换算需要实测上下方向的杆角，软限需要实测端点余量。这两项留作机械标定，日常调参保留原值。 | 重烧 |

丢球状态以**相机坐标**记号显示。 `vl=1`（`LOSTR`）表示正坐标端丢球，固件给负倾角；`vl=2`（`LOSTL`）表示负坐标端丢球，给正倾角；`vl=3` 表示没确认方向。若端头实际方向与状态相反，先对照第 4 节的坐标和电机符号。 [救球方向实现](Core/Src/ball_beam.c#L873)

## 7. 录波、验收和交接

1. 每圈停稳后等步进释放和 Flash 写入完成，确认 `ball_trace_saved_ok=1` 后再断电或开始下一圈。Flash 只保存最近一次录波，一圈一文件。当前 400 帧、名义约 70 ms 一帧，总覆盖约 28 s，接近 30 s 的测试要用视频补足末段。 [保存实现](Core/Src/ball_beam.c#L179) · [采样字段](Core/Src/ball_beam.c#L924)
2. 在融合工程目录执行下面命令。板上录波的 `-OutBin` 用每圈独立文件名。已有文件可以用 `-InputBin` 离线解析。

   ```powershell
   $traceFile = Join-Path (Get-Location) 'lap-0422-01.bin'
   & '..\handover\scripts\read_flash_trace.ps1' -CliPath $cli -OutBin $traceFile
   & '..\handover\scripts\read_flash_trace.ps1' -InputBin $traceFile
   ```

   [录波读取脚本](../handover/scripts/read_flash_trace.ps1)

| 字段 | 怎么用 |
| --- | --- |
| `t`、`ref`、`pos`、`vel` | `t` 为 RUN 后毫秒，`ref` 为锁点，`pos/vel` 是控制器估计的球位和球速。先用最后几条可见记录判断球往哪边滚，再对照实物。 |
| `vv`、`vl`、`LOST_EV` | `vv=1` 时视觉样本符合闭环条件。端头丢失期间，`pos=±13 cm` 是程序估计。用视频核对丢检段，另记最久离开视野多久。 |
| `cmd`、`act`、`hz` | 分别是名义杆角指令、编码器折算角和实际 STEP 频率。先看 `cmd` 是否出对方向，再看 `act` 是否跟上、`hz` 是否触限。真实倾角用视频或倾角仪核对。 |
| `ENC_WAIT`、`ENC_PAUSE_EV`、`END_BE` | 1104 在等待行附加 `ENC_WAIT=1`，这时两角沿用暂停前的值。暂停次数在头部的 `ENC_PAUSE_EV`，可发现发生在采样间隔内的暂停。故障码看 `END_BE`。用同版读取脚本解析，直接读二进制时先掩掉 16 位 `stepper_hz` 的最高位。 |
| `wl`、`wr`、`LAP_MS` | 用左右轮编码器速度找进弯、出弯和减速时刻。 `LAP_MS` 是固件记录时间，比赛用录像确认真正通过 A。OLED 显示 `ODO` 时尤其要检查有没有提前停车。 |
| `MAX_ERR` | 仅统计运行中控制器采用可信视觉时的估计偏差。全程合格还需检查相机漏检和视频覆盖。 |

每份测试记录至少注明 **固件版本、改动参数和读回值、锁点、实际过 A 时间、BC/DA 最大偏差、是否丢球、重捕用时、原始录波文件和视频编号**。以连续同条件试车的结果判断是否固化参数。完成 `0 cm` 对比后，再检查正负偏置点。
