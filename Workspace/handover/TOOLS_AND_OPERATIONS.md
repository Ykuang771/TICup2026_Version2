# 工具链配置与实板运维操作手册

本手册记录本机已实测验证的编译器、烧录器绝对路径以及常用编译、烧录、热连接诊断与 Flash 录波提取命令，确保任何接手工程师在 1 分钟内即可恢复完整开发与调参环境。

---

## 一、本机工具链路径与环境要点

所有构建与烧录均依托 STM32CubeIDE 1.19.0 自带工具链完成，路径均已在 Windows PowerShell 5.1 下实测通过。因工作区路径包含中文，PowerShell 需避免受限沙盒（Agent 调用 `run_command` 时须设置 `BypassSandbox: true`），且 PowerShell 5.1 不支持 `&&` 命令串联，需分行书写并通过 `$LASTEXITCODE` 判断状态。

| 工具组件 | 本机实测可用路径 |
| :--- | :--- |
| ARM GCC 14.3 | `D:\STM32CubeIDE_1.19.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740\tools\bin` |
| Ninja 1.11 | `D:\STM32CubeIDE_1.19.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.ninja.win32_1.1.200.202606260906\tools\bin` |
| CMake 3.28+ | `D:\STM32CubeIDE_1.19.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.cmake.win32_1.1.200.202605190741\tools\bin` |
| STM32_Programmer_CLI v2.23.0 | `D:\STM32CubeIDE_1.19.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.500.202603051304\tools\bin\STM32_Programmer_CLI.exe` |

---

## 二、常用命令速查

### 2.1 编译第 6 题主工程

```powershell
$plugins = 'D:\STM32CubeIDE_1.19.0\STM32CubeIDE\plugins'
$env:PATH = "$plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740\tools\bin;$plugins\com.st.stm32cube.ide.mcu.externaltools.ninja.win32_1.1.200.202606260906\tools\bin;$plugins\com.st.stm32cube.ide.mcu.externaltools.cmake.win32_1.1.200.202605190741\tools\bin;$env:PATH"
Set-Location 'c:\Users\27002\Desktop\电子系统设计\Workspace\BallRace_LaunchComp_LossRecovery'
cmake --build build/Debug
```

### 2.2 通过 ST-Link 烧录并校验启动

```powershell
$cli = 'D:\STM32CubeIDE_1.19.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.500.202603051304\tools\bin\STM32_Programmer_CLI.exe'
& $cli -c port=SWD -w 'c:\Users\27002\Desktop\电子系统设计\Workspace\BallRace_LaunchComp_LossRecovery\build\Debug\Followline.elf' -v -rst
```

若只需直接恢复本交接包归档的 `2026120418` 固件，可将 `-w` 目标改为 `Workspace\handover\firmware\2026120418\Followline_2026120418.elf`。

### 2.3 一键热连接状态核验与 Flash 录波读取

本目录已提供两个免配置 PowerShell 脚本，可直接运行。热连接核验不复位单片机，适合随时抽查版本号、I2C2 在线帧数与 MT6816 角度；Flash 录波读取支持直接从实板 `0x080E0000` 拉取最新一圈 28 秒数据（即使跑完已关电搬回电脑亦完好保留），也支持传入 `-InputBin` 参数离线解析历史波形文件。

```powershell
# 1. 热连接核验当前实板运行状态
powershell -ExecutionPolicy Bypass -File 'c:\Users\27002\Desktop\电子系统设计\Workspace\handover\scripts\check_live_state.ps1'

# 2. 从实板 Flash 0x080E0000 读取并解析最新整圈 28 秒波形
powershell -ExecutionPolicy Bypass -File 'c:\Users\27002\Desktop\电子系统设计\Workspace\handover\scripts\read_flash_trace.ps1'

# 3. 离线解析已归档的历史波形文件
powershell -ExecutionPolicy Bypass -File 'c:\Users\27002\Desktop\电子系统设计\Workspace\handover\scripts\read_flash_trace.ps1' -InputBin 'c:\Users\27002\Desktop\电子系统设计\Workspace\handover\traces\flash_trace_2026120417.bin'
```

---

## 三、关键数据格式与寄存器排查参考

### 3.1 片内 Flash 录波二进制布局（`0x080E0000` Sector 11）

总计读取 `14448` 字节，由 48 字节文件头 `BallTraceHeader` 与最多 400 帧、每帧 36 字节的 `BallTraceSample` 顺序组成（采样周期 `70 ms`，全长覆盖 `28.0 s`）。小端序结构定义如下表所示。

| 区域 | 偏移（字节） | 类型 | 字段含义 |
| :--- | :---: | :--- | :--- |
| Header (48 B) | `0..3` | `uint32` | `magic`，固定为 `0x42545232`（ASCII `"BTR2"`） |
| Header | `4..7` | `uint32` | `firmware_version`（如 `2026120418`） |
| Header | `8..11` | `uint32` | `count`（有效采样帧数，最大 `400`） |
| Header | `12..15` | `uint32` | `lap_ms`（整圈或停机耗时，单位 ms） |
| Header | `16..27` | `3 x uint32` | `end_line_state`、`end_line_fault`、`end_ball_error` |
| Header | `28..31` | `uint32` | `lost_events`（视觉丢失累计次数） |
| Header | `32..43` | `3 x float` | `locked_target_cm`、`max_abs_err_cm`、`level_offset_deg` |
| Sample (36 B × N) | `+0..3` | `uint32` | `t_ms`（相对按 `RUN` 的时间戳，ms） |
| Sample | `+4..23` | `5 x float` | `pos_cm`、`vel_cm_s`、`ref_cm`、`tilt_cmd_deg`、`beam_actual_deg` |
| Sample | `+24..31` | `2 x int32` | `wheel_l_cps`、`wheel_r_cps`（左负右正，均值 ÷ `76.42` = cm/s） |
| Sample | `+32..35` | `u16, u8, u8` | `stepper_hz`、`vision_lost`（0正常/1右/2左/3中）、`vision_valid` |

### 3.2 I2C2 与 SWD 快速排障口诀

若 ST-Link 提示 `Voltage: 3.27V` 但报 `Unable to get core ID / No STM32 target found`，通常为 `SWDIO / SWCLK / GND` 排线接触不良，插牢排线或轻按板载复位键即可恢复。若怀疑 I2C2 通信异常，可用 `-r32 0x40005800 28` 抽查 `I2C2` 寄存器（正常应见 `CR1 = 0x00000481` 表示 `PE=1, NOSTRETCH=1, ACK=1`，`OAR1 = 0x00004024` 对应 7-bit 地址 `0x12`，空闲时 `SR2 = 0`）并用 `-r32 0x40021410 4` 确认 `GPIOF->IDR` 低两位 `PF0/PF1` 均为高电平。
