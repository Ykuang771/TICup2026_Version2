param(
  [string]$MapPath = "$PSScriptRoot\..\firmware\2026120418\Followline_2026120418.map"
)

$cli = 'D:\STM32CubeIDE_1.19.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.500.202603051304\tools\bin\STM32_Programmer_CLI.exe'
if (-not (Test-Path $MapPath)) {
  $MapPath = 'c:\Users\27002\Desktop\电子系统设计\Workspace\BallRace_LaunchComp_LossRecovery\build\Debug\Followline.map'
}
if (-not (Test-Path $MapPath)) { Write-Error "Map file not found: $MapPath"; exit 1 }

$lines = Get-Content $MapPath
$syms = @(
  @{n='stepper_firmware_version'; t='u32'},
  @{n='absolute_signal_valid'; t='u32'},
  @{n='absolute_sensor_deg'; t='f32'},
  @{n='absolute_relative_deg'; t='f32'},
  @{n='vision_online'; t='u32'},
  @{n='vision_frame_count'; t='u32'},
  @{n='vision_bad_frames'; t='u32'},
  @{n='vision_bus_errors'; t='u32'},
  @{n='vision_restarts'; t='u32'},
  @{n='ball_stage'; t='u32'},
  @{n='ball_error'; t='u32'},
  @{n='ball_beam_limit_deg'; t='f32'},
  @{n='ball_loss_rescue_max_deg'; t='f32'},
  @{n='ball_vel_limit_cm_s'; t='f32'},
  @{n='ball_ki_limit_cm_s2'; t='f32'},
  @{n='ball_launch_kick_deg'; t='f32'},
  @{n='ball_trace_count'; t='u32'},
  @{n='ball_trace_saved_ok'; t='u32'},
  @{n='stepper_driver_enabled'; t='u32'},
  @{n='line_state'; t='u32'},
  @{n='line_fault'; t='u32'},
  @{n='line_black_level'; t='u32'}
)

Write-Output "=== I2C2 REGISTERS (0x40005800) ==="
& $cli -c port=SWD mode=HOTPLUG -r32 0x40005800 28 | Select-String -Pattern "0x400058"

Write-Output "=== LIVE RAM TELEMETRY ==="
foreach ($s in $syms) {
  $m = $lines | Select-String -Pattern ("^\s+0x([0-9a-fA-F]+)\s+" + [regex]::Escape($s.n) + "\s*$") | Select-Object -First 1
  if ($m) {
    $addr = "0x" + $m.Matches[0].Groups[1].Value
    $out = & $cli -c port=SWD mode=HOTPLUG -r32 $addr 4 2>&1 | Select-String -Pattern "0x200[0-9a-fA-F]+\s*:\s*([0-9a-fA-F]{8})"
    if ($out) {
      $hex = $out.Matches[0].Groups[1].Value
      $u = [Convert]::ToUInt32($hex, 16)
      if ($s.t -eq 'f32') {
        $f = [BitConverter]::ToSingle([BitConverter]::GetBytes($u), 0)
        Write-Output ("{0,-26} = {1:F2}" -f $s.n, $f)
      } else {
        Write-Output ("{0,-26} = {1}" -f $s.n, $u)
      }
    }
  }
}
