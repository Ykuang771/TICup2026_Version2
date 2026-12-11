param(
  [Parameter(Mandatory = $true)][string]$CliPath,
  [Parameter(Mandatory = $true)][string]$Name,
  [double]$Value,
  [string]$MapPath = "$PSScriptRoot\..\build\Debug\Followline.map",
  [ValidateSet(2026120419, 2026120420, 2026120421, 2026120422, 2026121103, 2026121104, 2026121105, 2026121106)][uint32]$FirmwareVersion = 2026121106
)

$ErrorActionPreference = 'Stop'
$write = $PSBoundParameters.ContainsKey('Value')
$limits = @{
  line_bench_mode          = @(0, 1)
  line_race_curve_pwm       = @(150, 400)
  line_race_return_curve_pwm = @(150, 400)
  line_race_curve_lead_permille = @(20, 80)
  ball_launch_comp_enable  = @(0, 1)
  ball_kp                  = @(0.5, 6.0)
  ball_kv                  = @(1.0, 12.0)
  ball_near_tilt_deg       = @(0.5, 4.0)
  ball_brake_lead_s        = @(0.0, 0.35)
  ball_beam_limit_deg      = @(1.0, 10.5)
  ball_beam_slew_deg_s     = @(15.0, 100.0)
  ball_fast_slew_deg_s     = @(50.0, 100.0)
  ball_fast_step_hz        = @(1000, 1250)
  ball_loss_rescue_tilt_deg = @(0.5, 8.5)
  ball_vel_limit_cm_s      = @(4.0, 35.0)
  ball_ki_dist             = @(0.0, 30.0)
  ball_ki_limit_cm_s2      = @(0.0, 80.0)
  ball_motor_restart_deg   = @(0.65, 4.0)
  ball_motor_servo_gain    = @(10.0, 100.0)
  ball_launch_kick_deg     = @(0.0, 6.0)
  ball_brake_ff_gain       = @(0.0, 2.0)
}
if (-not $limits.ContainsKey($Name)) { throw "Unknown parameter: $Name" }
$integer = $Name -in @('line_bench_mode', 'line_race_curve_pwm', 'line_race_return_curve_pwm',
                       'line_race_curve_lead_permille', 'ball_fast_step_hz', 'ball_launch_comp_enable')
if ($write) {
  $min, $max = $limits[$Name]
  if ([double]::IsNaN($Value) -or $Value -lt $min -or $Value -gt $max -or
      ($integer -and $Value -ne [Math]::Truncate($Value))) {
    throw "$Name requires a value in [$min, $max]."
  }
}
$cli = (Resolve-Path -LiteralPath $CliPath).Path
$map = Get-Content -LiteralPath $MapPath -Raw

function Get-Address([string]$Symbol) {
  $pattern = '(?m)^[ \t]+0x([0-9A-Fa-f]+)[ \t]+' + [regex]::Escape($Symbol) + '[ \t]*\r?$'
  $matchesForSymbol = [regex]::Matches($map, $pattern)
  if ($matchesForSymbol.Count -ne 1) { throw "Missing or ambiguous map symbol: $Symbol" }
  $address = [Convert]::ToUInt32($matchesForSymbol[0].Groups[1].Value, 16)
  if ($address -lt 0x20000000 -or $address -gt 0x2001FFFC -or ($address % 4) -ne 0) {
    throw "Symbol is outside aligned SRAM: $Symbol"
  }
  return ('0x{0:X8}' -f $address)
}

function Read-Word([string]$Address) {
  $output = & $cli -c port=SWD mode=HOTPLUG -r32 $Address 4
  $status = $LASTEXITCODE
  $pattern = '(?im)^[ \t]*' + [regex]::Escape($Address) + '\s*:\s*(?:0x)?([0-9a-f]{8})\b'
  $result = [regex]::Match(($output -join "`n"), $pattern)
  if ($status -ne 0 -or -not $result.Success) { throw "Could not read $Address from the board." }
  return [Convert]::ToUInt32($result.Groups[1].Value, 16)
}

if ((Read-Word (Get-Address 'stepper_firmware_version')) -ne $FirmwareVersion) {
  throw "The board is not running $FirmwareVersion, or this map does not match the loaded image."
}

$target = Get-Address $Name
if ($write) {
  if ((Read-Word (Get-Address 'line_state')) -eq 1 -or
      (Read-Word (Get-Address 'stepper_driver_enabled')) -ne 0) {
    throw 'Stop the run and wait for the stepper to release before tuning.'
  }
  $word = if ($integer) { [uint32]$Value } else {
    [BitConverter]::ToUInt32([BitConverter]::GetBytes([single]$Value), 0)
  }
  & $cli -c port=SWD mode=HOTPLUG -w32 $target ('0x{0:X8}' -f $word) | Out-Null
  if ($LASTEXITCODE -ne 0) { throw "Could not write $Name." }
}
$readback = Read-Word $target
if ($write -and $readback -ne $word) { throw "Readback mismatch for $Name." }
$display = if ($integer) { $readback } else {
  [BitConverter]::ToSingle([BitConverter]::GetBytes([uint32]$readback), 0)
}
Write-Output "$Name = $display"
