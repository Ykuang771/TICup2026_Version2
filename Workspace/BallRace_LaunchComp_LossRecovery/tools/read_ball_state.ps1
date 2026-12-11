param(
  [Parameter(Mandatory = $true)][string]$CliPath,
  [string]$MapPath = "$PSScriptRoot\..\build\Debug\Followline.map",
  [ValidateSet(2026121103, 2026121104, 2026121105, 2026121106)][uint32]$FirmwareVersion = 2026121106
)

$ErrorActionPreference = 'Stop'
$cli = (Resolve-Path -LiteralPath $CliPath).Path
$map = Get-Content -LiteralPath $MapPath -Raw
$symbols = [ordered]@{
  stepper_firmware_version = 'u32'
  line_state = 'u32'
  line_bench_active = 'u32'
  vision_online = 'u32'
  vision_valid = 'u32'
  vision_quality = 'u32'
  vision_frame_count = 'u32'
  ball_vision_lost = 'u32'
  ball_stage = 'u32'
  ball_error = 'u32'
  absolute_record_valid = 'u32'
  absolute_signal_valid = 'u32'
  absolute_relative_deg = 'f32'
  ball_encoder_waiting = 'u32'
  ball_encoder_pause_events = 'u32'
  ball_reference_cm = 'f32'
  ball_position_cm = 'f32'
  ball_velocity_cm_s = 'f32'
  ball_total_ff_deg = 'f32'
  ball_tilt_target_deg = 'f32'
  ball_motor_target_deg = 'f32'
  ball_motor_angle_deg = 'f32'
  stepper_state = 'u32'
  stepper_error = 'u32'
  stepper_driver_enabled = 'u32'
  stepper_direction = 'u32'
  stepper_actual_hz = 'u32'
}
if ($FirmwareVersion -eq 2026121106) {
  $symbols['ball_jog_state'] = 'u32'
  $symbols['ball_jog_elapsed_ms'] = 'u32'
  $symbols['ball_jog_peak_hz'] = 'u32'
  $symbols['ball_jog_delta_deg'] = 'f32'
}

$addresses = @{}
foreach ($name in $symbols.Keys) {
  $pattern = '(?m)^[ \t]+0x([0-9A-Fa-f]+)[ \t]+' + [regex]::Escape($name) + '[ \t]*\r?$'
  $hits = [regex]::Matches($map, $pattern)
  if ($hits.Count -ne 1) { throw "Missing or ambiguous map symbol: $name" }
  $address = [Convert]::ToUInt32($hits[0].Groups[1].Value, 16)
  if ($address -lt 0x20000000 -or $address -gt 0x2001FFFC -or ($address % 4) -ne 0) {
    throw "Symbol is outside aligned SRAM: $name"
  }
  $addresses[$name] = $address
}

$range = $addresses.Values | Measure-Object -Minimum -Maximum
$start = [uint32]$range.Minimum
$length = [int]($range.Maximum - $start + 4)
$snapshot = Join-Path ([IO.Path]::GetTempPath()) ("ball-state-{0}.bin" -f [guid]::NewGuid())
try {
  $output = & $cli -c port=SWD mode=HOTPLUG -u ('0x{0:X8}' -f $start) $length $snapshot
  if ($LASTEXITCODE -ne 0) { throw "SWD SRAM read failed.`n$($output -join "`n")" }
  $bytes = [IO.File]::ReadAllBytes($snapshot)
  if ($bytes.Length -ne $length) { throw "Expected $length SRAM bytes, got $($bytes.Length)." }
  $version = [BitConverter]::ToUInt32($bytes, $addresses['stepper_firmware_version'] - $start)
  if ($version -ne $FirmwareVersion) {
    throw "Read version $version. Use the Map from the flashed $FirmwareVersion build."
  }
  $state = [ordered]@{}
  foreach ($name in $symbols.Keys) {
    $offset = $addresses[$name] - $start
    $state[$name] = if ($symbols[$name] -eq 'f32') {
      [BitConverter]::ToSingle($bytes, $offset)
    } else {
      [BitConverter]::ToUInt32($bytes, $offset)
    }
  }
  [pscustomobject]$state
} finally {
  Remove-Item -LiteralPath $snapshot -ErrorAction SilentlyContinue
}
