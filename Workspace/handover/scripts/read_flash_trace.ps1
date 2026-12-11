param(
  [string]$InputBin = "",
  [string]$OutBin = "$PSScriptRoot\..\traces\latest_flash_trace.bin",
  [int]$Step = 1,
  [string]$CliPath = 'D:\STM32CubeIDE_1.19.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.500.202603051304\tools\bin\STM32_Programmer_CLI.exe'
)

if ([string]::IsNullOrWhiteSpace($InputBin)) {
  if (-not (Test-Path -LiteralPath $CliPath -PathType Leaf)) {
    Write-Error "STM32_Programmer_CLI.exe not found. Pass the installed path with -CliPath."
    exit 1
  }
  $dir = Split-Path -Parent $OutBin
  if (-not (Test-Path $dir)) { New-Item -ItemType Directory -Path $dir -Force | Out-Null }
  & $CliPath -c port=SWD mode=HOTPLUG -u 0x080E0000 14448 $OutBin
  if ($LASTEXITCODE -ne 0) { Write-Error "Failed to upload Flash trace via ST-Link."; exit $LASTEXITCODE }
  $InputBin = $OutBin
}

if (-not (Test-Path $InputBin)) { Write-Error "Trace file not found: $InputBin"; exit 1 }

$bytes = [System.IO.File]::ReadAllBytes($InputBin)
if ($bytes.Length -lt 48) { Write-Error "File too short ($($bytes.Length) bytes)."; exit 1 }

$magic = [BitConverter]::ToUInt32($bytes, 0)
if ($magic -eq 0x42545232) {
  $ver   = [BitConverter]::ToUInt32($bytes, 4)
  $cnt   = [BitConverter]::ToUInt32($bytes, 8)
  $lap   = [BitConverter]::ToUInt32($bytes, 12)
  $els   = [BitConverter]::ToUInt32($bytes, 16)
  $elf   = [BitConverter]::ToUInt32($bytes, 20)
  $ebe   = [BitConverter]::ToUInt32($bytes, 24)
  $lev   = [BitConverter]::ToUInt32($bytes, 28)
  $lock  = [BitConverter]::ToSingle($bytes, 32)
  $merr  = [BitConverter]::ToSingle($bytes, 36)
  $loffs = [BitConverter]::ToSingle($bytes, 40)
  Write-Output ("=== FLASH TRACE SUMMARY ===")
  Write-Output ("MAGIC=0x{0:X8} VER={1} CNT={2} LAP_MS={3} END_LS={4} END_LF={5} END_BE={6} LOST_EV={7} LOCK={8:F2} MAX_ERR={9:F2} LVL_OFF={10:F2}" -f $magic,$ver,$cnt,$lap,$els,$elf,$ebe,$lev,$lock,$merr,$loffs)
  if ($ver -ge 2026121104) {
    Write-Output ("ENC_PAUSE_EV={0}" -f [BitConverter]::ToUInt32($bytes, 44))
  }
  $headerBytes = 48
} else {
  Write-Output ("=== RAW RAM TRACE (no BTR2 header, size={0}) ===" -f $bytes.Length)
  $cnt = [Math]::Floor($bytes.Length / 36)
  $headerBytes = 0
}

$max = [Math]::Min($cnt, 400)
if ($Step -lt 1) { $Step = 1 }
for ($i = 0; $i -lt $max; $i += $Step) {
  $o = $headerBytes + $i * 36
  if ($o + 36 -gt $bytes.Length) { break }
  $t   = [BitConverter]::ToUInt32($bytes, $o + 0)
  $pos = [BitConverter]::ToSingle($bytes, $o + 4)
  $vel = [BitConverter]::ToSingle($bytes, $o + 8)
  $ref = [BitConverter]::ToSingle($bytes, $o + 12)
  $cmd = [BitConverter]::ToSingle($bytes, $o + 16)
  $act = [BitConverter]::ToSingle($bytes, $o + 20)
  $wl  = [BitConverter]::ToInt32($bytes,  $o + 24)
  $wr  = [BitConverter]::ToInt32($bytes,  $o + 28)
  $stepStatus = [BitConverter]::ToUInt16($bytes, $o + 32)
  $hz  = $stepStatus -band 0x7FFF
  $vl  = $bytes[$o + 34]
  $vv  = $bytes[$o + 35]
  $row = "{0,3} t={1,5} pos={2,6:F2} vel={3,6:F1} ref={4,5:F2} cmd={5,5:F2} act={6,5:F2} wl={7,5} wr={8,5} hz={9,3} vl={10} vv={11}" -f $i,$t,$pos,$vel,$ref,$cmd,$act,$wl,$wr,$hz,$vl,$vv
  if ($stepStatus -band 0x8000) { $row += ' ENC_WAIT=1' }
  Write-Output $row
}
