# Build.ps1 - command-line build with arduino-cli (same toolchain as Munro-VCU releases).
#   .\Build.ps1                 compile only
#   .\Build.ps1 -Port COM4      compile and upload through the Due programming port
param([string]$ArduinoCli, [string]$Port)
$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot
if (-not $ArduinoCli) {
  $cmd = Get-Command arduino-cli -ErrorAction SilentlyContinue
  $ArduinoCli = if ($cmd) { $cmd.Source } else { Join-Path $env:USERPROFILE 'Documents\ArduinoCLI\arduino-cli.exe' }
}
if (-not (Test-Path -LiteralPath $ArduinoCli)) { throw "arduino-cli not found. Pass -ArduinoCli, or build in the Arduino IDE." }

$cores = (& $ArduinoCli core list --format json | Out-String) | ConvertFrom-Json
$sam = @($cores.platforms | Where-Object { $_.id -eq 'arduino:sam' })
if ($sam.Count -ne 1 -or $sam[0].installed_version -ne '1.6.12') { throw "Arduino SAM core 1.6.12 is required (Munro-VCU toolchain)." }
if (-not (Test-Path (Join-Path $root 'ibst_test_controller/src/MunroDueCan/src/MunroDueCan.h'))) { throw "MunroDueCan missing: run Setup.ps1." }

& (Join-Path $root 'SetBuildId.ps1')
$sketch = Join-Path $root 'ibst_test_controller'
& $ArduinoCli compile --fqbn arduino:sam:arduino_due_x_dbg --warnings all $sketch
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
if ($Port) { & $ArduinoCli upload --fqbn arduino:sam:arduino_due_x_dbg -p $Port $sketch; exit $LASTEXITCODE }
