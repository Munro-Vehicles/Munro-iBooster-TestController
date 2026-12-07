# Setup.ps1 - one-time setup after unzipping or cloning.
# Adds the shared MunroDueCan CAN driver as a Git submodule pinned to the same commit Munro-VCU stable/VehicleOS uses,
# then writes build_id.h. Needs Git for Windows on PATH and read access to Munro-Vehicles/Munro-DueCan.
$ErrorActionPreference = 'Stop'
$root   = $PSScriptRoot
$path   = 'ibst_test_controller/src/MunroDueCan'
$url    = 'https://github.com/Munro-Vehicles/Munro-DueCan.git'
$pinned = 'a10119d0e4e0fd41e56105e6ceda327a954c89ad'   # MunroDueCan 1.0.0, as pinned in Munro-VCU

Push-Location $root
try {
  if (-not (Test-Path '.git')) { git init -b main | Out-Null }
  $registered = (Test-Path '.gitmodules') -and (Select-String -Path '.gitmodules' -Pattern 'MunroDueCan' -Quiet)
  if (-not $registered) { git submodule add $url $path | Out-Null }
  git submodule update --init --recursive
  git -C $path fetch --quiet origin
  git -C $path checkout --quiet $pinned
  $head = (git -C $path rev-parse HEAD).Trim()
  if ($head -ne $pinned) { throw "MunroDueCan is at $head, expected $pinned" }
  Write-Output "MunroDueCan pinned at $pinned"
  & (Join-Path $root 'SetBuildId.ps1')
  Write-Output "Done. Commit .gitmodules and the MunroDueCan submodule entry with everything else."
}
finally { Pop-Location }
