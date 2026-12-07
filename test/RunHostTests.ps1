# RunHostTests.ps1 - builds and runs the host tests on Windows (needs g++ on PATH, e.g. MSYS2 MinGW-w64).
# GitHub runs the same tests on every push (.github/workflows/host-tests.yml).
$ErrorActionPreference = 'Stop'
$here = $PSScriptRoot
g++ -std=c++11 -O2 -Wall -Wextra -pedantic -o (Join-Path $here 'host_test.exe') (Join-Path $here 'host_test.cpp')
& (Join-Path $here 'host_test.exe') (Join-Path $here 'capture_external_brake_request.csv')
exit $LASTEXITCODE
