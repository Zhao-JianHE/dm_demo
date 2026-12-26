# Host-side unit tests for bsp/uper/DM_S2325.c (does NOT build firmware).
# Usage:  powershell -ExecutionPolicy Bypass -File dm_demo\bsp\uper\tests\run_host_tests.ps1
$ErrorActionPreference = 'Stop'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$uper = Split-Path -Parent $here

$gcc = Get-Command gcc -ErrorAction SilentlyContinue
if ($null -ne $gcc) {
    $gccExe = $gcc.Source
} elseif (Test-Path 'C:\msys64\ucrt64\bin\gcc.exe') {
    $gccExe = 'C:\msys64\ucrt64\bin\gcc.exe'
} else {
    throw 'gcc not found (install msys64/ucrt64 or add gcc to PATH)'
}

Push-Location $uper
try {
    & $gccExe -std=c11 -Wall -Wextra -Werror -Itests/stub -I. tests/test_dm_s2325.c DM_S2325.c -lm -o tests/test_dm_s2325.exe
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    & (Join-Path $here 'test_dm_s2325.exe')
    exit $LASTEXITCODE
} finally {
    Pop-Location
}
