# Host-side tests for the firmware pose-servo state machine and the 0xFC pose frame.
# They do NOT build or flash firmware.
# Usage: powershell -ExecutionPolicy Bypass -File dm_demo\tests\run_host_tests.ps1
$ErrorActionPreference = 'Stop'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$root = Split-Path -Parent $here

$gcc = Get-Command gcc -ErrorAction SilentlyContinue
if ($null -ne $gcc) {
    $gccExe = $gcc.Source
} elseif (Test-Path 'C:\msys64\ucrt64\bin\gcc.exe') {
    $gccExe = 'C:\msys64\ucrt64\bin\gcc.exe'
} else {
    throw 'gcc not found (install msys64/ucrt64 or add gcc to PATH)'
}

$outDir = Join-Path $root 'build\host-tests'
New-Item -ItemType Directory -Force -Path $outDir | Out-Null
$servoExe = Join-Path $outDir 'test_pose_servo.exe'
$linkExe = Join-Path $outDir 'test_pose_link.exe'

& $gccExe -std=c11 -O2 -Wall -Wextra -Werror -pedantic -I (Join-Path $root 'app') `
    (Join-Path $here 'test_pose_servo.c') (Join-Path $root 'app\pose_servo.c') `
    -lm -o $servoExe
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

& $gccExe -std=c11 -O2 -Wall -Wextra -Werror -pedantic -I (Join-Path $here 'stub') `
    -I (Join-Path $root 'bsp\chassis') `
    (Join-Path $here 'test_pose_link.c') (Join-Path $root 'bsp\chassis\radar.c') `
    -lm -o $linkExe
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

& $servoExe
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& $linkExe
exit $LASTEXITCODE
