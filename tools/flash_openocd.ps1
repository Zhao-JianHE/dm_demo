# Flash MDK-ARM/R1/R1.hex through the wireless CMSIS-DAP using OpenOCD.
# Keil's CMSIS_AGDI driver does not work reliably with this wireless probe.
param(
    [string]$HexPath = ""
)

$ErrorActionPreference = "Continue"

if ([string]::IsNullOrWhiteSpace($HexPath)) {
    $HexPath = Join-Path (Split-Path -Parent $PSScriptRoot) "MDK-ARM\R1\R1.hex"
}
if (-not (Test-Path -LiteralPath $HexPath -PathType Leaf)) {
    Write-Error "Firmware not found: $HexPath"
    exit 2
}

$openocd = "C:\msys64\ucrt64\bin\openocd.exe"
if (-not (Test-Path -LiteralPath $openocd -PathType Leaf)) {
    $cmd = Get-Command openocd -ErrorAction SilentlyContinue
    if ($null -eq $cmd) {
        Write-Error "OpenOCD not found. Install it or edit tools\flash_openocd.ps1."
        exit 3
    }
    $openocd = $cmd.Source
}

$hexForOpenOcd = (Resolve-Path -LiteralPath $HexPath).Path.Replace("\", "/")
Write-Host "Flashing $hexForOpenOcd via wireless CMSIS-DAP (OpenOCD)..."

# This wireless link sometimes fails its first SWD handshake at full speed.
# Retry at progressively slower clocks before reporting failure.
$rc = 1
foreach ($speed in @(1800, 1000, 500, 250)) {
    Write-Host "OpenOCD attempt, SWD clock $speed kHz..."
    & $openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg `
        -c "adapter speed $speed" `
        -c "program {$hexForOpenOcd} verify reset exit"
    $rc = $LASTEXITCODE
    if ($rc -eq 0) { break }
    Start-Sleep -Milliseconds 1500
}

if ($rc -ne 0) {
    Write-Host ""
    Write-Host "Wireless flash failed. Check, in order:"
    Write-Host "  1. Target board is powered (3.3 V present), not only the USB DAP receiver."
    Write-Host "  2. Wireless DAP transmitter and receiver are paired and powered; indicator steady."
    Write-Host "  3. SWDIO / SWCLK / GND are connected firmly and share common ground."
    Write-Host "  4. 'Error connecting DP: cannot read IDR' means SWD cannot reach the STM32;"
    Write-Host "     power-cycle the target and DAP transmitter, then retry."
    Write-Host "If the receiver itself says 'CMD_INFO failed', unplug/replug its USB receiver."
}

exit $rc
