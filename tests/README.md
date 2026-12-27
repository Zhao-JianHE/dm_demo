# 位置伺服状态机 / 0xFC 位置帧 主机单测

这些测试只在 PC 上验证纯逻辑，**不参与固件构建，不能代替上板实车验证**：

- `test_pose_servo.c`：直接编译 `app/pose_servo.c`，覆盖 LOCK / RUN / SETTLE / ABORT
  的状态转移、2 cm 与 1.5° 到位阈值、稳定窗口、滞回、超时、定位丢失、障碍、急停、
  误差突跳以及故障锁存 / Rearm。
- `test_pose_link.c`：直接编译 `bsp/chassis/radar.c`（HAL 用 `stub/main.h` 替身），
  覆盖 0xFC 帧的字段解码、帧头/帧尾/版本/校验/长度任一破坏都拒收，并确认旧 30 字节帧仍可用。

运行（Windows PowerShell，gcc 取自 PATH 或 `C:\msys64\ucrt64\bin\gcc.exe`）：

```powershell
powershell -ExecutionPolicy Bypass -File dm_demo\tests\run_host_tests.ps1
```

最近结果（2026-12-27）：`test_pose_servo` 360 checks / 0 failures；
`test_pose_link` 55 checks / 0 failures。

固件全工程构建（arm-none-eabi-gcc，产物 `MDK-ARM/R1/R1.hex`）：

```powershell
$env:PATH = 'C:\msys64\usr\bin;C:\msys64\ucrt64\bin;' + $env:PATH
python dm_demo\build\gcc\gen_sources.py
make -C dm_demo\build\gcc -j8 "GNU=$env:USERPROFILE\.local\opt\arm-gnu\usr"
```
