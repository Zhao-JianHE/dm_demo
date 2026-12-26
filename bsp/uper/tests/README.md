# DM_S2325 主机侧单元测试

这些测试不属于固件构建（`tests/` 没有加进 Keil `bsp_upper` 组，也不在 `build/gcc/sources.mk` 里）。
它们用 `tests/stub/fdcan.h` 替代 STM32 HAL，用假 HAL 捕获每一帧发送数据、注入接收帧，
在 PC 上验证 `bsp/uper/DM_S2325.c` 的协议组帧、反馈解码和状态机。

运行（Windows / msys64 gcc；命令按本机 Windows PowerShell 5.1 写成，PowerShell 7 可把 `powershell` 换成 `pwsh`）：

```powershell
powershell -ExecutionPolicy Bypass -File dm_demo\bsp\uper\tests\run_host_tests.ps1
```

或手动：

```powershell
cd dm_demo\bsp\uper
C:\msys64\ucrt64\bin\gcc.exe -std=c11 -Wall -Wextra -Werror -Itests/stub -I. tests/test_dm_s2325.c DM_S2325.c -lm -o tests/test_dm_s2325.exe
.\tests\test_dm_s2325.exe
```

最近一次结果：`372 checks, 0 failures`，10 组用例全 PASS。

| 用例 | 覆盖点 |
| --- | --- |
| init_and_config | 初始化/非法参数安全返回、软件限幅、NaN/Inf 拒绝、低层协议限幅 |
| frames_match_manual | 手册 P10 60 rpm 例（0x203 `56 0E C9 40`）、20 rpm ID4（0x204 `2C F9 05 40`）、0x7FF 写模式帧、使能/失能特殊帧 |
| rx_filter_and_mode_ack | 只收本总线/标准帧/经典 CAN/数据帧/DLC8/MST_ID；寄存器应答识别、不计入反馈/在线时间；错误帧丢弃 |
| feedback_decode | POS 16 位、VEL/T 12 位解包，0/中值/满量程线性映射，状态/温度/rx 计数，错误过滤 |
| state_machine_ramp_and_stop | IDLE 周期帧 → Start → 写模式等应答 → 使能等 status=1 → RUN 按 10 rad/s² 斜坡到 2.093 rad/s → Stop 斜坡回 0 → 失能帧 → IDLE |
| feedback_timeout_and_restart | 100ms 边界（100 在线/101 超时）、FAULT 锁存、恢复反馈不自动再转、显式 Start 重新握手、last_fault/fault_count |
| driver_error_fault | RUN 中过流状态与掉使能(status=0) 都进 DRIVER_ERROR，零速、清目标、不自恢复 |
| mode_and_enable_timeouts | 模式应答 1s 超时、错误模式值不推进、使能 1s 超时、ENABLE_WAIT 中 Stop 安全回 IDLE |
| tx_backpressure | FIFO 满 HAL_BUSY 计数且不丢状态、HAL_ERROR 计数、下一拍重试成功 |
| telemetry_format | CSV 字段/缩放/前缀/CRLF、缓冲不足返回 0 且清空、空指针安全 |

注意：主机 gcc 上 `float` 也是小端 IEEE754，与 Cortex-M7 一致；真正的 STM32 HAL/FDCAN
编译由 `build/gcc` 的 arm-none-eabi-gcc 全工程构建验证，不能用主机测试代替上板验证。
