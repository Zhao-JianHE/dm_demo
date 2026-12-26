#ifndef DM_S2325_UPPER_H
#define DM_S2325_UPPER_H

#include "DM_S2325.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * DM-S2325 在本车（dm_demo / STM32H723，板载 3 路 FDCAN）的实例与接线约定
 *
 * 为什么选 CAN2：
 *   CAN1  4×3508 底盘(0x200/0x201..0x204) + 2×P630(0x1FF/0x205..0x206)，1kHz 反馈，已很满
 *   CAN2  3×DM4310 + 少量测试句柄，负载最轻；DM4310 任务 5ms 一次
 *   CAN3  6×3508 机械臂角度环，1kHz 反馈×6，接近 1Mbps 上限，不适合再加 1kHz 节点
 * 所以 S2325 挂 CAN2（PD? 见 Core/Src/fdcan.c：FDCAN2=PB5 RX/PB6 TX），
 * 用一颗现场空闲的 CAN_ID=4、MST_ID=0x5A5，与现有节点不冲突：
 *   - DM4310 控制帧 0x101..0x103（低字节 1..3），CAN_ID=4 的 S2325 不会应答它们；
 *   - DM4310 反馈的低 4 位是 1..3，DM4310_Get_MotorData 也会忽略低 4 位=4 的 S2325 反馈；
 *   - S2325 的 0x7FF 寄存器写命令 D[0]=4，DM4310 读到 ESC_ID=1..3 不匹配不会理会；
 *   - MST_ID=0x5A5 大于 8 位，所以驱动里 master_id 用 uint16_t（源工程是 uint8_t）；
 *   - 不选默认 MST_ID=0：DM4310 反馈的 MST_ID 现场可能是 0/CAN_ID/CAN_ID+0x10，
 *     用独立 MST_ID 避免同 ID 反馈在同一总线上打架。
 *
 * 驱动器（达妙调试助手，断电保存后生效）必须设置成：
 *   CAN_ID / ESC_ID = 4        （寄存器 0x08）
 *   MST_ID          = 0x5A5    （寄存器 0x07）
 *   控制模式 CTRL_MODE = 3 速度模式（代码空闲时也会每 200ms 写一次 RAM）
 *   波特率           = 1 Mbps 经典 CAN（寄存器 0x23 值 4；>1Mbps 会变 CAN FD，H7 这里不兼容）
 *   PMAX/VMAX/TMAX 保持 12.5 rad / 200 rad/s / 10 N·m（与 DM_S2325.h 解码量程一致）
 *   TIMEOUT 建议 100 ms（和本驱动反馈超时一致）
 *
 * 本车接入点（源文件只允许改 bsp_upper 层，以下 3 处 app/Core 的调用要由应用层补）：
 *   1) app/fdcan_it.c 的 Chassis_C620_Init() 末尾（hfdcan2 已 FDCAN_Init 后）：
 *          DM_S2325_Upper_Init();
 *   2) app/fdcan_it.c 的 HAL_FDCAN_RxFifo0Callback() 里 `hfdcan == &hfdcan2` 分支：
 *          DM_S2325_Upper_Rx(hfdcan, &rx_header, rx_data, HAL_GetTick());
 *   3) Core/Src/freertos.c：`extern void App_S2325(void *argument);`
 *      并在 USER CODE BEGIN RTOS_THREADS 里：
 *          osThreadNew(App_S2325, NULL, &FDCAN_attributes);
 * 详细补丁片段与验证步骤见同目录《DM_S2325_整合与验证方案.md》。
 * ========================================================================== */

/* ---- 本车接线/驱动器配置 -------------------------------------------------- */
#define DM_S2325_UPPER_CAN_ID             4u       /* 驱动器 ESC_ID，必须与助手一致 */
#define DM_S2325_UPPER_MASTER_ID          0x5A5u   /* 驱动器 MST_ID，必须与助手一致 */

/* 1 = 上电后自动跑一个 20 rpm 验证脚本（1s 后启动，5s 后 Stop）；量产/正常使用必须为 0 */
#define DM_S2325_UPPER_BENCH_TEST         0

/* 本车唯一的 S2325 句柄（定义在 DM_S2325_Upper.c）。app 层直接读它看诊断量。 */
extern DM_S2325_t g_dm_s2325;

/** @brief 初始化 S2325 句柄并绑定 CAN2；只清状态，不发帧、不使能。
 * @note 必须在 FDCAN_Init(&hfdcan2) 之后调用（Chassis_C620_Init 末尾即可）。 */
void DM_S2325_Upper_Init(void);

/** @brief FDCAN RxFifo0 回调里调用（可对 CAN2 的每一帧无条件调用，内部自己过滤）。
 * @param hfdcan 收到帧的总线。@param header HAL Rx 头。@param data 8 字节数据。
 * @param now_ms HAL_GetTick()。 */
void DM_S2325_Upper_Rx(FDCAN_HandleTypeDef *hfdcan, const FDCAN_RxHeaderTypeDef *header,
                       const uint8_t data[8], uint32_t now_ms);

/** @brief 1ms 状态机节拍；由 App_S2325 调用，也可在别的 1ms 任务里调用（不要重复调用）。 */
void DM_S2325_Upper_Task(uint32_t now_ms);

/** @brief S2325 专用 1ms 任务（osDelayUntil 定周期），由 freertos.c osThreadNew 创建。 */
void App_S2325(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* DM_S2325_UPPER_H */
