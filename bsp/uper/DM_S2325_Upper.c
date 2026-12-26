#include "DM_S2325_Upper.h"
#include "fdcan.h"
#include "cmsis_os.h"

/* 本车唯一的 S2325 实例：CAN2、ESC_ID=4、MST_ID=0x5A5（见 DM_S2325_Upper.h 的说明） */
DM_S2325_t g_dm_s2325;

void DM_S2325_Upper_Init(void)
{
    DM_S2325_Init(&g_dm_s2325, &hfdcan2, DM_S2325_UPPER_CAN_ID, DM_S2325_UPPER_MASTER_ID);
    g_dm_s2325.velocity_limit_rad_s = DM_S2325_SOFT_SPEED_LIMIT_RAD_S; /* ±20 rad/s ≈ ±191 rpm */
    g_dm_s2325.accel_limit_rad_s2 = DM_S2325_ACCEL_LIMIT_RAD_S2;       /* 10 rad/s² */
}

void DM_S2325_Upper_Rx(FDCAN_HandleTypeDef *hfdcan, const FDCAN_RxHeaderTypeDef *header,
                       const uint8_t data[8], uint32_t now_ms)
{
    (void)DM_S2325_RxCallback(&g_dm_s2325, hfdcan, header, data, now_ms);
}

void DM_S2325_Upper_Task(uint32_t now_ms)
{
    DM_S2325_Task(&g_dm_s2325, now_ms);
}

#if (DM_S2325_UPPER_BENCH_TEST != 0)
/* 台架验证脚本（默认关闭）：上电 1s 后给 20 rpm 目标并 Start，运行 5s 后 Stop。
 * 仅用于空载、电机固定、限流电源的 T3 低速验证；验证完把宏改回 0 再重编。 */
static void DM_S2325_Upper_BenchScript(uint32_t now_ms)
{
    static uint32_t s_start_ms;
    static uint8_t s_started;
    static uint8_t s_phase;

    if (s_started == 0u)
    {
        s_started = 1u;
        s_start_ms = now_ms;
        return;
    }
    if (s_phase == 0u)
    {
        if ((uint32_t)(now_ms - s_start_ms) >= 1000u)
        {
            (void)DM_S2325_SetSpeedRadS(&g_dm_s2325, 2.0933333f);   /* 20 rpm 输出轴 */
            DM_S2325_Start(&g_dm_s2325);
            s_phase = 1u;
        }
    }
    else if (s_phase == 1u)
    {
        if ((uint32_t)(now_ms - s_start_ms) >= 6000u)
        {
            DM_S2325_Stop(&g_dm_s2325);
            s_phase = 2u;
        }
    }
    else
    {
        /* 2：已发出 Stop，状态机自己减速并失能 */
    }
}
#endif

/**
 * @brief S2325 专用 1ms 任务（本车 App_ 命名习惯）。
 * @note 用 osDelayUntil 定周期，避免 osDelay(1) 每次多睡出的调度误差；
 *       若某拍已经晚了（被更高优先级任务/中断拖住），重新对齐到下一 tick，
 *       不连发补帧；DM_S2325_Task 内部把单拍积分时间限到 20ms。
 */
void App_S2325(void *argument)
{
    uint32_t wake;
    uint32_t now_tick;

    (void)argument;
    wake = osKernelGetTickCount();

    for (;;)
    {
        uint32_t now_ms = HAL_GetTick();

#if (DM_S2325_UPPER_BENCH_TEST != 0)
        DM_S2325_Upper_BenchScript(now_ms);
#endif
        DM_S2325_Upper_Task(now_ms);

        wake += DM_S2325_TASK_PERIOD_MS;
        now_tick = osKernelGetTickCount();
        if ((int32_t)(wake - now_tick) <= 0)
        {
            wake = now_tick + DM_S2325_TASK_PERIOD_MS;
        }
        (void)osDelayUntil(wake);
    }
}
