#include "DM_S2325.h"
#include <math.h>
#include <string.h>

/* ============================================================================
 * 内部小工具
 * ========================================================================== */

static float DM_S2325_Clamp(float value, float low, float high)
{
    if (value < low) { return low; }
    if (value > high) { return high; }
    return value;
}

/* 官方线性映射：raw 的 0..(2^bits-1) 对应 [lo, hi]，零点大约在量程中点。
 * 与源工程 dm_s2325.c 的 decode_u16/decode_u12 保持一致。 */
static float DM_S2325_DecodeU16(uint16_t raw, float low, float high)
{
    return low + (float)raw * (high - low) / 65535.0f;
}

static float DM_S2325_DecodeU12(uint16_t raw, float low, float high)
{
    return low + (float)(raw & 0x0FFFu) * (high - low) / 4095.0f;
}

/** @brief 非阻塞提交一帧经典 CAN 标准帧。FIFO 满时不发送，返回 HAL_BUSY。 */
static HAL_StatusTypeDef DM_S2325_SendClassic(DM_S2325_t *motor, uint16_t std_id,
                                              const uint8_t *data, uint8_t length)
{
    FDCAN_TxHeaderTypeDef header = {0};
    HAL_StatusTypeDef status;
    uint8_t i;

    if ((motor == NULL) || (motor->hfdcan == NULL) || (data == NULL)) { return HAL_ERROR; }
    if ((length != 4u) && (length != 8u)) { return HAL_ERROR; }

    /* 诊断：记录最近一次“尝试发送”的帧（即使 FIFO 满没进去也记下，便于对比分析仪） */
    motor->last_tx_id = std_id;
    motor->last_tx_length = length;
    memset(motor->last_tx_data, 0, sizeof(motor->last_tx_data));
    for (i = 0u; i < length; i++)
    {
        motor->last_tx_data[i] = data[i];
    }

    header.Identifier = std_id;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = (length == 4u) ? FDCAN_DLC_BYTES_4 : FDCAN_DLC_BYTES_8;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    header.MessageMarker = 0u;

    if (HAL_FDCAN_GetTxFifoFreeLevel(motor->hfdcan) == 0u)
    {
        motor->tx_busy++;
        return HAL_BUSY;
    }

    status = HAL_FDCAN_AddMessageToTxFifoQ(motor->hfdcan, &header, (uint8_t *)data);
    if (status == HAL_OK)
    {
        motor->tx_ok++;   /* 仅表示成功进了 Tx FIFO，不代表总线上已经 ACK */
    }
    else
    {
        motor->tx_fail++;
    }
    return status;
}

/** @brief 发送 8 字节特殊命令帧：D[0..6]=0xFF，D[7]=cmd，帧 ID=0x200+CAN_ID。 */
static HAL_StatusTypeDef DM_S2325_SendSpecial(DM_S2325_t *motor, uint8_t command)
{
    uint8_t data[8];

    if ((motor == NULL) || (motor->hfdcan == NULL)) { return HAL_ERROR; }
    memset(data, 0xFF, sizeof(data));
    data[7] = command;
    return DM_S2325_SendClassic(motor, (uint16_t)(0x200u + motor->id), data, 8u);
}

/* ---- 状态机内部辅助 ------------------------------------------------------ */

static void DM_S2325_EnterModeWait(DM_S2325_t *motor, uint32_t now_ms)
{
    motor->state = DM_S2325_STATE_MODE_WAIT;
    motor->fault = DM_S2325_FAULT_NONE;
    motor->mode_confirmed = 0u;
    motor->command_velocity_rad_s = 0.0f;
    motor->state_tick = now_ms;
    motor->mode_ack_mark = motor->mode_ack_count;
    motor->next_mode_write_tick = now_ms;   /* 下一拍立刻发写模式 */
    motor->enable_sent = 0u;
}

/** @brief 进入故障锁存态：清目标、请求标志和指令，立刻补发一帧零速。 */
static void DM_S2325_Fault(DM_S2325_t *motor, DM_S2325_Fault_e code, uint32_t now_ms)
{
    motor->state = DM_S2325_STATE_FAULT;
    motor->fault = code;
    motor->last_fault = code;
    motor->run_requested = 0u;
    motor->target_velocity_rad_s = 0.0f;
    motor->command_velocity_rad_s = 0.0f;
    motor->fault_tick = now_ms;
    motor->fault_count++;
    (void)DM_S2325_SendSpeedFrame(motor, 0.0f);
}

/** @brief 把 command 按 accel_limit 向 goal 推进一步（dt 用实际节拍，限幅防任务饿死）。 */
static void DM_S2325_RampStep(DM_S2325_t *motor, float goal, uint32_t now_ms)
{
    uint32_t dt;
    float step;

    dt = (uint32_t)(now_ms - motor->last_task_tick);
    motor->last_task_tick = now_ms;

    /* accel<=0 或非法：关闭斜率限制，直接给目标（用于阶跃响应测试） */
    if ((!isfinite(motor->accel_limit_rad_s2)) || (motor->accel_limit_rad_s2 <= 0.0f))
    {
        motor->command_velocity_rad_s = goal;
        return;
    }
    if (dt > DM_S2325_MAX_RAMP_DT_MS) { dt = DM_S2325_MAX_RAMP_DT_MS; }
    step = motor->accel_limit_rad_s2 * ((float)dt * 0.001f);

    if (motor->command_velocity_rad_s < goal)
    {
        motor->command_velocity_rad_s += step;
        if (motor->command_velocity_rad_s > goal) { motor->command_velocity_rad_s = goal; }
    }
    else if (motor->command_velocity_rad_s > goal)
    {
        motor->command_velocity_rad_s -= step;
        if (motor->command_velocity_rad_s < goal) { motor->command_velocity_rad_s = goal; }
    }
    else
    {
        /* 已经等于目标，什么都不做 */
    }
}

/** @brief 取当前生效的限幅（非法配置回退到协议量程）。 */
static float DM_S2325_EffectiveLimit(const DM_S2325_t *motor)
{
    float limit = motor->velocity_limit_rad_s;

    if ((!isfinite(limit)) || (limit <= 0.0f) || (limit > DM_S2325_V_MAX_RAD_S))
    {
        limit = DM_S2325_V_MAX_RAD_S;
    }
    return limit;
}

/* ============================================================================
 * 初始化 / 应用接口
 * ========================================================================== */

void DM_S2325_Init(DM_S2325_t *motor, FDCAN_HandleTypeDef *hfdcan,
                   uint8_t can_id, uint16_t master_id)
{
    if (motor == NULL) { return; }

    memset(motor, 0, sizeof(*motor));
    motor->state = DM_S2325_STATE_IDLE;
    motor->fault = DM_S2325_FAULT_NONE;
    motor->last_fault = DM_S2325_FAULT_NONE;
    motor->velocity_limit_rad_s = DM_S2325_SOFT_SPEED_LIMIT_RAD_S;
    motor->accel_limit_rad_s2 = DM_S2325_ACCEL_LIMIT_RAD_S2;
    motor->feedback_timeout_ms = DM_S2325_FEEDBACK_TIMEOUT_MS;
    motor->mode_retry_ms = DM_S2325_MODE_RETRY_MS;
    motor->enable_retry_ms = DM_S2325_ENABLE_RETRY_MS;
    motor->enable_timeout_ms = DM_S2325_ENABLE_TIMEOUT_MS;
    motor->mode_timeout_ms = DM_S2325_MODE_TIMEOUT_MS;

    if ((hfdcan == NULL) || (can_id < DM_S2325_CAN_ID_MIN) ||
        (can_id > DM_S2325_CAN_ID_MAX) || (master_id > DM_S2325_MASTER_ID_MAX))
    {
        /* 参数非法：hfdcan 保持 NULL，后续所有接口安全返回错误/不发帧 */
        return;
    }

    motor->hfdcan = hfdcan;
    motor->id = can_id;
    motor->master_id = master_id;
}

HAL_StatusTypeDef DM_S2325_SetSpeedRadS(DM_S2325_t *motor, float velocity_rad_s)
{
    float limit;

    if ((motor == NULL) || (!isfinite(velocity_rad_s))) { return HAL_ERROR; }
    limit = DM_S2325_EffectiveLimit(motor);
    motor->target_velocity_rad_s = DM_S2325_Clamp(velocity_rad_s, -limit, limit);
    return HAL_OK;
}

void DM_S2325_Start(DM_S2325_t *motor)
{
    if (motor == NULL) { return; }
    motor->run_requested = 1u;
}

void DM_S2325_Stop(DM_S2325_t *motor)
{
    if (motor == NULL) { return; }
    motor->run_requested = 0u;
    motor->target_velocity_rad_s = 0.0f;
}

/* ============================================================================
 * 低层发送
 * ========================================================================== */

HAL_StatusTypeDef DM_S2325_SendSpeedFrame(DM_S2325_t *motor, float velocity_rad_s)
{
    uint8_t data[4];
    uint32_t bits;
    float value;

    if ((motor == NULL) || (motor->hfdcan == NULL) || (!isfinite(velocity_rad_s)))
    {
        return HAL_ERROR;
    }
    value = DM_S2325_Clamp(velocity_rad_s, DM_S2325_V_MIN_RAD_S, DM_S2325_V_MAX_RAD_S);
    memcpy(&bits, &value, sizeof(bits));
    data[0] = (uint8_t)(bits & 0xFFu);
    data[1] = (uint8_t)((bits >> 8) & 0xFFu);
    data[2] = (uint8_t)((bits >> 16) & 0xFFu);
    data[3] = (uint8_t)((bits >> 24) & 0xFFu);
    return DM_S2325_SendClassic(motor, (uint16_t)(0x200u + motor->id), data, 4u);
}

HAL_StatusTypeDef DM_S2325_SendEnableFrame(DM_S2325_t *motor)
{
    return DM_S2325_SendSpecial(motor, 0xFCu);
}

HAL_StatusTypeDef DM_S2325_SendDisableFrame(DM_S2325_t *motor)
{
    return DM_S2325_SendSpecial(motor, 0xFDu);
}

HAL_StatusTypeDef DM_S2325_SendModeWrite(DM_S2325_t *motor, uint32_t mode)
{
    uint8_t data[8];

    if ((motor == NULL) || (motor->hfdcan == NULL)) { return HAL_ERROR; }
    data[0] = (uint8_t)(motor->id & 0xFFu);   /* CANID_L */
    data[1] = 0x00u;                          /* CANID_H（本驱动只支持 1..15） */
    data[2] = DM_S2325_REG_WRITE_CMD;         /* 0x55 写寄存器 */
    data[3] = DM_S2325_REG_CTRL_MODE;         /* RID=0x0A */
    data[4] = (uint8_t)(mode & 0xFFu);
    data[5] = (uint8_t)((mode >> 8) & 0xFFu);
    data[6] = (uint8_t)((mode >> 16) & 0xFFu);
    data[7] = (uint8_t)((mode >> 24) & 0xFFu);
    return DM_S2325_SendClassic(motor, (uint16_t)DM_S2325_SPECIAL_ID, data, 8u);
}

/* ============================================================================
 * 接收解析（FDCAN RxFifo0 中断上下文）
 * ========================================================================== */

uint8_t DM_S2325_RxCallback(DM_S2325_t *motor, FDCAN_HandleTypeDef *hfdcan,
                            const FDCAN_RxHeaderTypeDef *header,
                            const uint8_t data[8], uint32_t now_ms)
{
    uint16_t p_raw;
    uint16_t v_raw;
    uint16_t t_raw;
    uint32_t value;

    if ((motor == NULL) || (header == NULL) || (data == NULL) ||
        (motor->hfdcan == NULL) || (hfdcan != motor->hfdcan))
    {
        return DM_S2325_RX_NONE;
    }
    /* 只接受经典 CAN、标准 ID、数据帧；扩展帧/FD 帧/远程帧一律丢弃 */
    if ((header->IdType != FDCAN_STANDARD_ID) ||
        (header->RxFrameType != FDCAN_DATA_FRAME) ||
        (header->FDFormat != FDCAN_CLASSIC_CAN))
    {
        return DM_S2325_RX_NONE;
    }
    /* 反馈帧和寄存器应答都发到 MST_ID */
    if ((uint16_t)header->Identifier != motor->master_id) { return DM_S2325_RX_NONE; }
    if (header->DataLength != FDCAN_DLC_BYTES_8) { return DM_S2325_RX_NONE; }

    /* 寄存器写应答：D[0:1]=CANID 小端、D[2]=0x33、D[3]=RID、D[4:7]=读回值小端。
     * 先判应答再判反馈：应答帧不是反馈，绝不能刷新 last_feedback_tick / rx_count。 */
    if ((data[0] == motor->id) && (data[1] == 0x00u) &&
        (data[2] == DM_S2325_REG_ACK_CMD) && (data[3] == DM_S2325_REG_CTRL_MODE))
    {
        value = ((uint32_t)data[4]) |
                ((uint32_t)data[5] << 8) |
                ((uint32_t)data[6] << 16) |
                ((uint32_t)data[7] << 24);
        motor->mode_ack_value = value;
        motor->last_ack_tick = now_ms;
        motor->mode_ack_count++;
        return DM_S2325_RX_MODE_ACK;
    }

    /* 反馈帧：D[0]=ERR<<4 | ID(低4位) */
    if ((data[0] & 0x0Fu) != motor->id) { return DM_S2325_RX_NONE; }

    p_raw = (uint16_t)(((uint16_t)data[1] << 8) | data[2]);
    v_raw = (uint16_t)(((uint16_t)data[3] << 4) | ((uint16_t)data[4] >> 4));
    t_raw = (uint16_t)((((uint16_t)data[4] & 0x0Fu) << 8) | data[5]);

    motor->feedback.position_raw = p_raw;
    motor->feedback.velocity_raw = v_raw;
    motor->feedback.torque_raw = t_raw;
    motor->feedback.status = (uint8_t)(data[0] >> 4);
    motor->feedback.motor_id = (uint8_t)(data[0] & 0x0Fu);
    motor->feedback.temperature_mos_c = data[6];
    motor->feedback.temperature_rotor_c = data[7];
    motor->feedback.position_rad = DM_S2325_DecodeU16(p_raw, DM_S2325_P_MIN_RAD, DM_S2325_P_MAX_RAD);
    motor->feedback.velocity_rad_s = DM_S2325_DecodeU12(v_raw, DM_S2325_V_MIN_RAD_S, DM_S2325_V_MAX_RAD_S);
    motor->feedback.torque_nm = DM_S2325_DecodeU12(t_raw, DM_S2325_T_MIN_NM, DM_S2325_T_MAX_NM);
    motor->feedback.valid = 1u;
    motor->feedback.rx_count++;
    motor->feedback.last_rx_tick = now_ms;
    motor->last_feedback_tick = now_ms;
    motor->ever_seen = 1u;
    return DM_S2325_RX_FEEDBACK;
}

void DM_S2325_GetFeedback(const DM_S2325_t *motor, DM_S2325_Feedback_t *out)
{
    uint32_t primask;

    if ((motor == NULL) || (out == NULL)) { return; }
    primask = __get_PRIMASK();
    __disable_irq();
    *out = motor->feedback;          /* 16 位/32 位字段整块拷贝，避免 ISR 写一半被读到 */
    __set_PRIMASK(primask);
}

uint8_t DM_S2325_IsOnline(const DM_S2325_t *motor, uint32_t now_ms)
{
    if ((motor == NULL) || (motor->hfdcan == NULL) || (motor->ever_seen == 0u)) { return 0u; }
    return ((uint32_t)(now_ms - motor->last_feedback_tick) <= (uint32_t)motor->feedback_timeout_ms)
           ? 1u : 0u;
}

/* ============================================================================
 * 1ms 状态机
 * ========================================================================== */

void DM_S2325_Task(DM_S2325_t *motor, uint32_t now_ms)
{
    float goal;
    float limit;
    uint8_t status;

    if ((motor == NULL) || (motor->hfdcan == NULL)) { return; }

    switch (motor->state)
    {
    case DM_S2325_STATE_IDLE:
        if (motor->run_requested != 0u)
        {
            DM_S2325_EnterModeWait(motor, now_ms);
            return;
        }
        /* 空闲也持续以零速查询，这样随时能拿到反馈/温度，同时驱动器处于安全指令下 */
        (void)DM_S2325_SendSpeedFrame(motor, 0.0f);
        if ((int32_t)(now_ms - motor->next_mode_tick) >= 0)
        {
            /* CTRL_MODE=3 写在 RAM，掉电丢失；空闲时定期重写，驱动器重启后也能自愈 */
            if (DM_S2325_SendModeWrite(motor, DM_S2325_MODE_SPEED) == HAL_OK)
            {
                motor->next_mode_tick = now_ms + (uint32_t)motor->mode_retry_ms;
            }
            else
            {
                motor->next_mode_tick = now_ms + 1u;   /* FIFO 满：下一拍重试写模式 */
            }
        }
        return;

    case DM_S2325_STATE_MODE_WAIT:
        if (motor->run_requested == 0u)
        {
            motor->state = DM_S2325_STATE_IDLE;
            motor->next_mode_tick = now_ms + (uint32_t)motor->mode_retry_ms;
            motor->command_velocity_rad_s = 0.0f;
            return;
        }
        (void)DM_S2325_SendSpeedFrame(motor, 0.0f);

        if (motor->mode_ack_count != motor->mode_ack_mark)
        {
            if (motor->mode_ack_value == DM_S2325_MODE_SPEED)
            {
                motor->mode_confirmed = 1u;
                motor->state = DM_S2325_STATE_ENABLE_WAIT;
                motor->state_tick = now_ms;
                motor->enable_sent = 0u;
                motor->next_enable_tick = now_ms;   /* 下一拍发使能帧 */
                return;
            }
            /* 读回的不是速度模式：记住这次应答，继续等下一次重写的应答 */
            motor->mode_ack_mark = motor->mode_ack_count;
        }

        if ((uint32_t)(now_ms - motor->state_tick) >= (uint32_t)motor->mode_timeout_ms)
        {
            DM_S2325_Fault(motor, DM_S2325_FAULT_MODE_TIMEOUT, now_ms);
            return;
        }
        if ((int32_t)(now_ms - motor->next_mode_write_tick) >= 0)
        {
            if (DM_S2325_SendModeWrite(motor, DM_S2325_MODE_SPEED) == HAL_OK)
            {
                motor->next_mode_write_tick = now_ms + (uint32_t)motor->mode_retry_ms;
            }
            else
            {
                motor->next_mode_write_tick = now_ms + 1u;
            }
        }
        return;

    case DM_S2325_STATE_ENABLE_WAIT:
        if (motor->run_requested == 0u)
        {
            motor->state = DM_S2325_STATE_STOPPING;
            motor->state_tick = now_ms;
            motor->last_task_tick = now_ms;
            motor->command_velocity_rad_s = 0.0f;
            return;
        }
        (void)DM_S2325_SendSpeedFrame(motor, 0.0f);

        if ((motor->enable_sent != 0u) && (motor->ever_seen != 0u) &&
            ((int32_t)(now_ms - motor->last_feedback_tick) <= (int32_t)motor->feedback_timeout_ms))
        {
            status = motor->feedback.status;
            if (status == DM_S2325_ERR_ENABLED)
            {
                /* 使能后收到 status=1 的反馈：进入 RUN，从零速开始按斜率给目标 */
                motor->state = DM_S2325_STATE_RUN;
                motor->state_tick = now_ms;
                motor->last_task_tick = now_ms;
                motor->command_velocity_rad_s = 0.0f;
                return;
            }
            if (status != DM_S2325_ERR_DISABLED)
            {
                DM_S2325_Fault(motor, DM_S2325_FAULT_DRIVER_ERROR, now_ms);
                return;
            }
        }
        if ((uint32_t)(now_ms - motor->state_tick) >= (uint32_t)motor->enable_timeout_ms)
        {
            DM_S2325_Fault(motor, DM_S2325_FAULT_ENABLE_TIMEOUT, now_ms);
            return;
        }
        if ((int32_t)(now_ms - motor->next_enable_tick) >= 0)
        {
            if (DM_S2325_SendEnableFrame(motor) == HAL_OK)
            {
                motor->enable_sent = 1u;
                motor->next_enable_tick = now_ms + (uint32_t)motor->enable_retry_ms;
            }
            else
            {
                motor->next_enable_tick = now_ms + 1u;
            }
        }
        return;

    case DM_S2325_STATE_RUN:
        if ((motor->ever_seen == 0u) ||
            ((int32_t)(now_ms - motor->last_feedback_tick) > (int32_t)motor->feedback_timeout_ms))
        {
            DM_S2325_Fault(motor, DM_S2325_FAULT_FEEDBACK_TIMEOUT, now_ms);
            return;
        }
        status = motor->feedback.status;
        if (status != DM_S2325_ERR_ENABLED)
        {
            /* 包括被驱动器自己失能（status=0）以及过流/过温/通讯丢失等故障位 */
            DM_S2325_Fault(motor, DM_S2325_FAULT_DRIVER_ERROR, now_ms);
            return;
        }
        if (motor->run_requested == 0u)
        {
            motor->state = DM_S2325_STATE_STOPPING;
            motor->state_tick = now_ms;
            motor->last_task_tick = now_ms;
            return;
        }

        limit = DM_S2325_EffectiveLimit(motor);
        goal = DM_S2325_Clamp(motor->target_velocity_rad_s, -limit, limit);
        DM_S2325_RampStep(motor, goal, now_ms);
        (void)DM_S2325_SendSpeedFrame(motor, motor->command_velocity_rad_s);
        return;

    case DM_S2325_STATE_STOPPING:
        if (motor->ever_seen == 0u)
        {
            /* 还没使能过就被 Stop：直接回空闲，不必等反馈 */
            (void)DM_S2325_SendDisableFrame(motor);
            motor->command_velocity_rad_s = 0.0f;
            motor->state = DM_S2325_STATE_IDLE;
            motor->state_tick = now_ms;
            motor->next_mode_tick = now_ms + (uint32_t)motor->mode_retry_ms;
            return;
        }
        if ((int32_t)(now_ms - motor->last_feedback_tick) > (int32_t)motor->feedback_timeout_ms)
        {
            DM_S2325_Fault(motor, DM_S2325_FAULT_FEEDBACK_TIMEOUT, now_ms);
            return;
        }
        status = motor->feedback.status;
        if (status != DM_S2325_ERR_ENABLED)
        {
            if (status == DM_S2325_ERR_DISABLED)
            {
                motor->command_velocity_rad_s = 0.0f;
                motor->state = DM_S2325_STATE_IDLE;
                motor->state_tick = now_ms;
                motor->next_mode_tick = now_ms + (uint32_t)motor->mode_retry_ms;
            }
            else
            {
                DM_S2325_Fault(motor, DM_S2325_FAULT_DRIVER_ERROR, now_ms);
            }
            return;
        }
        if (motor->run_requested != 0u)
        {
            /* 减速过程中又 Start：直接在当前指令上继续向目标加速 */
            motor->state = DM_S2325_STATE_RUN;
            motor->last_task_tick = now_ms;
            return;
        }

        DM_S2325_RampStep(motor, 0.0f, now_ms);
        (void)DM_S2325_SendSpeedFrame(motor, motor->command_velocity_rad_s);
        if (motor->command_velocity_rad_s == 0.0f)
        {
            (void)DM_S2325_SendDisableFrame(motor);
            motor->state = DM_S2325_STATE_IDLE;
            motor->state_tick = now_ms;
            motor->next_mode_tick = now_ms + (uint32_t)motor->mode_retry_ms;
        }
        return;

    case DM_S2325_STATE_FAULT:
        if (motor->run_requested != 0u)
        {
            /* 只有应用显式 Start 的这一次才重走 写模式->使能 流程，并清掉当前故障码 */
            DM_S2325_EnterModeWait(motor, now_ms);
            return;
        }
        motor->command_velocity_rad_s = 0.0f;
        (void)DM_S2325_SendSpeedFrame(motor, 0.0f);
        return;

    default:
        motor->state = DM_S2325_STATE_IDLE;
        motor->command_velocity_rad_s = 0.0f;
        return;
    }
}

/* ============================================================================
 * 调试遥测：不依赖 printf / UART，写入调用者缓冲区
 * ========================================================================== */

typedef struct
{
    char *buf;
    uint32_t size;
    uint32_t len;
    uint8_t overflow;
} DM_S2325_Text_t;

static void DM_S2325_TextChar(DM_S2325_Text_t *t, char c)
{
    if (t->overflow != 0u) { return; }
    if ((t->len + 1u) >= t->size) { t->overflow = 1u; return; }
    t->buf[t->len] = c;
    t->len++;
}

static void DM_S2325_TextStr(DM_S2325_Text_t *t, const char *s)
{
    while ((*s != '\0') && (t->overflow == 0u))
    {
        DM_S2325_TextChar(t, *s);
        s++;
    }
}

static void DM_S2325_TextU32(DM_S2325_Text_t *t, uint32_t value)
{
    char digits[10];
    uint8_t count = 0u;

    do
    {
        digits[count] = (char)('0' + (value % 10u));
        count++;
        value /= 10u;
    } while ((value != 0u) && (count < sizeof(digits)));

    while (count != 0u)
    {
        count--;
        DM_S2325_TextChar(t, digits[count]);
    }
}

static void DM_S2325_TextI32(DM_S2325_Text_t *t, int32_t value)
{
    uint32_t magnitude;

    if (value < 0)
    {
        DM_S2325_TextChar(t, '-');
        magnitude = 0u - (uint32_t)value;
    }
    else
    {
        magnitude = (uint32_t)value;
    }
    DM_S2325_TextU32(t, magnitude);
}

static void DM_S2325_TextKV(DM_S2325_Text_t *t, const char *key)
{
    DM_S2325_TextStr(t, ",");
    DM_S2325_TextStr(t, key);
    DM_S2325_TextStr(t, "=");
}

static void DM_S2325_TextKeyStart(DM_S2325_Text_t *t, const char *key)
{
    DM_S2325_TextStr(t, key);
    DM_S2325_TextStr(t, "=");
}

uint32_t DM_S2325_FormatTelemetry(const DM_S2325_t *motor, uint32_t now_ms,
                                  char *buf, uint32_t size)
{
    DM_S2325_Feedback_t fb;
    DM_S2325_Text_t t;
    int32_t age = -1;
    uint32_t age_ms;

    if ((motor == NULL) || (buf == NULL) || (size == 0u)) { return 0u; }
    buf[0] = '\0';
    DM_S2325_GetFeedback(motor, &fb);

    t.buf = buf;
    t.size = size;
    t.len = 0u;
    t.overflow = 0u;

    if ((motor->ever_seen != 0u))
    {
        age_ms = (uint32_t)(now_ms - motor->last_feedback_tick);
        age = (age_ms <= 0x7FFFFFFFu) ? (int32_t)age_ms : 0x7FFFFFFF;
    }

    DM_S2325_TextStr(&t, "S2325 ");
    DM_S2325_TextKeyStart(&t, "t");      DM_S2325_TextU32(&t, now_ms);
    DM_S2325_TextKV(&t, "st");           DM_S2325_TextU32(&t, (uint32_t)motor->state);
    DM_S2325_TextKV(&t, "fault");        DM_S2325_TextU32(&t, (uint32_t)motor->fault);
    DM_S2325_TextKV(&t, "on");           DM_S2325_TextU32(&t, (uint32_t)DM_S2325_IsOnline(motor, now_ms));
    DM_S2325_TextKV(&t, "en");
    DM_S2325_TextU32(&t, ((motor->state == DM_S2325_STATE_RUN) ||
                          (motor->state == DM_S2325_STATE_STOPPING)) ? 1u : 0u);
    DM_S2325_TextKV(&t, "rx");           DM_S2325_TextU32(&t, fb.rx_count);
    DM_S2325_TextKV(&t, "ma");           DM_S2325_TextU32(&t, motor->mode_ack_count);
    DM_S2325_TextKV(&t, "mv");           DM_S2325_TextU32(&t, motor->mode_ack_value);
    DM_S2325_TextKV(&t, "err");          DM_S2325_TextU32(&t, (uint32_t)fb.status);
    DM_S2325_TextKV(&t, "V");            DM_S2325_TextI32(&t, (int32_t)(motor->target_velocity_rad_s * 1000.0f));
    DM_S2325_TextKV(&t, "cmd");          DM_S2325_TextI32(&t, (int32_t)(motor->command_velocity_rad_s * 1000.0f));
    DM_S2325_TextKV(&t, "fbV");          DM_S2325_TextI32(&t, (int32_t)(fb.velocity_rad_s * 1000.0f));
    DM_S2325_TextKV(&t, "pos");          DM_S2325_TextI32(&t, (int32_t)(fb.position_rad * 1000.0f));
    DM_S2325_TextKV(&t, "trq");          DM_S2325_TextI32(&t, (int32_t)(fb.torque_nm * 1000.0f));
    DM_S2325_TextKV(&t, "tm");           DM_S2325_TextU32(&t, (uint32_t)fb.temperature_mos_c);
    DM_S2325_TextKV(&t, "tr");           DM_S2325_TextU32(&t, (uint32_t)fb.temperature_rotor_c);
    DM_S2325_TextKV(&t, "txo");          DM_S2325_TextU32(&t, motor->tx_ok);
    DM_S2325_TextKV(&t, "txf");          DM_S2325_TextU32(&t, motor->tx_fail);
    DM_S2325_TextKV(&t, "txb");          DM_S2325_TextU32(&t, motor->tx_busy);
    DM_S2325_TextKV(&t, "age");          DM_S2325_TextI32(&t, age);
    DM_S2325_TextStr(&t, "\r\n");

    if (t.overflow != 0u)
    {
        buf[0] = '\0';
        return 0u;
    }
    buf[t.len] = '\0';
    return t.len;
}

const char *DM_S2325_StateString(DM_S2325_State_e state)
{
    switch (state)
    {
    case DM_S2325_STATE_IDLE:        return "IDLE";
    case DM_S2325_STATE_MODE_WAIT:   return "MODE_WAIT";
    case DM_S2325_STATE_ENABLE_WAIT: return "ENABLE_WAIT";
    case DM_S2325_STATE_RUN:         return "RUN";
    case DM_S2325_STATE_STOPPING:    return "STOPPING";
    case DM_S2325_STATE_FAULT:       return "FAULT";
    default:                         return "UNKNOWN";
    }
}

const char *DM_S2325_FaultString(DM_S2325_Fault_e fault)
{
    switch (fault)
    {
    case DM_S2325_FAULT_NONE:             return "NONE";
    case DM_S2325_FAULT_FEEDBACK_TIMEOUT: return "FEEDBACK_TIMEOUT";
    case DM_S2325_FAULT_DRIVER_ERROR:     return "DRIVER_ERROR";
    case DM_S2325_FAULT_ENABLE_TIMEOUT:   return "ENABLE_TIMEOUT";
    case DM_S2325_FAULT_MODE_TIMEOUT:     return "MODE_TIMEOUT";
    default:                              return "UNKNOWN";
    }
}

const char *DM_S2325_ErrorString(uint8_t error_code)
{
    switch (error_code & 0x0Fu)
    {
    case DM_S2325_ERR_DISABLED:       return "DISABLED";
    case DM_S2325_ERR_ENABLED:        return "ENABLED";
    case DM_S2325_ERR_SENSOR:         return "SENSOR";
    case DM_S2325_ERR_PARAMETER:      return "PARAMETER";
    case DM_S2325_ERR_OVERVOLTAGE:    return "OVERVOLTAGE";
    case DM_S2325_ERR_UNDERVOLTAGE:   return "UNDERVOLTAGE";
    case DM_S2325_ERR_OVERCURRENT:    return "OVERCURRENT";
    case DM_S2325_ERR_MOS_OVERTEMP:   return "MOS_OVERTEMP";
    case DM_S2325_ERR_MOTOR_OVERTEMP: return "MOTOR_OVERTEMP";
    case DM_S2325_ERR_COMM_LOST:      return "COMM_LOST";
    case DM_S2325_ERR_OVERLOAD:       return "OVERLOAD";
    default:                          return "UNKNOWN";
    }
}
