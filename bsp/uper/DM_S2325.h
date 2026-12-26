#ifndef DM_S2325_H
#define DM_S2325_H

#include "fdcan.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * DM-S2325-1EC + DM3520-1EC 速度模式驱动（整车工程：STM32H723 FDCAN 版）
 *
 * 由 移植代码·/S2325/Core/Src/dm_s2325.c（大疆 A 板 STM32F427，HAL CAN）移植：
 *   - CAN_HandleTypeDef / HAL_CAN_*  ->  FDCAN_HandleTypeDef / HAL_FDCAN_*
 *   - 经典 CAN、标准帧、1 Mbps；速度帧 0x200+ID、DLC=4、float32 小端 rad/s
 *   - 反馈由驱动器按"问询式"返回：收到匹配 CAN ID 的帧就回一帧，ID = MST_ID
 *   - 控制模式用 0x7FF 寄存器写命令设置（CTRL_MODE=0x0A，值 3=速度模式）
 *
 * 与源工程的区别（都是为了在整车上安全运行）：
 *   - 1ms 节拍由整车任务调用 DM_S2325_Task() 提供，不再用 main() 里的忙等
 *   - 用 1ms 节拍的显式状态机：空闲 -> 写模式并等应答 -> 使能并等状态=1 -> RUN
 *   - 反馈超时 / 驱动器故障 / 使能超时 / 模式应答超时 都会锁存到 FAULT，
 *     输出零速并清掉目标，必须由应用重新 SetSpeedRadS + Start，不会自动再转
 *   - 速度指令有限幅（默认 ±20 rad/s）和加速度限幅（默认 10 rad/s²），
 *     不会把一个阶跃直接砸给驱动器；accel_limit_rad_s2=0 可关闭斜率限制
 *   - TX 非阻塞：FDCAN Tx FIFO 满时只计 tx_busy，下一拍再发，不卡死任务
 *   - RX 只接受：本总线 + 标准帧 + 经典 CAN + 数据帧 + DLC=8 + ID=MST_ID；
 *     反馈还要求 D[0] 低 4 位 = 本机 CAN ID；寄存器应答不刷新反馈在线时间
 *   - 反馈用快照读取（短临界区），ISR 写、任务读不会读到写了一半的数据
 *
 * 使用方式（所有接口都带 DM_S2325_t *motor）：
 *   1) 总线启动后 DM_S2325_Init(&motor, &hfdcanX, CAN_ID, MASTER_ID);
 *   2) FDCAN RxFifo0 回调里对收到的每一帧调用 DM_S2325_RxCallback(...)
 *   3) 一个 1ms 周期任务调用 DM_S2325_Task(&motor, HAL_GetTick());
 *      （bsp/uper/DM_S2325_Upper.c 已给出本车实例和 App_S2325 任务）
 *   4) DM_S2325_SetSpeedRadS(&motor, 2.093333f);  // 20 rpm 输出轴
 *      DM_S2325_Start(&motor);
 *   停止：DM_S2325_Stop(&motor);  // 先按加速度降到 0，再发失能帧，目标清零
 *
 * 手册依据（DM-S2325-1EC 使用说明书 V1.0 2025.09.15）：
 *   - P8-10：速度模式；帧 ID=0x200+ID，DLC=4，v_des float 小端 rad/s；
 *            反馈 D[0]=ERR<<4|ID, D[1:2]=POS, D[3:4]高12位=VEL, D[4]低4位+D[5]=T,
 *            D[6]=T_MOS, D[7]=T_Rotor；位置/速度/扭矩都是输出轴（减速后）单位
 *   - P17-18：0x7FF 写寄存器 D[0:1]=CANID 小端、D[2]=0x55、D[3]=RID、D[4:7]=数据小端；
 *             成功回 MST_ID：D[0:1]=CANID、D[2]=0x33、D[3]=RID、D[4:7]=读回数据；
 *             CTRL_MODE=0x0A，3=速度模式；模式修改只在 RAM，掉电不保存
 *   - P19：寄存器 0x15/0x16/0x17 = PMAX/VMAX/TMAX，反馈解码量程必须与驱动器一致
 *   - P22：额定 380 rpm、空载最大 560 rpm；额定扭矩 1.35 N·m，峰值 5 N·m；减速比 25
 *
 * 注意：使能/失能/清错的 8 字节特殊帧（FF..FC/FD/FB）与源工程那份已能跑通的
 *       代码保持一致；手册正文没有展开这几帧，上板验证时第一步就是确认状态位。
 * ========================================================================== */

/* ---- 协议 / 时序常量 ------------------------------------------------------ */
#define DM_S2325_CAN_ID_MIN               1u
#define DM_S2325_CAN_ID_MAX               15u
#define DM_S2325_MASTER_ID_MAX            0x7FFu
#define DM_S2325_SPECIAL_ID               0x7FFu  /* 寄存器读写帧 ID */
#define DM_S2325_MODE_SPEED               3u      /* CTRL_MODE 值：速度模式 */
#define DM_S2325_REG_CTRL_MODE            0x0Au   /* 控制模式寄存器 RID */
#define DM_S2325_REG_WRITE_CMD            0x55u
#define DM_S2325_REG_ACK_CMD              0x33u

#define DM_S2325_TASK_PERIOD_MS           1u      /* DM_S2325_Task 调用周期 */
#define DM_S2325_FEEDBACK_TIMEOUT_MS      100u    /* 无反馈 -> FAULT */
#define DM_S2325_MODE_RETRY_MS            200u    /* 空闲时重写 CTRL_MODE 的间隔 */
#define DM_S2325_ENABLE_RETRY_MS          50u     /* 等使能时补发使能帧的间隔 */
#define DM_S2325_ENABLE_TIMEOUT_MS        1000u   /* 发使能后等 status=1 的上限 */
#define DM_S2325_MODE_TIMEOUT_MS          1000u   /* 写模式后等 0x33 应答的上限 */
#define DM_S2325_MAX_RAMP_DT_MS           20u     /* 任务被饿死后单拍最大积分时间 */

/* 软件限幅/斜率默认值：调试从 20 rpm 开始；额定 380 rpm = 39.79 rad/s */
#define DM_S2325_SOFT_SPEED_LIMIT_RAD_S   20.0f   /* ≈191 rpm，输出轴 */
#define DM_S2325_ACCEL_LIMIT_RAD_S2       10.0f   /* 0 = 关闭斜率限制（直接阶跃） */

/* ---- 反馈解码量程（必须与驱动器 PMAX/VMAX/TMAX 寄存器一致） ---------------- */
#define DM_S2325_P_MIN_RAD              (-12.5f)
#define DM_S2325_P_MAX_RAD              ( 12.5f)
#define DM_S2325_V_MIN_RAD_S            (-200.0f)
#define DM_S2325_V_MAX_RAD_S            ( 200.0f)
#define DM_S2325_T_MIN_NM               (-10.0f)
#define DM_S2325_T_MAX_NM               ( 10.0f)

/* ---- 反馈状态位 D[0] 高 4 位（手册 P9） ---------------------------------- */
#define DM_S2325_ERR_DISABLED           0x0U
#define DM_S2325_ERR_ENABLED            0x1U
#define DM_S2325_ERR_SENSOR             0x5U
#define DM_S2325_ERR_PARAMETER          0x6U
#define DM_S2325_ERR_OVERVOLTAGE        0x8U
#define DM_S2325_ERR_UNDERVOLTAGE       0x9U
#define DM_S2325_ERR_OVERCURRENT        0xAU
#define DM_S2325_ERR_MOS_OVERTEMP       0xBU
#define DM_S2325_ERR_MOTOR_OVERTEMP     0xCU
#define DM_S2325_ERR_COMM_LOST          0xDU
#define DM_S2325_ERR_OVERLOAD           0xEU

/* ---- DM_S2325_RxCallback 返回值 ------------------------------------------ */
#define DM_S2325_RX_NONE                0u
#define DM_S2325_RX_FEEDBACK            1u
#define DM_S2325_RX_MODE_ACK            2u

/** @brief 状态机状态（数值会出现在遥测 st= 中）。 */
typedef enum
{
    DM_S2325_STATE_IDLE = 0,        /* 未使能：1kHz 零速查询 + 周期写 CTRL_MODE */
    DM_S2325_STATE_MODE_WAIT = 1,   /* 已发写模式，等 0x33/0x0A 应答 */
    DM_S2325_STATE_ENABLE_WAIT = 2, /* 已发使能，等反馈 status=ENABLED */
    DM_S2325_STATE_RUN = 3,         /* 已使能：每拍按斜率逼近目标并下发速度 */
    DM_S2325_STATE_STOPPING = 4,    /* 指令降到 0 后发失能帧回 IDLE */
    DM_S2325_STATE_FAULT = 5        /* 故障锁存：只发零速，必须重新 Start */
} DM_S2325_State_e;

/** @brief 故障码（数值会出现在遥测 fault= 中）。 */
typedef enum
{
    DM_S2325_FAULT_NONE = 0,
    DM_S2325_FAULT_FEEDBACK_TIMEOUT = 1, /* RUN/STOPPING 中超过 timeout 没反馈 */
    DM_S2325_FAULT_DRIVER_ERROR = 2,     /* RUN 中反馈状态不是 ENABLED（掉使能/过流等） */
    DM_S2325_FAULT_ENABLE_TIMEOUT = 3,   /* 使能后 1s 内没等到 status=1 */
    DM_S2325_FAULT_MODE_TIMEOUT = 4      /* 写 CTRL_MODE 后 1s 内没等到寄存器应答 */
} DM_S2325_Fault_e;

/** @brief 驱动器反馈快照（D[0..7] 解析后的原始值 + 物理量，均为输出轴单位）。 */
typedef struct
{
    uint16_t position_raw;      /* POS[15:0]：0..65535，零点在中间 */
    uint16_t velocity_raw;      /* VEL[11:0]：0..4095，零点在中间 */
    uint16_t torque_raw;        /* T[11:0]  ：0..4095，零点在中间 */
    uint8_t  status;            /* D[0]>>4：0 失能 1 使能 其它=故障码 */
    uint8_t  motor_id;          /* D[0]&0x0F */
    uint8_t  temperature_mos_c; /* D[6] 驱动 MOS 平均温度 ℃ */
    uint8_t  temperature_rotor_c; /* D[7] 电机线圈平均温度 ℃ */
    uint8_t  valid;             /* 1 = 至少收到过一帧合法反馈 */
    float    position_rad;      /* 输出轴位置，rad */
    float    velocity_rad_s;    /* 输出轴速度，rad/s（反馈，不是指令） */
    float    torque_nm;         /* 输出轴扭矩，N·m */
    uint32_t rx_count;          /* 收到的合法反馈帧总数（不含寄存器应答） */
    uint32_t last_rx_tick;      /* 最近一帧合法反馈的 HAL 毫秒时间戳 */
} DM_S2325_Feedback_t;

/** @brief 单个 S2325 的句柄。应用侧可改字段：velocity_limit_rad_s、
 *         accel_limit_rad_s2、feedback_timeout_ms 等配置；state/fault/command 只读。 */
typedef struct
{
    FDCAN_HandleTypeDef *hfdcan;        /* 已由总线模块启动的 FDCAN（经典 CAN 1Mbps） */
    uint8_t  id;                         /* CAN_ID / ESC_ID：1..15 */
    uint16_t master_id;                  /* MST_ID：0..0x7FF，反馈帧和寄存器应答都用它 */

    /* ---- 应用可配置项（DM_S2325_Init 填默认值） ---- */
    float    target_velocity_rad_s;      /* 目标速度，输出轴 rad/s，有符号 */
    float    velocity_limit_rad_s;       /* 软件对称限幅，rad/s（>0，最大 200） */
    float    accel_limit_rad_s2;         /* 斜率限制，rad/s²；0=不限斜率 */
    uint16_t feedback_timeout_ms;
    uint16_t mode_retry_ms;
    uint16_t enable_retry_ms;
    uint16_t enable_timeout_ms;
    uint16_t mode_timeout_ms;

    /* ---- 运行状态（DM_S2325_Task 写；其他上下文只读） ---- */
    float             command_velocity_rad_s; /* 当前实际下发（经斜率限制）的速度 */
    DM_S2325_State_e  state;
    DM_S2325_Fault_e  fault;                  /* 当前锁存故障；NONE=无 */
    DM_S2325_Fault_e  last_fault;             /* 最近一次故障（重试后仍保留，供诊断） */
    uint8_t           run_requested;          /* Start 置 1 / Stop 清 0 */
    uint8_t           mode_confirmed;         /* 最近一次 CTRL_MODE 应答读回 3 */
    uint8_t           enable_sent;            /* 本次使能流程至少发过一帧使能 */
    uint32_t          state_tick;             /* 进入当前状态的时刻 */
    uint32_t          last_task_tick;         /* 上一拍 RUN/STOPPING 积分时刻 */
    uint32_t          next_mode_tick;         /* IDLE 下次重写 CTRL_MODE 时刻 */
    uint32_t          next_mode_write_tick;   /* MODE_WAIT 下次重发写模式时刻 */
    uint32_t          next_enable_tick;       /* ENABLE_WAIT 下次重发使能帧时刻 */
    uint32_t          mode_ack_mark;          /* 进入 MODE_WAIT 时的 mode_ack_count */
    uint32_t          fault_tick;             /* 最近一次进入 FAULT 的时刻 */
    uint32_t          fault_count;            /* 进入 FAULT 的累计次数 */

    /* ---- ISR 写、任务读（volatile） ---- */
    volatile DM_S2325_Feedback_t feedback;
    volatile uint32_t last_feedback_tick;
    volatile uint32_t mode_ack_count;   /* 合法 0x33/0x0A 应答总数 */
    volatile uint32_t mode_ack_value;   /* 最近一次应答读回的值（应为 3） */
    volatile uint32_t last_ack_tick;
    volatile uint8_t  ever_seen;        /* 1 = 收到过合法反馈 */

    /* ---- 诊断计数（TX 入口由任务上下文修改） ---- */
    uint32_t tx_ok;                     /* 已成功放入 Tx FIFO 的帧数（不代表已被 ACK） */
    uint32_t tx_fail;                   /* HAL_FDCAN_AddMessageToTxFifoQ 返回非 HAL_OK */
    uint32_t tx_busy;                   /* Tx FIFO 满，未提交，下一拍重试 */
    uint16_t last_tx_id;                /* 最近一次尝试发送的帧 ID */
    uint8_t  last_tx_length;            /* 最近一次尝试发送的字节数（4/8） */
    uint8_t  last_tx_data[8];           /* 最近一次尝试发送的数据 */
} DM_S2325_t;

/** @brief 初始化句柄（只清状态，不发帧、不使能）。默认目标速度 0。
 * @param motor 非空句柄。@param hfdcan 已启动的 FDCAN（经典 CAN、1 Mbps）。
 * @param can_id 电机 ESC_ID，1..15。@param master_id 电机 MST_ID，0..0x7FF。
 * @note 参数非法时清空句柄并保持 hfdcan=NULL，后续调用均安全返回错误。 */
void DM_S2325_Init(DM_S2325_t *motor, FDCAN_HandleTypeDef *hfdcan,
                   uint8_t can_id, uint16_t master_id);

/** @brief 设置目标速度（输出轴 rad/s，有符号），按 velocity_limit_rad_s 限幅。
 * @return HAL_OK；句柄/数值非法（NaN/Inf）返回 HAL_ERROR 并保持原目标。 */
HAL_StatusTypeDef DM_S2325_SetSpeedRadS(DM_S2325_t *motor, float velocity_rad_s);

/** @brief 请求启动：IDLE/FAULT -> 写 CTRL_MODE=3 -> 等应答 -> 使能 -> RUN。
 * @note 只置请求标志，真正的状态转换和发帧在下一个 DM_S2325_Task 节拍完成。
 *       FAULT 下不会自动重启，必须显式调用本函数。 */
void DM_S2325_Start(DM_S2325_t *motor);

/** @brief 请求停止：目标清零，按斜率降到 0 后发失能帧回 IDLE（FAULT 下保持锁存）。
 * @note 调用后不会立刻发帧；DM_S2325_Task 继续运行即可。 */
void DM_S2325_Stop(DM_S2325_t *motor);

/** @brief 1ms 状态机节拍（必须由单一任务按约 1ms 调用，不可在 ISR 里调用）。
 * @param motor 句柄。@param now_ms HAL_GetTick() 毫秒时间戳。
 * @note 非阻塞；Tx FIFO 满时只计数并在下一拍重试。每拍最多提交 2 帧
 *       （空闲时：零速帧 + 到点的模式写帧）。 */
void DM_S2325_Task(DM_S2325_t *motor, uint32_t now_ms);

/** @brief FDCAN RxFifo0 回调中调用（中断上下文）。只处理本总线 MST_ID 的 8 字节经典标准帧。
 * @param motor 句柄。@param hfdcan 收到帧的总线（必须等于 motor->hfdcan）。
 * @param header HAL 给出的 Rx 头。@param data HAL 给出的 8 字节接收缓冲。
 * @param now_ms HAL_GetTick() 时间戳。
 * @return DM_S2325_RX_NONE / DM_S2325_RX_FEEDBACK / DM_S2325_RX_MODE_ACK。 */
uint8_t DM_S2325_RxCallback(DM_S2325_t *motor, FDCAN_HandleTypeDef *hfdcan,
                            const FDCAN_RxHeaderTypeDef *header,
                            const uint8_t data[8], uint32_t now_ms);

/** @brief 取一致的反馈快照（短临界区拷贝，任务上下文调用）。
 * @param motor 句柄。@param out 输出，不能为空。 */
void DM_S2325_GetFeedback(const DM_S2325_t *motor, DM_S2325_Feedback_t *out);

/** @brief 反馈是否在线：收到过反馈且距上次合法反馈不超过 feedback_timeout_ms。
 * @param motor 句柄。@param now_ms HAL 毫秒。@return 1=在线。 */
uint8_t DM_S2325_IsOnline(const DM_S2325_t *motor, uint32_t now_ms);

/** @brief 低层：立即发一帧速度指令（0x200+ID，DLC=4，float 小端），按协议量程 ±200 限幅。
 * @note 不改变句柄的 target/command，也不做斜率/状态检查；正常使用请走 SetSpeedRadS+Task。 */
HAL_StatusTypeDef DM_S2325_SendSpeedFrame(DM_S2325_t *motor, float velocity_rad_s);

/** @brief 低层：发使能特殊帧（0x200+ID，DLC=8，FF..FF FC）。 */
HAL_StatusTypeDef DM_S2325_SendEnableFrame(DM_S2325_t *motor);

/** @brief 低层：发失能特殊帧（0x200+ID，DLC=8，FF..FF FD）。 */
HAL_StatusTypeDef DM_S2325_SendDisableFrame(DM_S2325_t *motor);

/** @brief 低层：写驱动器寄存器（0x7FF，DLC=8，D[2]=0x55，D[3]=RID，数据 uint32 小端）。
 * @param mode 写入 CTRL_MODE 的值（3=速度模式）；当前只封装了 CTRL_MODE 这个 RID。 */
HAL_StatusTypeDef DM_S2325_SendModeWrite(DM_S2325_t *motor, uint32_t mode);

/** @brief 生成一行调试遥测（不依赖 UART/printf，写入调用者缓冲区）。
 * 格式：S2325 t=<ms>,st=<状态号>,fault=<故障号>,on=<0/1>,en=<0/1>,rx=<反馈数>,
 *       ma=<模式应答数>,mv=<应答读回值>,err=<状态半字节>,V=<目标 mrad/s>,cmd=<指令 mrad/s>,
 *       fbV=<反馈 mrad/s>,pos=<mrad>,trq=<mNm>,tm=<MOS℃>,tr=<线圈℃>,txo=<>,txf=<>,txb=<>,
 *       age=<距上次反馈 ms，未收到过为 -1>\r\n
 * @param motor 句柄。@param now_ms HAL 毫秒。@param buf 输出缓冲。@param size 缓冲字节数。
 * @return 写入的字符数（不含结尾 '\0'）；缓冲不够或参数非法返回 0 且 buf[0]='\0'。
 * @note 建议缓冲 >= 256 字节。 */
uint32_t DM_S2325_FormatTelemetry(const DM_S2325_t *motor, uint32_t now_ms,
                                  char *buf, uint32_t size);

/** @brief 状态名（调试打印用，不参与控制）。 */
const char *DM_S2325_StateString(DM_S2325_State_e state);

/** @brief 故障码名（调试打印用，不参与控制）。 */
const char *DM_S2325_FaultString(DM_S2325_Fault_e fault);

/** @brief 驱动器 ERR 状态名（手册 P9，调试打印用）。 */
const char *DM_S2325_ErrorString(uint8_t error_code);

#ifdef __cplusplus
}
#endif

#endif /* DM_S2325_H */
