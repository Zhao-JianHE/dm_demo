#ifndef POSE_SERVO_H
#define POSE_SERVO_H

/**
 * @file pose_servo.h
 * @brief 底盘位置伺服状态机（纯 C，不依赖 HAL / FreeRTOS / 串口，可在主机上单测）
 *
 * 状态机（与 2026-12-27 的“状态机建议”一致）：
 *
 *   LOCK   保持锁定航向，平移输出为 0，等待目标点
 *   RUN    接收目标 (xg, yg, theta_g)，同时做位置环 + 航向环：
 *            d      = hypot(xg - x, yg - y)
 *            alpha  = wrap(atan2(yg - y, xg - x) - theta)   （目标在车体坐标系的方向）
 *            e_theta= wrap(theta_g - theta)
 *            v      = clamp(k_position * d, 0, max_linear_speed)
 *            vx     = v * cos(alpha),  vy = v * sin(alpha)  （车体系，+x 前 +y 左）
 *            omega  = clamp(k_heading * e_theta, +-max_angular_speed) （逆时针为正）
 *          平移和旋转同时输出（全向底盘边平移边旋转）。
 *   SETTLE d <= 2cm 且 |e_theta| <= 1~2deg 且实测线速度/角速度接近 0 时进入；
 *          平移指令固定 0，航向环继续把航向保持在 theta_g；
 *          连续稳定 settle_hold_ms 后“完成”，进入 LOCK 并继续锁定 theta_g。
 *          若在 SETTLE 中位置/航向误差回涨超过退出阈值，退回 RUN 重新收敛。
 *   ABORT  超时、定位丢失（valid=0 / 非有限数）、障碍、急停、误差突然变大：
 *          输出固定为 0 并锁存，必须由上层显式 Rearm 才回到 LOCK。
 *
 * 约定：
 *   - 位置单位 m，角度单位 rad；theta 从 +x 轴向 +y 轴（逆时针）为正。
 *   - 输出是“车体系期望速度”，不是摇杆量；遥测/执行器换算（死区补偿、正负号）
 *     在 app/pose_servo_app.c 里完成。
 *   - 本模块不直接操作电机。上层每拍调用 PoseServo_Step()，ABORT 时由执行层把
 *     所有轮速命令清零。
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    POSE_SERVO_LOCK = 0,   /* 保持航向，等待目标 */
    POSE_SERVO_RUN,        /* 位置 + 航向同时闭环 */
    POSE_SERVO_SETTLE,     /* 到位后消余速、保持航向、等稳定 */
    POSE_SERVO_ABORT       /* 故障锁存，输出 0 */
} PoseServoState;

typedef enum
{
    POSE_SERVO_FAULT_NONE = 0,
    POSE_SERVO_FAULT_TIMEOUT,        /* RUN / SETTLE 超时 */
    POSE_SERVO_FAULT_LOCALIZATION,   /* 定位无效、非有限数或串口丢失（上层传 valid=0） */
    POSE_SERVO_FAULT_OBSTACLE,       /* 障碍输入 */
    POSE_SERVO_FAULT_EMERGENCY_STOP, /* 急停输入 */
    POSE_SERVO_FAULT_ERROR_JUMP      /* 新一帧定位误差突然变大 */
} PoseServoFault;

/**
 * 可调参数。默认值见 PoseServo_DefaultConfig()。
 * 增益只是保守起点：实车需按重量/轮子摩擦标定；阈值可在调用 Init 前改。
 */
typedef struct
{
    float k_position;             /* 位置环 P，1/s */
    float max_linear_speed;       /* m/s */
    float k_heading;              /* 航向环 P，1/s */
    float max_angular_speed;      /* rad/s（逆时针为正） */

    float settle_distance;        /* 进入 SETTLE：d <= 该值，m（2 cm） */
    float settle_heading;         /* 进入 SETTLE：|e_theta| <= 该值，rad（1.5 deg） */
    float settle_exit_distance;   /* SETTLE 中 d > 该值退回 RUN，m（3.5 cm） */
    float settle_exit_heading;    /* SETTLE 中 |e_theta| > 该值退回 RUN，rad（3 deg） */
    float settle_linear_speed;    /* “速度接近 0”：|v| <= 该值，m/s */
    float settle_angular_speed;   /* “速度接近 0”：|omega| <= 该值，rad/s */
    uint32_t settle_hold_ms;      /* 条件连续满足多久算稳定完成，ms */

    uint32_t run_timeout_ms;      /* 从首次 SetTarget 起的总时间上限 */
    uint32_t settle_timeout_ms;   /* 每次进入 SETTLE 后的上限（未稳定完成即超时） */

    /* “误差突然变大”判据：相邻两个新定位样本，误差增量超过
     *   margin + max_speed * dt
     * 即判定位跳变/被外力推走。dt 单位 s。样本间隔 > 0.5 s 时不判（超时另行处理）。 */
    float error_jump_distance;    /* m */
    float error_jump_heading;     /* rad */
} PoseServoConfig;

typedef struct
{
    uint8_t valid;                /* 定位可用（1）/ 丢失（0） */
    float x;                      /* 当前位置，m */
    float y;
    float theta;                  /* 当前航向，rad，逆时针为正 */
    float linear_speed;           /* 实测线速度模长，m/s（符号不参与判据，取绝对值） */
    float angular_speed;          /* 实测角速度，rad/s，逆时针为正 */
    uint8_t obstacle;             /* 1 = 有障碍 / 外部安全请求 */
    uint8_t emergency_stop;       /* 1 = 外部急停（最高优先级） */
    uint32_t sample_id;           /* 新定位样本的序号（每次新样本递增；相同值=同一旧样本） */
} PoseServoObservation;

typedef struct
{
    PoseServoState state;
    PoseServoFault fault;
    float d;                      /* 到目标距离，m（仅 RUN/SETTLE 有意义） */
    float alpha;                  /* 目标方向在车体系中的角度，rad */
    float e_theta;                /* 航向误差 wrap(theta_g - theta)，rad */
    float vx;                     /* 车体系期望速度：+x 向前，m/s */
    float vy;                     /* 车体系期望速度：+y 向左，m/s */
    float omega;                  /* 期望角速度，rad/s，逆时针为正 */
    uint8_t completed;            /* 本拍刚由 SETTLE 稳定完成，1 拍脉冲 */
} PoseServoOutput;

typedef struct
{
    PoseServoConfig cfg;
    PoseServoState state;
    PoseServoFault fault;

    float target_x;
    float target_y;
    float target_theta;

    float locked_heading;         /* LOCK 期间要保持的航向 */
    uint8_t heading_locked;

    uint32_t run_start_ms;
    uint32_t settle_start_ms;
    uint32_t stable_since_ms;
    uint8_t stable_timer_active;

    /* “误差突然变大”判据用的上一新样本 */
    uint32_t last_sample_id;
    uint32_t last_sample_ms;
    float prev_d;
    float prev_abs_e_theta;
    uint8_t prev_valid;
} PoseServo;

PoseServoConfig PoseServo_DefaultConfig(void);

/** @brief 初始化为 LOCK；cfg 传 NULL 用默认值。 */
void PoseServo_Init(PoseServo *self, const PoseServoConfig *cfg, uint32_t now_ms);

/**
 * @brief 提交目标 (xg, yg, theta_g)。
 * @return 1 = 已在 LOCK 接收并进入 RUN；0 = 非法参数或当前不在 LOCK（RUN/SETTLE/ABORT 拒绝改目标）。
 */
uint8_t PoseServo_SetTarget(PoseServo *self, float xg, float yg, float theta_g, uint32_t now_ms);

/**
 * @brief 清故障锁存：仅 ABORT 可调用，成功后回到 LOCK，下一拍以当时实测航向重新锁定。
 * @return 1 = 已清除并回到 LOCK。
 */
uint8_t PoseServo_Rearm(PoseServo *self, uint32_t now_ms);

/**
 * @brief 推进一拍（任务里周期调用；now_ms 用单调毫秒时钟）。
 * @note  同一份定位样本（sample_id 不变）可以每拍重复传入：输出会持续重算，
 *        “误差突然变大”只在 sample_id 变化时判定一次。ABORT 后输出始终为 0。
 */
void PoseServo_Step(PoseServo *self, const PoseServoObservation *obs,
                    uint32_t now_ms, PoseServoOutput *out);

const char *PoseServo_StateName(PoseServoState state);
const char *PoseServo_FaultName(PoseServoFault fault);

/** @brief 把角度折到 (-pi, pi]，供上层/测试核对。 */
float PoseServo_WrapAngle(float rad);

#ifdef __cplusplus
}
#endif

#endif /* POSE_SERVO_H */
