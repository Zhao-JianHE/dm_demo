#include "pose_servo_app.h"

#include "usart_it.h"

#include <math.h>
#include <string.h>

/*
 * 执行器换算（标定来源：上位机仓库 Docs/calibration.md，2026-12-05 实测）
 *
 *   线速度：stick = 95.48 * |v| + 10.9，150 stick ≈ 1.57 m/s，死区 10.9 stick
 *   角速度：|z| = 88.1 * |omega| + 16.6，150 stick ≈ 1.51 rad/s，死区 16.6 stick
 *
 * 协议/固件的符号：+Vx 车头前，+Vy 车头左；但 +z 实测是“顺时针”（ROS yaw 的负方向）。
 * 状态机统一用逆时针为正，所以 omega>0 时下发的 z 必须取负。
 * 线速度按“矢量模长”加一次死区再按方向分解，避免斜向时逐轴加死区把方向带偏。
 */
#define POSE_LINEAR_STICK_PER_MPS    (150.0f / 1.571f)
#define POSE_LINEAR_STICK_DEADZONE   10.9f
#define POSE_ANGULAR_STICK_PER_RADPS 88.1f
#define POSE_ANGULAR_STICK_DEADZONE  16.6f
#define POSE_STICK_FULL_SCALE        150.0f
#define POSE_CCW_STICK_SIGN          (-1.0f)

/* 位置帧超过 200 ms 没有新的合法帧 → 定位丢失 → ABORT。 */
#define POSE_LINK_TIMEOUT_MS         200u
/* ENABLE 清 0（释放请求）后先强制 ABORT 并保持零输出这么久，再交回旧手动通道。 */
#define POSE_RELEASE_HOLD_MS         300u

static PoseServo s_servo;
static uint8_t s_initialized = 0u;
static uint8_t s_session = 0u;

/* 最近一次从 ISR 邮箱取到的帧（只在新的 rx_count 到来时覆盖）。 */
static PoseLink_Frame s_frame;
static uint32_t s_frame_rx_count = 0u;
static uint32_t s_frame_stamp_ms = 0u;
static uint32_t s_processed_rx_count = 0u;
static uint8_t s_seen_any_frame = 0u;

/* 标志位边沿检测：START/REARM 都是上升沿触发，主机保持高电平不会重复触发。 */
static uint8_t s_prev_flags = 0u;

/* ENABLE=0 释放保持计时。 */
static uint8_t s_release_active = 0u;
static uint32_t s_release_since_ms = 0u;

/* 故障计数：只有“非 ABORT -> ABORT”才 +1，方便现场看是否反复触发。 */
static PoseServoState s_prev_state = POSE_SERVO_LOCK;

volatile PoseServoTelemetry pose_servo_tel;

void PoseServo_AppInit(uint32_t now_ms)
{
    PoseServo_Init(&s_servo, NULL, now_ms);
    s_initialized = 1u;
    s_session = 0u;
    s_seen_any_frame = 0u;
    s_frame_rx_count = 0u;
    s_processed_rx_count = 0u;
    s_frame_stamp_ms = 0u;
    s_prev_flags = 0u;
    s_release_active = 0u;
    s_release_since_ms = 0u;
    s_prev_state = POSE_SERVO_LOCK;
    memset(&s_frame, 0, sizeof(s_frame));
    memset((void *)&pose_servo_tel, 0, sizeof(pose_servo_tel));
}

float PoseServo_AppWheelScale(void)
{
    /* 与 fdcan_it.c 的 GEAR_FAST_SCALE 同源：原标定倍率 12 × 全局速度比例。 */
    return 12.0f * CHASSIS_DRIVE_SPEED_TRIM;
}

/* 物理量 → 旧执行器链路的摇杆量。状态机输出的是车体系：vx 前，vy 左，omega 逆时针正。 */
static void PoseServo_WriteActuator(const PoseServoOutput *out, Chassis_Data *chassis)
{
    float x_stick = 0.0f;
    float y_stick = 0.0f;
    float wz_stick = 0.0f;
    float mag = hypotf(out->vx, out->vy);

    if (out->state != POSE_SERVO_ABORT && mag > 1.0e-6f)
    {
        float s = mag * POSE_LINEAR_STICK_PER_MPS + POSE_LINEAR_STICK_DEADZONE;
        if (s > POSE_STICK_FULL_SCALE)
        {
            s = POSE_STICK_FULL_SCALE;
        }
        x_stick = out->vx / mag * s;
        y_stick = out->vy / mag * s;
    }

    if (out->state != POSE_SERVO_ABORT && fabsf(out->omega) > 1.0e-6f)
    {
        float w = fabsf(out->omega) * POSE_ANGULAR_STICK_PER_RADPS + POSE_ANGULAR_STICK_DEADZONE;
        if (w > POSE_STICK_FULL_SCALE)
        {
            w = POSE_STICK_FULL_SCALE;
        }
        wz_stick = POSE_CCW_STICK_SIGN * ((out->omega > 0.0f) ? w : -w);
    }

    /*
     * 车体系指令走 current_yaw=0 的旧链路（不要再被 current_yaw 旋转一次）。
     *
     * 注意：旧版 legacy 执行器链路已按“车头零位/场地固定方向”改动回退，它的
     * Chassis_Contrary_Calculte 逆解相对状态机车体系逆时针转了 90°：
     *   旧逆解 O(vx,vy) 驱动出来的实际车体运动 == 新版已验证逆解 N(-vy, vx)。
     * 状态机的 vx/vy 定义为车体系 (+x 前、+y 左)，这里只对“位置伺服分支”做
     * 入参旋转补偿，让旧逆解最终输出与 N(vx, vy) 相同：
     *   输入旧链路 (Vx,Vy) = (vy, -vx)  =>  O(vy,-vx) = N(vx,vy)。
     * 这只改状态机这一条路的指令映射；遥控器/旧 30B 速度帧的 legacy 行为
     * 保持回退后的原样，没有被这里“修回去”。
     */
    chassis->current_yaw = 0.0f;
    chassis->target_yaw = 0.0f;
    chassis->input_world_velocity.Vx = y_stick;
    chassis->input_world_velocity.Vy = -x_stick;
    chassis->input_world_velocity.Vw = wz_stick;

    if (out->state == POSE_SERVO_RUN)
    {
        /* 平移起步/换向沿用旧链路的加减速规划；SETTLE/LOCK 要求平移立即为零。 */
        Velocity_Planning(chassis);
    }
    else
    {
        chassis->planning_velocity.Vx = 0.0f;
        chassis->planning_velocity.Vy = 0.0f;
    }

    /* ABORT：旧逆解里 stop_flag 会把四轮清零（急停，不等规划减速）。 */
    chassis->stop_flag = (out->state == POSE_SERVO_ABORT) ? 1u : 0u;
    chassis->ladar_err_flag = 0u;
}

static void PoseServo_PublishTelemetry(const PoseServoOutput *out, uint32_t rx_count,
                                       uint32_t stamp, uint8_t fresh)
{
    pose_servo_tel.session_active = s_session;
    pose_servo_tel.frame_fresh = fresh;
    pose_servo_tel.fault = (uint8_t)out->fault;
    pose_servo_tel.state = (uint8_t)out->state;
    pose_servo_tel.rx_count = rx_count;
    pose_servo_tel.last_rx_ms = stamp;
    pose_servo_tel.x = s_frame.x;
    pose_servo_tel.y = s_frame.y;
    pose_servo_tel.theta = s_frame.theta;
    pose_servo_tel.target_x = s_frame.xg;
    pose_servo_tel.target_y = s_frame.yg;
    pose_servo_tel.target_theta = s_frame.theta_g;
    pose_servo_tel.d = out->d;
    pose_servo_tel.alpha = out->alpha;
    pose_servo_tel.e_theta = out->e_theta;
    pose_servo_tel.vx = out->vx;
    pose_servo_tel.vy = out->vy;
    pose_servo_tel.omega = out->omega;
}

uint8_t PoseServo_AppStep(uint32_t now_ms, Chassis_Data *chassis)
{
    PoseLink_Frame incoming;
    uint32_t incoming_stamp = 0u;
    uint32_t incoming_count = 0u;
    uint8_t got_snapshot;
    uint8_t new_frame = 0u;
    uint8_t enabled;
    uint8_t fresh;
    PoseServoObservation obs;
    PoseServoOutput out;

    if (chassis == NULL)
    {
        return 0u;
    }
    if (s_initialized == 0u)
    {
        PoseServo_AppInit(now_ms);
    }

    got_snapshot = PoseLink_TakeSnapshot(&incoming, &incoming_stamp, &incoming_count);
    if (got_snapshot != 0u)
    {
        s_seen_any_frame = 1u;
        if (incoming_count != s_processed_rx_count)
        {
            /* 新的一帧：更新最近样本。帧可能比 2 ms 任务快，只保留最新一份，不影响超时判据。 */
            s_processed_rx_count = incoming_count;
            s_frame = incoming;
            s_frame_rx_count = incoming_count;
            s_frame_stamp_ms = incoming_stamp;
            new_frame = 1u;
        }
    }

    if (new_frame != 0u)
    {
        if (s_session == 0u)
        {
            if ((s_frame.flags & POSE_LINK_FLAG_ENABLE) != 0u)
            {
                /* 新会话：状态机回 LOCK，边沿历史清零，让首帧的 START/REARM 也能被识别。 */
                PoseServo_Init(&s_servo, NULL, now_ms);
                s_session = 1u;
                s_prev_flags = 0u;
                s_release_active = 0u;
                s_prev_state = POSE_SERVO_LOCK;
            }
        }

        if (s_session != 0u)
        {
            enabled = (s_frame.flags & POSE_LINK_FLAG_ENABLE) != 0u ? 1u : 0u;
            if (enabled != 0u)
            {
                uint8_t rearm_edge = ((s_frame.flags & POSE_LINK_FLAG_REARM) != 0u &&
                                      (s_prev_flags & POSE_LINK_FLAG_REARM) == 0u)
                                         ? 1u
                                         : 0u;
                uint8_t start_edge = ((s_frame.flags & POSE_LINK_FLAG_START) != 0u &&
                                      (s_prev_flags & POSE_LINK_FLAG_START) == 0u)
                                         ? 1u
                                         : 0u;
                if (rearm_edge != 0u)
                {
                    (void)PoseServo_Rearm(&s_servo, now_ms);
                }
                if (start_edge != 0u)
                {
                    /* 只允许 LOCK 收目标；RUN/SETTLE 中忽略，避免运行中改目标导致误差突跳。 */
                    (void)PoseServo_SetTarget(&s_servo, s_frame.xg, s_frame.yg,
                                              s_frame.theta_g, now_ms);
                }
            }
            s_prev_flags = s_frame.flags;
        }
    }

    if (s_session == 0u)
    {
        return 0u;
    }

    enabled = (s_frame.flags & POSE_LINK_FLAG_ENABLE) != 0u ? 1u : 0u;
    fresh = ((uint32_t)(now_ms - s_frame_stamp_ms) <= POSE_LINK_TIMEOUT_MS) ? 1u : 0u;

    memset(&obs, 0, sizeof(obs));
    obs.sample_id = s_frame_rx_count;

    if (enabled == 0u)
    {
        /* 释放请求：无论此前是 LOCK 还是 RUN/SETTLE，先走急停锁存；保持零输出
         * POSE_RELEASE_HOLD_MS 后再把控制权交回旧手动通道。 */
        if (s_release_active == 0u)
        {
            s_release_active = 1u;
            s_release_since_ms = now_ms;
        }
        obs.emergency_stop = 1u;
        obs.valid = 0u;
    }
    else
    {
        s_release_active = 0u;
        obs.valid = fresh;
        obs.x = s_frame.x;
        obs.y = s_frame.y;
        obs.theta = s_frame.theta;
        obs.linear_speed = s_frame.linear_speed;
        obs.angular_speed = s_frame.omega;
        obs.obstacle = ((s_frame.flags & POSE_LINK_FLAG_OBSTACLE) != 0u) ? 1u : 0u;
        obs.emergency_stop = ((s_frame.flags & POSE_LINK_FLAG_ESTOP) != 0u) ? 1u : 0u;
    }

    PoseServo_Step(&s_servo, &obs, now_ms, &out);

    if (out.completed != 0u)
    {
        pose_servo_tel.completed_count++;
    }
    if (out.state == POSE_SERVO_ABORT && s_prev_state != POSE_SERVO_ABORT)
    {
        pose_servo_tel.abort_count++;
    }
    s_prev_state = out.state;
    PoseServo_PublishTelemetry(&out, s_frame_rx_count, s_frame_stamp_ms, fresh);

    /* 释放请求保持够久：本拍仍输出 ABORT 的零速度，下一拍交回旧通道。 */
    if (s_release_active != 0u &&
        (uint32_t)(now_ms - s_release_since_ms) >= POSE_RELEASE_HOLD_MS)
    {
        s_session = 0u;
        s_release_active = 0u;
        radar_stamp_ms = 0u;
        pose_servo_tel.session_active = 0u;
        return 0u;
    }

    PoseServo_WriteActuator(&out, chassis);
    return 1u;
}
