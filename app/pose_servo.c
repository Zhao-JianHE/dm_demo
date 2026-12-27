#include "pose_servo.h"

#include <float.h>
#include <math.h>
#include <string.h>

#define POSE_SERVO_PI 3.14159265358979323846f

static float PoseServo_Clamp(float v, float limit)
{
    if (v > limit)
    {
        return limit;
    }
    if (v < -limit)
    {
        return -limit;
    }
    return v;
}

static uint8_t PoseServo_Finite(float v)
{
    /* 不用 isfinite(): 兼容 Keil ARMCC5 的库，同时能拒 NaN/Inf。 */
    return ((v == v) && (v <= FLT_MAX) && (v >= -FLT_MAX)) ? 1u : 0u;
}

static uint8_t PoseServo_ObservationOk(const PoseServoObservation *obs)
{
    if (obs == NULL || obs->valid == 0u)
    {
        return 0u;
    }
    if (PoseServo_Finite(obs->x) == 0u || PoseServo_Finite(obs->y) == 0u ||
        PoseServo_Finite(obs->theta) == 0u ||
        PoseServo_Finite(obs->linear_speed) == 0u ||
        PoseServo_Finite(obs->angular_speed) == 0u)
    {
        return 0u;
    }
    return 1u;
}

float PoseServo_WrapAngle(float rad)
{
    if (PoseServo_Finite(rad) == 0u)
    {
        return 0.0f;
    }
    while (rad > POSE_SERVO_PI)
    {
        rad -= 2.0f * POSE_SERVO_PI;
    }
    while (rad <= -POSE_SERVO_PI)
    {
        rad += 2.0f * POSE_SERVO_PI;
    }
    return rad;
}

static void PoseServo_ZeroOutput(PoseServo *self, PoseServoOutput *out)
{
    memset(out, 0, sizeof(*out));
    out->state = self->state;
    out->fault = self->fault;
}

static void PoseServo_Abort(PoseServo *self, PoseServoOutput *out, PoseServoFault fault)
{
    self->state = POSE_SERVO_ABORT;
    self->fault = fault;
    self->stable_timer_active = 0u;
    self->prev_valid = 0u;
    PoseServo_ZeroOutput(self, out);
}

static void PoseServo_ResetMissionTracking(PoseServo *self)
{
    self->stable_timer_active = 0u;
    self->stable_since_ms = 0u;
    self->settle_start_ms = 0u;
    self->last_sample_id = 0u;
    self->last_sample_ms = 0u;
    self->prev_d = 0.0f;
    self->prev_abs_e_theta = 0.0f;
    self->prev_valid = 0u;
}

PoseServoConfig PoseServo_DefaultConfig(void)
{
    PoseServoConfig cfg;
    memset(&cfg, 0, sizeof(cfg));

    cfg.k_position = 2.0f;                 /* 2 cm 误差 -> 0.04 m/s 起纠 */
    cfg.max_linear_speed = 0.25f;          /* 保守起步，实车标定后可调 */
    cfg.k_heading = 1.5f;
    cfg.max_angular_speed = 1.0f;

    cfg.settle_distance = 0.02f;           /* 2 cm */
    cfg.settle_heading = 0.0261799388f;    /* 1.5 deg */
    cfg.settle_exit_distance = 0.035f;     /* 滞回：3.5 cm 才退回 RUN */
    cfg.settle_exit_heading = 0.0523598776f; /* 3 deg */
    cfg.settle_linear_speed = 0.02f;       /* m/s */
    cfg.settle_angular_speed = 0.05f;      /* rad/s */
    cfg.settle_hold_ms = 300u;

    cfg.run_timeout_ms = 10000u;
    cfg.settle_timeout_ms = 2000u;

    cfg.error_jump_distance = 0.05f;
    cfg.error_jump_heading = 0.12f;
    return cfg;
}

void PoseServo_Init(PoseServo *self, const PoseServoConfig *cfg, uint32_t now_ms)
{
    (void)now_ms;
    if (self == NULL)
    {
        return;
    }

    memset(self, 0, sizeof(*self));
    self->cfg = (cfg != NULL) ? *cfg : PoseServo_DefaultConfig();
    self->state = POSE_SERVO_LOCK;
    self->fault = POSE_SERVO_FAULT_NONE;
    self->heading_locked = 0u;
    PoseServo_ResetMissionTracking(self);
}

uint8_t PoseServo_SetTarget(PoseServo *self, float xg, float yg, float theta_g, uint32_t now_ms)
{
    if (self == NULL || self->state != POSE_SERVO_LOCK)
    {
        return 0u;
    }
    if (PoseServo_Finite(xg) == 0u || PoseServo_Finite(yg) == 0u ||
        PoseServo_Finite(theta_g) == 0u)
    {
        return 0u;
    }

    self->target_x = xg;
    self->target_y = yg;
    self->target_theta = PoseServo_WrapAngle(theta_g);
    self->fault = POSE_SERVO_FAULT_NONE;
    self->state = POSE_SERVO_RUN;
    self->run_start_ms = now_ms;
    self->settle_start_ms = 0u;
    self->stable_since_ms = 0u;
    self->stable_timer_active = 0u;
    self->last_sample_id = 0u;
    self->last_sample_ms = 0u;
    self->prev_d = 0.0f;
    self->prev_abs_e_theta = 0.0f;
    self->prev_valid = 0u;
    return 1u;
}

uint8_t PoseServo_Rearm(PoseServo *self, uint32_t now_ms)
{
    (void)now_ms;
    if (self == NULL || self->state != POSE_SERVO_ABORT)
    {
        return 0u;
    }

    self->state = POSE_SERVO_LOCK;
    self->fault = POSE_SERVO_FAULT_NONE;
    self->heading_locked = 0u;
    self->locked_heading = 0.0f;
    self->target_theta = 0.0f;
    PoseServo_ResetMissionTracking(self);
    return 1u;
}

static void PoseServo_ComputeDrive(const PoseServo *self,
                                   float d, float alpha, float e_theta,
                                   PoseServoOutput *out)
{
    float v = self->cfg.k_position * d;
    float omega;

    if (v > self->cfg.max_linear_speed)
    {
        v = self->cfg.max_linear_speed;
    }
    if (v < 0.0f)
    {
        v = 0.0f;
    }
    /* 极小指令不驱动（避免浮点残差变成最小脉冲）。 */
    if (v < 1.0e-5f)
    {
        v = 0.0f;
    }

    omega = PoseServo_Clamp(self->cfg.k_heading * e_theta, self->cfg.max_angular_speed);
    if (fabsf(omega) < 1.0e-5f)
    {
        omega = 0.0f;
    }

    out->d = d;
    out->alpha = alpha;
    out->e_theta = e_theta;
    out->vx = v * cosf(alpha);
    out->vy = v * sinf(alpha);
    out->omega = omega;
}

void PoseServo_Step(PoseServo *self, const PoseServoObservation *obs,
                    uint32_t now_ms, PoseServoOutput *out)
{
    float dx;
    float dy;
    float d;
    float alpha;
    float e_theta;
    float abs_e;
    float linear_speed;
    float angular_speed;
    uint8_t new_sample;

    if (self == NULL || out == NULL)
    {
        return;
    }

    PoseServo_ZeroOutput(self, out);

    if (self->state == POSE_SERVO_ABORT)
    {
        /* 锁存：不因输入恢复而自己动起来，必须 Rearm。 */
        return;
    }

    if (obs == NULL || obs->emergency_stop != 0u)
    {
        PoseServo_Abort(self, out, POSE_SERVO_FAULT_EMERGENCY_STOP);
        return;
    }
    if (obs->obstacle != 0u)
    {
        PoseServo_Abort(self, out, POSE_SERVO_FAULT_OBSTACLE);
        return;
    }
    if (PoseServo_ObservationOk(obs) == 0u)
    {
        PoseServo_Abort(self, out, POSE_SERVO_FAULT_LOCALIZATION);
        return;
    }

    linear_speed = fabsf(obs->linear_speed);
    angular_speed = fabsf(obs->angular_speed);

    /* ---------------- LOCK / IDLE：只保持航向，不动平移 ---------------- */
    if (self->state == POSE_SERVO_LOCK)
    {
        if (self->heading_locked == 0u)
        {
            /* “当前航向”= 进入 LOCK 后第一次有效定位的航向 */
            self->locked_heading = PoseServo_WrapAngle(obs->theta);
            self->heading_locked = 1u;
        }
        e_theta = PoseServo_WrapAngle(self->locked_heading - obs->theta);
        out->e_theta = e_theta;
        out->omega = PoseServo_Clamp(self->cfg.k_heading * e_theta, self->cfg.max_angular_speed);
        if (fabsf(out->omega) < 1.0e-5f)
        {
            out->omega = 0.0f;
        }
        return;
    }

    /* ---------------- RUN / SETTLE 共用误差 ---------------- */
    dx = self->target_x - obs->x;
    dy = self->target_y - obs->y;
    d = hypotf(dx, dy);
    alpha = PoseServo_WrapAngle(atan2f(dy, dx) - obs->theta);
    e_theta = PoseServo_WrapAngle(self->target_theta - obs->theta);
    abs_e = fabsf(e_theta);

    /* 超时 */
    if (self->state == POSE_SERVO_RUN &&
        (uint32_t)(now_ms - self->run_start_ms) >= self->cfg.run_timeout_ms)
    {
        PoseServo_Abort(self, out, POSE_SERVO_FAULT_TIMEOUT);
        return;
    }
    if (self->state == POSE_SERVO_SETTLE &&
        (uint32_t)(now_ms - self->settle_start_ms) >= self->cfg.settle_timeout_ms)
    {
        PoseServo_Abort(self, out, POSE_SERVO_FAULT_TIMEOUT);
        return;
    }

    /* 误差突然变大：只看新样本、只看误差“变大”的方向。
     * 正常收敛（误差减小）不会触发；小步噪声被 margin 吃掉。 */
    /* prev_valid=0 表示本任务还没有吃过第一个样本：即使 sample_id 恰好为 0 也要算新样本。 */
    new_sample = (self->prev_valid == 0u || obs->sample_id != self->last_sample_id) ? 1u : 0u;
    if (new_sample != 0u)
    {
        if (self->prev_valid != 0u)
        {
            uint32_t dt_ms = (uint32_t)(now_ms - self->last_sample_ms);
            if (dt_ms <= 500u)
            {
                float dt_s = (float)dt_ms * 0.001f;
                float allowed_d = self->cfg.error_jump_distance +
                                  self->cfg.max_linear_speed * dt_s;
                float allowed_e = self->cfg.error_jump_heading +
                                  self->cfg.max_angular_speed * dt_s;

                if (d > self->prev_d + allowed_d || abs_e > self->prev_abs_e_theta + allowed_e)
                {
                    PoseServo_Abort(self, out, POSE_SERVO_FAULT_ERROR_JUMP);
                    return;
                }
            }
        }
        self->last_sample_id = obs->sample_id;
        self->last_sample_ms = now_ms;
        self->prev_d = d;
        self->prev_abs_e_theta = abs_e;
        self->prev_valid = 1u;
    }

    /* ---------------- RUN -> SETTLE ---------------- */
    if (self->state == POSE_SERVO_RUN)
    {
        uint8_t near_target = (d <= self->cfg.settle_distance &&
                               abs_e <= self->cfg.settle_heading &&
                               linear_speed <= self->cfg.settle_linear_speed &&
                               angular_speed <= self->cfg.settle_angular_speed)
                                  ? 1u
                                  : 0u;

        if (near_target == 0u)
        {
            PoseServo_ComputeDrive(self, d, alpha, e_theta, out);
            return;
        }

        /* 进入 SETTLE 的这一拍开始就算稳定窗口的第一拍。 */
        self->state = POSE_SERVO_SETTLE;
        self->settle_start_ms = now_ms;
        self->stable_timer_active = 1u;
        self->stable_since_ms = now_ms;
        out->state = self->state;
    }

    /* ---------------- SETTLE ----------------
     * 输出 vx=vy=0；航向继续闭环在 theta_g；等稳定后完成。 */
    if (d > self->cfg.settle_exit_distance || abs_e > self->cfg.settle_exit_heading)
    {
        self->state = POSE_SERVO_RUN;
        self->stable_timer_active = 0u;
        out->state = self->state;
        PoseServo_ComputeDrive(self, d, alpha, e_theta, out);
        return;
    }

    out->d = d;
    out->alpha = alpha;
    out->e_theta = e_theta;
    out->vx = 0.0f;
    out->vy = 0.0f;
    out->omega = PoseServo_Clamp(self->cfg.k_heading * e_theta, self->cfg.max_angular_speed);
    if (fabsf(out->omega) < 1.0e-5f)
    {
        out->omega = 0.0f;
    }

    if (d <= self->cfg.settle_distance &&
        abs_e <= self->cfg.settle_heading &&
        linear_speed <= self->cfg.settle_linear_speed &&
        angular_speed <= self->cfg.settle_angular_speed)
    {
        if (self->stable_timer_active == 0u)
        {
            self->stable_timer_active = 1u;
            self->stable_since_ms = now_ms;
        }
        if ((uint32_t)(now_ms - self->stable_since_ms) >= self->cfg.settle_hold_ms)
        {
            /* 完成：回到 LOCK，但航向锁定在目标航向 theta_g，而不是此刻的实测值。 */
            self->state = POSE_SERVO_LOCK;
            self->locked_heading = self->target_theta;
            self->heading_locked = 1u;
            self->stable_timer_active = 0u;
            self->prev_valid = 0u;
            out->state = self->state;
            out->vx = 0.0f;
            out->vy = 0.0f;
            out->omega = 0.0f;
            out->completed = 1u;
            return;
        }
    }
    else
    {
        /* 稳定窗口必须连续；中途晃了一下就重新计时。 */
        self->stable_timer_active = 0u;
    }
}

const char *PoseServo_StateName(PoseServoState state)
{
    switch (state)
    {
        case POSE_SERVO_LOCK: return "LOCK";
        case POSE_SERVO_RUN: return "RUN";
        case POSE_SERVO_SETTLE: return "SETTLE";
        case POSE_SERVO_ABORT: return "ABORT";
        default: return "UNKNOWN";
    }
}

const char *PoseServo_FaultName(PoseServoFault fault)
{
    switch (fault)
    {
        case POSE_SERVO_FAULT_NONE: return "NONE";
        case POSE_SERVO_FAULT_TIMEOUT: return "TIMEOUT";
        case POSE_SERVO_FAULT_LOCALIZATION: return "LOCALIZATION";
        case POSE_SERVO_FAULT_OBSTACLE: return "OBSTACLE";
        case POSE_SERVO_FAULT_EMERGENCY_STOP: return "EMERGENCY_STOP";
        case POSE_SERVO_FAULT_ERROR_JUMP: return "ERROR_JUMP";
        default: return "UNKNOWN";
    }
}
