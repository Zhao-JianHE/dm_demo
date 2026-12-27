/*
 * 位置伺服状态机的主机单测（不依赖 ROS / HAL / 串口）。
 *
 * 编译（在 dm_demo 根目录）：
 *   gcc -std=c11 -Wall -Wextra -Werror -I app tests/test_pose_servo.c \
 *       app/pose_servo.c -lm -o build/test_pose_servo.exe
 *   ./build/test_pose_servo.exe
 */

#include "pose_servo.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int g_checks = 0;
static int g_failures = 0;

#define CHECK(cond)                                                          \
    do                                                                       \
    {                                                                        \
        g_checks++;                                                          \
        if (!(cond))                                                         \
        {                                                                    \
            g_failures++;                                                    \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
        }                                                                    \
    } while (0)

#define NEAR(a, b, eps) (fabsf((float)(a) - (float)(b)) <= (float)(eps))

static const float kPi = 3.14159265358979323846f;
static const float kDeg = 0.017453292519943295f;

static PoseServoObservation Obs(float x, float y, float theta,
                                float linear_speed, float omega, uint32_t id)
{
    PoseServoObservation o;
    memset(&o, 0, sizeof(o));
    o.valid = 1u;
    o.x = x;
    o.y = y;
    o.theta = theta;
    o.linear_speed = linear_speed;
    o.angular_speed = omega;
    o.sample_id = id;
    return o;
}

static PoseServo Make(void)
{
    PoseServo s;
    PoseServo_Init(&s, NULL, 0u);
    return s;
}

/* 初始化 → 第一拍有效定位 → LOCK 锁定当前航向。 */
static PoseServo MakeLocked(float x, float y, float theta, uint32_t now)
{
    PoseServo s = Make();
    PoseServoOutput out;
    PoseServoObservation o = Obs(x, y, theta, 0.0f, 0.0f, 1u);
    PoseServo_Step(&s, &o, now, &out);
    return s;
}

static void Test_DefaultsAndNames(void)
{
    PoseServoConfig c = PoseServo_DefaultConfig();
    printf("Test_DefaultsAndNames\n");
    CHECK(NEAR(c.settle_distance, 0.02f, 1e-7f));
    CHECK(NEAR(c.settle_heading, 1.5f * kDeg, 1e-6f));
    CHECK(c.settle_heading >= 1.0f * kDeg && c.settle_heading <= 2.0f * kDeg);
    CHECK(c.settle_linear_speed > 0.0f && c.settle_angular_speed > 0.0f);
    CHECK(c.settle_hold_ms > 0u);
    CHECK(strcmp(PoseServo_StateName(POSE_SERVO_LOCK), "LOCK") == 0);
    CHECK(strcmp(PoseServo_FaultName(POSE_SERVO_FAULT_ERROR_JUMP), "ERROR_JUMP") == 0);
    CHECK(NEAR(PoseServo_WrapAngle(2.0f * kPi + 0.1f), 0.1f, 1e-6f));
    CHECK(NEAR(PoseServo_WrapAngle(-2.0f * kPi - 0.1f), -0.1f, 1e-6f));
}

static void Test_LockHoldsHeadingOnly(void)
{
    PoseServo s = MakeLocked(0.0f, 0.0f, 0.0f, 1000u);
    PoseServoOutput out;
    PoseServoObservation o;
    printf("Test_LockHoldsHeadingOnly\n");

    CHECK(s.state == POSE_SERVO_LOCK);
    CHECK(s.heading_locked == 1u);
    CHECK(NEAR(s.locked_heading, 0.0f, 1e-6f));

    /* 无人碰它：无输出 */
    o = Obs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u);
    PoseServo_Step(&s, &o, 1002u, &out);
    CHECK(out.state == POSE_SERVO_LOCK);
    CHECK(out.vx == 0.0f && out.vy == 0.0f && out.omega == 0.0f);

    /* 被转了 +0.2 rad（逆时针多了）：要输出负 omega 拉回 0；平移仍必须为 0 */
    o = Obs(0.0f, 0.0f, 0.2f, 0.0f, 0.0f, 2u);
    PoseServo_Step(&s, &o, 1050u, &out);
    CHECK(out.state == POSE_SERVO_LOCK);
    CHECK(out.vx == 0.0f && out.vy == 0.0f);
    CHECK(out.e_theta < 0.0f);
    CHECK(NEAR(out.omega, s.cfg.k_heading * (-0.2f), 1e-5f));
    CHECK(out.omega < 0.0f);

    /* 大偏差时航向环输出限幅 */
    o = Obs(0.0f, 0.0f, -3.0f, 0.0f, 0.0f, 3u);
    PoseServo_Step(&s, &o, 1100u, &out);
    CHECK(NEAR(out.omega, s.cfg.max_angular_speed, 1e-6f));
}

static void Test_SetTargetAndRunPositionLoop(void)
{
    PoseServo s = MakeLocked(0.0f, 0.0f, 0.0f, 100u);
    PoseServoOutput out;
    PoseServoObservation o = Obs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u);
    printf("Test_SetTargetAndRunPositionLoop\n");

    CHECK(PoseServo_SetTarget(&s, 1.0f, 0.0f, 0.0f, 110u) == 1u);
    CHECK(s.state == POSE_SERVO_RUN);
    PoseServo_Step(&s, &o, 110u, &out);
    CHECK(out.state == POSE_SERVO_RUN);
    CHECK(NEAR(out.d, 1.0f, 1e-5f));
    CHECK(NEAR(out.alpha, 0.0f, 1e-6f));
    CHECK(NEAR(out.e_theta, 0.0f, 1e-6f));
    CHECK(NEAR(out.vx, s.cfg.max_linear_speed, 1e-6f));
    CHECK(NEAR(out.vy, 0.0f, 1e-6f));
    CHECK(NEAR(out.omega, 0.0f, 1e-6f));
    CHECK(out.completed == 0u);

    /* 同一份定位样本 repeated 多拍：输出连续，不误判“误差变大” */
    PoseServo_Step(&s, &o, 150u, &out);
    CHECK(out.state == POSE_SERVO_RUN);
    CHECK(NEAR(out.vx, s.cfg.max_linear_speed, 1e-6f));

    /* 运行中不允许中途改目标 */
    CHECK(PoseServo_SetTarget(&s, 2.0f, 0.0f, 0.0f, 160u) == 0u);
    CHECK(NEAR(s.target_x, 1.0f, 1e-6f));
    CHECK(s.state == POSE_SERVO_RUN);

    /* 目标在正后方：alpha=±pi，vx<0 */
    {
        PoseServo b = MakeLocked(0.0f, 0.0f, 0.0f, 0u);
        PoseServoObservation bo = Obs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u);
        CHECK(PoseServo_SetTarget(&b, -1.0f, 0.0f, 0.0f, 1u) == 1u);
        PoseServo_Step(&b, &bo, 1u, &out);
        CHECK(fabsf(out.alpha) > 3.0f);
        CHECK(out.vx < -0.249f);
        CHECK(fabsf(out.vy) < 1e-5f);
    }
}

static void Test_RunTranslatesAndRotatesTogether(void)
{
    PoseServo s = MakeLocked(0.5f, 0.0f, 0.0f, 0u);
    PoseServoOutput out;
    PoseServoObservation o = Obs(0.5f, 0.0f, 0.0f, 0.1f, 0.0f, 1u);
    printf("Test_RunTranslatesAndRotatesTogether\n");

    CHECK(PoseServo_SetTarget(&s, 1.0f, 0.0f, 0.2f, 1u) == 1u);
    PoseServo_Step(&s, &o, 1u, &out);
    CHECK(out.state == POSE_SERVO_RUN);
    CHECK(NEAR(out.d, 0.5f, 1e-5f));
    CHECK(NEAR(out.alpha, 0.0f, 1e-6f));
    CHECK(NEAR(out.e_theta, 0.2f, 1e-6f));
    CHECK(NEAR(out.vx, 0.25f, 1e-5f));            /* k*0.5=1.0，被 max 0.25 限幅 */
    CHECK(NEAR(out.omega, s.cfg.k_heading * 0.2f, 1e-5f)); /* 同时有旋转 */
    CHECK(out.omega > 0.0f);
}

static void Test_BodyFrameAlphaAndHeadingWrap(void)
{
    PoseServo s = MakeLocked(0.0f, 0.0f, kPi * 0.5f, 0u);
    PoseServoOutput out;
    PoseServoObservation o = Obs(0.0f, 0.0f, kPi * 0.5f, 0.0f, 0.0f, 1u);
    printf("Test_BodyFrameAlphaAndHeadingWrap\n");

    /* 车头朝 +y，目标在车体正右方：alpha=-90deg，vx≈0，vy≈-max */
    CHECK(PoseServo_SetTarget(&s, 1.0f, 0.0f, kPi * 0.5f, 1u) == 1u);
    PoseServo_Step(&s, &o, 1u, &out);
    CHECK(NEAR(out.alpha, -kPi * 0.5f, 1e-5f));
    CHECK(fabsf(out.vx) < 1e-5f);
    CHECK(NEAR(out.vy, -s.cfg.max_linear_speed, 1e-5f));
    CHECK(NEAR(out.omega, 0.0f, 1e-6f));

    /* 航向误差跨 ±pi 要归一化：目标 -179deg、当前 +179deg，误差应该是 +2deg 而不是 -358deg */
    {
        PoseServo w = MakeLocked(0.0f, 0.0f, 179.0f * kDeg, 0u);
        PoseServoObservation wo = Obs(0.0f, 0.0f, 179.0f * kDeg, 0.0f, 0.0f, 1u);
        CHECK(PoseServo_SetTarget(&w, 1.0f, 0.0f, -179.0f * kDeg, 1u) == 1u);
        PoseServo_Step(&w, &wo, 1u, &out);
        CHECK(NEAR(out.e_theta, 2.0f * kDeg, 1e-5f));
        CHECK(out.omega > 0.0f);
    }
}

static void Test_SettleEntryRequiresAllConditions(void)
{
    PoseServoConfig cfg = PoseServo_DefaultConfig();
    PoseServo s = MakeLocked(0.0f, 0.0f, 0.0f, 0u);
    PoseServoOutput out;
    PoseServoObservation o;
    printf("Test_SettleEntryRequiresAllConditions\n");

    CHECK(PoseServo_SetTarget(&s, 0.019f, 0.0f, 0.02f, 1u) == 1u);
    /* 线速度还很大：即使位置/航向已在容差内，也不能进 SETTLE */
    o = Obs(0.0f, 0.0f, 0.0f, 0.03f, 0.0f, 1u);
    PoseServo_Step(&s, &o, 1u, &out);
    CHECK(out.state == POSE_SERVO_RUN);
    /* 角速度还很大：同样不能进 */
    o = Obs(0.0f, 0.0f, 0.0f, 0.0f, 0.06f, 2u);
    PoseServo_Step(&s, &o, 20u, &out);
    CHECK(out.state == POSE_SERVO_RUN);
    /* 四个条件全满足（含边界 <=）：进 SETTLE，且平移输出必须精确为 0 */
    o = Obs(0.0f, 0.0f, 0.0f, cfg.settle_linear_speed, cfg.settle_angular_speed, 3u);
    PoseServo_Step(&s, &o, 40u, &out);
    CHECK(out.state == POSE_SERVO_SETTLE);
    CHECK(out.vx == 0.0f && out.vy == 0.0f);
    /* 航向环仍保持在 theta_g（此时 e_theta=0.02，omega=k*e>0） */
    CHECK(NEAR(out.omega, cfg.k_heading * 0.02f, 1e-5f));
    CHECK(out.omega > 0.0f);
    CHECK(out.completed == 0u);

    /* 边界值：d 恰为 2cm、|e_theta| 恰为 1.5deg、速度 0 -> 可以进 */
    {
        PoseServo b = MakeLocked(0.0f, 0.0f, 0.0f, 0u);
        PoseServoObservation bo = Obs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u);
        CHECK(PoseServo_SetTarget(&b, cfg.settle_distance, 0.0f, cfg.settle_heading, 1u) == 1u);
        PoseServo_Step(&b, &bo, 1u, &out);
        CHECK(out.state == POSE_SERVO_SETTLE);
    }
}

static void Test_SettleHoldsThenCompletesAndLocksGoalHeading(void)
{
    PoseServo s = MakeLocked(0.0f, 0.0f, 0.0f, 0u);
    PoseServoOutput out;
    PoseServoObservation o = Obs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u);
    uint32_t hold = PoseServo_DefaultConfig().settle_hold_ms;
    printf("Test_SettleHoldsThenCompletesAndLocksGoalHeading\n");

    CHECK(PoseServo_SetTarget(&s, 0.019f, 0.0f, 0.02f, 1000u) == 1u);
    PoseServo_Step(&s, &o, 1000u, &out);
    CHECK(out.state == POSE_SERVO_SETTLE);
    CHECK(out.completed == 0u);

    PoseServo_Step(&s, &o, 1000u + hold - 1u, &out);
    CHECK(out.state == POSE_SERVO_SETTLE);
    CHECK(out.completed == 0u);
    CHECK(out.vx == 0.0f && out.vy == 0.0f);

    PoseServo_Step(&s, &o, 1000u + hold, &out);
    CHECK(out.state == POSE_SERVO_LOCK);
    CHECK(out.completed == 1u);
    CHECK(out.vx == 0.0f && out.vy == 0.0f && out.omega == 0.0f);
    CHECK(NEAR(s.locked_heading, 0.02f, 1e-6f));   /* 锁定在目标航向，不是实测 0 */

    /* completed 只是 1 拍脉冲 */
    PoseServo_Step(&s, &o, 1000u + hold + 2u, &out);
    CHECK(out.state == POSE_SERVO_LOCK);
    CHECK(out.completed == 0u);
    CHECK(out.vx == 0.0f && out.vy == 0.0f);

    /* 完成后若航向漂了，LOCK 仍按 theta_g 纠正且不平移 */
    o = Obs(0.0f, 0.0f, -0.01f, 0.0f, 0.0f, 2u);
    PoseServo_Step(&s, &o, 1400u, &out);
    CHECK(out.state == POSE_SERVO_LOCK);
    CHECK(NEAR(out.e_theta, 0.03f, 1e-5f));
    CHECK(out.omega > 0.0f);
    CHECK(out.vx == 0.0f && out.vy == 0.0f);
}

static void Test_StableWindowMustBeContinuous(void)
{
    PoseServo s = MakeLocked(0.0f, 0.0f, 0.0f, 0u);
    PoseServoOutput out;
    PoseServoObservation o;
    PoseServoConfig cfg = PoseServo_DefaultConfig();
    printf("Test_StableWindowMustBeContinuous\n");

    CHECK(PoseServo_SetTarget(&s, 0.015f, 0.0f, 0.01f, 1000u) == 1u);
    o = Obs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u);
    PoseServo_Step(&s, &o, 1000u, &out);
    CHECK(out.state == POSE_SERVO_SETTLE);

    /* 200ms 后速度噪声冒头：稳定窗口清零，但位置/航向仍在滞回带内，所以留在 SETTLE */
    o = Obs(0.0f, 0.0f, 0.0f, 0.1f, 0.0f, 2u);
    PoseServo_Step(&s, &o, 1200u, &out);
    CHECK(out.state == POSE_SERVO_SETTLE);
    CHECK(out.completed == 0u);
    CHECK(out.vx == 0.0f && out.vy == 0.0f);

    /* 速度恢复，但计时要从 1250 重新开始：1400（离首次已 400ms）不能完成 */
    o = Obs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 3u);
    PoseServo_Step(&s, &o, 1250u, &out);
    CHECK(out.state == POSE_SERVO_SETTLE);
    PoseServo_Step(&s, &o, 1400u, &out);
    CHECK(out.state == POSE_SERVO_SETTLE);
    CHECK(out.completed == 0u);
    PoseServo_Step(&s, &o, 1250u + cfg.settle_hold_ms - 1u, &out);
    CHECK(out.completed == 0u);
    PoseServo_Step(&s, &o, 1250u + cfg.settle_hold_ms, &out);
    CHECK(out.state == POSE_SERVO_LOCK);
    CHECK(out.completed == 1u);
}

static void Test_SettleExitHysteresis(void)
{
    PoseServo s = MakeLocked(0.0f, 0.0f, 0.0f, 0u);
    PoseServoOutput out;
    PoseServoObservation o = Obs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u);
    printf("Test_SettleExitHysteresis\n");

    CHECK(PoseServo_SetTarget(&s, 0.019f, 0.0f, 0.02f, 1000u) == 1u);
    PoseServo_Step(&s, &o, 1000u, &out);
    CHECK(out.state == POSE_SERVO_SETTLE);

    /* 被推远：d 从 1.9cm 变 4cm，超过退出阈值 3.5cm，但增量未触发跳变 -> 退回 RUN 继续收敛 */
    o = Obs(-0.021f, 0.0f, 0.0f, 0.0f, 0.0f, 2u);
    PoseServo_Step(&s, &o, 1050u, &out);
    CHECK(out.state == POSE_SERVO_RUN);
    CHECK(NEAR(out.d, 0.04f, 1e-5f));
    CHECK(out.vx > 0.0f);
    CHECK(out.omega > 0.0f);
    CHECK(out.completed == 0u);

    /* 回到容差内又能重新进 SETTLE */
    o = Obs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 3u);
    PoseServo_Step(&s, &o, 1100u, &out);
    CHECK(out.state == POSE_SERVO_SETTLE);
}

static void Test_RunTimeout(void)
{
    PoseServo s = MakeLocked(0.0f, 0.0f, 0.0f, 0u);
    PoseServoOutput out;
    PoseServoObservation o = Obs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u);
    uint32_t timeout = PoseServo_DefaultConfig().run_timeout_ms;
    printf("Test_RunTimeout\n");

    CHECK(PoseServo_SetTarget(&s, 10.0f, 0.0f, 0.0f, 2000u) == 1u);
    PoseServo_Step(&s, &o, 2000u, &out);
    CHECK(out.state == POSE_SERVO_RUN);
    PoseServo_Step(&s, &o, 2000u + timeout - 1u, &out);
    CHECK(out.state == POSE_SERVO_RUN);
    PoseServo_Step(&s, &o, 2000u + timeout, &out);
    CHECK(out.state == POSE_SERVO_ABORT);
    CHECK(out.fault == POSE_SERVO_FAULT_TIMEOUT);
    CHECK(out.vx == 0.0f && out.vy == 0.0f && out.omega == 0.0f);
    /* 锁存：给新定位也不会自己恢复 */
    o = Obs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 2u);
    PoseServo_Step(&s, &o, 2000u + timeout + 50u, &out);
    CHECK(out.state == POSE_SERVO_ABORT);
    CHECK(out.fault == POSE_SERVO_FAULT_TIMEOUT);
    CHECK(out.vx == 0.0f && out.vy == 0.0f && out.omega == 0.0f);
}

static void Test_SettleTimeoutWhenNeverQuiet(void)
{
    PoseServo s = MakeLocked(0.0f, 0.0f, 0.0f, 0u);
    PoseServoOutput out;
    PoseServoObservation o;
    uint32_t st = PoseServo_DefaultConfig().settle_timeout_ms;
    printf("Test_SettleTimeoutWhenNeverQuiet\n");

    CHECK(PoseServo_SetTarget(&s, 0.015f, 0.0f, 0.01f, 500u) == 1u);
    o = Obs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u);
    PoseServo_Step(&s, &o, 500u, &out);
    CHECK(out.state == POSE_SERVO_SETTLE);

    /* 位置/航向一直在带内，但实测速度一直不归零：进得了 SETTLE，稳定计时却永远清零 */
    o = Obs(0.0f, 0.0f, 0.0f, 0.10f, 0.0f, 2u);
    PoseServo_Step(&s, &o, 550u, &out);
    CHECK(out.state == POSE_SERVO_SETTLE);
    PoseServo_Step(&s, &o, 500u + st - 1u, &out);
    CHECK(out.state == POSE_SERVO_SETTLE);
    PoseServo_Step(&s, &o, 500u + st, &out);
    CHECK(out.state == POSE_SERVO_ABORT);
    CHECK(out.fault == POSE_SERVO_FAULT_TIMEOUT);
}

static void Test_FaultsAndLatchedAbort(void)
{
    PoseServo s;
    PoseServoOutput out;
    PoseServoObservation o;
    printf("Test_FaultsAndLatchedAbort\n");

    /* 定位丢失（valid=0） */
    s = MakeLocked(0.0f, 0.0f, 0.0f, 0u);
    PoseServo_SetTarget(&s, 1.0f, 0.0f, 0.0f, 1u);
    o = Obs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u);
    PoseServo_Step(&s, &o, 1u, &out);
    CHECK(out.state == POSE_SERVO_RUN);
    o.valid = 0u;
    PoseServo_Step(&s, &o, 50u, &out);
    CHECK(out.state == POSE_SERVO_ABORT);
    CHECK(out.fault == POSE_SERVO_FAULT_LOCALIZATION);
    CHECK(out.vx == 0.0f && out.vy == 0.0f && out.omega == 0.0f);
    CHECK(PoseServo_SetTarget(&s, 2.0f, 0.0f, 0.0f, 60u) == 0u);

    /* 非有限数也视为定位坏 */
    s = MakeLocked(0.0f, 0.0f, 0.0f, 0u);
    o = Obs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u);
    o.x = NAN;
    PoseServo_Step(&s, &o, 2u, &out);
    CHECK(out.state == POSE_SERVO_ABORT && out.fault == POSE_SERVO_FAULT_LOCALIZATION);

    /* 障碍（即使在 LOCK 等待目标也要停） */
    s = MakeLocked(0.0f, 0.0f, 0.0f, 0u);
    o = Obs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u);
    o.obstacle = 1u;
    PoseServo_Step(&s, &o, 2u, &out);
    CHECK(out.state == POSE_SERVO_ABORT && out.fault == POSE_SERVO_FAULT_OBSTACLE);
    CHECK(out.vx == 0.0f && out.vy == 0.0f && out.omega == 0.0f);

    /* 急停优先级最高（同时定位无效/障碍/非有限数也报急停） */
    s = MakeLocked(0.0f, 0.0f, 0.0f, 0u);
    o = Obs(NAN, NAN, NAN, NAN, NAN, 1u);
    o.valid = 0u;
    o.obstacle = 1u;
    o.emergency_stop = 1u;
    PoseServo_Step(&s, &o, 2u, &out);
    CHECK(out.state == POSE_SERVO_ABORT && out.fault == POSE_SERVO_FAULT_EMERGENCY_STOP);

    /* ABORT 锁存：后续定位恢复且障碍/急停消失，也不会自己动；只有 Rearm 能回 LOCK */
    o = Obs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 2u);
    o.obstacle = 0u;
    o.emergency_stop = 0u;
    PoseServo_Step(&s, &o, 30u, &out);
    CHECK(out.state == POSE_SERVO_ABORT);
    CHECK(out.fault == POSE_SERVO_FAULT_EMERGENCY_STOP);
    CHECK(out.vx == 0.0f && out.vy == 0.0f && out.omega == 0.0f);
    CHECK(PoseServo_Rearm(&s, 40u) == 1u);
    CHECK(s.state == POSE_SERVO_LOCK);
    CHECK(s.fault == POSE_SERVO_FAULT_NONE);
    /* Rearm 后重新锁定的是“当时实测”的航向，不是故障前的旧锁定 */
    o = Obs(0.0f, 0.0f, 0.3f, 0.0f, 0.0f, 3u);
    PoseServo_Step(&s, &o, 42u, &out);
    CHECK(out.state == POSE_SERVO_LOCK);
    CHECK(NEAR(out.e_theta, 0.0f, 1e-6f));
    CHECK(NEAR(out.omega, 0.0f, 1e-6f));
    CHECK(NEAR(s.locked_heading, 0.3f, 1e-6f));
    CHECK(PoseServo_SetTarget(&s, 1.0f, 0.0f, 0.0f, 44u) == 1u);
    CHECK(PoseServo_Rearm(&s, 45u) == 0u);   /* 只有 ABORT 可清故障 */
}

static void Test_ErrorJumpAbort(void)
{
    PoseServo s;
    PoseServoOutput out;
    PoseServoObservation o;
    printf("Test_ErrorJumpAbort\n");

    /* 位置误差突然变大：距离 1.0m -> 1.5m（50ms）远超正常运动能力 -> ERROR_JUMP */
    s = MakeLocked(0.0f, 0.0f, 0.0f, 0u);
    CHECK(PoseServo_SetTarget(&s, 1.0f, 0.0f, 0.0f, 1000u) == 1u);
    o = Obs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u);
    PoseServo_Step(&s, &o, 1000u, &out);
    CHECK(out.state == POSE_SERVO_RUN);
    o = Obs(-0.5f, 0.0f, 0.0f, 0.0f, 0.0f, 2u);
    PoseServo_Step(&s, &o, 1050u, &out);
    CHECK(out.state == POSE_SERVO_ABORT);
    CHECK(out.fault == POSE_SERVO_FAULT_ERROR_JUMP);
    CHECK(out.vx == 0.0f && out.vy == 0.0f && out.omega == 0.0f);

    /* 航向误差突然变大：|e_theta| 从 0 跳到 0.4rad（50ms）-> ERROR_JUMP */
    s = MakeLocked(0.9f, 0.0f, 0.0f, 0u);
    CHECK(PoseServo_SetTarget(&s, 1.0f, 0.0f, 0.0f, 1000u) == 1u);
    o = Obs(0.9f, 0.0f, 0.0f, 0.0f, 0.0f, 1u);
    PoseServo_Step(&s, &o, 1000u, &out);
    CHECK(out.state == POSE_SERVO_RUN);
    o = Obs(0.9f, 0.0f, -0.4f, 0.0f, 0.0f, 2u);
    PoseServo_Step(&s, &o, 1050u, &out);
    CHECK(out.state == POSE_SERVO_ABORT);
    CHECK(out.fault == POSE_SERVO_FAULT_ERROR_JUMP);

    /* 正常收敛（误差变小）绝不误报 */
    s = MakeLocked(0.0f, 0.0f, 0.0f, 0u);
    CHECK(PoseServo_SetTarget(&s, 1.0f, 0.0f, 0.0f, 1000u) == 1u);
    o = Obs(0.0f, 0.0f, 0.0f, 0.1f, 0.0f, 1u);
    PoseServo_Step(&s, &o, 1000u, &out);
    o = Obs(0.03f, 0.0f, 0.02f, 0.1f, 0.0f, 2u);
    PoseServo_Step(&s, &o, 1050u, &out);
    CHECK(out.state == POSE_SERVO_RUN && out.fault == POSE_SERVO_FAULT_NONE);
    o = Obs(0.07f, 0.0f, 0.03f, 0.1f, 0.0f, 3u);
    PoseServo_Step(&s, &o, 1100u, &out);
    CHECK(out.state == POSE_SERVO_RUN && out.fault == POSE_SERVO_FAULT_NONE);

    /* 同一份旧样本重复很多拍不误判；下一份新样本即使时间晚也不把误差增大误判为可忽略 */
    s = MakeLocked(0.0f, 0.0f, 0.0f, 0u);
    CHECK(PoseServo_SetTarget(&s, 1.0f, 0.0f, 0.0f, 0u) == 1u);
    o = Obs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1u);
    for (uint32_t t = 0u; t < 400u; t += 2u)
    {
        PoseServo_Step(&s, &o, t, &out);
        CHECK(out.state == POSE_SERVO_RUN);
    }
    o = Obs(-0.6f, 0.0f, 0.0f, 0.0f, 0.0f, 2u);
    PoseServo_Step(&s, &o, 450u, &out);
    CHECK(out.state == POSE_SERVO_ABORT && out.fault == POSE_SERVO_FAULT_ERROR_JUMP);

    /* 首次样本 sample_id 恰为 0 也必须被当成新样本登记（之后才能检测跳变） */
    s = MakeLocked(0.0f, 0.0f, 0.0f, 0u);
    CHECK(PoseServo_SetTarget(&s, 1.0f, 0.0f, 0.0f, 0u) == 1u);
    o = Obs(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0u);
    PoseServo_Step(&s, &o, 0u, &out);
    CHECK(out.state == POSE_SERVO_RUN);
    o = Obs(-0.5f, 0.0f, 0.0f, 0.0f, 0.0f, 1u);
    PoseServo_Step(&s, &o, 50u, &out);
    CHECK(out.state == POSE_SERVO_ABORT && out.fault == POSE_SERVO_FAULT_ERROR_JUMP);
}

static void Test_SetTargetValidation(void)
{
    PoseServo s = MakeLocked(0.0f, 0.0f, 0.0f, 0u);
    printf("Test_SetTargetValidation\n");
    CHECK(PoseServo_SetTarget(&s, NAN, 0.0f, 0.0f, 1u) == 0u);
    CHECK(PoseServo_SetTarget(&s, 0.0f, INFINITY, 0.0f, 1u) == 0u);
    CHECK(PoseServo_SetTarget(&s, 0.0f, 0.0f, NAN, 1u) == 0u);
    CHECK(s.state == POSE_SERVO_LOCK);
    /* 目标航向超出 ±pi 先归一化 */
    CHECK(PoseServo_SetTarget(&s, 1.0f, 0.0f, 4.0f * kPi, 1u) == 1u);
    CHECK(NEAR(s.target_theta, 0.0f, 1e-5f));
}

int main(void)
{
    Test_DefaultsAndNames();
    Test_LockHoldsHeadingOnly();
    Test_SetTargetAndRunPositionLoop();
    Test_RunTranslatesAndRotatesTogether();
    Test_BodyFrameAlphaAndHeadingWrap();
    Test_SettleEntryRequiresAllConditions();
    Test_SettleHoldsThenCompletesAndLocksGoalHeading();
    Test_StableWindowMustBeContinuous();
    Test_SettleExitHysteresis();
    Test_RunTimeout();
    Test_SettleTimeoutWhenNeverQuiet();
    Test_FaultsAndLatchedAbort();
    Test_ErrorJumpAbort();
    Test_SetTargetValidation();

    printf("\n%d checks, %d failure(s)\n", g_checks, g_failures);
    return (g_failures == 0) ? 0 : 1;
}
