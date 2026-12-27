/*
 * 0xFC 位置伺服帧解析单测（直接编译 bsp/chassis/radar.c，HAL 用 tests/stub/main.h 替身）。
 * 与旧 30 字节 Radar_Data_Process 并存，确认新帧头/长度/校验/字段解码以及旧帧不受影响。
 */
#include "radar.h"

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

static void PutF32(uint8_t *p, float value)
{
    /* 主机 gcc 与 Cortex-M7 都是小端 IEEE754；这里按字节写以明确协议字节序。 */
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    p[0] = (uint8_t)(bits & 0xFFu);
    p[1] = (uint8_t)((bits >> 8) & 0xFFu);
    p[2] = (uint8_t)((bits >> 16) & 0xFFu);
    p[3] = (uint8_t)((bits >> 24) & 0xFFu);
}

static void BuildPoseFrame(uint8_t *f, float xg, float yg, float tg,
                           float x, float y, float th,
                           float speed, float omega, uint8_t flags, uint8_t seq)
{
    uint8_t sum = 0u;
    int i;
    memset(f, 0, POSE_LINK_FRAME_LEN);
    f[0] = POSE_LINK_HEAD;
    PutF32(&f[1], xg);
    PutF32(&f[5], yg);
    PutF32(&f[9], tg);
    PutF32(&f[13], x);
    PutF32(&f[17], y);
    PutF32(&f[21], th);
    PutF32(&f[25], speed);
    PutF32(&f[29], omega);
    f[33] = flags;
    f[34] = seq;
    f[35] = POSE_LINK_VERSION;
    for (i = 1; i <= 35; i++)
    {
        sum = (uint8_t)(sum + f[i]);
    }
    f[36] = sum;
    f[37] = POSE_LINK_TAIL;
}

static void BuildLegacyFrame(uint8_t *f, float x, float y, float z,
                             uint8_t error_flag)
{
    uint8_t sum = 0u;
    int i;
    memset(f, 0, 30u);
    f[0] = 0xFFu;
    PutF32(&f[1], x);
    PutF32(&f[5], y);
    PutF32(&f[9], z);
    f[27] = error_flag;
    for (i = 1; i <= 27; i++)
    {
        sum = (uint8_t)(sum + f[i]);
    }
    f[28] = sum;
    f[29] = 0xFEu;
}

static void Test_PoseLinkValid(void)
{
    uint8_t f[POSE_LINK_FRAME_LEN];
    PoseLink_Frame out;
    printf("Test_PoseLinkValid\n");

    memset(&out, 0xA5, sizeof(out));
    BuildPoseFrame(f, 1.25f, -0.5f, 0.75f, 0.1f, 0.2f, -0.3f, 0.18f, -0.4f,
                   POSE_LINK_FLAG_ENABLE | POSE_LINK_FLAG_START, 7u);
    CHECK(PoseLink_Data_Process(&out, f, POSE_LINK_FRAME_LEN) == 1u);
    CHECK(out.xg == 1.25f && out.yg == -0.5f && out.theta_g == 0.75f);
    CHECK(out.x == 0.1f && out.y == 0.2f && out.theta == -0.3f);
    CHECK(out.linear_speed == 0.18f && out.omega == -0.4f);
    CHECK(out.flags == (POSE_LINK_FLAG_ENABLE | POSE_LINK_FLAG_START));
    CHECK(out.seq == 7u);
}

static void Test_PoseLinkRejectsCorruption(void)
{
    uint8_t good[POSE_LINK_FRAME_LEN];
    uint8_t f[POSE_LINK_FRAME_LEN];
    PoseLink_Frame out;
    int i;
    printf("Test_PoseLinkRejectsCorruption\n");
    BuildPoseFrame(good, 1.0f, 2.0f, 0.1f, 3.0f, 4.0f, 0.2f, 0.5f, -0.1f,
                   POSE_LINK_FLAG_ENABLE, 1u);

    CHECK(PoseLink_Data_Process(&out, good, POSE_LINK_FRAME_LEN) == 1u);
    CHECK(PoseLink_Data_Process(&out, good, POSE_LINK_FRAME_LEN - 1u) == 0u);
    CHECK(PoseLink_Data_Process(&out, good, POSE_LINK_FRAME_LEN + 1u) == 0u);
    CHECK(PoseLink_Data_Process(NULL, good, POSE_LINK_FRAME_LEN) == 0u);
    CHECK(PoseLink_Data_Process(&out, NULL, POSE_LINK_FRAME_LEN) == 0u);

    /* 帧头 / 帧尾 / 版本 / 校验 / 任一数据字节被改，都必须整帧拒绝 */
    memcpy(f, good, sizeof(f)); f[0] = 0xFD; CHECK(PoseLink_Data_Process(&out, f, sizeof(f)) == 0u);
    memcpy(f, good, sizeof(f)); f[37] = 0xFD; CHECK(PoseLink_Data_Process(&out, f, sizeof(f)) == 0u);
    memcpy(f, good, sizeof(f)); f[35] = 2u; CHECK(PoseLink_Data_Process(&out, f, sizeof(f)) == 0u);
    memcpy(f, good, sizeof(f)); f[36] ^= 0x01u; CHECK(PoseLink_Data_Process(&out, f, sizeof(f)) == 0u);
    for (i = 1; i <= 35; i++)
    {
        memcpy(f, good, sizeof(f));
        f[i] ^= 0x01u;
        CHECK(PoseLink_Data_Process(&out, f, sizeof(f)) == 0u);
    }

    /* 常见错配：把 0xFC 新帧按旧 30 字节解析（或反过来）都不能成功 */
    {
        Radar_HandleTypeDef legacy;
        memset(&legacy, 0, sizeof(legacy));
        CHECK(Radar_Data_Process(&legacy, good) == 0u);
        BuildLegacyFrame(f, 1.0f, 2.0f, 3.0f, 0u);
        CHECK(PoseLink_Data_Process(&out, f, POSE_LINK_FRAME_LEN) == 0u);
    }
}

static void Test_LegacyStillWorks(void)
{
    uint8_t f[30];
    Radar_HandleTypeDef legacy;
    printf("Test_LegacyStillWorks\n");
    memset(&legacy, 0, sizeof(legacy));
    BuildLegacyFrame(f, 50.0f, -25.0f, 0.0f, 0u);
    CHECK(Radar_Data_Process(&legacy, f) == 1u);
    CHECK(legacy.x == 50.0f && legacy.y == -25.0f && legacy.error_flag == 0u);
    f[28] ^= 0x01u;
    CHECK(Radar_Data_Process(&legacy, f) == 0u);
}

int main(void)
{
    Test_PoseLinkValid();
    Test_PoseLinkRejectsCorruption();
    Test_LegacyStillWorks();
    printf("\n%d checks, %d failure(s)\n", g_checks, g_failures);
    return (g_failures == 0) ? 0 : 1;
}
