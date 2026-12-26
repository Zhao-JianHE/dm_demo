/* Host-side unit tests for bsp/uper/DM_S2325.c
 *
 * Build/run on Windows (msys64 gcc):
 *   cd dm_demo/bsp/uper
 *   gcc -std=c11 -Wall -Wextra -Werror -Itests/stub -I. tests/test_dm_s2325.c DM_S2325.c -lm -o tests/test_dm_s2325.exe
 *   tests/test_dm_s2325.exe
 *
 * No STM32 headers are used: tests/stub/fdcan.h supplies the small FDCAN subset and
 * the fake HAL below captures every transmitted frame for assertions.
 */
#include "DM_S2325.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int g_checks;
static int g_failures;

#define CHECK(cond)                                                        \
    do                                                                     \
    {                                                                      \
        g_checks++;                                                        \
        if (!(cond))                                                       \
        {                                                                  \
            g_failures++;                                                  \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
        }                                                                  \
    } while (0)

#define CHECK_NEAR(actual, expected, tol)                                  \
    do                                                                     \
    {                                                                      \
        double a_ = (double)(actual);                                      \
        double e_ = (double)(expected);                                    \
        g_checks++;                                                        \
        if (!(fabs(a_ - e_) <= (double)(tol)))                             \
        {                                                                  \
            g_failures++;                                                  \
            printf("  FAIL %s:%d: %s = %.9g, expected %.9g (tol %.3g)\n",  \
                   __FILE__, __LINE__, #actual, a_, e_, (double)(tol));    \
        }                                                                  \
    } while (0)

/* ------------------------------------------------------------------------- */
/* Fake FDCAN HAL: capture TX, fake FIFO level / errors                       */
/* ------------------------------------------------------------------------- */

#define TX_MAX 8192

typedef struct
{
    uint32_t id;
    uint32_t id_type;
    uint32_t frame_type;
    uint32_t dlc_code;
    uint32_t fd_format;
    uint32_t len;       /* payload bytes = dlc code for classic frames 4/8 */
    uint8_t  data[8];
} TxFrame;

static TxFrame g_tx[TX_MAX];
static uint32_t g_tx_n;
static uint32_t g_free_level = 3u;
static uint32_t g_fail_next;
static FDCAN_HandleTypeDef g_bus = {0};
static FDCAN_HandleTypeDef g_other_bus = {1};

static void tx_reset(void)
{
    g_tx_n = 0u;
    g_free_level = 3u;
    g_fail_next = 0u;
}

uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *hfdcan)
{
    (void)hfdcan;
    return g_free_level;
}

HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *hfdcan,
                                                const FDCAN_TxHeaderTypeDef *pTxHeader,
                                                const uint8_t *pTxData)
{
    uint32_t i;
    uint32_t len;
    TxFrame *f;

    (void)hfdcan;
    if (g_fail_next != 0u)
    {
        g_fail_next--;
        return HAL_ERROR;
    }
    if (g_tx_n >= TX_MAX) { return HAL_OK; }
    f = &g_tx[g_tx_n++];
    memset(f, 0, sizeof(*f));
    f->id = pTxHeader->Identifier;
    f->id_type = pTxHeader->IdType;
    f->frame_type = pTxHeader->TxFrameType;
    f->dlc_code = pTxHeader->DataLength;
    f->fd_format = pTxHeader->FDFormat;
    len = (pTxHeader->DataLength == FDCAN_DLC_BYTES_4) ? 4u : 8u;
    f->len = len;   /* byte count; classic DLC code == byte count for 4/8 */
    for (i = 0u; i < len; i++) { f->data[i] = pTxData[i]; }
    return HAL_OK;
}

/* ------------------------------------------------------------------------- */
/* Helpers to build RX frames                                                 */
/* ------------------------------------------------------------------------- */

static FDCAN_RxHeaderTypeDef MakeHeader(uint32_t id)
{
    FDCAN_RxHeaderTypeDef h;
    memset(&h, 0, sizeof(h));
    h.Identifier = id;
    h.IdType = FDCAN_STANDARD_ID;
    h.RxFrameType = FDCAN_DATA_FRAME;
    h.DataLength = FDCAN_DLC_BYTES_8;
    h.FDFormat = FDCAN_CLASSIC_CAN;
    h.BitRateSwitch = FDCAN_BRS_OFF;
    return h;
}

static void MakeFeedback(uint8_t data[8], uint8_t status, uint8_t id,
                         uint16_t pos_raw, uint16_t vel_raw, uint16_t trq_raw,
                         uint8_t t_mos, uint8_t t_rotor)
{
    data[0] = (uint8_t)(((status & 0x0Fu) << 4) | (id & 0x0Fu));
    data[1] = (uint8_t)(pos_raw >> 8);
    data[2] = (uint8_t)(pos_raw & 0xFFu);
    data[3] = (uint8_t)((vel_raw >> 4) & 0xFFu);
    data[4] = (uint8_t)(((vel_raw & 0x0Fu) << 4) | ((trq_raw >> 8) & 0x0Fu));
    data[5] = (uint8_t)(trq_raw & 0xFFu);
    data[6] = t_mos;
    data[7] = t_rotor;
}

static uint8_t FeedFeedback(DM_S2325_t *m, uint32_t now_ms, uint8_t status,
                            uint16_t pos_raw, uint16_t vel_raw, uint16_t trq_raw,
                            uint8_t t_mos, uint8_t t_rotor)
{
    uint8_t data[8];
    FDCAN_RxHeaderTypeDef h = MakeHeader(m->master_id);

    MakeFeedback(data, status, m->id, pos_raw, vel_raw, trq_raw, t_mos, t_rotor);
    return DM_S2325_RxCallback(m, &g_bus, &h, data, now_ms);
}

static uint8_t FeedAck(DM_S2325_t *m, uint32_t now_ms, uint32_t value)
{
    uint8_t data[8];
    FDCAN_RxHeaderTypeDef h = MakeHeader(m->master_id);

    data[0] = m->id;
    data[1] = 0x00u;
    data[2] = 0x33u;
    data[3] = 0x0Au;
    data[4] = (uint8_t)(value & 0xFFu);
    data[5] = (uint8_t)((value >> 8) & 0xFFu);
    data[6] = (uint8_t)((value >> 16) & 0xFFu);
    data[7] = (uint8_t)((value >> 24) & 0xFFu);
    return DM_S2325_RxCallback(m, &g_bus, &h, data, now_ms);
}

static float FrameFloat(const TxFrame *f)
{
    float v = 0.0f;
    memcpy(&v, f->data, sizeof(v));
    return v;
}

static int FrameIsSpeed(const TxFrame *f, uint32_t id, float expected)
{
    float v;
    if ((f->id != id) || (f->len != 4u) || (f->dlc_code != FDCAN_DLC_BYTES_4)) { return 0; }
    v = FrameFloat(f);
    return (fabsf(v - expected) < 1e-5f) ? 1 : 0;
}

static int FrameIsSpecial(const TxFrame *f, uint32_t id, uint8_t command)
{
    uint32_t i;
    if ((f->id != id) || (f->len != 8u) || (f->dlc_code != FDCAN_DLC_BYTES_8)) { return 0; }
    for (i = 0u; i < 7u; i++)
    {
        if (f->data[i] != 0xFFu) { return 0; }
    }
    return (f->data[7] == command) ? 1 : 0;
}

static int FrameIsModeWrite(const TxFrame *f, uint8_t id, uint32_t mode);

/* Drive a handle from IDLE/FAULT through MODE_WAIT -> ENABLE_WAIT -> RUN.
 * Assumes the handle is already DM_S2325_Init'ed. */
static void DriveToRun(DM_S2325_t *m, uint32_t *now, float target)
{
    uint32_t t = *now;

    CHECK(DM_S2325_SetSpeedRadS(m, target) == HAL_OK);
    DM_S2325_Start(m);
    tx_reset();
    DM_S2325_Task(m, t);                 /* IDLE/FAULT -> MODE_WAIT */
    CHECK(m->state == DM_S2325_STATE_MODE_WAIT);
    t++;
    tx_reset();
    DM_S2325_Task(m, t);                 /* zero speed + CTRL_MODE write */
    CHECK(g_tx_n >= 1u);
    CHECK(FrameIsModeWrite(&g_tx[g_tx_n - 1u], m->id, 3u));
    t++;
    CHECK(FeedAck(m, t, 3u) == DM_S2325_RX_MODE_ACK);
    t++;
    tx_reset();
    DM_S2325_Task(m, t);                 /* sees ack -> ENABLE_WAIT; sends zero speed */
    CHECK(m->state == DM_S2325_STATE_ENABLE_WAIT);
    t++;
    tx_reset();
    DM_S2325_Task(m, t);                 /* zero speed + enable */
    CHECK(m->enable_sent == 1u);
    CHECK(g_tx_n == 2u);
    CHECK(FrameIsSpecial(&g_tx[1], 0x200u + m->id, 0xFCu));
    t++;
    CHECK(FeedFeedback(m, t, DM_S2325_ERR_ENABLED, 32768u, 2048u, 2048u, 30u, 40u) == DM_S2325_RX_FEEDBACK);
    t++;
    tx_reset();
    DM_S2325_Task(m, t);                 /* sees status=ENABLED -> RUN */
    CHECK(m->state == DM_S2325_STATE_RUN);
    CHECK(m->command_velocity_rad_s == 0.0f);
    *now = t;
}

/* Defined here so DriveToRun can use it. */
static int FrameIsModeWrite(const TxFrame *f, uint8_t id, uint32_t mode)
{
    uint8_t expect[8];
    expect[0] = id;
    expect[1] = 0x00u;
    expect[2] = 0x55u;
    expect[3] = 0x0Au;
    expect[4] = (uint8_t)(mode & 0xFFu);
    expect[5] = (uint8_t)((mode >> 8) & 0xFFu);
    expect[6] = (uint8_t)((mode >> 16) & 0xFFu);
    expect[7] = (uint8_t)((mode >> 24) & 0xFFu);
    return ((f->id == 0x7FFu) && (f->len == 8u) &&
            (memcmp(f->data, expect, 8u) == 0)) ? 1 : 0;
}

/* ------------------------------------------------------------------------- */
/* Tests                                                                      */
/* ------------------------------------------------------------------------- */

static void TestInitAndConfig(void)
{
    DM_S2325_t m;

    DM_S2325_Init(&m, &g_bus, 4u, 0x5A5u);
    CHECK(m.hfdcan == &g_bus);
    CHECK(m.id == 4u);
    CHECK(m.master_id == 0x5A5u);
    CHECK(m.state == DM_S2325_STATE_IDLE);
    CHECK(m.fault == DM_S2325_FAULT_NONE);
    CHECK(m.target_velocity_rad_s == 0.0f);
    CHECK(m.velocity_limit_rad_s == DM_S2325_SOFT_SPEED_LIMIT_RAD_S);
    CHECK(m.accel_limit_rad_s2 == DM_S2325_ACCEL_LIMIT_RAD_S2);
    CHECK(m.feedback_timeout_ms == DM_S2325_FEEDBACK_TIMEOUT_MS);
    CHECK(m.mode_retry_ms == DM_S2325_MODE_RETRY_MS);

    /* invalid arguments -> unusable handle, no TX, safe calls */
    DM_S2325_Init(&m, &g_bus, 0u, 0u);          CHECK(m.hfdcan == NULL);
    DM_S2325_Init(&m, &g_bus, 16u, 0u);         CHECK(m.hfdcan == NULL);
    DM_S2325_Init(&m, &g_bus, 4u, 0x800u);      CHECK(m.hfdcan == NULL);
    DM_S2325_Init(&m, NULL, 4u, 0u);            CHECK(m.hfdcan == NULL);
    tx_reset();
    CHECK(DM_S2325_SendSpeedFrame(&m, 1.0f) == HAL_ERROR);
    CHECK(DM_S2325_SendModeWrite(&m, 3u) == HAL_ERROR);
    CHECK(DM_S2325_SendEnableFrame(&m) == HAL_ERROR);
    DM_S2325_Task(&m, 1u);
    DM_S2325_Start(&m);
    DM_S2325_Task(&m, 2u);
    CHECK(g_tx_n == 0u);
    CHECK(DM_S2325_SetSpeedRadS(NULL, 1.0f) == HAL_ERROR);

    /* target clamp / NaN rejection */
    DM_S2325_Init(&m, &g_bus, 4u, 0x5A5u);
    CHECK(DM_S2325_SetSpeedRadS(&m, 2.093333f) == HAL_OK);
    CHECK_NEAR(m.target_velocity_rad_s, 2.093333f, 1e-6);
    CHECK(DM_S2325_SetSpeedRadS(&m, 1000.0f) == HAL_OK);
    CHECK(m.target_velocity_rad_s == 20.0f);
    CHECK(DM_S2325_SetSpeedRadS(&m, -1000.0f) == HAL_OK);
    CHECK(m.target_velocity_rad_s == -20.0f);
    CHECK(DM_S2325_SetSpeedRadS(&m, NAN) == HAL_ERROR);
    CHECK(m.target_velocity_rad_s == -20.0f);
    CHECK(DM_S2325_SetSpeedRadS(&m, INFINITY) == HAL_ERROR);
    CHECK(m.target_velocity_rad_s == -20.0f);
    m.velocity_limit_rad_s = 5.0f;
    CHECK(DM_S2325_SetSpeedRadS(&m, 100.0f) == HAL_OK);
    CHECK(m.target_velocity_rad_s == 5.0f);
    m.velocity_limit_rad_s = -1.0f;             /* invalid -> fall back to protocol max */
    CHECK(DM_S2325_SetSpeedRadS(&m, 100.0f) == HAL_OK);
    CHECK(m.target_velocity_rad_s == 100.0f);

    /* low-level protocol clamp */
    tx_reset();
    CHECK(DM_S2325_SendSpeedFrame(&m, 500.0f) == HAL_OK);
    CHECK(FrameFloat(&g_tx[0]) == 200.0f);
    CHECK(DM_S2325_SendSpeedFrame(&m, -500.0f) == HAL_OK);
    CHECK(FrameFloat(&g_tx[1]) == -200.0f);
    CHECK(DM_S2325_SendSpeedFrame(&m, NAN) == HAL_ERROR);
    CHECK(g_tx_n == 2u);
}

static void TestFramesMatchManual(void)
{
    DM_S2325_t m;
    TxFrame *f;

    /* Manual P10 example: ID 3, 60 rpm = 6.283 rad/s -> 0x203, 56 0E C9 40
     * (the manual's float literal is 6.283, not 2*pi) */
    DM_S2325_Init(&m, &g_bus, 3u, 0x5A5u);
    tx_reset();
    CHECK(DM_S2325_SendSpeedFrame(&m, 6.283f) == HAL_OK);
    CHECK(g_tx_n == 1u);
    f = &g_tx[0];
    CHECK(f->id == 0x203u);
    CHECK(f->id_type == FDCAN_STANDARD_ID);
    CHECK(f->frame_type == FDCAN_DATA_FRAME);
    CHECK(f->fd_format == FDCAN_CLASSIC_CAN);
    CHECK(f->dlc_code == FDCAN_DLC_BYTES_4);
    CHECK(f->len == 4u);
    CHECK(f->data[0] == 0x56u && f->data[1] == 0x0Eu && f->data[2] == 0xC9u && f->data[3] == 0x40u);
    CHECK(m.tx_ok == 1u);
    CHECK(m.last_tx_id == 0x203u);
    CHECK(m.last_tx_length == 4u);
    CHECK(m.last_tx_data[2] == 0xC9u);

    /* 20 rpm on the vehicle instance ID 4: 2.093333 rad/s -> 2c f9 05 40 */
    DM_S2325_Init(&m, &g_bus, 4u, 0x5A5u);
    tx_reset();
    CHECK(DM_S2325_SendSpeedFrame(&m, 2.0933333f) == HAL_OK);
    CHECK(g_tx[0].id == 0x204u);
    CHECK(g_tx[0].data[0] == 0x2Cu && g_tx[0].data[1] == 0xF9u &&
          g_tx[0].data[2] == 0x05u && g_tx[0].data[3] == 0x40u);
    CHECK_NEAR(FrameFloat(&g_tx[0]), 2.0933333f, 1e-6);
    /* Host float is little-endian (same as Cortex-M7) */

    /* zero speed */
    CHECK(DM_S2325_SendSpeedFrame(&m, 0.0f) == HAL_OK);
    CHECK(FrameIsSpeed(&g_tx[1], 0x204u, 0.0f));

    /* CTRL_MODE=3 register write: 0x7FF, 8 bytes, 04 00 55 0A 03 00 00 00 */
    tx_reset();
    CHECK(DM_S2325_SendModeWrite(&m, 3u) == HAL_OK);
    CHECK(g_tx_n == 1u);
    CHECK(FrameIsModeWrite(&g_tx[0], 4u, 3u));
    CHECK(g_tx[0].data[0] == 0x04u && g_tx[0].data[1] == 0x00u &&
          g_tx[0].data[2] == 0x55u && g_tx[0].data[3] == 0x0Au &&
          g_tx[0].data[4] == 0x03u && g_tx[0].data[5] == 0x00u &&
          g_tx[0].data[6] == 0x00u && g_tx[0].data[7] == 0x00u);

    /* Enable / disable special frames (from the working standalone project) */
    tx_reset();
    CHECK(DM_S2325_SendEnableFrame(&m) == HAL_OK);
    CHECK(g_tx_n == 1u);
    CHECK(FrameIsSpecial(&g_tx[0], 0x204u, 0xFCu));
    CHECK(DM_S2325_SendDisableFrame(&m) == HAL_OK);
    CHECK(FrameIsSpecial(&g_tx[1], 0x204u, 0xFDu));
    CHECK(m.tx_ok == 5u);   /* 20rpm + zero + mode write + enable + disable since last Init */
}

static void TestRxFilterAndModeAck(void)
{
    DM_S2325_t m;
    FDCAN_RxHeaderTypeDef h;
    uint8_t ack[8] = {0x04u, 0x00u, 0x33u, 0x0Au, 0x03u, 0x00u, 0x00u, 0x00u};
    uint8_t data[8];

    DM_S2325_Init(&m, &g_bus, 4u, 0x5A5u);
    h = MakeHeader(0x5A5u);

    CHECK(DM_S2325_RxCallback(&m, &g_bus, &h, ack, 1000u) == DM_S2325_RX_MODE_ACK);
    CHECK(m.mode_ack_count == 1u);
    CHECK(m.mode_ack_value == 3u);
    CHECK(m.last_ack_tick == 1000u);
    CHECK(m.feedback.rx_count == 0u);      /* ack is NOT feedback */
    CHECK(m.ever_seen == 0u);
    CHECK(DM_S2325_IsOnline(&m, 1000u) == 0u);

    /* wrong bus */
    CHECK(DM_S2325_RxCallback(&m, &g_other_bus, &h, ack, 1001u) == DM_S2325_RX_NONE);
    CHECK(m.mode_ack_count == 1u);
    /* wrong MST_ID */
    h = MakeHeader(0x5A4u);
    CHECK(DM_S2325_RxCallback(&m, &g_bus, &h, ack, 1002u) == DM_S2325_RX_NONE);
    /* extended frame / FD frame / remote frame / wrong DLC */
    h = MakeHeader(0x5A5u); h.IdType = FDCAN_EXTENDED_ID;
    CHECK(DM_S2325_RxCallback(&m, &g_bus, &h, ack, 1003u) == DM_S2325_RX_NONE);
    h = MakeHeader(0x5A5u); h.FDFormat = FDCAN_FD_CAN;
    CHECK(DM_S2325_RxCallback(&m, &g_bus, &h, ack, 1004u) == DM_S2325_RX_NONE);
    h = MakeHeader(0x5A5u); h.RxFrameType = FDCAN_REMOTE_FRAME;
    CHECK(DM_S2325_RxCallback(&m, &g_bus, &h, ack, 1005u) == DM_S2325_RX_NONE);
    h = MakeHeader(0x5A5u); h.DataLength = FDCAN_DLC_BYTES_4;
    CHECK(DM_S2325_RxCallback(&m, &g_bus, &h, ack, 1006u) == DM_S2325_RX_NONE);
    CHECK(m.mode_ack_count == 1u);
    CHECK(m.feedback.rx_count == 0u);

    /* ack for another ESC_ID / wrong command / wrong RID are not mode acks.
     * Use D[0]=0x05 so these frames also fail the "feedback for this motor" low-nibble check
     * and cannot accidentally count as feedback (D[0]=0x04 would be a legal feedback frame). */
    h = MakeHeader(0x5A5u);
    data[0] = 0x05u; data[1] = 0x00u; data[2] = 0x33u; data[3] = 0x0Au;
    data[4] = 0x03u; data[5] = 0u; data[6] = 0u; data[7] = 0u;
    (void)DM_S2325_RxCallback(&m, &g_bus, &h, data, 1010u);
    data[0] = 0x05u; data[2] = 0x34u;
    (void)DM_S2325_RxCallback(&m, &g_bus, &h, data, 1011u);
    data[2] = 0x33u; data[3] = 0x0Bu;
    (void)DM_S2325_RxCallback(&m, &g_bus, &h, data, 1012u);
    CHECK(m.mode_ack_count == 1u);
    CHECK(m.ever_seen == 0u);
    CHECK(m.feedback.rx_count == 0u);

    /* a mode write that reads back a non-speed value still counts, value is kept */
    CHECK(FeedAck(&m, 1020u, 2u) == DM_S2325_RX_MODE_ACK);
    CHECK(m.mode_ack_count == 2u);
    CHECK(m.mode_ack_value == 2u);
    CHECK(m.last_ack_tick == 1020u);

    /* Ack with non-zero high CAN ID byte is not accepted as ack */
    data[0] = 0x05u; data[1] = 0x01u; data[2] = 0x33u; data[3] = 0x0Au;
    data[4] = 0x03u; data[5] = 0u; data[6] = 0u; data[7] = 0u;
    (void)DM_S2325_RxCallback(&m, &g_bus, &h, data, 1030u);
    CHECK(m.mode_ack_count == 2u);

    CHECK(m.ever_seen == 0u);
    CHECK(m.feedback.rx_count == 0u);
}

static void TestFeedbackDecode(void)
{
    DM_S2325_t m;
    DM_S2325_Feedback_t fb;
    FDCAN_RxHeaderTypeDef h;
    uint8_t data[8];

    DM_S2325_Init(&m, &g_bus, 4u, 0x5A5u);

    /* min values: status=1, id=4, pos=0, vel=0, trq=0, temps 30/40 */
    CHECK(FeedFeedback(&m, 100u, DM_S2325_ERR_ENABLED, 0u, 0u, 0u, 30u, 40u) == DM_S2325_RX_FEEDBACK);
    DM_S2325_GetFeedback(&m, &fb);
    CHECK(fb.valid == 1u);
    CHECK(fb.motor_id == 4u);
    CHECK(fb.status == DM_S2325_ERR_ENABLED);
    CHECK(fb.position_raw == 0u);
    CHECK(fb.velocity_raw == 0u);
    CHECK(fb.torque_raw == 0u);
    CHECK_NEAR(fb.position_rad, DM_S2325_P_MIN_RAD, 1e-6);
    CHECK_NEAR(fb.velocity_rad_s, DM_S2325_V_MIN_RAD_S, 1e-6);
    CHECK_NEAR(fb.torque_nm, DM_S2325_T_MIN_NM, 1e-6);
    CHECK(fb.temperature_mos_c == 30u);
    CHECK(fb.temperature_rotor_c == 40u);
    CHECK(fb.rx_count == 1u);
    CHECK(fb.last_rx_tick == 100u);
    CHECK(m.last_feedback_tick == 100u);
    CHECK(m.ever_seen == 1u);
    CHECK(DM_S2325_IsOnline(&m, 200u) == 1u);
    CHECK(DM_S2325_IsOnline(&m, 201u) == 0u);

    /* max values */
    CHECK(FeedFeedback(&m, 300u, DM_S2325_ERR_ENABLED, 65535u, 4095u, 4095u, 60u, 70u) == DM_S2325_RX_FEEDBACK);
    DM_S2325_GetFeedback(&m, &fb);
    CHECK(fb.position_raw == 65535u);
    CHECK(fb.velocity_raw == 4095u);
    CHECK(fb.torque_raw == 4095u);
    CHECK_NEAR(fb.position_rad, DM_S2325_P_MAX_RAD, 1e-6);
    CHECK_NEAR(fb.velocity_rad_s, DM_S2325_V_MAX_RAD_S, 1e-3);
    CHECK_NEAR(fb.torque_nm, DM_S2325_T_MAX_NM, 1e-4);
    CHECK(fb.rx_count == 2u);
    CHECK(fb.last_rx_tick == 300u);

    /* mid values: check linear mapping */
    CHECK(FeedFeedback(&m, 500u, 0x0Au /* overcurrent */, 32768u, 2048u, 2048u, 41u, 52u) == DM_S2325_RX_FEEDBACK);
    DM_S2325_GetFeedback(&m, &fb);
    CHECK_NEAR(fb.position_rad, -12.5 + 32768.0 * 25.0 / 65535.0, 1e-4);
    CHECK_NEAR(fb.velocity_rad_s, -200.0 + 2048.0 * 400.0 / 4095.0, 1e-3);
    CHECK_NEAR(fb.torque_nm, -10.0 + 2048.0 * 20.0 / 4095.0, 1e-4);
    CHECK(fb.status == 0x0Au);
    CHECK(fb.temperature_mos_c == 41u);
    CHECK(fb.temperature_rotor_c == 52u);
    CHECK(fb.rx_count == 3u);
    CHECK(fb.last_rx_tick == 500u);
    CHECK(strcmp(DM_S2325_ErrorString(0x0Au), "OVERCURRENT") == 0);
    CHECK(strcmp(DM_S2325_ErrorString(0x0Du), "COMM_LOST") == 0);
    CHECK(strcmp(DM_S2325_ErrorString(0x00u), "DISABLED") == 0);
    CHECK(strcmp(DM_S2325_StateString(DM_S2325_STATE_RUN), "RUN") == 0);
    CHECK(strcmp(DM_S2325_FaultString(DM_S2325_FAULT_FEEDBACK_TIMEOUT), "FEEDBACK_TIMEOUT") == 0);

    /* wrong motor id in D[0] low nibble -> ignored, no counter/timestamp change */
    MakeFeedback(data, DM_S2325_ERR_ENABLED, 5u, 0u, 0u, 0u, 0u, 0u);
    h = MakeHeader(m.master_id);
    CHECK(DM_S2325_RxCallback(&m, &g_bus, &h, data, 600u) == DM_S2325_RX_NONE);
    CHECK(m.feedback.rx_count == 3u);
    CHECK(m.last_feedback_tick == 500u);
    /* wrong MST_ID, extended, FD, remote, DLC=4 all ignored */
    MakeFeedback(data, DM_S2325_ERR_ENABLED, 4u, 0u, 0u, 0u, 0u, 0u);
    h = MakeHeader(0x5A4u);
    CHECK(DM_S2325_RxCallback(&m, &g_bus, &h, data, 601u) == DM_S2325_RX_NONE);
    h = MakeHeader(m.master_id); h.IdType = FDCAN_EXTENDED_ID;
    CHECK(DM_S2325_RxCallback(&m, &g_bus, &h, data, 602u) == DM_S2325_RX_NONE);
    h = MakeHeader(m.master_id); h.FDFormat = FDCAN_FD_CAN;
    CHECK(DM_S2325_RxCallback(&m, &g_bus, &h, data, 603u) == DM_S2325_RX_NONE);
    h = MakeHeader(m.master_id); h.RxFrameType = FDCAN_REMOTE_FRAME;
    CHECK(DM_S2325_RxCallback(&m, &g_bus, &h, data, 604u) == DM_S2325_RX_NONE);
    h = MakeHeader(m.master_id); h.DataLength = FDCAN_DLC_BYTES_4;
    CHECK(DM_S2325_RxCallback(&m, &g_bus, &h, data, 605u) == DM_S2325_RX_NONE);
    h = MakeHeader(m.master_id);
    CHECK(DM_S2325_RxCallback(&m, &g_other_bus, &h, data, 606u) == DM_S2325_RX_NONE);
    CHECK(m.feedback.rx_count == 3u);
    CHECK(m.last_feedback_tick == 500u);

    /* mode ack must not touch feedback counters or online age */
    CHECK(FeedAck(&m, 700u, 3u) == DM_S2325_RX_MODE_ACK);
    CHECK(m.feedback.rx_count == 3u);
    CHECK(m.last_feedback_tick == 500u);
    CHECK(DM_S2325_IsOnline(&m, 601u) == 0u);
}

static void TestStateMachineRampAndStop(void)
{
    DM_S2325_t m;
    uint32_t t;
    uint32_t now = 1000u;
    uint32_t start;
    float target = 2.0933333f;
    float prev;
    int monotonic = 1;
    int saw_target = 0;
    int saw_disable = 0;
    uint32_t i;

    DM_S2325_Init(&m, &g_bus, 4u, 0x5A5u);
    tx_reset();
    DM_S2325_Task(&m, 1000u);
    /* first IDLE tick at t=1000: next_mode_tick(0) already due -> zero speed + mode write */
    CHECK(g_tx_n == 2u);
    CHECK(FrameIsSpeed(&g_tx[0], 0x204u, 0.0f));
    CHECK(FrameIsModeWrite(&g_tx[1], 4u, 3u));
    CHECK(m.state == DM_S2325_STATE_IDLE);
    CHECK(m.tx_ok == 2u);
    /* ack during IDLE: counted, but state remains IDLE */
    CHECK(FeedAck(&m, 1001u, 3u) == DM_S2325_RX_MODE_ACK);
    tx_reset();
    DM_S2325_Task(&m, 1001u);
    CHECK(g_tx_n == 1u);
    CHECK(m.state == DM_S2325_STATE_IDLE);
    CHECK(m.mode_ack_count == 1u);

    /* start transition is executed by the next Task tick */
    CHECK(DM_S2325_SetSpeedRadS(&m, target) == HAL_OK);
    DM_S2325_Start(&m);
    tx_reset();
    DM_S2325_Task(&m, 1050u);
    CHECK(m.state == DM_S2325_STATE_MODE_WAIT);
    CHECK(g_tx_n == 0u);
    CHECK(m.mode_ack_mark == 1u);

    tx_reset();
    DM_S2325_Task(&m, 1051u);
    CHECK(g_tx_n == 2u);
    CHECK(FrameIsSpeed(&g_tx[0], 0x204u, 0.0f));
    CHECK(FrameIsModeWrite(&g_tx[g_tx_n - 1u], 4u, 3u));
    CHECK(m.state == DM_S2325_STATE_MODE_WAIT);

    CHECK(FeedAck(&m, 1052u, 3u) == DM_S2325_RX_MODE_ACK);
    tx_reset();
    DM_S2325_Task(&m, 1053u);
    CHECK(m.state == DM_S2325_STATE_ENABLE_WAIT);
    CHECK(g_tx_n == 1u);
    CHECK(FrameIsSpeed(&g_tx[0], 0x204u, 0.0f));
    CHECK(m.mode_confirmed == 1u);

    tx_reset();
    DM_S2325_Task(&m, 1054u);
    CHECK(g_tx_n == 2u);
    CHECK(FrameIsSpecial(&g_tx[1], 0x204u, 0xFCu));
    CHECK(m.enable_sent == 1u);

    CHECK(FeedFeedback(&m, 1055u, DM_S2325_ERR_ENABLED, 32768u, 2048u, 2048u, 30u, 40u) == DM_S2325_RX_FEEDBACK);
    tx_reset();
    DM_S2325_Task(&m, 1056u);
    CHECK(m.state == DM_S2325_STATE_RUN);
    CHECK(m.command_velocity_rad_s == 0.0f);

    /* first RUN tick: 1 ms * 10 rad/s^2 = 0.01 rad/s */
    tx_reset();
    DM_S2325_Task(&m, 1057u);
    CHECK(g_tx_n == 1u);
    CHECK_NEAR(FrameFloat(&g_tx[0]), 0.01f, 1e-5);
    CHECK_NEAR(m.command_velocity_rad_s, 0.01f, 1e-6);

    start = 1057u;
    prev = m.command_velocity_rad_s;
    for (t = start + 1u; t <= start + 400u; ++t)
    {
        if (((t - start) % 10u) == 0u)
        {
            (void)FeedFeedback(&m, t, DM_S2325_ERR_ENABLED, 32768u, 2048u, 2048u, 30u, 40u);
        }
        tx_reset();
        DM_S2325_Task(&m, t);
        if (m.state != DM_S2325_STATE_RUN) { break; }
        if (m.command_velocity_rad_s + 1e-6f < prev) { monotonic = 0; }
        prev = m.command_velocity_rad_s;
        if ((g_tx_n >= 1u) && (fabsf(FrameFloat(&g_tx[g_tx_n - 1u]) - target) < 1e-5f))
        {
            saw_target = 1;
        }
    }
    CHECK(m.state == DM_S2325_STATE_RUN);
    CHECK(monotonic == 1);
    CHECK_NEAR(m.command_velocity_rad_s, target, 1e-5);
    CHECK(saw_target == 1);
    CHECK(DM_S2325_IsOnline(&m, t - 1u) == 1u);

    /* Stop: target cleared immediately, command ramps down then disable frame + IDLE */
    now = t - 1u;
    DM_S2325_Stop(&m);
    CHECK(m.target_velocity_rad_s == 0.0f);
    CHECK(m.run_requested == 0u);
    CHECK(m.state == DM_S2325_STATE_RUN);      /* state changes on the next Task tick */
    prev = m.command_velocity_rad_s;
    monotonic = 1;
    for (t = now + 1u; (t <= now + 600u) && (m.state != DM_S2325_STATE_IDLE); ++t)
    {
        if (((t - now) % 10u) == 0u)
        {
            (void)FeedFeedback(&m, t, DM_S2325_ERR_ENABLED, 32768u, 2048u, 2048u, 30u, 40u);
        }
        tx_reset();
        DM_S2325_Task(&m, t);
        if ((m.state == DM_S2325_STATE_STOPPING) || (m.state == DM_S2325_STATE_IDLE))
        {
            if (m.command_velocity_rad_s > prev + 1e-6f) { monotonic = 0; }
        }
        prev = m.command_velocity_rad_s;
        for (i = 0u; i < g_tx_n; i++)
        {
            if (FrameIsSpecial(&g_tx[i], 0x204u, 0xFDu)) { saw_disable = 1; }
        }
    }
    CHECK(m.state == DM_S2325_STATE_IDLE);
    CHECK(saw_disable == 1);
    CHECK(monotonic == 1);
    CHECK(m.command_velocity_rad_s == 0.0f);
    CHECK(m.target_velocity_rad_s == 0.0f);

    /* IDLE tick: only zero speed (no mode write yet: next_mode_tick is 200 ms away) */
    tx_reset();
    DM_S2325_Task(&m, t);
    CHECK(m.state == DM_S2325_STATE_IDLE);
    CHECK(g_tx_n == 1u);
    CHECK(FrameIsSpeed(&g_tx[0], 0x204u, 0.0f));
}

static void TestFeedbackTimeoutAndRestart(void)
{
    DM_S2325_t m;
    uint32_t now = 3000u;
    uint32_t fb_tick;
    uint32_t fault_time;

    DM_S2325_Init(&m, &g_bus, 4u, 0x5A5u);
    DriveToRun(&m, &now, 1.5f);
    fb_tick = m.last_feedback_tick;
    CHECK(fb_tick == now - 1u);

    /* still alive at age == timeout (100 ms) */
    tx_reset();
    DM_S2325_Task(&m, fb_tick + 100u);
    CHECK(m.state == DM_S2325_STATE_RUN);

    fault_time = fb_tick + 101u;
    tx_reset();
    DM_S2325_Task(&m, fault_time);
    CHECK(m.state == DM_S2325_STATE_FAULT);
    CHECK(m.fault == DM_S2325_FAULT_FEEDBACK_TIMEOUT);
    CHECK(m.last_fault == DM_S2325_FAULT_FEEDBACK_TIMEOUT);
    CHECK(m.run_requested == 0u);
    CHECK(m.target_velocity_rad_s == 0.0f);
    CHECK(m.command_velocity_rad_s == 0.0f);
    CHECK(m.fault_count == 1u);
    CHECK(g_tx_n == 1u);
    CHECK(FrameIsSpeed(&g_tx[0], 0x204u, 0.0f));

    /* feedback comes back, but the fault stays latched and only zero speed is sent */
    now = fault_time + 1u;
    CHECK(FeedFeedback(&m, now, DM_S2325_ERR_ENABLED, 32768u, 2048u, 2048u, 30u, 40u) == DM_S2325_RX_FEEDBACK);
    tx_reset();
    DM_S2325_Task(&m, now + 1u);
    CHECK(m.state == DM_S2325_STATE_FAULT);
    CHECK(m.fault == DM_S2325_FAULT_FEEDBACK_TIMEOUT);
    CHECK(m.command_velocity_rad_s == 0.0f);
    CHECK(g_tx_n == 1u);
    CHECK(FrameIsSpeed(&g_tx[0], 0x204u, 0.0f));

    /* explicit restart goes through the full mode/enable handshake again */
    now += 2u;
    DriveToRun(&m, &now, 0.5f);
    CHECK(m.state == DM_S2325_STATE_RUN);
    CHECK(m.fault == DM_S2325_FAULT_NONE);
    CHECK(m.last_fault == DM_S2325_FAULT_FEEDBACK_TIMEOUT);
    CHECK(m.fault_count == 1u);
    CHECK(m.run_requested == 1u);
}

static void TestDriverErrorFault(void)
{
    DM_S2325_t m;
    uint32_t now = 4000u;

    DM_S2325_Init(&m, &g_bus, 4u, 0x5A5u);
    DriveToRun(&m, &now, 1.0f);

    /* overcurrent status from the driver while RUN */
    CHECK(FeedFeedback(&m, now + 1u, DM_S2325_ERR_OVERCURRENT, 32768u, 2048u, 2048u, 50u, 60u) == DM_S2325_RX_FEEDBACK);
    tx_reset();
    DM_S2325_Task(&m, now + 2u);
    CHECK(m.state == DM_S2325_STATE_FAULT);
    CHECK(m.fault == DM_S2325_FAULT_DRIVER_ERROR);
    CHECK(m.target_velocity_rad_s == 0.0f);
    CHECK(m.fault_count == 1u);
    CHECK(g_tx_n == 1u);
    CHECK(FrameIsSpeed(&g_tx[0], 0x204u, 0.0f));

    /* fresh enabled feedback does not auto-restart */
    CHECK(FeedFeedback(&m, now + 3u, DM_S2325_ERR_ENABLED, 32768u, 2048u, 2048u, 30u, 40u) == DM_S2325_RX_FEEDBACK);
    tx_reset();
    DM_S2325_Task(&m, now + 4u);
    CHECK(m.state == DM_S2325_STATE_FAULT);
    CHECK(g_tx_n == 1u);

    /* driver dropping enable (status=0) while RUN is also a driver fault */
    now += 5u;
    DriveToRun(&m, &now, 1.0f);
    CHECK(FeedFeedback(&m, now + 1u, DM_S2325_ERR_DISABLED, 32768u, 2048u, 2048u, 30u, 40u) == DM_S2325_RX_FEEDBACK);
    tx_reset();
    DM_S2325_Task(&m, now + 2u);
    CHECK(m.state == DM_S2325_STATE_FAULT);
    CHECK(m.fault == DM_S2325_FAULT_DRIVER_ERROR);
    CHECK(m.fault_count == 2u);
    CHECK(g_tx_n == 1u);
    CHECK(FrameIsSpeed(&g_tx[0], 0x204u, 0.0f));
}

static void TestModeAndEnableTimeouts(void)
{
    DM_S2325_t m;
    uint32_t t;
    uint32_t t0;

    /* ---- mode ack timeout ---- */
    DM_S2325_Init(&m, &g_bus, 4u, 0x5A5u);
    tx_reset();
    CHECK(DM_S2325_SetSpeedRadS(&m, 1.0f) == HAL_OK);
    DM_S2325_Start(&m);
    t0 = 5000u;
    DM_S2325_Task(&m, t0);
    CHECK(m.state == DM_S2325_STATE_MODE_WAIT);
    for (t = t0 + 1u; t < t0 + DM_S2325_MODE_TIMEOUT_MS; ++t)
    {
        DM_S2325_Task(&m, t);
        if (m.state != DM_S2325_STATE_MODE_WAIT) { break; }
    }
    CHECK(m.state == DM_S2325_STATE_MODE_WAIT);
    tx_reset();
    DM_S2325_Task(&m, t0 + DM_S2325_MODE_TIMEOUT_MS);
    CHECK(m.state == DM_S2325_STATE_FAULT);
    CHECK(m.fault == DM_S2325_FAULT_MODE_TIMEOUT);
    CHECK(m.fault_count == 1u);
    /* MODE_WAIT sends its polling zero-speed frame, then Fault() sends another */
    CHECK(g_tx_n == 2u);
    CHECK(FrameIsSpeed(&g_tx[0], 0x204u, 0.0f));
    CHECK(FrameIsSpeed(&g_tx[1], 0x204u, 0.0f));

    /* wrong ack value does not advance the state machine and still times out */
    DM_S2325_Init(&m, &g_bus, 4u, 0x5A5u);
    tx_reset();
    CHECK(DM_S2325_SetSpeedRadS(&m, 1.0f) == HAL_OK);
    DM_S2325_Start(&m);
    t0 = 5500u;
    DM_S2325_Task(&m, t0);
    DM_S2325_Task(&m, t0 + 1u);
    CHECK(FeedAck(&m, t0 + 2u, 2u) == DM_S2325_RX_MODE_ACK);
    DM_S2325_Task(&m, t0 + 3u);
    CHECK(m.state == DM_S2325_STATE_MODE_WAIT);
    DM_S2325_Task(&m, t0 + DM_S2325_MODE_TIMEOUT_MS);
    CHECK(m.state == DM_S2325_STATE_FAULT);
    CHECK(m.fault == DM_S2325_FAULT_MODE_TIMEOUT);

    /* ---- enable status timeout ---- */
    DM_S2325_Init(&m, &g_bus, 4u, 0x5A5u);
    tx_reset();
    CHECK(DM_S2325_SetSpeedRadS(&m, 1.0f) == HAL_OK);
    DM_S2325_Start(&m);
    t0 = 6000u;
    DM_S2325_Task(&m, t0);               /* -> MODE_WAIT, state_tick=t0 */
    DM_S2325_Task(&m, t0 + 1u);          /* zero speed + mode write */
    CHECK(FeedAck(&m, t0 + 2u, 3u) == DM_S2325_RX_MODE_ACK);
    DM_S2325_Task(&m, t0 + 3u);          /* -> ENABLE_WAIT, state_tick=t0+3 */
    CHECK(m.state == DM_S2325_STATE_ENABLE_WAIT);
    for (t = t0 + 4u; t < t0 + 3u + DM_S2325_ENABLE_TIMEOUT_MS; ++t)
    {
        DM_S2325_Task(&m, t);
        if (m.state != DM_S2325_STATE_ENABLE_WAIT) { break; }
    }
    CHECK(m.state == DM_S2325_STATE_ENABLE_WAIT);
    CHECK(m.enable_sent == 1u);
    tx_reset();
    DM_S2325_Task(&m, t0 + 3u + DM_S2325_ENABLE_TIMEOUT_MS);
    CHECK(m.state == DM_S2325_STATE_FAULT);
    CHECK(m.fault == DM_S2325_FAULT_ENABLE_TIMEOUT);
    CHECK(g_tx_n == 2u);
    CHECK(FrameIsSpeed(&g_tx[0], 0x204u, 0.0f));
    CHECK(FrameIsSpeed(&g_tx[1], 0x204u, 0.0f));

    /* Stop issued during ENABLE_WAIT must fall back to IDLE without faulting */
    DM_S2325_Init(&m, &g_bus, 4u, 0x5A5u);
    tx_reset();
    CHECK(DM_S2325_SetSpeedRadS(&m, 1.0f) == HAL_OK);
    DM_S2325_Start(&m);
    t0 = 6500u;
    DM_S2325_Task(&m, t0);
    DM_S2325_Task(&m, t0 + 1u);
    CHECK(FeedAck(&m, t0 + 2u, 3u) == DM_S2325_RX_MODE_ACK);
    DM_S2325_Task(&m, t0 + 3u);
    CHECK(m.state == DM_S2325_STATE_ENABLE_WAIT);
    DM_S2325_Stop(&m);
    tx_reset();
    DM_S2325_Task(&m, t0 + 4u);
    CHECK(m.state == DM_S2325_STATE_STOPPING);
    DM_S2325_Task(&m, t0 + 5u);
    CHECK(m.state == DM_S2325_STATE_IDLE);
    CHECK(m.fault == DM_S2325_FAULT_NONE);
    CHECK(m.target_velocity_rad_s == 0.0f);
}

static void TestTxBackpressure(void)
{
    DM_S2325_t m;
    uint32_t t;

    DM_S2325_Init(&m, &g_bus, 4u, 0x5A5u);
    tx_reset();
    g_free_level = 0u;
    CHECK(DM_S2325_SendSpeedFrame(&m, 1.0f) == HAL_BUSY);
    CHECK(g_tx_n == 0u);
    CHECK(m.tx_busy == 1u);
    CHECK(m.tx_ok == 0u);
    CHECK(m.tx_fail == 0u);
    CHECK(m.last_tx_id == 0x204u);
    CHECK(m.last_tx_length == 4u);

    g_free_level = 3u;
    g_fail_next = 1u;
    CHECK(DM_S2325_SendSpeedFrame(&m, 1.0f) == HAL_ERROR);
    CHECK(g_tx_n == 0u);
    CHECK(m.tx_fail == 1u);
    CHECK(DM_S2325_SendSpeedFrame(&m, 1.0f) == HAL_OK);
    CHECK(g_tx_n == 1u);
    CHECK(m.tx_ok == 1u);

    /* state machine under FIFO full: no TX, counters explain it, same state next tick */
    DM_S2325_Init(&m, &g_bus, 4u, 0x5A5u);
    tx_reset();
    CHECK(DM_S2325_SetSpeedRadS(&m, 1.0f) == HAL_OK);
    DM_S2325_Start(&m);
    t = 7000u;
    DM_S2325_Task(&m, t);                 /* -> MODE_WAIT */
    g_free_level = 0u;
    DM_S2325_Task(&m, t + 1u);            /* zero speed busy + mode write busy */
    CHECK(g_tx_n == 0u);
    CHECK(m.state == DM_S2325_STATE_MODE_WAIT);
    CHECK(m.tx_busy == 2u);

    g_free_level = 3u;
    DM_S2325_Task(&m, t + 2u);            /* both go out now */
    CHECK(g_tx_n == 2u);
    CHECK(FrameIsSpeed(&g_tx[0], 0x204u, 0.0f));
    CHECK(FrameIsModeWrite(&g_tx[1], 4u, 3u));
    CHECK(m.state == DM_S2325_STATE_MODE_WAIT);
    CHECK(m.tx_ok == 2u);
}

static void TestTelemetryFormat(void)
{
    DM_S2325_t m;
    uint32_t now = 8000u;
    char buf[256];
    char small[32];
    char cmd_expect[32];
    uint32_t n;

    DM_S2325_Init(&m, &g_bus, 4u, 0x5A5u);
    DriveToRun(&m, &now, 2.0933333f);
    /* run a few ticks so command is non-zero */
    tx_reset();
    DM_S2325_Task(&m, now + 1u);
    CHECK(FeedFeedback(&m, now + 2u, DM_S2325_ERR_ENABLED, 32768u, 2048u, 2048u, 30u, 40u) == DM_S2325_RX_FEEDBACK);

    memset(buf, 'x', sizeof(buf));
    n = DM_S2325_FormatTelemetry(&m, now + 2u, buf, (uint32_t)sizeof(buf));
    CHECK(n > 0u);
    CHECK(strlen(buf) == (size_t)n);
    CHECK(strncmp(buf, "S2325 t=", 8u) == 0);
    CHECK(strstr(buf, ",st=3,") != NULL);
    CHECK(strstr(buf, ",V=2093,") != NULL);
    (void)snprintf(cmd_expect, sizeof(cmd_expect), ",cmd=%d,",
                   (int)(m.command_velocity_rad_s * 1000.0f));
    CHECK(strstr(buf, cmd_expect) != NULL);
    CHECK(strstr(buf, ",on=1,") != NULL);
    CHECK(strstr(buf, ",en=1,") != NULL);
    CHECK(strstr(buf, ",err=1,") != NULL);
    CHECK(strstr(buf, ",ma=1,") != NULL);
    CHECK(strstr(buf, ",mv=3,") != NULL);
    CHECK(strstr(buf, ",tm=30,") != NULL);
    CHECK(strstr(buf, ",tr=40,") != NULL);
    CHECK(strstr(buf, ",age=0\r\n") != NULL);
    CHECK(strstr(buf, ",fault=0,") != NULL);
    CHECK(buf[n - 2u] == '\r' && buf[n - 1u] == '\n');
    CHECK(buf[n] == '\0');

    /* too small buffer, NULL buffer, NULL handle */
    memset(small, 'x', sizeof(small));
    CHECK(DM_S2325_FormatTelemetry(&m, now + 2u, small, (uint32_t)sizeof(small)) == 0u);
    CHECK(small[0] == '\0');
    CHECK(DM_S2325_FormatTelemetry(&m, now + 2u, NULL, 100u) == 0u);
    CHECK(DM_S2325_FormatTelemetry(NULL, now + 2u, buf, (uint32_t)sizeof(buf)) == 0u);
    CHECK(DM_S2325_FormatTelemetry(&m, now + 2u, buf, 1u) == 0u);
    CHECK(buf[0] == '\0');
}

int main(void)
{
    struct
    {
        const char *name;
        void (*fn)(void);
    } tests[] =
    {
        { "init_and_config", TestInitAndConfig },
        { "frames_match_manual", TestFramesMatchManual },
        { "rx_filter_and_mode_ack", TestRxFilterAndModeAck },
        { "feedback_decode", TestFeedbackDecode },
        { "state_machine_ramp_and_stop", TestStateMachineRampAndStop },
        { "feedback_timeout_and_restart", TestFeedbackTimeoutAndRestart },
        { "driver_error_fault", TestDriverErrorFault },
        { "mode_and_enable_timeouts", TestModeAndEnableTimeouts },
        { "tx_backpressure", TestTxBackpressure },
        { "telemetry_format", TestTelemetryFormat }
    };
    size_t i;

    for (i = 0u; i < sizeof(tests) / sizeof(tests[0]); i++)
    {
        int before = g_failures;
        tests[i].fn();
        printf("[%s] %s\n", (g_failures == before) ? "PASS" : "FAIL", tests[i].name);
    }
    printf("\n%d checks, %d failures\n", g_checks, g_failures);
    return (g_failures == 0) ? 0 : 1;
}
