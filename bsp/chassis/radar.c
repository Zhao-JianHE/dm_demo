#include "radar.h"

static uint8_t Ccr_Check(uint8_t *message, uint8_t start_index, uint8_t len);

/* 给小电脑回包用的静态缓冲（DMA 发送期间必须一直有效，不能用局部变量） */
static uint8_t s_nuc_reply_buf[NUC_REPLY_LEN];

/* 调试用计数 */
volatile uint32_t nuc_reply_cnt = 0;
volatile int16_t  nuc_reply_value = 0;

/* 发一个 int16 值给小电脑：AA lo hi sum BB
 * 用非阻塞 DMA；如果上一次还没发完（UART 忙）就丢掉这一包，不阻塞中断 */
void Radar_SendValue(UART_HandleTypeDef *huart, int16_t value)
{
    s_nuc_reply_buf[0] = NUC_REPLY_HEAD;
    s_nuc_reply_buf[1] = (uint8_t)((uint16_t)value & 0x00FFu);
    s_nuc_reply_buf[2] = (uint8_t)(((uint16_t)value >> 8) & 0x00FFu);
    s_nuc_reply_buf[3] = (uint8_t)(s_nuc_reply_buf[1] + s_nuc_reply_buf[2]);
    s_nuc_reply_buf[4] = NUC_REPLY_TAIL;

    (void)HAL_UART_Transmit_DMA(huart, s_nuc_reply_buf, NUC_REPLY_LEN);
}

typedef union
{
    float f;
    uint8_t u8[4];
}F_U8;


/* 解析一帧 30 字节指令；返回 1 = 帧头/帧尾/校验全部合法并已更新 radar，0 = 丢弃 */
uint8_t Radar_Data_Process(Radar_HandleTypeDef *radar, uint8_t *pdata)
{
    F_U8 x;
    F_U8 y;
    F_U8 z;
    F_U8 translation_distance;
    F_U8 high_err;
    F_U8 front_err;

     if(pdata[0] == 0xFF && pdata[29] == 0xFE)
    {
        if(Ccr_Check(pdata, 1, 27) == pdata[28])
        {
            x.u8[0] = pdata[1];
            x.u8[1] = pdata[2];
            x.u8[2] = pdata[3];
            x.u8[3] = pdata[4];

            y.u8[0] = pdata[5];
            y.u8[1] = pdata[6];
            y.u8[2] = pdata[7];
            y.u8[3] = pdata[8];

            z.u8[0] = pdata[9];
            z.u8[1] = pdata[10];
            z.u8[2] = pdata[11];
            z.u8[3] = pdata[12];

            translation_distance.u8[0] = pdata[13];
            translation_distance.u8[1] = pdata[14];
            translation_distance.u8[2] = pdata[15];
            translation_distance.u8[3] = pdata[16];

            high_err.u8[0] = pdata[17];
            high_err.u8[1] = pdata[18];
            high_err.u8[2] = pdata[19];
            high_err.u8[3] = pdata[20];

            front_err.u8[0] = pdata[21];
            front_err.u8[1] = pdata[22];
            front_err.u8[2] = pdata[23];
            front_err.u8[3] = pdata[24];

            radar->x = x.f;
            radar->y = y.f;
            radar->z = z.f;
            radar->high_err = high_err.f / 1000.0f;
            radar->front_err = front_err.f / 1000.0f;
			radar->translation_distance = translation_distance.f / 1000.0f;
            radar->route_flag = pdata[25];
            radar->transmit_block_flag = pdata[26];
            radar->error_flag = pdata[27];

            return 1u;
        }

    }

    return 0u;
}

static float PoseLink_ReadFloat(const uint8_t *p)
{
    F_U8 v;
    v.u8[0] = p[0];
    v.u8[1] = p[1];
    v.u8[2] = p[2];
    v.u8[3] = p[3];
    return v.f;
}

uint8_t PoseLink_Data_Process(PoseLink_Frame *out, const uint8_t *pdata, uint16_t len)
{
    uint8_t sum = 0u;
    uint16_t i;

    if (out == NULL || pdata == NULL || len != POSE_LINK_FRAME_LEN)
    {
        return 0u;
    }
    if (pdata[0] != POSE_LINK_HEAD || pdata[37] != POSE_LINK_TAIL)
    {
        return 0u;
    }
    for (i = 1u; i <= 35u; i++)
    {
        sum = (uint8_t)(sum + pdata[i]);
    }
    if (sum != pdata[36] || pdata[35] != POSE_LINK_VERSION)
    {
        return 0u;
    }

    out->xg = PoseLink_ReadFloat(&pdata[1]);
    out->yg = PoseLink_ReadFloat(&pdata[5]);
    out->theta_g = PoseLink_ReadFloat(&pdata[9]);
    out->x = PoseLink_ReadFloat(&pdata[13]);
    out->y = PoseLink_ReadFloat(&pdata[17]);
    out->theta = PoseLink_ReadFloat(&pdata[21]);
    out->linear_speed = PoseLink_ReadFloat(&pdata[25]);
    out->omega = PoseLink_ReadFloat(&pdata[29]);
    out->flags = pdata[33];
    out->seq = pdata[34];
    return 1u;
}

static uint8_t Ccr_Check(uint8_t *message, uint8_t start_index, uint8_t len)
{
    uint8_t ccr = 0;
    for (int i = start_index; i < start_index + len; i++)
    {
        ccr += message[i];
    }
    return ccr;
}
