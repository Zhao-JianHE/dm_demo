#ifndef RADAR_H
#define RADAR_H

#include "main.h"



typedef struct
{
    float x;
    float y;
    float z;

    float translation_distance;                     //当前对接差的距离 单位m
    float high_err;                                 //对接高度误差
    float front_err;                                //对接前后误差

    uint8_t error_flag;                                //错误标志位
    uint8_t route_flag;                                 //路径标志位
    uint8_t transmit_block_flag;                      //递块标志位

    uint8_t data_flag;                              //数据是否丢失标志位  串口一直收不到则置1
    uint8_t nuc_flag;                   //是否给小电脑发送数据标志位

}Radar_HandleTypeDef;





/*==============================================================================
 * "小电脑"（上位机）串口协议：30 字节/帧
 *   [0]=0xFF 包头，[1..27] 数据，[28]=校验和([1..27] 求和取低8位)，[29]=0xFE 包尾
 *============================================================================*/
#define RADAR_HEAD              0xFFu
#define RADAR_TAIL              0xFEu
#define RADAR_FRAME_LEN         30u

/* 检测到包头后回给"小电脑"的值：AA <值低字节> <值高字节> <校验和> BB（5 字节）
 * 值 = 收到的包计数（自增，方便对面看连通性）；想发固定值把下面改成非 0 */
#define NUC_REPLY_FIXED_VALUE   0
#define NUC_REPLY_HEAD          0xAAu
#define NUC_REPLY_TAIL          0xBBu
#define NUC_REPLY_LEN           5u

/*==============================================================================
 * 新增“位置伺服帧”（上位机 -> 底盘），与旧 30 字节速度帧并存，固定 38 字节：
 *   [0]      0xFC  帧头（旧帧仍然是 0xFF）
 *   [1..32]  8 个 float 小端：
 *            xg, yg, theta_g, x, y, theta, linear_speed, omega
 *            目标 x/y/航向、当前定位 x/y/航向、实测线速度模长、实测角速度
 *   [33]     flags：bit0 ENABLE / bit1 REARM / bit2 START / bit3 OBSTACLE / bit4 ESTOP
 *   [34]     seq：帧序号（仅诊断；模块用接收计数当 sample_id）
 *   [35]     version = 1
 *   [36]     CHECKSUM = sum([1..35]) & 0xFF
 *   [37]     0xFE  帧尾
 * 单位：位置 m，角度 rad（逆时针为正），线速度 m/s，角速度 rad/s。
 * 详见 doc/底盘位置伺服帧_v1.0.md 与 app/pose_servo.h。
 *============================================================================*/
#define POSE_LINK_FRAME_LEN     38u
#define POSE_LINK_HEAD          0xFCu
#define POSE_LINK_TAIL          0xFEu
#define POSE_LINK_VERSION       1u

#define POSE_LINK_FLAG_ENABLE   0x01u   /* 1=位置伺服会话保持；清 0=请求退出 */
#define POSE_LINK_FLAG_REARM    0x02u   /* 上升沿：ABORT -> LOCK，清故障锁存 */
#define POSE_LINK_FLAG_START    0x04u   /* 上升沿：LOCK 里提交本帧的 (xg, yg, theta_g) */
#define POSE_LINK_FLAG_OBSTACLE 0x08u   /* 1=有障碍，ABORT */
#define POSE_LINK_FLAG_ESTOP    0x10u   /* 1=急停，ABORT */

typedef struct PoseLink_Frame_s
{
    float xg;
    float yg;
    float theta_g;
    float x;
    float y;
    float theta;
    float linear_speed;
    float omega;
    uint8_t flags;
    uint8_t seq;
} PoseLink_Frame;

/* 解析一帧 38 字节位置伺服帧；返回 1 = 长度/帧头/帧尾/版本/校验全过并已填 out */
uint8_t PoseLink_Data_Process(PoseLink_Frame *out, const uint8_t *pdata, uint16_t len);

/* 解析一帧 30 字节指令；返回 1 = 帧头/帧尾/校验全部合法并已更新 radar，0 = 丢弃 */
uint8_t Radar_Data_Process(Radar_HandleTypeDef *radar, uint8_t *pdata);

/* 给"小电脑"回一个 int16 值（非阻塞 DMA 发送，5 字节） */
void Radar_SendValue(UART_HandleTypeDef *huart, int16_t value);

/* 调试用：检测到包头的次数 / 最近一次回出去的值 */
extern volatile uint32_t nuc_reply_cnt;
extern volatile int16_t  nuc_reply_value;



#endif
