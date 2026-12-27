#ifndef POSE_SERVO_APP_H
#define POSE_SERVO_APP_H

/**
 * @file pose_servo_app.h
 * @brief 位置伺服状态机的底盘适配层（0xFC 位置帧 → PoseServo → 30B 执行器量）。
 *
 * 只由 App_SBUS_Chassis 每 2 ms 调用一次。没有收到过位置帧时本层完全不介入，
 * 原来的遥控器 / 小电脑速度帧 / 航向逻辑保持原样。
 */

#include <stdint.h>
#include "chassis.h"
#include "pose_servo.h"

typedef struct
{
    uint8_t session_active;       /* 1 = 当前由位置伺服接管底盘 */
    uint8_t frame_fresh;          /* 最近一帧是否在超时窗口内 */
    uint8_t fault;
    uint8_t state;                /* PoseServoState */
    uint32_t rx_count;            /* 累计收到的合法 0xFC 帧数 */
    uint32_t last_rx_ms;
    uint32_t completed_count;     /* SETTLE 稳定完成次数 */
    uint32_t abort_count;         /* 进入 ABORT 的次数（含重复） */

    float x, y, theta;            /* 最近一帧定位 */
    float target_x, target_y, target_theta;
    float d, alpha, e_theta;      /* 状态机最近一拍误差 */
    float vx, vy, omega;          /* 状态机输出的车体系速度（物理量，不是摇杆） */
} PoseServoTelemetry;

extern volatile PoseServoTelemetry pose_servo_tel;

void PoseServo_AppInit(uint32_t now_ms);

/**
 * @brief 每 2 ms 调一次。返回 1 = 位置伺服接管本拍底盘（调用方跳过手动/旧速度来源，
 *        并用 PoseServo_AppWheelScale 的轮速倍率发 CAN）；返回 0 = 未接管（旧逻辑照常）。
 *
 * 接管期间本函数已经写好 chassis->input_world_velocity / planning_velocity / stop_flag，
 * 调用方只需照常调用 Chassis_Control(&chassis, mid_speed, 0)。
 */
uint8_t PoseServo_AppStep(uint32_t now_ms, Chassis_Data *chassis);

/** 位置伺服接管时的轮速倍率：固定用标定时的快档倍率，避免遥控器档位改变闭环增益。 */
float PoseServo_AppWheelScale(void);

#endif /* POSE_SERVO_APP_H */
