#ifndef POSE_LINK_TEST_STUB_MAIN_H
#define POSE_LINK_TEST_STUB_MAIN_H

/* 只给 tests/test_pose_link.c 编译 bsp/chassis/radar.c 用的最小 HAL 替身。 */
#include <stdint.h>

typedef struct
{
    int unused;
} UART_HandleTypeDef;

static inline int HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart,
                                        uint8_t *pData, uint16_t Size)
{
    (void)huart;
    (void)pData;
    (void)Size;
    return 0;
}

#endif
