/* Host-side test stub for the small subset of STM32H7 HAL FDCAN used by DM_S2325.c.
 * It is ONLY for tests/ and must never be on the firmware include path. */
#ifndef DM_S2325_TEST_STUB_FDCAN_H
#define DM_S2325_TEST_STUB_FDCAN_H

#include <stdint.h>

typedef enum
{
    HAL_OK = 0x00U,
    HAL_ERROR = 0x01U,
    HAL_BUSY = 0x02U,
    HAL_TIMEOUT = 0x03U
} HAL_StatusTypeDef;

typedef struct
{
    uint32_t unused;
} FDCAN_HandleTypeDef;

typedef struct
{
    uint32_t Identifier;
    uint32_t IdType;
    uint32_t TxFrameType;
    uint32_t DataLength;
    uint32_t ErrorStateIndicator;
    uint32_t BitRateSwitch;
    uint32_t FDFormat;
    uint32_t TxEventFifoControl;
    uint32_t MessageMarker;
} FDCAN_TxHeaderTypeDef;

typedef struct
{
    uint32_t Identifier;
    uint32_t IdType;
    uint32_t RxFrameType;
    uint32_t DataLength;
    uint32_t ErrorStateIndicator;
    uint32_t BitRateSwitch;
    uint32_t FDFormat;
    uint32_t RxTimestamp;
    uint32_t FilterIndex;
    uint32_t IsFilterMatchingFrame;
} FDCAN_RxHeaderTypeDef;

#define FDCAN_STANDARD_ID  0x00000000U
#define FDCAN_EXTENDED_ID  0x40000000U
#define FDCAN_DATA_FRAME   0x00000000U
#define FDCAN_REMOTE_FRAME 0x20000000U
#define FDCAN_DLC_BYTES_4  0x00000004U
#define FDCAN_DLC_BYTES_8  0x00000008U
#define FDCAN_CLASSIC_CAN  0x00000000U
#define FDCAN_FD_CAN       0x00200000U
#define FDCAN_ESI_ACTIVE   0x00000000U
#define FDCAN_BRS_OFF      0x00000000U
#define FDCAN_NO_TX_EVENTS 0x00000000U

uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *hfdcan);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *hfdcan,
                                                const FDCAN_TxHeaderTypeDef *pTxHeader,
                                                const uint8_t *pTxData);

/* Host stand-ins for CMSIS intrinsics used by DM_S2325_GetFeedback(). */
static inline uint32_t __get_PRIMASK(void) { return 0u; }
static inline void __disable_irq(void) { }
static inline void __set_PRIMASK(uint32_t primask) { (void)primask; }

#endif /* DM_S2325_TEST_STUB_FDCAN_H */
