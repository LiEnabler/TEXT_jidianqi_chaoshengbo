/**
 ******************************************************************************
 * @file    tf_mini_s.h
 * @brief   TF Mini-S (Benewake) LiDAR driver header
 * @author  User
 * @date    2026-06-08
 *
 * @details Modular driver for Benewake TF Mini-S LiDAR sensor.
 *          Uses UART interrupt reception + state machine parsing.
 *          Communication: USART3 (PB10/PB11), output via USART1 (PA9/PA10).
 ******************************************************************************
 */

#ifndef __TF_MINI_S_H__
#define __TF_MINI_S_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Exported types ------------------------------------------------------------*/

/** @brief TF Mini-S parsed data frame */
typedef struct
{
    uint16_t distance_cm;   /**< Distance in centimeters */
    uint16_t strength;      /**< Signal strength */
    uint8_t  quality;       /**< Original signal quality (reserved byte) */
} TF_Mini_S_Frame_t;

/* Exported functions prototypes ---------------------------------------------*/

/**
 * @brief  Initialize the TF Mini-S driver.
 * @note   Must be called after MX_USART3_UART_Init().
 *         Starts UART interrupt reception of the first byte.
 */
void TF_Mini_S_Init(void);

/**
 * @brief  Check if a new valid frame has been received.
 * @retval 1 if a new frame is available, 0 otherwise.
 */
uint8_t TF_Mini_S_NewFrameAvailable(void);

/**
 * @brief  Retrieve the latest received frame data.
 * @note   Reads the most recent valid frame. Call only when
 *         TF_Mini_S_NewFrameAvailable() returns 1.
 * @param  frame: pointer to a TF_Mini_S_Frame_t structure to fill.
 */
void TF_Mini_S_GetFrame(TF_Mini_S_Frame_t *frame);

/**
 * @brief  Feed one received byte into the frame parser.
 * @note   Called from UART RX interrupt callback (HAL_UART_RxCpltCallback).
 * @param  byte: received byte from UART.
 */
void TF_Mini_S_FeedByte(uint8_t byte);

#ifdef __cplusplus
}
#endif

#endif /* __TF_MINI_S_H__ */
