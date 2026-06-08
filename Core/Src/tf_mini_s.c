/**
 ******************************************************************************
 * @file    tf_mini_s.c
 * @brief   TF Mini-S (Benewake) LiDAR driver implementation
 * @author  User
 * @date    2026-06-08
 *
 * @details State-machine based frame parser for TF Mini-S LiDAR.
 *
 *          Frame format (9 bytes total):
 *            Byte0: 0x59  (Header 1)
 *            Byte1: 0x59  (Header 2)
 *            Byte2: Dist_L    (distance low byte)
 *            Byte3: Dist_H    (distance high byte)
 *            Byte4: Strength_L
 *            Byte5: Strength_H
 *            Byte6: Reserved
 *            Byte7: Signal quality
 *            Byte8: Checksum  (lower 8 bits of sum of bytes 0~7)
 *
 *          Distance (cm) = Dist_L + Dist_H * 256
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "tf_mini_s.h"
#include "usart.h"

/* Private defines -----------------------------------------------------------*/
#define TF_FRAME_HEADER      0x59U   /**< Frame header byte value */
#define TF_FRAME_LENGTH         9U   /**< Total bytes in one frame */
#define TF_HEADER_COUNT         2U   /**< Number of header bytes */

/* Private types -------------------------------------------------------------*/

/** @brief Frame parser state machine states */
typedef enum
{
    TF_STATE_HEADER1 = 0,   /**< Searching for first 0x59 */
    TF_STATE_HEADER2,       /**< Searching for second 0x59 */
    TF_STATE_DATA           /**< Collecting remaining 7 data bytes */
} TF_Parser_State_t;

/* Private variables ---------------------------------------------------------*/
static TF_Parser_State_t parser_state   = TF_STATE_HEADER1;
static uint8_t           data_index     = 0;
static uint8_t           rx_buffer[TF_FRAME_LENGTH]; /**< Full 9-byte frame buffer */
static TF_Mini_S_Frame_t valid_frame    = {0, 0, 0};
static uint8_t           new_frame_flag = 0;

/** @brief Single-byte buffer used by HAL_UART_Receive_IT */
static uint8_t tf_rx_byte = 0;

/* Private function prototypes -----------------------------------------------*/
static uint8_t TF_Mini_S_ValidateChecksum(const uint8_t *buf);

/* ---------------------------------------------------------------------------*/
/*                         Exported Functions                                 */
/* ---------------------------------------------------------------------------*/

/**
 * @brief  Initialize TF Mini-S driver.
 * @note   Resets state machine and starts UART2 interrupt reception.
 */
void TF_Mini_S_Init(void)
{
    parser_state   = TF_STATE_HEADER1;
    data_index     = 0;
    new_frame_flag = 0;

    /* Enable USART3 interrupt in NVIC */
    HAL_NVIC_SetPriority(USART3_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);

    /* Kick off interrupt-driven byte reception on USART3 */
    HAL_UART_Receive_IT(&huart3, &tf_rx_byte, 1);
}

/**
 * @brief  Check if a new valid frame has been received since last read.
 * @retval 1 = new frame available, 0 = no new frame.
 */
uint8_t TF_Mini_S_NewFrameAvailable(void)
{
    return new_frame_flag;
}

/**
 * @brief  Retrieve the most recent valid frame.
 * @note   Clears the new-frame flag after copying data.
 * @param  frame: [out] pointer to user-allocated TF_Mini_S_Frame_t.
 */
void TF_Mini_S_GetFrame(TF_Mini_S_Frame_t *frame)
{
    if (frame != NULL)
    {
        frame->distance_cm = valid_frame.distance_cm;
        frame->strength    = valid_frame.strength;
        frame->quality     = valid_frame.quality;
    }
    new_frame_flag = 0;
}

/**
 * @brief  Feed one received byte into the frame parser.
 * @note   Called from HAL_UART_RxCpltCallback for every byte received on USART3.
 *         Re-arms the UART interrupt for the next byte.
 * @param  byte: the received byte.
 */
void TF_Mini_S_FeedByte(uint8_t byte)
{
    switch (parser_state)
    {
        /* ---------------------------------------------------------------- */
        case TF_STATE_HEADER1:
            if (byte == TF_FRAME_HEADER)
            {
                rx_buffer[0] = byte;
                parser_state  = TF_STATE_HEADER2;
            }
            /* Non-header byte: stay in HEADER1, discard */
            break;

        /* ---------------------------------------------------------------- */
        case TF_STATE_HEADER2:
            if (byte == TF_FRAME_HEADER)
            {
                rx_buffer[1] = byte;
                data_index   = TF_HEADER_COUNT;   /* Next write at index 2 */
                parser_state = TF_STATE_DATA;
            }
            else
            {
                /* Not a valid second header.
                 * Check if this byte itself is a new first header,
                 * in case of sync loss within a partial frame. */
                parser_state = TF_STATE_HEADER1;
                if (byte == TF_FRAME_HEADER)
                {
                    rx_buffer[0] = byte;
                    parser_state  = TF_STATE_HEADER2;
                }
            }
            break;

        /* ---------------------------------------------------------------- */
        case TF_STATE_DATA:
            rx_buffer[data_index] = byte;
            data_index++;

            /* Full frame received when all 9 bytes are collected */
            if (data_index >= TF_FRAME_LENGTH)
            {
                if (TF_Mini_S_ValidateChecksum(rx_buffer))
                {
                    /* Extract distance: Dist_L | (Dist_H << 8) */
                    valid_frame.distance_cm = (uint16_t)rx_buffer[2]
                                            | ((uint16_t)rx_buffer[3] << 8);
                    /* Extract signal strength */
                    valid_frame.strength    = (uint16_t)rx_buffer[4]
                                            | ((uint16_t)rx_buffer[5] << 8);
                    /* Original signal quality (byte 7) */
                    valid_frame.quality     = rx_buffer[7];

                    new_frame_flag = 1;
                }
                /* Checksum failed → frame silently discarded */

                /* Reset parser for the next frame */
                parser_state = TF_STATE_HEADER1;
                data_index   = 0;
            }
            break;

        /* ---------------------------------------------------------------- */
        default:
            /* Safety: reset to known state */
            parser_state = TF_STATE_HEADER1;
            data_index   = 0;
            break;
    }
}

/**
 * @brief  HAL UART RX Complete callback (overrides weak HAL default).
 * @note   Called from USART3 interrupt context when a byte is received.
 *         Feeds the byte to the TF Mini-S parser and re-arms reception.
 * @param  huart: pointer to the UART handle that triggered the callback.
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        /* Feed received byte to state-machine parser */
        TF_Mini_S_FeedByte(tf_rx_byte);

        /* Re-arm interrupt for the next byte */
        HAL_UART_Receive_IT(&huart3, &tf_rx_byte, 1);
    }
}

/* ---------------------------------------------------------------------------*/
/*                         Private Functions                                  */
/* ---------------------------------------------------------------------------*/

/**
 * @brief  Validate frame checksum.
 * @details The checksum is the lower 8 bits of the sum of the first
 *          8 bytes of the frame (bytes 0 through 7). It is compared
 *          against byte 8 of the frame.
 * @param  buf: pointer to the full 9-byte frame buffer.
 * @retval 1 = checksum valid, 0 = checksum error.
 */
static uint8_t TF_Mini_S_ValidateChecksum(const uint8_t *buf)
{
    uint16_t sum = 0;

    /* Accumulate bytes 0 through 7 (8 bytes) */
    sum  = (uint16_t)buf[0];
    sum += (uint16_t)buf[1];
    sum += (uint16_t)buf[2];
    sum += (uint16_t)buf[3];
    sum += (uint16_t)buf[4];
    sum += (uint16_t)buf[5];
    sum += (uint16_t)buf[6];
    sum += (uint16_t)buf[7];

    /* Compare lower 8 bits of sum with checksum byte */
    return ((uint8_t)(sum & 0xFFU) == buf[8]) ? 1U : 0U;
}
