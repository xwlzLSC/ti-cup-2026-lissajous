/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.h
  * @brief   This file contains all the function prototypes for
  *          the usart.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __USART_H__
#define __USART_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USART1 RX carries fixed FPGA display frames; TX is only used at boot. */

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* USART1 句柄由 usart.c 定义，应用层通过 HAL_UART_Transmit 使用。 */
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;

/* USER CODE BEGIN Private defines */

#define FPGA_UART_SAMPLE_COUNT       181U
#define FPGA_UART_FRAME_SIZE         255U
#define FPGA_UART_SIGNAL_PRESENT     0x01U
#define FPGA_UART_PHASE_VALID        0x02U
#define FPGA_UART_PHASE_LOCKED       0x04U
#define FPGA_UART_FEEDBACK_INVERTED  0x08U
#define FPGA_UART_PHASE_REASON_MASK  0xF0U
#define FPGA_UART_PHASE_REASON_SHIFT 4U
#define FPGA_UART_REASON_NONE        0x0U
#define FPGA_UART_REASON_ACQUIRE     0x1U
#define FPGA_UART_REASON_X_LOSS      0x2U
#define FPGA_UART_REASON_PERIOD      0x3U
#define FPGA_UART_REASON_REF_LOW     0x4U
#define FPGA_UART_REASON_FB_LOW      0x5U
#define FPGA_UART_REASON_P_CHANGE    0x6U
#define FPGA_UART_REASON_FB_TIMEOUT  0x7U
#define FPGA_UART_REASON_WINDOW      0x8U
#define FPGA_UART_REASON_JITTER      0x9U
#define FPGA_UART_REASON_POLARITY    0xAU
#define FPGA_UART_REASON_OFF         0xBU
/* Task5 is intentionally kept separate from the legacy Task1--Task4
 * 0x55/0xAA seven-byte control frame.  It uses a versioned, CRC protected
 * 16-byte frame so it cannot be mistaken for either legacy control or the
 * FPGA waveform telemetry. */
#define FPGA_AUTO_FRAME_SIZE         16U
#define FPGA_AUTO_PROTOCOL_VERSION   0x51U
#define STM32_UART_TRACE_BYTES       16U
#define STM32_UART_TRACE_EMPTY       0U
#define STM32_UART_TRACE_OK          1U
#define STM32_UART_TRACE_ERROR       2U

/* USER CODE END Private defines */

/* 初始化 PA9/PA10 复用和 115200-8-N-1 串口参数。 */
void MX_USART1_UART_Init(void);
void MX_USART2_UART_Init(void);

/* USER CODE BEGIN Prototypes */

typedef struct
{
  uint32_t frequency_hz;
  uint32_t sample_div;
  uint32_t period_cycles;
  int32_t phase_delta_ticks;
  uint32_t applied_delay_ticks;
  uint32_t received_tick_ms;
  uint16_t samples[FPGA_UART_SAMPLE_COUNT];
  uint8_t flags;
  uint8_t sequence;
  uint8_t telemetry_valid;
} FPGA_UART_Frame;

/* A Task5 reply emitted by the FPGA.  sequence/opcode are the reply frame's
 * fields; payload[0:2] identify the command that was acknowledged. */
typedef struct
{
  uint8_t flags;
  uint8_t sequence;
  uint8_t opcode;
  uint8_t payload[8];
} FPGA_UART_AutoReply;

typedef struct
{
  uint32_t bytes_received;
  uint32_t valid_frames;
  uint32_t crc_errors;
  uint32_t format_errors;
  uint32_t ring_overflows;
  uint32_t uart_errors;
  uint32_t sequence_errors;
  uint32_t last_frame_tick_ms;
  uint8_t last_sequence;
} FPGA_UART_Stats;

/* Compact counters used by the Task5 LCD I/O table.  The byte counters are
 * successful/received bytes; errors includes UART, ring, protocol and TX
 * failures reported by the corresponding port. */
typedef struct
{
  uint32_t rx_bytes;
  uint32_t tx_bytes;
  uint32_t rx_frames;
  uint32_t tx_frames;
  uint32_t errors;
} STM32_UART_IO_Stats;

/* Last on-wire data seen in each STM32 UART direction.  Task5 control frames
 * fit in full; longer FPGA telemetry keeps its first 16 bytes and total size. */
typedef struct
{
  uint8_t data[STM32_UART_TRACE_BYTES];
  uint16_t total_length;
  uint8_t captured_length;
  uint8_t status;
} STM32_UART_TraceFrame;

typedef struct
{
  STM32_UART_TraceFrame usart1_rx;
  STM32_UART_TraceFrame usart1_tx;
  STM32_UART_TraceFrame usart2_rx;
  STM32_UART_TraceFrame usart2_tx;
} STM32_UART_Trace;

HAL_StatusTypeDef FPGA_UART_Start(void);
HAL_StatusTypeDef FPGA_UART_SendControl(uint8_t mode, int8_t phaseTrim,
                                        uint8_t amplitudeIndex);
HAL_StatusTypeDef FPGA_UART_SendAutoFrame(
    const uint8_t frame[FPGA_AUTO_FRAME_SIZE]);
void FPGA_UART_IRQHandler(void);
void FPGA_UART_Process(void);
uint8_t FPGA_UART_TakeLatest(FPGA_UART_Frame *frame);
uint8_t FPGA_UART_TakeAutoReply(FPGA_UART_AutoReply *reply);
void FPGA_UART_GetStats(FPGA_UART_Stats *stats);
void FPGA_UART_GetIoStats(STM32_UART_IO_Stats *stats);
HAL_StatusTypeDef RPI_UART_Start(void);
void RPI_UART_Stop(void);
HAL_StatusTypeDef RPI_UART_Transmit(const uint8_t *data, uint16_t length);
uint8_t RPI_UART_ReadByte(uint8_t *value);
void RPI_UART_IRQHandler(void);
void RPI_UART_RecordProtocolFrame(
    const uint8_t frame[FPGA_AUTO_FRAME_SIZE], uint8_t valid);
void RPI_UART_GetIoStats(STM32_UART_IO_Stats *stats);
void STM32_UART_GetTrace(STM32_UART_Trace *trace);

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __USART_H__ */

