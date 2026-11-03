/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.c
  * @brief   This file provides code for the configuration
  *          of the USART instances.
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
/* Includes ------------------------------------------------------------------*/
#include "usart.h"

/* USART1 receives FPGA display frames on PA10; PA9 keeps boot diagnostics. */

/* USER CODE BEGIN 0 */

#define FPGA_UART_RING_SIZE          2048U
#define FPGA_UART_RING_MASK          (FPGA_UART_RING_SIZE - 1U)
#define FPGA_UART_SYNC_0             0xA5U
#define FPGA_UART_SYNC_1             0x5AU
#define FPGA_UART_VERSION_V1         0x01U
#define FPGA_UART_VERSION_V2         0x02U
#define FPGA_UART_VERSION_V3         0x03U
#define FPGA_UART_VERSION_TASK5      FPGA_AUTO_PROTOCOL_VERSION
#define FPGA_UART_FRAME_SIZE_V1      197U
#define FPGA_UART_FRAME_SIZE_V2      247U
#define FPGA_UART_FRAME_SIZE_V3      FPGA_UART_FRAME_SIZE
#define FPGA_UART_FRAME_SIZE_TASK5   FPGA_AUTO_FRAME_SIZE
#define FPGA_UART_CRC_DATA_SIZE_V1   195U
#define FPGA_UART_CRC_DATA_SIZE_V2   245U
#define FPGA_UART_CRC_DATA_SIZE_V3   253U
#define FPGA_UART_CRC_DATA_SIZE_TASK5 14U
#define FPGA_UART_PERIOD_OFFSET      14U
#define FPGA_UART_PHASE_OFFSET_V3    18U
#define FPGA_UART_DELAY_OFFSET_V3    22U
#define FPGA_UART_SAMPLE_OFFSET_V1   14U
#define FPGA_UART_SAMPLE_OFFSET_V2   18U
#define FPGA_UART_SAMPLE_OFFSET_V3   26U
#define RPI_UART_RING_SIZE            256U
#define RPI_UART_RING_MASK            (RPI_UART_RING_SIZE - 1U)

static volatile uint8_t fpgaRxRing[FPGA_UART_RING_SIZE];
static volatile uint16_t fpgaRxHead;
static volatile uint16_t fpgaRxTail;
static volatile uint8_t fpgaRxStarted;

static uint8_t fpgaParserFrame[FPGA_UART_FRAME_SIZE];
static uint16_t fpgaParserLength;
static uint16_t fpgaExpectedFrameSize;
static FPGA_UART_Frame fpgaLatestFrame;
static uint8_t fpgaLatestReady;
static FPGA_UART_AutoReply fpgaLatestAutoReply;
static uint8_t fpgaAutoReplyReady;
static volatile FPGA_UART_Stats fpgaStats;
static uint8_t fpgaHaveSequence;
static uint8_t fpgaControlSequence;
static volatile uint32_t fpgaTxBytes;
static volatile uint32_t fpgaTxFrames;
static volatile uint32_t fpgaTxErrors;
static volatile uint8_t rpiRxRing[RPI_UART_RING_SIZE];
static volatile uint16_t rpiRxHead;
static volatile uint16_t rpiRxTail;
static volatile uint8_t rpiRxStarted;
static volatile STM32_UART_IO_Stats rpiIoStats;
static STM32_UART_Trace uartTrace;

static void STM32_UART_RecordTrace(STM32_UART_TraceFrame *trace,
                                    const uint8_t *data, uint16_t length,
                                    uint8_t status)
{
  uint16_t index;
  uint16_t capturedLength = length;

  if (trace == NULL || data == NULL)
  {
    return;
  }
  if (capturedLength > STM32_UART_TRACE_BYTES)
  {
    capturedLength = STM32_UART_TRACE_BYTES;
  }
  for (index = 0U; index < STM32_UART_TRACE_BYTES; index++)
  {
    trace->data[index] = index < capturedLength ? data[index] : 0U;
  }
  trace->total_length = length;
  trace->captured_length = (uint8_t)capturedLength;
  trace->status = status;
}

static void STM32_UART_ClearTraceFrame(STM32_UART_TraceFrame *trace)
{
  uint8_t index;

  if (trace == NULL)
  {
    return;
  }
  for (index = 0U; index < STM32_UART_TRACE_BYTES; index++)
  {
    trace->data[index] = 0U;
  }
  trace->total_length = 0U;
  trace->captured_length = 0U;
  trace->status = STM32_UART_TRACE_EMPTY;
}

static uint16_t FPGA_UART_Crc16(const uint8_t *data, uint16_t length)
{
  uint16_t crc = 0xFFFFU;
  uint16_t index;
  uint8_t bit;

  for (index = 0U; index < length; index++)
  {
    crc ^= (uint16_t)data[index] << 8U;
    for (bit = 0U; bit < 8U; bit++)
    {
      if ((crc & 0x8000U) != 0U)
      {
        crc = (uint16_t)((crc << 1U) ^ 0x1021U);
      }
      else
      {
        crc <<= 1U;
      }
    }
  }
  return crc;
}

static uint32_t FPGA_UART_ReadU32Le(const uint8_t *data)
{
  return (uint32_t)data[0] |
         ((uint32_t)data[1] << 8U) |
         ((uint32_t)data[2] << 16U) |
         ((uint32_t)data[3] << 24U);
}

static uint8_t FPGA_UART_RingPop(uint8_t *value)
{
  uint16_t tail = fpgaRxTail;

  if (tail == fpgaRxHead)
  {
    return 0U;
  }
  *value = fpgaRxRing[tail];
  fpgaRxTail = (uint16_t)((tail + 1U) & FPGA_UART_RING_MASK);
  return 1U;
}

static HAL_StatusTypeDef FPGA_UART_TransmitTracked(const uint8_t *data,
                                                    uint16_t length)
{
  HAL_StatusTypeDef status;

  status = HAL_UART_Transmit(&huart1, (uint8_t *)data, length, 20U);
  STM32_UART_RecordTrace(&uartTrace.usart1_tx, data, length,
                          status == HAL_OK ? STM32_UART_TRACE_OK :
                                             STM32_UART_TRACE_ERROR);
  if (status == HAL_OK)
  {
    fpgaTxBytes += length;
    fpgaTxFrames++;
  }
  else
  {
    fpgaTxErrors++;
  }
  return status;
}

static void FPGA_UART_ResetParser(uint8_t trailingByte)
{
  fpgaExpectedFrameSize = 0U;
  if (trailingByte == FPGA_UART_SYNC_0)
  {
    fpgaParserFrame[0] = FPGA_UART_SYNC_0;
    fpgaParserLength = 1U;
  }
  else
  {
    fpgaParserLength = 0U;
  }
}

static void FPGA_UART_ResyncFrame(void)
{
  uint16_t start;
  uint16_t index;
  uint16_t remaining;

  for (start = 1U; start + 1U < fpgaParserLength; start++)
  {
    if (fpgaParserFrame[start] == FPGA_UART_SYNC_0 &&
        fpgaParserFrame[start + 1U] == FPGA_UART_SYNC_1)
    {
      remaining = (uint16_t)(fpgaParserLength - start);
      for (index = 0U; index < remaining; index++)
      {
        fpgaParserFrame[index] = fpgaParserFrame[start + index];
      }
      fpgaParserLength = remaining;
      fpgaExpectedFrameSize = 0U;
      if (remaining >= 3U)
      {
        if (fpgaParserFrame[2] == FPGA_UART_VERSION_V1)
        {
          fpgaExpectedFrameSize = FPGA_UART_FRAME_SIZE_V1;
        }
        else if (fpgaParserFrame[2] == FPGA_UART_VERSION_V2)
        {
          fpgaExpectedFrameSize = FPGA_UART_FRAME_SIZE_V2;
        }
        else if (fpgaParserFrame[2] == FPGA_UART_VERSION_V3)
        {
          fpgaExpectedFrameSize = FPGA_UART_FRAME_SIZE_V3;
        }
        else if (fpgaParserFrame[2] == FPGA_UART_VERSION_TASK5)
        {
          fpgaExpectedFrameSize = FPGA_UART_FRAME_SIZE_TASK5;
        }
        else
        {
          fpgaParserLength = 0U;
        }
      }
      return;
    }
  }
  FPGA_UART_ResetParser(fpgaParserFrame[fpgaParserLength - 1U]);
}

static void FPGA_UART_AcceptFrame(void)
{
  uint16_t index;
  uint16_t packed;
  uint16_t byteOffset;
  uint8_t bitShift;
  uint8_t sequence = fpgaParserFrame[3];

  fpgaLatestFrame.sequence = sequence;
  fpgaLatestFrame.frequency_hz = FPGA_UART_ReadU32Le(&fpgaParserFrame[4]);
  fpgaLatestFrame.sample_div = FPGA_UART_ReadU32Le(&fpgaParserFrame[8]);
  fpgaLatestFrame.flags = fpgaParserFrame[13];
  fpgaLatestFrame.phase_delta_ticks = 0;
  fpgaLatestFrame.applied_delay_ticks = 0U;
  fpgaLatestFrame.telemetry_valid = 0U;
  if (fpgaParserFrame[2] == FPGA_UART_VERSION_V1)
  {
    fpgaLatestFrame.period_cycles = 0U;
    for (index = 0U; index < FPGA_UART_SAMPLE_COUNT; index++)
    {
      packed = fpgaParserFrame[FPGA_UART_SAMPLE_OFFSET_V1 + index];
      fpgaLatestFrame.samples[index] = (uint16_t)((packed << 2U) | (packed >> 6U));
    }
  }
  else if (fpgaParserFrame[2] == FPGA_UART_VERSION_V2)
  {
    fpgaLatestFrame.period_cycles =
        FPGA_UART_ReadU32Le(&fpgaParserFrame[FPGA_UART_PERIOD_OFFSET]);
    for (index = 0U; index < FPGA_UART_SAMPLE_COUNT; index++)
    {
      byteOffset = (uint16_t)(FPGA_UART_SAMPLE_OFFSET_V2 + ((index * 10U) >> 3U));
      bitShift = (uint8_t)((index * 10U) & 7U);
      packed = (uint16_t)fpgaParserFrame[byteOffset] |
               ((uint16_t)fpgaParserFrame[byteOffset + 1U] << 8U);
      fpgaLatestFrame.samples[index] = (uint16_t)((packed >> bitShift) & 0x03FFU);
    }
  }
  else
  {
    fpgaLatestFrame.period_cycles =
        FPGA_UART_ReadU32Le(&fpgaParserFrame[FPGA_UART_PERIOD_OFFSET]);
    fpgaLatestFrame.phase_delta_ticks = (int32_t)FPGA_UART_ReadU32Le(
        &fpgaParserFrame[FPGA_UART_PHASE_OFFSET_V3]);
    fpgaLatestFrame.applied_delay_ticks = FPGA_UART_ReadU32Le(
        &fpgaParserFrame[FPGA_UART_DELAY_OFFSET_V3]);
    fpgaLatestFrame.telemetry_valid = 1U;
    for (index = 0U; index < FPGA_UART_SAMPLE_COUNT; index++)
    {
      byteOffset = (uint16_t)(FPGA_UART_SAMPLE_OFFSET_V3 + ((index * 10U) >> 3U));
      bitShift = (uint8_t)((index * 10U) & 7U);
      packed = (uint16_t)fpgaParserFrame[byteOffset] |
               ((uint16_t)fpgaParserFrame[byteOffset + 1U] << 8U);
      fpgaLatestFrame.samples[index] = (uint16_t)((packed >> bitShift) & 0x03FFU);
    }
  }
  fpgaLatestFrame.received_tick_ms = HAL_GetTick();
  fpgaLatestReady = 1U;

  if (fpgaHaveSequence != 0U && sequence != (uint8_t)(fpgaStats.last_sequence + 1U))
  {
    fpgaStats.sequence_errors++;
  }
  fpgaHaveSequence = 1U;
  fpgaStats.last_sequence = sequence;
  fpgaStats.last_frame_tick_ms = fpgaLatestFrame.received_tick_ms;
  fpgaStats.valid_frames++;
}

static void FPGA_UART_AcceptAutoReply(void)
{
  uint8_t index;

  fpgaLatestAutoReply.flags = fpgaParserFrame[3];
  fpgaLatestAutoReply.sequence = fpgaParserFrame[4];
  fpgaLatestAutoReply.opcode = fpgaParserFrame[5];
  for (index = 0U; index < 8U; index++)
  {
    fpgaLatestAutoReply.payload[index] = fpgaParserFrame[6U + index];
  }
  fpgaAutoReplyReady = 1U;
  fpgaStats.valid_frames++;
}

static void FPGA_UART_ParseByte(uint8_t value)
{
  uint16_t receivedCrc;
  uint16_t calculatedCrc;
  uint8_t accepted = 0U;

  if (fpgaParserLength == 0U)
  {
    if (value == FPGA_UART_SYNC_0)
    {
      fpgaParserFrame[0] = value;
      fpgaParserLength = 1U;
    }
    return;
  }

  if (fpgaParserLength == 1U)
  {
    if (value == FPGA_UART_SYNC_1)
    {
      fpgaParserFrame[1] = value;
      fpgaParserLength = 2U;
    }
    else if (value != FPGA_UART_SYNC_0)
    {
      fpgaParserLength = 0U;
    }
    return;
  }

  if (fpgaParserLength == 2U)
  {
    if (value == FPGA_UART_VERSION_V1)
    {
      fpgaExpectedFrameSize = FPGA_UART_FRAME_SIZE_V1;
    }
    else if (value == FPGA_UART_VERSION_V2)
    {
      fpgaExpectedFrameSize = FPGA_UART_FRAME_SIZE_V2;
    }
    else if (value == FPGA_UART_VERSION_V3)
    {
      fpgaExpectedFrameSize = FPGA_UART_FRAME_SIZE_V3;
    }
    else if (value == FPGA_UART_VERSION_TASK5)
    {
      fpgaExpectedFrameSize = FPGA_UART_FRAME_SIZE_TASK5;
    }
    else
    {
      fpgaStats.format_errors++;
      FPGA_UART_ResetParser(value);
      return;
    }
    fpgaParserFrame[2] = value;
    fpgaParserLength = 3U;
    return;
  }

  fpgaParserFrame[fpgaParserLength] = value;
  fpgaParserLength++;
  if (fpgaParserFrame[2] != FPGA_UART_VERSION_TASK5 &&
      fpgaParserLength == 13U && fpgaParserFrame[12] != FPGA_UART_SAMPLE_COUNT)
  {
    fpgaStats.format_errors++;
    STM32_UART_RecordTrace(&uartTrace.usart1_rx, fpgaParserFrame,
                            fpgaParserLength, STM32_UART_TRACE_ERROR);
    FPGA_UART_ResetParser(value);
    return;
  }
  if (fpgaExpectedFrameSize == 0U ||
      fpgaParserLength < fpgaExpectedFrameSize)
  {
    return;
  }

  receivedCrc = (uint16_t)fpgaParserFrame[fpgaExpectedFrameSize - 2U] |
                ((uint16_t)fpgaParserFrame[fpgaExpectedFrameSize - 1U] << 8U);
  if (fpgaExpectedFrameSize == FPGA_UART_FRAME_SIZE_TASK5)
  {
    calculatedCrc = FPGA_UART_Crc16(fpgaParserFrame,
                                    FPGA_UART_CRC_DATA_SIZE_TASK5);
  }
  else if (fpgaExpectedFrameSize == FPGA_UART_FRAME_SIZE_V1)
  {
    calculatedCrc = FPGA_UART_Crc16(fpgaParserFrame,
                                    FPGA_UART_CRC_DATA_SIZE_V1);
  }
  else if (fpgaExpectedFrameSize == FPGA_UART_FRAME_SIZE_V2)
  {
    calculatedCrc = FPGA_UART_Crc16(fpgaParserFrame,
                                    FPGA_UART_CRC_DATA_SIZE_V2);
  }
  else
  {
    calculatedCrc = FPGA_UART_Crc16(fpgaParserFrame,
                                    FPGA_UART_CRC_DATA_SIZE_V3);
  }
  if (receivedCrc != calculatedCrc)
  {
    fpgaStats.crc_errors++;
    STM32_UART_RecordTrace(&uartTrace.usart1_rx, fpgaParserFrame,
                            fpgaExpectedFrameSize,
                            STM32_UART_TRACE_ERROR);
  }
  else if (fpgaParserFrame[2] != FPGA_UART_VERSION_TASK5 &&
           fpgaParserFrame[12] != FPGA_UART_SAMPLE_COUNT)
  {
    fpgaStats.format_errors++;
    STM32_UART_RecordTrace(&uartTrace.usart1_rx, fpgaParserFrame,
                            fpgaExpectedFrameSize,
                            STM32_UART_TRACE_ERROR);
  }
  else
  {
    STM32_UART_RecordTrace(&uartTrace.usart1_rx, fpgaParserFrame,
                            fpgaExpectedFrameSize, STM32_UART_TRACE_OK);
    if (fpgaParserFrame[2] == FPGA_UART_VERSION_TASK5)
    {
      FPGA_UART_AcceptAutoReply();
    }
    else
    {
      FPGA_UART_AcceptFrame();
    }
    accepted = 1U;
  }
  if (accepted != 0U)
  {
    FPGA_UART_ResetParser(fpgaParserFrame[fpgaParserLength - 1U]);
  }
  else
  {
    FPGA_UART_ResyncFrame();
  }
}

/* USER CODE END 0 */

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USART1 init function */

void MX_USART1_UART_Init(void)
{
  /* 115200 波特率、8 位数据、无校验、1 位停止位。 */

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
}

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspInit 0 */

  /* USER CODE END USART1_MspInit 0 */
    /* 打开 USART1 时钟，并将 PA9/PA10 配置为 AF7。 */
    __HAL_RCC_USART1_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_9|GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN USART1_MspInit 1 */

    HAL_NVIC_SetPriority(USART1_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(USART1_IRQn);

  /* USER CODE END USART1_MspInit 1 */
  }
  else if(uartHandle->Instance==USART2)
  {
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    HAL_NVIC_SetPriority(USART2_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle)
{

  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspDeInit 0 */

    HAL_NVIC_DisableIRQ(USART1_IRQn);

  /* USER CODE END USART1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART1_CLK_DISABLE();

    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_9|GPIO_PIN_10);

  /* USER CODE BEGIN USART1_MspDeInit 1 */

  /* USER CODE END USART1_MspDeInit 1 */
  }
  else if(uartHandle->Instance==USART2)
  {
    HAL_NVIC_DisableIRQ(USART2_IRQn);
    __HAL_RCC_USART2_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_2 | GPIO_PIN_3);
  }
}

/* USER CODE BEGIN 1 */

HAL_StatusTypeDef FPGA_UART_Start(void)
{
  fpgaRxStarted = 0U;
  CLEAR_BIT(huart1.Instance->CR1, USART_CR1_RXNEIE | USART_CR1_PEIE);
  CLEAR_BIT(huart1.Instance->CR3, USART_CR3_EIE);
  fpgaRxHead = 0U;
  fpgaRxTail = 0U;
  fpgaParserLength = 0U;
  fpgaExpectedFrameSize = 0U;
  fpgaLatestReady = 0U;
  fpgaAutoReplyReady = 0U;
  fpgaHaveSequence = 0U;
  fpgaStats.bytes_received = 0U;
  fpgaStats.valid_frames = 0U;
  fpgaStats.crc_errors = 0U;
  fpgaStats.format_errors = 0U;
  fpgaStats.ring_overflows = 0U;
  fpgaStats.uart_errors = 0U;
  fpgaStats.sequence_errors = 0U;
  fpgaStats.last_frame_tick_ms = 0U;
  fpgaStats.last_sequence = 0U;
  fpgaControlSequence = 0U;
  fpgaTxBytes = 0U;
  fpgaTxFrames = 0U;
  fpgaTxErrors = 0U;
  STM32_UART_ClearTraceFrame(&uartTrace.usart1_rx);
  STM32_UART_ClearTraceFrame(&uartTrace.usart1_tx);
  STM32_UART_ClearTraceFrame(&uartTrace.usart2_rx);
  STM32_UART_ClearTraceFrame(&uartTrace.usart2_tx);

  (void)huart1.Instance->SR;
  (void)huart1.Instance->DR;
  fpgaRxStarted = 1U;
  SET_BIT(huart1.Instance->CR3, USART_CR3_EIE);
  SET_BIT(huart1.Instance->CR1, USART_CR1_RXNEIE | USART_CR1_PEIE);
  return HAL_OK;
}

HAL_StatusTypeDef FPGA_UART_SendControl(uint8_t mode, int8_t phaseTrim,
                                        uint8_t amplitudeIndex)
{
  uint8_t frame[7];
  uint8_t index;
  uint8_t sum = 0U;

  frame[0] = 0x55U;
  frame[1] = 0xAAU;
  frame[2] = fpgaControlSequence++;
  frame[3] = mode & 0x03U;
  frame[4] = (uint8_t)phaseTrim;
  frame[5] = amplitudeIndex & 0x03U;
  for (index = 0U; index < 6U; index++)
  {
    sum = (uint8_t)(sum + frame[index]);
  }
  frame[6] = (uint8_t)(0U - sum);

  return FPGA_UART_TransmitTracked(frame, sizeof(frame));
}

HAL_StatusTypeDef FPGA_UART_SendAutoFrame(
    const uint8_t frame[FPGA_AUTO_FRAME_SIZE])
{
  if (frame == NULL)
  {
    return HAL_ERROR;
  }
  return FPGA_UART_TransmitTracked(frame, FPGA_AUTO_FRAME_SIZE);
}

void FPGA_UART_IRQHandler(void)
{
  uint32_t status = huart1.Instance->SR;
  uint8_t value;
  uint16_t head;
  uint16_t next;

  if ((status & (USART_SR_PE | USART_SR_FE | USART_SR_NE | USART_SR_ORE)) != 0U)
  {
    fpgaStats.uart_errors++;
  }

  if ((status & USART_SR_RXNE) == 0U)
  {
    if ((status & (USART_SR_PE | USART_SR_FE | USART_SR_NE | USART_SR_ORE)) != 0U)
    {
      (void)huart1.Instance->DR;
    }
    return;
  }

  value = (uint8_t)huart1.Instance->DR;
  if (fpgaRxStarted == 0U)
  {
    return;
  }

  fpgaStats.bytes_received++;
  head = fpgaRxHead;
  next = (uint16_t)((head + 1U) & FPGA_UART_RING_MASK);
  if (next == fpgaRxTail)
  {
    fpgaStats.ring_overflows++;
    fpgaRxTail = (uint16_t)((fpgaRxTail + 1U) & FPGA_UART_RING_MASK);
  }
  fpgaRxRing[head] = value;
  fpgaRxHead = next;
}

void FPGA_UART_Process(void)
{
  uint8_t value;

  while (FPGA_UART_RingPop(&value) != 0U)
  {
    FPGA_UART_ParseByte(value);
  }

}

uint8_t FPGA_UART_TakeLatest(FPGA_UART_Frame *frame)
{
  if (frame == NULL || fpgaLatestReady == 0U)
  {
    return 0U;
  }
  *frame = fpgaLatestFrame;
  fpgaLatestReady = 0U;
  return 1U;
}

uint8_t FPGA_UART_TakeAutoReply(FPGA_UART_AutoReply *reply)
{
  if (reply == NULL || fpgaAutoReplyReady == 0U)
  {
    return 0U;
  }
  *reply = fpgaLatestAutoReply;
  fpgaAutoReplyReady = 0U;
  return 1U;
}

void FPGA_UART_GetStats(FPGA_UART_Stats *stats)
{
  if (stats == NULL)
  {
    return;
  }
  stats->bytes_received = fpgaStats.bytes_received;
  stats->valid_frames = fpgaStats.valid_frames;
  stats->crc_errors = fpgaStats.crc_errors;
  stats->format_errors = fpgaStats.format_errors;
  stats->ring_overflows = fpgaStats.ring_overflows;
  stats->uart_errors = fpgaStats.uart_errors;
  stats->sequence_errors = fpgaStats.sequence_errors;
  stats->last_frame_tick_ms = fpgaStats.last_frame_tick_ms;
  stats->last_sequence = fpgaStats.last_sequence;
}

void FPGA_UART_GetIoStats(STM32_UART_IO_Stats *stats)
{
  if (stats == NULL)
  {
    return;
  }
  stats->rx_bytes = fpgaStats.bytes_received;
  stats->tx_bytes = fpgaTxBytes;
  stats->rx_frames = fpgaStats.valid_frames;
  stats->tx_frames = fpgaTxFrames;
  stats->errors = fpgaStats.crc_errors + fpgaStats.format_errors +
                  fpgaStats.ring_overflows + fpgaStats.uart_errors +
                  fpgaStats.sequence_errors + fpgaTxErrors;
}

HAL_StatusTypeDef RPI_UART_Start(void)
{
  rpiRxStarted = 0U;
  CLEAR_BIT(huart2.Instance->CR1, USART_CR1_RXNEIE | USART_CR1_PEIE);
  CLEAR_BIT(huart2.Instance->CR3, USART_CR3_EIE);
  rpiRxHead = 0U;
  rpiRxTail = 0U;
  rpiIoStats.rx_bytes = 0U;
  rpiIoStats.tx_bytes = 0U;
  rpiIoStats.rx_frames = 0U;
  rpiIoStats.tx_frames = 0U;
  rpiIoStats.errors = 0U;
  STM32_UART_ClearTraceFrame(&uartTrace.usart2_rx);
  STM32_UART_ClearTraceFrame(&uartTrace.usart2_tx);
  (void)huart2.Instance->SR;
  (void)huart2.Instance->DR;
  rpiRxStarted = 1U;
  SET_BIT(huart2.Instance->CR3, USART_CR3_EIE);
  SET_BIT(huart2.Instance->CR1, USART_CR1_RXNEIE | USART_CR1_PEIE);
  return HAL_OK;
}

void RPI_UART_Stop(void)
{
  rpiRxStarted = 0U;
  CLEAR_BIT(huart2.Instance->CR1, USART_CR1_RXNEIE | USART_CR1_PEIE);
  CLEAR_BIT(huart2.Instance->CR3, USART_CR3_EIE);
  rpiRxHead = 0U;
  rpiRxTail = 0U;
  (void)huart2.Instance->SR;
  (void)huart2.Instance->DR;
}

HAL_StatusTypeDef RPI_UART_Transmit(const uint8_t *data, uint16_t length)
{
  HAL_StatusTypeDef status;

  if (data == NULL || length == 0U)
  {
    return HAL_ERROR;
  }
  status = HAL_UART_Transmit(&huart2, (uint8_t *)data, length, 20U);
  STM32_UART_RecordTrace(&uartTrace.usart2_tx, data, length,
                          status == HAL_OK ? STM32_UART_TRACE_OK :
                                             STM32_UART_TRACE_ERROR);
  if (status == HAL_OK)
  {
    rpiIoStats.tx_bytes += length;
    rpiIoStats.tx_frames++;
  }
  else
  {
    rpiIoStats.errors++;
  }
  return status;
}

uint8_t RPI_UART_ReadByte(uint8_t *value)
{
  uint16_t tail;

  if (value == NULL)
  {
    return 0U;
  }
  tail = rpiRxTail;
  if (tail == rpiRxHead)
  {
    return 0U;
  }
  *value = rpiRxRing[tail];
  rpiRxTail = (uint16_t)((tail + 1U) & RPI_UART_RING_MASK);
  return 1U;
}

void RPI_UART_IRQHandler(void)
{
  uint32_t status = huart2.Instance->SR;
  uint8_t value;
  uint16_t head;
  uint16_t next;

  if ((status & (USART_SR_PE | USART_SR_FE | USART_SR_NE | USART_SR_ORE)) != 0U)
  {
    rpiIoStats.errors++;
  }

  if ((status & USART_SR_RXNE) == 0U)
  {
    if ((status & (USART_SR_PE | USART_SR_FE | USART_SR_NE | USART_SR_ORE)) != 0U)
    {
      (void)huart2.Instance->DR;
    }
    return;
  }

  value = (uint8_t)huart2.Instance->DR;
  if (rpiRxStarted == 0U)
  {
    return;
  }
  rpiIoStats.rx_bytes++;
  head = rpiRxHead;
  next = (uint16_t)((head + 1U) & RPI_UART_RING_MASK);
  if (next == rpiRxTail)
  {
    rpiIoStats.errors++;
    rpiRxTail = (uint16_t)((rpiRxTail + 1U) & RPI_UART_RING_MASK);
  }
  rpiRxRing[head] = value;
  rpiRxHead = next;
}

void RPI_UART_RecordProtocolFrame(
    const uint8_t frame[FPGA_AUTO_FRAME_SIZE], uint8_t valid)
{
  STM32_UART_RecordTrace(&uartTrace.usart2_rx, frame, FPGA_AUTO_FRAME_SIZE,
                          valid != 0U ? STM32_UART_TRACE_OK :
                                        STM32_UART_TRACE_ERROR);
  if (valid != 0U)
  {
    rpiIoStats.rx_frames++;
  }
  else
  {
    rpiIoStats.errors++;
  }
}

void RPI_UART_GetIoStats(STM32_UART_IO_Stats *stats)
{
  if (stats == NULL)
  {
    return;
  }
  stats->rx_bytes = rpiIoStats.rx_bytes;
  stats->tx_bytes = rpiIoStats.tx_bytes;
  stats->rx_frames = rpiIoStats.rx_frames;
  stats->tx_frames = rpiIoStats.tx_frames;
  stats->errors = rpiIoStats.errors;
}

void STM32_UART_GetTrace(STM32_UART_Trace *trace)
{
  if (trace == NULL)
  {
    return;
  }
  *trace = uartTrace;
}

/* USER CODE END 1 */
