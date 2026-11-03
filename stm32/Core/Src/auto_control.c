#include "auto_control.h"

#include "main.h"
#include "task5_indicators.h"
#include "usart.h"
#include "waveform.h"

/* Task5 has its own versioned transport.  The legacy 0x55/0xAA Task1--Task4
 * path remains in usart.c and is deliberately not shared with this parser. */
#define AUTO_SYNC_0                    0xA5U
#define AUTO_SYNC_1                    0x5AU
#define AUTO_PROTOCOL_VERSION           FPGA_AUTO_PROTOCOL_VERSION
#define AUTO_FRAME_FLAGS_OFFSET         3U
#define AUTO_FRAME_SEQUENCE_OFFSET      4U
#define AUTO_FRAME_OPCODE_OFFSET        5U
#define AUTO_FRAME_PAYLOAD_OFFSET       6U
#define AUTO_FRAME_CRC_OFFSET           14U

#define AUTO_FLAG_ACK_REQUEST           0x01U
#define AUTO_FLAG_RETRY                 0x02U
#define AUTO_FLAG_RESPONSE_ACK          0x80U
#define AUTO_FLAG_RESPONSE_NACK         0x40U

/* Keep the established Task5 command values.  Only the on-wire envelope is
 * new, which keeps the command semantics aligned across all three devices. */
#define AUTO_CMD_DISABLE                0x00U
#define AUTO_CMD_ARM                    0x01U
#define AUTO_CMD_PROBE_SINGLE           0x10U
#define AUTO_CMD_PROBE_DUAL             0x11U
#define AUTO_CMD_TARGET                 0x20U
#define AUTO_EVENT_START                0x40U
#define AUTO_EVENT_CANCEL               0x41U
#define AUTO_STATUS_PROGRESS            0x80U
#define AUTO_STATUS_LOCKED              0x81U
#define AUTO_STATUS_ERROR               0x82U
#define AUTO_STATUS_HEARTBEAT           0x83U
#define AUTO_CMD_ACK                    0x70U
#define AUTO_CMD_NACK                   0x71U

#define AUTO_PI_TIMEOUT_MS              2000UL
#define AUTO_CONTROL_TIMEOUT_MS         20000UL
#define AUTO_UI_REFRESH_MS              500UL
#define AUTO_FPGA_ACK_TIMEOUT_MS        250UL
#define AUTO_FPGA_RETRY_LIMIT           3U

#define AUTO_TW_MIN_1KHZ                85899UL
#define AUTO_TW_MAX_100KHZ              8589935UL

#define AUTO_ERROR_TIMEOUT              4U
#define AUTO_ERROR_PI_OFFLINE           7U
#define AUTO_ERROR_FPGA_TIMEOUT         8U
#define AUTO_ERROR_FPGA_NACK            9U

#define AUTO_RESULT_ACCEPTED            0U
#define AUTO_RESULT_DUPLICATE           1U
#define AUTO_RESULT_BAD_PAYLOAD         2U
#define AUTO_RESULT_UNSUPPORTED         3U
#define AUTO_RESULT_BUSY                4U
#define AUTO_RESULT_TIMEOUT             5U
#define AUTO_RESULT_TRANSPORT           6U

#define AUTO_PENDING_ACTION_NONE        0U
#define AUTO_PENDING_ACTION_START_PI    1U

#define AUTO_LED0_PORT                  GPIOB
#define AUTO_LED0_PIN                   GPIO_PIN_1
#define AUTO_LED1_PORT                  GPIOB
#define AUTO_LED1_PIN                   GPIO_PIN_0
#define AUTO_PCF8574_SCL_PORT           GPIOH
#define AUTO_PCF8574_SCL_PIN            GPIO_PIN_4
#define AUTO_PCF8574_SDA_PORT           GPIOH
#define AUTO_PCF8574_SDA_PIN            GPIO_PIN_5
#define AUTO_PCF8574_WRITE_ADDRESS      0x40U
#define AUTO_PCF8574_BEEP_BIT           0U
#define AUTO_PCF8574_DEFAULT_SHADOW     0xFFU

typedef struct
{
    uint32_t frequencyMilliHz;
    uint32_t coarseFrequencyMilliHz;
    uint32_t lastPiFrameTickMs;
    uint32_t startTickMs;
    uint32_t lockTickMs;
    uint32_t lastUiTickMs;
    uint32_t indicatorStateTickMs;
    int32_t frequencyCorrectionMilliHz;
    uint8_t target;
    uint8_t state;
    uint8_t probes;
    uint8_t quality;
    uint8_t stage;
    uint8_t medianPoints;
    uint8_t coarseWidthCode;
    uint8_t errorCode;
    uint8_t piOnline;
    uint8_t pageActive;
    uint8_t uiDirty;
    uint8_t fpgaArmed;
    uint8_t piStartSent;
    uint8_t indicatorState;
} AutoControlState;

typedef struct
{
    uint8_t active;
    uint8_t sequence;
    uint8_t opcode;
    uint8_t sourcePi;
    uint8_t piSequence;
    uint8_t piOpcode;
    uint8_t action;
    uint8_t retries;
    uint32_t sentTickMs;
    uint8_t frame[FPGA_AUTO_FRAME_SIZE];
} AutoPendingCommand;

typedef struct
{
    uint8_t valid;
    uint8_t requestSequence;
    uint8_t requestOpcode;
    uint8_t frame[FPGA_AUTO_FRAME_SIZE];
} AutoCachedPiReply;

static AutoControlState control;
static AutoPendingCommand pending;
static AutoCachedPiReply cachedPiReply;
static uint8_t rxFrame[FPGA_AUTO_FRAME_SIZE];
static uint8_t rxLength;
static uint8_t txSequence;
static uint8_t fpgaSequence;
static uint8_t lastPiRequestValid;
static uint8_t lastPiRequestSequence;
static uint8_t lastPiRequestOpcode;
static uint8_t lastPiRequestPayload[8];
static uint8_t pcf8574Shadow = AUTO_PCF8574_DEFAULT_SHADOW;
static uint8_t pcf8574Ready;

static void Auto_Control_Pcf8574Delay(void)
{
    volatile uint32_t index;

    for (index = 0U; index < 120U; index++)
    {
        __NOP();
    }
}

static void Auto_Control_Pcf8574SdaMode(uint32_t mode)
{
    GPIO_InitTypeDef gpio = {0};

    gpio.Pin = AUTO_PCF8574_SDA_PIN;
    gpio.Mode = mode;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(AUTO_PCF8574_SDA_PORT, &gpio);
}

static void Auto_Control_Pcf8574SdaOutput(void)
{
    Auto_Control_Pcf8574SdaMode(GPIO_MODE_OUTPUT_OD);
}

static void Auto_Control_Pcf8574SdaInput(void)
{
    Auto_Control_Pcf8574SdaMode(GPIO_MODE_INPUT);
}

static void Auto_Control_Pcf8574SclWrite(GPIO_PinState state)
{
    HAL_GPIO_WritePin(AUTO_PCF8574_SCL_PORT, AUTO_PCF8574_SCL_PIN, state);
}

static void Auto_Control_Pcf8574SdaWrite(GPIO_PinState state)
{
    HAL_GPIO_WritePin(AUTO_PCF8574_SDA_PORT, AUTO_PCF8574_SDA_PIN, state);
}

static GPIO_PinState Auto_Control_Pcf8574SdaRead(void)
{
    return HAL_GPIO_ReadPin(AUTO_PCF8574_SDA_PORT, AUTO_PCF8574_SDA_PIN);
}

static void Auto_Control_Pcf8574Start(void)
{
    Auto_Control_Pcf8574SdaOutput();
    Auto_Control_Pcf8574SdaWrite(GPIO_PIN_SET);
    Auto_Control_Pcf8574SclWrite(GPIO_PIN_SET);
    Auto_Control_Pcf8574Delay();
    Auto_Control_Pcf8574SdaWrite(GPIO_PIN_RESET);
    Auto_Control_Pcf8574Delay();
    Auto_Control_Pcf8574SclWrite(GPIO_PIN_RESET);
    Auto_Control_Pcf8574Delay();
}

static void Auto_Control_Pcf8574Stop(void)
{
    Auto_Control_Pcf8574SdaOutput();
    Auto_Control_Pcf8574SclWrite(GPIO_PIN_RESET);
    Auto_Control_Pcf8574SdaWrite(GPIO_PIN_RESET);
    Auto_Control_Pcf8574Delay();
    Auto_Control_Pcf8574SclWrite(GPIO_PIN_SET);
    Auto_Control_Pcf8574Delay();
    Auto_Control_Pcf8574SdaWrite(GPIO_PIN_SET);
    Auto_Control_Pcf8574Delay();
}

static void Auto_Control_Pcf8574WriteByte(uint8_t value)
{
    uint8_t bit;

    Auto_Control_Pcf8574SdaOutput();
    for (bit = 0U; bit < 8U; bit++)
    {
        Auto_Control_Pcf8574SdaWrite(
            (value & 0x80U) != 0U ? GPIO_PIN_SET : GPIO_PIN_RESET);
        Auto_Control_Pcf8574Delay();
        Auto_Control_Pcf8574SclWrite(GPIO_PIN_SET);
        Auto_Control_Pcf8574Delay();
        Auto_Control_Pcf8574SclWrite(GPIO_PIN_RESET);
        Auto_Control_Pcf8574Delay();
        value <<= 1U;
    }
}

static uint8_t Auto_Control_Pcf8574WaitAck(void)
{
    uint8_t ack;

    Auto_Control_Pcf8574SdaInput();
    Auto_Control_Pcf8574Delay();
    Auto_Control_Pcf8574SclWrite(GPIO_PIN_SET);
    Auto_Control_Pcf8574Delay();
    ack = Auto_Control_Pcf8574SdaRead() == GPIO_PIN_RESET ? 1U : 0U;
    Auto_Control_Pcf8574SclWrite(GPIO_PIN_RESET);
    Auto_Control_Pcf8574Delay();
    Auto_Control_Pcf8574SdaOutput();
    return ack;
}

static uint8_t Auto_Control_Pcf8574WriteShadow(uint8_t value)
{
    uint8_t addressAck;
    uint8_t dataAck;

    Auto_Control_Pcf8574Start();
    Auto_Control_Pcf8574WriteByte(AUTO_PCF8574_WRITE_ADDRESS);
    addressAck = Auto_Control_Pcf8574WaitAck();
    Auto_Control_Pcf8574WriteByte(value);
    dataAck = Auto_Control_Pcf8574WaitAck();
    Auto_Control_Pcf8574Stop();
    return (addressAck != 0U && dataAck != 0U) ? 1U : 0U;
}

static void Auto_Control_Pcf8574Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOH_CLK_ENABLE();

    gpio.Pin = AUTO_PCF8574_SCL_PIN | AUTO_PCF8574_SDA_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOH, &gpio);

    Auto_Control_Pcf8574SclWrite(GPIO_PIN_SET);
    Auto_Control_Pcf8574SdaWrite(GPIO_PIN_SET);
    Auto_Control_Pcf8574Delay();

    pcf8574Shadow = AUTO_PCF8574_DEFAULT_SHADOW;
    pcf8574Ready = Auto_Control_Pcf8574WriteShadow(pcf8574Shadow);
}

static void Auto_Control_Pcf8574SetBuzzer(uint8_t enabled)
{
    uint8_t nextShadow = pcf8574Shadow;

    if (enabled != 0U)
    {
        nextShadow &= (uint8_t)~(1U << AUTO_PCF8574_BEEP_BIT);
    }
    else
    {
        nextShadow |= (uint8_t)(1U << AUTO_PCF8574_BEEP_BIT);
    }

    if (nextShadow == pcf8574Shadow && pcf8574Ready != 0U)
    {
        return;
    }

    pcf8574Shadow = nextShadow;
    pcf8574Ready = Auto_Control_Pcf8574WriteShadow(pcf8574Shadow);
}

static uint32_t Auto_Control_ReadU32Le(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8U) |
           ((uint32_t)data[2] << 16U) |
           ((uint32_t)data[3] << 24U);
}

static uint16_t Auto_Control_Crc16(const uint8_t *data, uint8_t length)
{
    uint16_t crc = 0xFFFFU;
    uint8_t index;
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

static void Auto_Control_WriteFrameCrc(uint8_t frame[FPGA_AUTO_FRAME_SIZE])
{
    uint16_t crc = Auto_Control_Crc16(frame, AUTO_FRAME_CRC_OFFSET);

    frame[AUTO_FRAME_CRC_OFFSET] = (uint8_t)crc;
    frame[AUTO_FRAME_CRC_OFFSET + 1U] = (uint8_t)(crc >> 8U);
}

static uint8_t Auto_Control_FrameCrcValid(const uint8_t *frame)
{
    uint16_t expected = (uint16_t)frame[AUTO_FRAME_CRC_OFFSET] |
                        ((uint16_t)frame[AUTO_FRAME_CRC_OFFSET + 1U] << 8U);

    return Auto_Control_Crc16(frame, AUTO_FRAME_CRC_OFFSET) == expected ?
           1U : 0U;
}

static void Auto_Control_SetIndicators(uint8_t led0, uint8_t led1,
                                       uint8_t buzzer)
{
    HAL_GPIO_WritePin(AUTO_LED0_PORT, AUTO_LED0_PIN,
                      led0 != 0U ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(AUTO_LED1_PORT, AUTO_LED1_PIN,
                      led1 != 0U ? GPIO_PIN_RESET : GPIO_PIN_SET);
    Auto_Control_Pcf8574SetBuzzer(buzzer);
}

static void Auto_Control_UpdateIndicators(uint32_t now)
{
    uint8_t pattern;

    if (control.indicatorState != control.state)
    {
        control.indicatorState = control.state;
        control.indicatorStateTickMs = now;
    }

    pattern = Task5_IndicatorPattern(control.pageActive, control.state,
                                     now - control.indicatorStateTickMs);
    Auto_Control_SetIndicators(
        (pattern & TASK5_INDICATOR_LED0) != 0U ? 1U : 0U,
        (pattern & TASK5_INDICATOR_LED1) != 0U ? 1U : 0U,
        (pattern & TASK5_INDICATOR_BUZZER) != 0U ? 1U : 0U);
}

static void Auto_Control_BuildFrame(uint8_t frame[FPGA_AUTO_FRAME_SIZE],
                                    uint8_t flags, uint8_t sequence,
                                    uint8_t opcode, const uint8_t payload[8])
{
    uint8_t index;

    frame[0] = AUTO_SYNC_0;
    frame[1] = AUTO_SYNC_1;
    frame[2] = AUTO_PROTOCOL_VERSION;
    frame[AUTO_FRAME_FLAGS_OFFSET] = flags;
    frame[AUTO_FRAME_SEQUENCE_OFFSET] = sequence;
    frame[AUTO_FRAME_OPCODE_OFFSET] = opcode;
    for (index = 0U; index < 8U; index++)
    {
        frame[AUTO_FRAME_PAYLOAD_OFFSET + index] = payload[index];
    }
    Auto_Control_WriteFrameCrc(frame);
}

static void Auto_Control_CopyFrame(uint8_t destination[FPGA_AUTO_FRAME_SIZE],
                                   const uint8_t source[FPGA_AUTO_FRAME_SIZE])
{
    uint8_t index;

    for (index = 0U; index < FPGA_AUTO_FRAME_SIZE; index++)
    {
        destination[index] = source[index];
    }
}

static void Auto_Control_ClearPending(void)
{
    pending.active = 0U;
    pending.sourcePi = 0U;
    pending.action = AUTO_PENDING_ACTION_NONE;
    pending.retries = 0U;
}

static uint8_t Auto_Control_IsForwardedOpcode(uint8_t opcode)
{
    return (opcode == AUTO_CMD_DISABLE || opcode == AUTO_CMD_PROBE_SINGLE ||
            opcode == AUTO_CMD_PROBE_DUAL || opcode == AUTO_CMD_TARGET) ?
           1U : 0U;
}

static HAL_StatusTypeDef Auto_Control_SendPiFrame(uint8_t flags,
                                                   uint8_t opcode,
                                                   const uint8_t payload[8],
                                                   uint8_t *sentFrame)
{
    uint8_t frame[FPGA_AUTO_FRAME_SIZE];
    HAL_StatusTypeDef status;

    Auto_Control_BuildFrame(frame, flags, txSequence++, opcode, payload);
    status = RPI_UART_Transmit(frame, sizeof(frame));
    if (sentFrame != NULL)
    {
        Auto_Control_CopyFrame(sentFrame, frame);
    }
    return status;
}

static void Auto_Control_CachePiReply(uint8_t requestSequence,
                                      uint8_t requestOpcode,
                                      const uint8_t frame[FPGA_AUTO_FRAME_SIZE])
{
    cachedPiReply.valid = 1U;
    cachedPiReply.requestSequence = requestSequence;
    cachedPiReply.requestOpcode = requestOpcode;
    Auto_Control_CopyFrame(cachedPiReply.frame, frame);
}

static void Auto_Control_SendPiReply(uint8_t requestSequence,
                                     uint8_t requestOpcode, uint8_t nack,
                                     uint8_t result,
                                     const uint8_t details[8])
{
    uint8_t payload[8] = {0U};
    uint8_t frame[FPGA_AUTO_FRAME_SIZE];
    uint8_t index;

    payload[0] = requestSequence;
    payload[1] = requestOpcode;
    payload[2] = result;
    if (details != NULL)
    {
        for (index = 3U; index < 8U; index++)
        {
            payload[index] = details[index];
        }
    }
    (void)Auto_Control_SendPiFrame(nack != 0U ? AUTO_FLAG_RESPONSE_NACK :
                                   AUTO_FLAG_RESPONSE_ACK,
                                   nack != 0U ? AUTO_CMD_NACK : AUTO_CMD_ACK,
                                   payload, frame);
    Auto_Control_CachePiReply(requestSequence, requestOpcode, frame);
}

static void Auto_Control_SendEvent(uint8_t event, uint8_t target)
{
    uint8_t payload[8] = {0U};

    payload[0] = target;
    if (Auto_Control_SendPiFrame(0U, event, payload, NULL) == HAL_OK &&
        event == AUTO_EVENT_START)
    {
        control.piStartSent = 1U;
    }
}

static HAL_StatusTypeDef Auto_Control_SendImmediateFpga(uint8_t opcode,
                                                         const uint8_t payload[8])
{
    uint8_t frame[FPGA_AUTO_FRAME_SIZE];

    /* The FPGA validates every v2 command as an ACK-capable request.  These
     * safety commands deliberately do not reserve the pending transaction;
     * any late reply is harmlessly discarded after applying the command. */
    Auto_Control_BuildFrame(frame, AUTO_FLAG_ACK_REQUEST,
                            fpgaSequence++, opcode, payload);
    return FPGA_UART_SendAutoFrame(frame);
}

static uint8_t Auto_Control_TargetConfirmationValid(const uint8_t *payload)
{
    uint32_t tuningWord = Auto_Control_ReadU32Le(&payload[4]);

    return (control.pageActive != 0U && Auto_Control_IsBusy() != 0U &&
            payload[0] == control.target &&
            payload[0] >= AUTO_TARGET_DIAGONAL &&
            payload[0] <= AUTO_TARGET_EIGHT &&
            payload[1] != 0U && payload[3] == 0U &&
            tuningWord >= AUTO_TW_MIN_1KHZ &&
            tuningWord <= AUTO_TW_MAX_100KHZ) ? 1U : 0U;
}

static uint8_t Auto_Control_ProbeValid(uint8_t opcode, const uint8_t *payload)
{
    uint8_t index;

    /* Simplified Task5 bridge mode: once the Task5 page is active, probe
     * commands from the Pi are forwarded directly to the FPGA.  Do not gate
     * them on the STM32 visual-control state; the Pi owns the measurement
     * sequence and the STM32 is only a UART bridge here. */
    if (control.pageActive == 0U || payload[0] > 3U)
    {
        return 0U;
    }
    if (opcode == AUTO_CMD_PROBE_SINGLE)
    {
        for (index = 1U; index < 8U; index++)
        {
            if (payload[index] != 0U)
            {
                return 0U;
            }
        }
        return 1U;
    }
    if (opcode == AUTO_CMD_PROBE_DUAL)
    {
        if (payload[1] > 1U)
        {
            return 0U;
        }
        for (index = 2U; index < 8U; index++)
        {
            if (payload[index] != 0U)
            {
                return 0U;
            }
        }
        return 1U;
    }
    return 0U;
}

static void Auto_Control_ApplyProgress(const uint8_t *payload)
{
    if (payload[0] <= AUTO_STATE_ERROR)
    {
        control.state = payload[0];
    }
    control.stage = payload[1];
    control.quality = payload[2] > 100U ? 100U : payload[2];
    control.medianPoints = payload[3];
    control.frequencyMilliHz = Auto_Control_ReadU32Le(&payload[4]);
    if (payload[0] == AUTO_STATE_PROBE &&
        control.frequencyMilliHz != 0U && payload[1] <= 3U)
    {
        control.coarseFrequencyMilliHz = control.frequencyMilliHz;
        control.coarseWidthCode = payload[1];
    }
}

static void Auto_Control_ApplyLocked(const uint8_t *payload)
{
    uint32_t lockedFrequency = Auto_Control_ReadU32Le(&payload[4]);

    if (payload[0] == control.target && payload[0] >= 1U &&
        payload[0] <= 3U && payload[2] <= 3U &&
        lockedFrequency >= 1000000UL && lockedFrequency <= 100000000UL)
    {
        control.quality = payload[1] > 100U ? 100U : payload[1];
        control.coarseWidthCode = payload[2];
        control.frequencyMilliHz = lockedFrequency;
        control.frequencyCorrectionMilliHz =
            (int32_t)lockedFrequency - (int32_t)control.coarseFrequencyMilliHz;
        control.state = AUTO_STATE_LOCKED;
        control.lockTickMs = HAL_GetTick();
    }
}

static void Auto_Control_RememberPiRequest(const uint8_t *frame)
{
    uint8_t index;

    lastPiRequestValid = 1U;
    lastPiRequestSequence = frame[AUTO_FRAME_SEQUENCE_OFFSET];
    lastPiRequestOpcode = frame[AUTO_FRAME_OPCODE_OFFSET];
    for (index = 0U; index < 8U; index++)
    {
        lastPiRequestPayload[index] = frame[AUTO_FRAME_PAYLOAD_OFFSET + index];
    }
}

static uint8_t Auto_Control_IsDuplicatePiRequest(const uint8_t *frame)
{
    uint8_t index;

    if (lastPiRequestValid == 0U ||
        (frame[AUTO_FRAME_FLAGS_OFFSET] & AUTO_FLAG_RETRY) == 0U ||
        frame[AUTO_FRAME_SEQUENCE_OFFSET] != lastPiRequestSequence ||
        frame[AUTO_FRAME_OPCODE_OFFSET] != lastPiRequestOpcode)
    {
        return 0U;
    }
    for (index = 0U; index < 8U; index++)
    {
        if (frame[AUTO_FRAME_PAYLOAD_OFFSET + index] != lastPiRequestPayload[index])
        {
            return 0U;
        }
    }
    return 1U;
}

static void Auto_Control_ResendPiDuplicate(uint8_t sequence, uint8_t opcode)
{
    if (pending.active != 0U && pending.sourcePi != 0U &&
        pending.piSequence == sequence && pending.piOpcode == opcode)
    {
        pending.frame[AUTO_FRAME_FLAGS_OFFSET] |= AUTO_FLAG_RETRY;
        Auto_Control_WriteFrameCrc(pending.frame);
        if (FPGA_UART_SendAutoFrame(pending.frame) == HAL_OK)
        {
            pending.sentTickMs = HAL_GetTick();
        }
        return;
    }
    if (cachedPiReply.valid != 0U &&
        cachedPiReply.requestSequence == sequence &&
        cachedPiReply.requestOpcode == opcode)
    {
        (void)RPI_UART_Transmit(cachedPiReply.frame, sizeof(cachedPiReply.frame));
        return;
    }
    Auto_Control_SendPiReply(sequence, opcode, 1U, AUTO_RESULT_BUSY, NULL);
}

static void Auto_Control_CompletePending(uint8_t nack,
                                         const uint8_t details[8])
{
    uint8_t sourcePi = pending.sourcePi;
    uint8_t piSequence = pending.piSequence;
    uint8_t piOpcode = pending.piOpcode;
    uint8_t opcode = pending.opcode;
    uint8_t action = pending.action;
    uint8_t result = details != NULL ? details[2] : AUTO_RESULT_TRANSPORT;
    uint8_t probeWidth = pending.frame[AUTO_FRAME_PAYLOAD_OFFSET];
    uint8_t dualInterval = pending.frame[AUTO_FRAME_PAYLOAD_OFFSET + 1U];

    if (nack != 0U)
    {
        Auto_Control_ClearPending();
        control.fpgaArmed = 0U;
        if (sourcePi != 0U)
        {
            Auto_Control_SendPiReply(piSequence, piOpcode, 1U, result, details);
        }
        else if (control.pageActive != 0U)
        {
            control.state = AUTO_STATE_ERROR;
            control.errorCode = AUTO_ERROR_FPGA_NACK;
            control.uiDirty = 1U;
        }
        return;
    }

    Auto_Control_ClearPending();
    if (opcode == AUTO_CMD_ARM)
    {
        control.fpgaArmed = 1U;
        if (action == AUTO_PENDING_ACTION_START_PI &&
            control.pageActive != 0U && control.state == AUTO_STATE_WAIT_PI)
        {
            Auto_Control_SendEvent(AUTO_EVENT_START, control.target);
        }
    }
    else if (opcode == AUTO_CMD_TARGET && sourcePi != 0U)
    {
        control.state = AUTO_STATE_TRACK;
    }
    else if (opcode == AUTO_CMD_DISABLE && sourcePi != 0U)
    {
        control.state = AUTO_STATE_IDLE;
        control.fpgaArmed = 0U;
        control.piStartSent = 0U;
    }
    else if (opcode == AUTO_CMD_PROBE_SINGLE && sourcePi != 0U)
    {
        control.state = AUTO_STATE_PROBE;
        control.stage = probeWidth;
    }
    else if (opcode == AUTO_CMD_PROBE_DUAL && sourcePi != 0U)
    {
        control.state = AUTO_STATE_DUAL;
        control.stage = dualInterval;
    }

    if (sourcePi != 0U)
    {
        Auto_Control_SendPiReply(piSequence, piOpcode, 0U, result, details);
    }
    control.uiDirty = 1U;
}

static void Auto_Control_ProcessFpgaReplies(void)
{
    FPGA_UART_AutoReply reply;
    uint8_t nack;

    while (FPGA_UART_TakeAutoReply(&reply) != 0U)
    {
        nack = (reply.opcode == AUTO_CMD_NACK ||
                (reply.flags & AUTO_FLAG_RESPONSE_NACK) != 0U) ? 1U : 0U;
        if ((reply.opcode != AUTO_CMD_ACK && reply.opcode != AUTO_CMD_NACK) ||
            (reply.flags & (AUTO_FLAG_RESPONSE_ACK | AUTO_FLAG_RESPONSE_NACK)) == 0U)
        {
            continue;
        }
        if (pending.active == 0U || reply.payload[0] != pending.sequence ||
            reply.payload[1] != pending.opcode)
        {
            continue;
        }
        if (nack == 0U && reply.payload[2] > AUTO_RESULT_DUPLICATE)
        {
            nack = 1U;
        }
        Auto_Control_CompletePending(nack, reply.payload);
    }
}

static void Auto_Control_RequestArm(uint8_t startPiAfterAck)
{
    uint8_t payload[8] = {0U};

    /* Task5 operation must not depend on receiving the FPGA ACK on the shared
     * telemetry UART.  Send ARM as a best-effort command and let the Pi start;
     * later PROBE/TARGET commands are forwarded independently. */
    Auto_Control_ClearPending();
    if (Auto_Control_SendImmediateFpga(AUTO_CMD_ARM, payload) != HAL_OK)
    {
        if (control.pageActive != 0U)
        {
            control.state = AUTO_STATE_ERROR;
            control.errorCode = AUTO_ERROR_FPGA_TIMEOUT;
            control.uiDirty = 1U;
        }
        return;
    }
    control.fpgaArmed = 1U;
    if (startPiAfterAck != 0U && control.state == AUTO_STATE_WAIT_PI)
    {
        Auto_Control_SendEvent(AUTO_EVENT_START, control.target);
    }
}

static void Auto_Control_ForwardPiCommand(const uint8_t *frame)
{
    uint8_t sequence = frame[AUTO_FRAME_SEQUENCE_OFFSET];
    uint8_t opcode = frame[AUTO_FRAME_OPCODE_OFFSET];
    uint8_t flags = frame[AUTO_FRAME_FLAGS_OFFSET];
    const uint8_t *payload = &frame[AUTO_FRAME_PAYLOAD_OFFSET];
    uint8_t valid = 0U;
    uint8_t wantsReply = (flags & AUTO_FLAG_ACK_REQUEST) != 0U ? 1U : 0U;
    uint8_t armPayload[8] = {0U};

    if (control.pageActive == 0U)
    {
        if (wantsReply != 0U)
        {
            Auto_Control_SendPiReply(sequence, opcode, 1U,
                                     AUTO_RESULT_UNSUPPORTED, NULL);
        }
        return;
    }
    Auto_Control_ClearPending();

    if (opcode == AUTO_CMD_DISABLE)
    {
        uint8_t index;
        valid = 1U;
        for (index = 0U; index < 8U; index++)
        {
            if (payload[index] != 0U)
            {
                valid = 0U;
                break;
            }
        }
    }
    else if (opcode == AUTO_CMD_PROBE_SINGLE || opcode == AUTO_CMD_PROBE_DUAL)
    {
        valid = Auto_Control_ProbeValid(opcode, payload);
    }
    else if (opcode == AUTO_CMD_TARGET)
    {
        valid = Auto_Control_TargetConfirmationValid(payload);
    }

    if (valid == 0U)
    {
        if (wantsReply != 0U)
        {
            Auto_Control_SendPiReply(sequence, opcode, 1U,
                                     AUTO_RESULT_BAD_PAYLOAD, NULL);
        }
        return;
    }
    if ((opcode == AUTO_CMD_PROBE_SINGLE || opcode == AUTO_CMD_PROBE_DUAL ||
         opcode == AUTO_CMD_TARGET) && control.fpgaArmed == 0U)
    {
        if (Auto_Control_SendImmediateFpga(AUTO_CMD_ARM, armPayload) == HAL_OK)
        {
            control.fpgaArmed = 1U;
        }
    }

    if (Auto_Control_SendImmediateFpga(opcode, payload) != HAL_OK)
    {
        if (wantsReply != 0U)
        {
            Auto_Control_SendPiReply(sequence, opcode, 1U,
                                     AUTO_RESULT_TRANSPORT, NULL);
        }
        return;
    }

    if (opcode == AUTO_CMD_DISABLE)
    {
        control.state = AUTO_STATE_IDLE;
        control.fpgaArmed = 0U;
        control.piStartSent = 0U;
    }
    else if (opcode == AUTO_CMD_PROBE_SINGLE)
    {
        control.state = AUTO_STATE_PROBE;
        control.stage = payload[0];
    }
    else if (opcode == AUTO_CMD_PROBE_DUAL)
    {
        control.state = AUTO_STATE_DUAL;
        control.stage = payload[1];
    }
    else if (opcode == AUTO_CMD_TARGET)
    {
        control.state = AUTO_STATE_TRACK;
    }
    control.uiDirty = 1U;
    if (wantsReply != 0U)
    {
        Auto_Control_SendPiReply(sequence, opcode, 0U,
                                 AUTO_RESULT_ACCEPTED, NULL);
    }
}

static void Auto_Control_HandleFrame(const uint8_t *frame)
{
    uint8_t opcode = frame[AUTO_FRAME_OPCODE_OFFSET];
    uint8_t sequence = frame[AUTO_FRAME_SEQUENCE_OFFSET];
    uint8_t flags = frame[AUTO_FRAME_FLAGS_OFFSET];
    const uint8_t *payload = &frame[AUTO_FRAME_PAYLOAD_OFFSET];

    control.lastPiFrameTickMs = HAL_GetTick();
    control.piOnline = 1U;
    control.uiDirty = 1U;

    if (opcode == AUTO_CMD_ACK || opcode == AUTO_CMD_NACK ||
        (flags & (AUTO_FLAG_RESPONSE_ACK | AUTO_FLAG_RESPONSE_NACK)) != 0U)
    {
        return;
    }

    if (Auto_Control_IsForwardedOpcode(opcode) != 0U)
    {
        if (Auto_Control_IsDuplicatePiRequest(frame) != 0U)
        {
            Auto_Control_ResendPiDuplicate(sequence, opcode);
            return;
        }
        Auto_Control_RememberPiRequest(frame);
        Auto_Control_ForwardPiCommand(frame);
        return;
    }

    if (opcode == AUTO_STATUS_PROGRESS)
    {
        Auto_Control_ApplyProgress(payload);
    }
    else if (opcode == AUTO_STATUS_LOCKED)
    {
        Auto_Control_ApplyLocked(payload);
    }
    else if (opcode == AUTO_STATUS_ERROR)
    {
        control.errorCode = payload[0];
        control.target = payload[1];
        control.state = AUTO_STATE_ERROR;
    }
    else if (opcode == AUTO_STATUS_HEARTBEAT)
    {
        /* A heartbeat intentionally only refreshes the Pi liveness timer. */
    }
    else if ((flags & AUTO_FLAG_ACK_REQUEST) != 0U)
    {
        Auto_Control_SendPiReply(sequence, opcode, 1U, AUTO_RESULT_UNSUPPORTED, NULL);
    }
}

static void Auto_Control_ParseByte(uint8_t value)
{
    uint8_t valid;

    if (rxLength == 0U)
    {
        if (value == AUTO_SYNC_0)
        {
            rxFrame[0] = value;
            rxLength = 1U;
        }
        return;
    }
    if (rxLength == 1U)
    {
        if (value == AUTO_SYNC_1)
        {
            rxFrame[1] = value;
            rxLength = 2U;
        }
        else if (value != AUTO_SYNC_0)
        {
            rxLength = 0U;
        }
        return;
    }
    if (rxLength == 2U)
    {
        if (value == AUTO_PROTOCOL_VERSION)
        {
            rxFrame[2] = value;
            rxLength = 3U;
        }
        else
        {
            rxLength = value == AUTO_SYNC_0 ? 1U : 0U;
            if (rxLength != 0U)
            {
                rxFrame[0] = value;
            }
        }
        return;
    }

    rxFrame[rxLength++] = value;
    if (rxLength >= FPGA_AUTO_FRAME_SIZE)
    {
        valid = Auto_Control_FrameCrcValid(rxFrame);
        RPI_UART_RecordProtocolFrame(rxFrame, valid);
        if (valid != 0U)
        {
            Waveform_SetPiRxFrame(rxFrame[AUTO_FRAME_SEQUENCE_OFFSET],
                                  rxFrame[AUTO_FRAME_OPCODE_OFFSET],
                                  &rxFrame[AUTO_FRAME_PAYLOAD_OFFSET]);
            Auto_Control_HandleFrame(rxFrame);
        }
        rxLength = value == AUTO_SYNC_0 ? 1U : 0U;
        if (rxLength != 0U)
        {
            rxFrame[0] = value;
        }
    }
}

static void Auto_Control_ProcessPendingTimeout(uint32_t now)
{
    uint8_t sourcePi;
    uint8_t piSequence;
    uint8_t piOpcode;

    if (pending.active == 0U ||
        (now - pending.sentTickMs) < AUTO_FPGA_ACK_TIMEOUT_MS)
    {
        return;
    }
    if (pending.retries < AUTO_FPGA_RETRY_LIMIT)
    {
        pending.retries++;
        pending.frame[AUTO_FRAME_FLAGS_OFFSET] |= AUTO_FLAG_RETRY;
        Auto_Control_WriteFrameCrc(pending.frame);
        (void)FPGA_UART_SendAutoFrame(pending.frame);
        pending.sentTickMs = now;
        return;
    }

    sourcePi = pending.sourcePi;
    piSequence = pending.piSequence;
    piOpcode = pending.piOpcode;
    Auto_Control_ClearPending();
    control.fpgaArmed = 0U;
    if (sourcePi != 0U)
    {
        Auto_Control_SendPiReply(piSequence, piOpcode, 1U, AUTO_RESULT_TIMEOUT, NULL);
    }
    else if (control.pageActive != 0U)
    {
        control.state = AUTO_STATE_ERROR;
        control.errorCode = AUTO_ERROR_FPGA_TIMEOUT;
        control.uiDirty = 1U;
    }
}

void Auto_Control_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();

    gpio.Pin = AUTO_LED0_PIN | AUTO_LED1_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);

    Auto_Control_Pcf8574Init();
    Auto_Control_SetIndicators(0U, 0U, 0U);

    control.frequencyMilliHz = 0U;
    control.coarseFrequencyMilliHz = 0U;
    control.lastPiFrameTickMs = 0U;
    control.startTickMs = 0U;
    control.lockTickMs = 0U;
    control.lastUiTickMs = 0U;
    control.indicatorStateTickMs = 0U;
    control.frequencyCorrectionMilliHz = 0;
    control.target = AUTO_TARGET_DIAGONAL;
    control.state = AUTO_STATE_IDLE;
    control.probes = 0U;
    control.quality = 0U;
    control.stage = 0U;
    control.medianPoints = 0U;
    control.coarseWidthCode = 0U;
    control.errorCode = 0U;
    control.piOnline = 0U;
    control.pageActive = 0U;
    control.uiDirty = 0U;
    control.fpgaArmed = 0U;
    control.piStartSent = 0U;
    control.indicatorState = AUTO_STATE_IDLE;
    rxLength = 0U;
    txSequence = 0U;
    fpgaSequence = 0U;
    lastPiRequestValid = 0U;
    cachedPiReply.valid = 0U;
    Auto_Control_ClearPending();
    RPI_UART_Stop();
}

void Auto_Control_EnterPage(void)
{
    (void)RPI_UART_Start();
    control.pageActive = 1U;
    control.state = AUTO_STATE_IDLE;
    control.frequencyMilliHz = 0U;
    control.coarseFrequencyMilliHz = 0U;
    control.frequencyCorrectionMilliHz = 0;
    control.lastPiFrameTickMs = 0U;
    control.probes = 0U;
    control.quality = 0U;
    control.stage = 0U;
    control.medianPoints = 0U;
    control.coarseWidthCode = 0U;
    control.errorCode = 0U;
    control.piOnline = 0U;
    control.fpgaArmed = 0U;
    control.piStartSent = 0U;
    control.indicatorState = AUTO_STATE_IDLE;
    control.indicatorStateTickMs = HAL_GetTick();
    rxLength = 0U;
    lastPiRequestValid = 0U;
    cachedPiReply.valid = 0U;
    Auto_Control_ClearPending();
    control.uiDirty = 1U;
    Waveform_ClearPiRxFrame();
    Auto_Control_RequestArm(0U);
}

void Auto_Control_LeavePage(void)
{
    uint8_t payload[8] = {0U};

    if (Auto_Control_IsBusy() != 0U)
    {
        Auto_Control_SendEvent(AUTO_EVENT_CANCEL, control.target);
    }
    Auto_Control_ClearPending();
    (void)Auto_Control_SendImmediateFpga(AUTO_CMD_DISABLE, payload);
    control.pageActive = 0U;
    control.state = AUTO_STATE_IDLE;
    control.piOnline = 0U;
    control.fpgaArmed = 0U;
    control.piStartSent = 0U;
    rxLength = 0U;
    RPI_UART_Stop();
    Auto_Control_SetIndicators(0U, 0U, 0U);
}

void Auto_Control_StartTarget(uint8_t target)
{
    uint8_t previousTarget;

    if (control.pageActive == 0U ||
        target < AUTO_TARGET_DIAGONAL || target > AUTO_TARGET_EIGHT)
    {
        return;
    }

    previousTarget = control.target;
    if (control.piStartSent != 0U)
    {
        /* A target key always starts a fresh measurement while Task5 remains
         * open.  CANCEL is serialized before the new START, so the Pi can
         * leave an active, locked or error session without a blocking delay. */
        Auto_Control_SendEvent(AUTO_EVENT_CANCEL, previousTarget);
    }

    control.target = target;
    control.state = AUTO_STATE_WAIT_PI;
    control.frequencyMilliHz = 0U;
    control.coarseFrequencyMilliHz = 0U;
    control.frequencyCorrectionMilliHz = 0;
    control.probes = 0U;
    control.quality = 0U;
    control.stage = 0U;
    control.medianPoints = 0U;
    control.coarseWidthCode = 0U;
    control.errorCode = 0U;
    control.piStartSent = 0U;
    control.startTickMs = HAL_GetTick();
    control.uiDirty = 1U;

    /* Start the Pi immediately after best-effort ARM forwarding.  The LCD
     * UART table is now the diagnostic source for whether the FPGA also
     * produced a Task5 ACK. */
    Auto_Control_RequestArm(1U);
}

uint8_t Auto_Control_IsBusy(void)
{
    return (control.state == AUTO_STATE_WAIT_PI ||
            control.state == AUTO_STATE_PROBE ||
            control.state == AUTO_STATE_DUAL ||
            control.state == AUTO_STATE_TRACK) ? 1U : 0U;
}

uint8_t Auto_Control_IsPiOnline(void)
{
    return control.piOnline;
}

void Auto_Control_Poll(void)
{
    uint8_t value;
    uint32_t now = HAL_GetTick();
    uint8_t online;

    Auto_Control_ProcessFpgaReplies();
    while (control.pageActive != 0U && RPI_UART_ReadByte(&value) != 0U)
    {
        Auto_Control_ParseByte(value);
    }
    Auto_Control_ProcessPendingTimeout(now);

    /* Simplified bridge mode: the Pi no longer sends periodic heartbeats or
     * progress packets.  Treat it as online after the first valid frame and
     * do not force ARM/CANCEL just because the camera is busy measuring. */
    online = (control.pageActive != 0U &&
              control.lastPiFrameTickMs != 0U) ? 1U : 0U;
    if (online != control.piOnline)
    {
        control.piOnline = online;
        control.uiDirty = 1U;
    }

    Auto_Control_UpdateIndicators(now);
    if (control.pageActive != 0U &&
        (control.uiDirty != 0U ||
         (now - control.lastUiTickMs) >= AUTO_UI_REFRESH_MS))
    {
        Waveform_SetAutoState(control.target, control.state,
                              control.frequencyMilliHz,
                              control.frequencyCorrectionMilliHz,
                              control.stage, control.medianPoints,
                              control.quality, control.piOnline,
                              control.errorCode);
        control.lastUiTickMs = now;
        control.uiDirty = 0U;
    }
}
