#include "waveform.h"

#include "lcd.h"
#include "usart.h"
#include "zh_font.h"

#define SAMPLE_COUNT                 WAVEFORM_SAMPLE_COUNT
#define ADC_CLOCK_HZ                 50000000UL
#define ADC_TICK_NS                  20UL
#define LINK_TIMEOUT_MS              2000UL
#define DISPLAY_REFRESH_MS           100UL
#define PHASE_REASON_HOLD_MS         1500UL
#define PHASE_FILTER_SAMPLES         7U
#define PHASE_STATE_CONFIRM_FRAMES   3U

#define PHASE_FLAG_SIGNAL_PRESENT    0x01U
#define PHASE_FLAG_VALID             0x02U
#define PHASE_FLAG_STABLE            0x04U
#define PHASE_FLAG_INVERTED          0x08U
#define PHASE_REASON_MASK            0xF0U
#define PHASE_REASON_SHIFT           4U

#define PHASE_DISPLAY_WAIT           0U
#define PHASE_DISPLAY_UNSTABLE       1U
#define PHASE_DISPLAY_STABLE         2U

/* RGB888 转 RGB565,便于直接采用 ui_mock/index.html 的柔和配色。 */
#define RGB565(r, g, b)              ((((uint16_t)(r) & 0xF8U) << 8U) | \
                                      (((uint16_t)(g) & 0xFCU) << 3U) | \
                                      ((uint16_t)(b) >> 3U))

#define COLOR_BG                     RGB565(0xF4U, 0xF5U, 0xF7U)
#define COLOR_HEADER                 RGB565(0xECU, 0xEEU, 0xF2U)
#define COLOR_PANEL                  RGB565(0xFBU, 0xFBU, 0xFDU)
#define COLOR_PANEL_BORDER           RGB565(0xDDU, 0xDFU, 0xE5U)
#define COLOR_TITLE                  RGB565(0x4AU, 0x52U, 0x61U)
#define COLOR_TEXT                   RGB565(0x56U, 0x5FU, 0x6EU)
#define COLOR_MUTED                  RGB565(0x8AU, 0x91U, 0xA0U)
#define COLOR_SUB                    RGB565(0xA5U, 0xAAU, 0xB6U)
#define COLOR_ACCENT                 RGB565(0xD8U, 0xDBU, 0xE1U)
#define COLOR_VALUE                  RGB565(0x46U, 0x58U, 0x6EU)
#define COLOR_PHASE                  RGB565(0x4EU, 0x6EU, 0x5EU)
#define COLOR_OK                     RGB565(0x4FU, 0x8AU, 0x6DU)
#define COLOR_WARN                   RGB565(0xA5U, 0x85U, 0x4BU)
#define COLOR_BAD                    RGB565(0xB0U, 0x6AU, 0x76U)
#define COLOR_INFO                   RGB565(0x5DU, 0x7FU, 0x9EU)

#define FREQ_X1                      16U
#define FREQ_Y1                      62U
#define FREQ_X2                      382U
#define FREQ_Y2                      166U
#define PERIOD_X1                    398U
#define PERIOD_Y1                    62U
#define PERIOD_X2                    783U
#define PERIOD_Y2                    166U
#define PHASE_X1                     16U
#define PHASE_Y1                     178U
#define PHASE_X2                     783U
#define PHASE_Y2                     321U
#define AD_X1                        16U
#define AD_Y1                        333U
#define AD_X2                        382U
#define AD_Y2                        465U
#define UART_X1                      398U
#define UART_Y1                      333U
#define UART_X2                      783U
#define UART_Y2                      465U

static uint16_t samples[SAMPLE_COUNT];
static uint16_t pendingSamples[SAMPLE_COUNT];

static uint32_t pendingFrequencyHz;
static uint32_t pendingSampleDiv;
static uint32_t pendingPeriodCycles;
static int32_t pendingPhaseDeltaTicks;
static uint32_t pendingAppliedDelayTicks;
static uint8_t pendingTelemetryValid;
static uint8_t pendingFlags;
static uint8_t pendingSequence;
static uint8_t framePending;

static uint32_t frequencyHz;
static uint32_t sampleDiv;
static uint32_t sampleRateHz;
static uint32_t phasePeriodCycles;
static int32_t phaseDeltaTicks;
static uint32_t appliedDelayTicks;
static uint8_t phaseTelemetryValid;
static uint8_t signalFlags;
static uint8_t frameSequence;
static uint8_t frameAvailable;
static uint8_t linkTimedOut;
static uint32_t lastFrameTickMs;

static uint16_t peakToPeakMv;
static uint16_t rmsMv;
static int32_t offsetMv;
static uint16_t ad1MinimumCode;
static uint16_t ad1MaximumCode;

static int32_t phaseDeltaHistory[PHASE_FILTER_SAMPLES];
static uint32_t phasePeriodHistory[PHASE_FILTER_SAMPLES];
static uint8_t phaseHistoryCount;
static uint8_t phaseHistoryIndex;
static uint8_t phaseHistoryInverted;
static int32_t filteredPhaseDeltaTicks;
static uint32_t filteredPhasePeriodCycles;
static uint32_t phaseJitterTicks;
static uint8_t phaseDisplayState;
static uint8_t phaseDisplayCandidate;
static uint8_t phaseDisplayCandidateCount;
static uint8_t latchedPhaseReason;
static uint32_t latchedPhaseReasonTickMs;

static uint8_t controlProblem = 1U;
static uint8_t controlAmplitudePercent = 50U;
static uint8_t controlTxOk;
static uint8_t autoTarget;
static uint8_t autoState;
static uint32_t autoFrequencyMilliHz;
static int32_t autoFrequencyCorrectionMilliHz;
static uint8_t autoProbes;
static uint8_t autoQuality;
static uint8_t autoPiOnline;
static uint8_t autoStage;
static uint8_t autoMedianPoints;
static uint8_t autoErrorCode;
static uint8_t autoPiRxSequence;
static uint8_t autoPiRxCommand;
static uint8_t autoPiRxPayload[8];
static uint8_t autoPiRxValid;
static FPGA_UART_Stats uartStats;
static uint32_t fallbackBytesReceived;
static uint32_t fallbackValidFrames;
static uint32_t fallbackTotalErrors;

static uint8_t displayDirty;
static uint8_t headerDirty;
static uint32_t lastDisplayTickMs;

static const char glyphCharacters[] =
    " 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ:.-+/()%";

static const uint8_t glyphRows[][7] = {
    {0,0,0,0,0,0,0},
    {14,17,19,21,25,17,14},{4,12,4,4,4,4,14},{14,17,1,2,4,8,31},
    {30,1,1,14,1,1,30},{2,6,10,18,31,2,2},{31,16,16,30,1,1,30},
    {14,16,16,30,17,17,14},{31,1,2,4,8,8,8},{14,17,17,14,17,17,14},
    {14,17,17,15,1,1,14},
    {14,17,17,31,17,17,17},{30,17,17,30,17,17,30},{14,17,16,16,16,17,14},
    {30,17,17,17,17,17,30},{31,16,16,30,16,16,31},{31,16,16,30,16,16,16},
    {14,17,16,23,17,17,15},{17,17,17,31,17,17,17},{14,4,4,4,4,4,14},
    {7,2,2,2,2,18,12},{17,18,20,24,20,18,17},{16,16,16,16,16,16,31},
    {17,27,21,21,17,17,17},{17,25,21,19,17,17,17},{14,17,17,17,17,17,14},
    {30,17,17,30,16,16,16},{14,17,17,17,21,18,13},{30,17,17,30,20,18,17},
    {15,16,16,14,1,1,30},{31,4,4,4,4,4,4},{17,17,17,17,17,17,14},
    {17,17,17,17,17,10,4},{17,17,17,21,21,21,10},{17,17,10,4,10,17,17},
    {17,17,10,4,4,4,4},{31,1,2,4,8,16,31},
    {0,4,0,0,4,0,0},{0,0,0,0,0,4,4},{0,0,0,31,0,0,0},
    {0,4,4,31,4,4,0},{1,2,4,8,16,0,0},{14,17,2,4,8,17,14},
    {6,9,10,4,10,9,6},{24,25,2,4,8,19,3}
};

static const uint8_t *Waveform_FindGlyph(char character)
{
    uint16_t index;

    for (index = 0U; glyphCharacters[index] != '\0'; index++)
    {
        if (glyphCharacters[index] == character)
        {
            return glyphRows[index];
        }
    }
    return glyphRows[0];
}

static void Waveform_DrawCharacter(uint16_t x, uint16_t y, char character,
                                   uint16_t color, uint8_t scale)
{
    const uint8_t *rows = Waveform_FindGlyph(character);
    uint8_t row;
    uint8_t column;

    for (row = 0U; row < 7U; row++)
    {
        for (column = 0U; column < 5U; column++)
        {
            if ((rows[row] & (1U << (4U - column))) != 0U)
            {
                LCD_Fill(x + column * scale, y + row * scale,
                         x + column * scale + scale - 1U,
                         y + row * scale + scale - 1U, color);
            }
        }
    }
}

/* 绘制一个 16x16 中文字模;scale 时每个点画 scale x scale 色块。 */
static void Waveform_DrawZhGlyph(uint16_t x, uint16_t y, int glyphIndex,
                                 uint16_t color, uint8_t scale)
{
    const uint8_t *bitmap = zhFontBitmaps[glyphIndex];
    uint8_t row;
    uint8_t column;

    for (row = 0U; row < ZH_FONT_HEIGHT; row++)
    {
        for (column = 0U; column < ZH_FONT_WIDTH; column++)
        {
            if ((bitmap[row * 2U + column / 8U] &
                 (0x80U >> (column % 8U))) != 0U)
            {
                LCD_Fill((uint16_t)(x + column * scale),
                         (uint16_t)(y + row * scale),
                         (uint16_t)(x + column * scale + scale - 1U),
                         (uint16_t)(y + row * scale + scale - 1U), color);
            }
        }
    }
}

/* 解码 text 处的一个 UTF-8 字符,返回码点;无效序列返回 0xFFFF。 */
static uint16_t Waveform_DecodeUtf8(const char *text, uint8_t *length)
{
    uint8_t lead = (uint8_t)text[0];

    if (lead < 0x80U)
    {
        *length = 1U;
        return lead;
    }
    if ((lead & 0xE0U) == 0xC0U &&
        ((uint8_t)text[1] & 0xC0U) == 0x80U)
    {
        *length = 2U;
        return (uint16_t)(((uint16_t)(lead & 0x1FU) << 6U) |
                          ((uint8_t)text[1] & 0x3FU));
    }
    if ((lead & 0xF0U) == 0xE0U &&
        ((uint8_t)text[1] & 0xC0U) == 0x80U &&
        ((uint8_t)text[2] & 0xC0U) == 0x80U)
    {
        *length = 3U;
        return (uint16_t)(((uint16_t)(lead & 0x0FU) << 12U) |
                          (((uint16_t)((uint8_t)text[1] & 0x3FU)) << 6U) |
                          ((uint8_t)text[2] & 0x3FU));
    }
    *length = 1U;
    return 0xFFFFU;
}

static void Waveform_DrawText(uint16_t x, uint16_t y, const char *text,
                              uint16_t color, uint8_t scale)
{
    while (*text != '\0')
    {
        uint8_t length;
        uint16_t codepoint = Waveform_DecodeUtf8(text, &length);

        if (codepoint < 0x80U)
        {
            Waveform_DrawCharacter(x, y, (char)codepoint, color, scale);
            x = (uint16_t)(x + 6U * scale);
        }
        else
        {
            int glyphIndex = ZhFont_Find(codepoint);

            if (glyphIndex >= 0)
            {
                Waveform_DrawZhGlyph(x, y, glyphIndex, color, scale);
            }
            /* 未收录的字只步进,不画,避免出现错误字形。 */
            x = (uint16_t)(x + (ZH_FONT_WIDTH + 2U) * scale);
        }
        text += length;
    }
}

/* 计算 text 绘制后的像素宽度,供布局对齐使用。 */
static uint16_t Waveform_TextWidth(const char *text, uint8_t scale)
{
    uint16_t width = 0U;

    while (*text != '\0')
    {
        uint8_t length;
        uint16_t codepoint = Waveform_DecodeUtf8(text, &length);

        width = (uint16_t)(width +
                           (codepoint < 0x80U ? 6U * scale :
                            (ZH_FONT_WIDTH + 2U) * scale));
        text += length;
    }
    return width;
}

static void Waveform_UintToText(uint32_t value, char *text, uint8_t digits)
{
    uint8_t index;

    for (index = 0U; index < digits; index++)
    {
        text[digits - index - 1U] = (char)('0' + value % 10U);
        value /= 10U;
    }
    text[digits] = '\0';
}

static char Waveform_HexDigit(uint8_t value)
{
    value &= 0x0FU;
    return value < 10U ? (char)('0' + value) :
                         (char)('A' + value - 10U);
}

static void Waveform_ByteToHex(uint8_t value, char text[3])
{
    text[0] = Waveform_HexDigit((uint8_t)(value >> 4U));
    text[1] = Waveform_HexDigit(value);
    text[2] = '\0';
}

static uint8_t Waveform_UintToCompactText(uint32_t value, char *text)
{
    uint8_t digits = 0U;
    uint8_t index;
    char temporary;

    do
    {
        text[digits++] = (char)('0' + value % 10U);
        value /= 10U;
    } while (value != 0U && digits < 10U);

    for (index = 0U; index < digits / 2U; index++)
    {
        temporary = text[index];
        text[index] = text[digits - index - 1U];
        text[digits - index - 1U] = temporary;
    }
    text[digits] = '\0';
    return digits;
}

static void Waveform_DrawUnsigned(uint16_t x, uint16_t y, uint32_t value,
                                  const char *unit, uint16_t color,
                                  uint8_t scale)
{
    char text[11];
    uint8_t digits = Waveform_UintToCompactText(value, text);

    Waveform_DrawText(x, y, text, color, scale);
    if (unit != NULL && unit[0] != '\0')
    {
        Waveform_DrawText((uint16_t)(x + digits * 6U * scale + 6U),
                          (uint16_t)(y + (scale > 1U ? 7U : 0U)),
                          unit, COLOR_MUTED, 1U);
    }
}

static void Waveform_DrawSigned(uint16_t x, uint16_t y, int32_t value,
                                uint8_t digits, const char *unit,
                                uint16_t color, uint8_t scale)
{
    char text[11];
    uint32_t magnitude = value < 0 ?
                         (uint32_t)(-(int64_t)value) : (uint32_t)value;

    Waveform_DrawText(x, y, value < 0 ? "-" : "+", color, scale);
    Waveform_UintToText(magnitude, text, digits);
    Waveform_DrawText((uint16_t)(x + 6U * scale), y, text, color, scale);
    if (unit != NULL && unit[0] != '\0')
    {
        Waveform_DrawText((uint16_t)(x + (digits + 1U) * 6U * scale + 6U),
                          (uint16_t)(y + (scale > 1U ? 7U : 0U)),
                          unit, COLOR_MUTED, 1U);
    }
}

static void Waveform_DrawSignedTenths(uint16_t x, uint16_t y, int32_t value,
                                      uint8_t integerDigits,
                                      const char *unit, uint16_t color,
                                      uint8_t scale)
{
    char text[11];
    uint32_t magnitude = value < 0 ?
                         (uint32_t)(-(int64_t)value) : (uint32_t)value;
    uint16_t cursor = x;

    Waveform_DrawText(cursor, y, value < 0 ? "-" : "+", color, scale);
    cursor = (uint16_t)(cursor + 6U * scale);
    Waveform_UintToText(magnitude / 10U, text, integerDigits);
    Waveform_DrawText(cursor, y, text, color, scale);
    cursor = (uint16_t)(cursor + integerDigits * 6U * scale);
    Waveform_DrawText(cursor, y, ".", color, scale);
    cursor = (uint16_t)(cursor + 6U * scale);
    Waveform_UintToText(magnitude % 10U, text, 1U);
    Waveform_DrawText(cursor, y, text, color, scale);
    cursor = (uint16_t)(cursor + 6U * scale + 6U);
    Waveform_DrawText(cursor, (uint16_t)(y + (scale > 1U ? 7U : 0U)),
                      unit, COLOR_MUTED, 1U);
}

static void Waveform_DrawPanel(uint16_t x1, uint16_t y1,
                               uint16_t x2, uint16_t y2)
{
    LCD_Fill(x1, y1, x2, y2, COLOR_PANEL);
    POINT_COLOR = COLOR_PANEL_BORDER;
    LCD_DrawRectangle(x1, y1, x2, y2);
}

static void Waveform_ClearPanelInterior(uint16_t x1, uint16_t y1,
                                        uint16_t x2, uint16_t y2)
{
    LCD_Fill((uint16_t)(x1 + 1U), (uint16_t)(y1 + 1U),
             (uint16_t)(x2 - 1U), (uint16_t)(y2 - 1U), COLOR_PANEL);
}

static uint32_t Waveform_Isqrt64(uint64_t value)
{
    uint64_t result = 0U;
    uint64_t bit = (uint64_t)1U << 62U;

    while (bit > value)
    {
        bit >>= 2U;
    }
    while (bit != 0U)
    {
        if (value >= result + bit)
        {
            value -= result + bit;
            result = (result >> 1U) + bit;
        }
        else
        {
            result >>= 1U;
        }
        bit >>= 2U;
    }
    return (uint32_t)result;
}

static int32_t Waveform_CodeToMillivolts(uint16_t code)
{
    return (int32_t)(((uint32_t)code * 10000U + 2047U) / 4095U) - 5000;
}

static void Waveform_ComputeMeasurements(void)
{
    uint16_t index;
    uint16_t minimum = 4095U;
    uint16_t maximum = 0U;
    int64_t sum = 0;
    uint64_t sumSquares = 0U;
    int32_t millivolts;

    for (index = 0U; index < SAMPLE_COUNT; index++)
    {
        if (samples[index] < minimum)
        {
            minimum = samples[index];
        }
        if (samples[index] > maximum)
        {
            maximum = samples[index];
        }
        sum += Waveform_CodeToMillivolts(samples[index]);
    }

    ad1MinimumCode = minimum;
    ad1MaximumCode = maximum;
    peakToPeakMv = (uint16_t)(((uint32_t)(maximum - minimum) * 10000U +
                               2047U) / 4095U);
    offsetMv = (int32_t)(sum / (int32_t)SAMPLE_COUNT);

    for (index = 0U; index < SAMPLE_COUNT; index++)
    {
        millivolts = Waveform_CodeToMillivolts(samples[index]) - offsetMv;
        sumSquares += (uint64_t)((int64_t)millivolts * millivolts);
    }
    rmsMv = (uint16_t)Waveform_Isqrt64(sumSquares / SAMPLE_COUNT);
}

static int32_t Waveform_MedianI32(const int32_t *values, uint8_t count)
{
    int32_t sorted[PHASE_FILTER_SAMPLES];
    int32_t current;
    uint8_t index;
    uint8_t insert;

    for (index = 0U; index < count; index++)
    {
        current = values[index];
        insert = index;
        while (insert > 0U && sorted[insert - 1U] > current)
        {
            sorted[insert] = sorted[insert - 1U];
            insert--;
        }
        sorted[insert] = current;
    }
    return sorted[count >> 1U];
}

static uint32_t Waveform_MedianU32(const uint32_t *values, uint8_t count)
{
    uint32_t sorted[PHASE_FILTER_SAMPLES];
    uint32_t current;
    uint8_t index;
    uint8_t insert;

    for (index = 0U; index < count; index++)
    {
        current = values[index];
        insert = index;
        while (insert > 0U && sorted[insert - 1U] > current)
        {
            sorted[insert] = sorted[insert - 1U];
            insert--;
        }
        sorted[insert] = current;
    }
    return sorted[count >> 1U];
}

static void Waveform_UpdatePhaseHistory(int32_t deltaTicks,
                                        uint32_t periodCycles,
                                        uint8_t flags)
{
    int32_t minimumDelta;
    int32_t maximumDelta;
    uint32_t previousPeriod;
    uint32_t periodDifference;
    uint32_t periodTolerance;
    uint8_t previousIndex;
    uint8_t inverted = (flags & PHASE_FLAG_INVERTED) != 0U ? 1U : 0U;
    uint8_t index;

    if (phaseHistoryCount != 0U)
    {
        previousIndex = phaseHistoryIndex == 0U ?
                        (PHASE_FILTER_SAMPLES - 1U) :
                        (uint8_t)(phaseHistoryIndex - 1U);
        previousPeriod = phasePeriodHistory[previousIndex];
        periodDifference = periodCycles > previousPeriod ?
                           periodCycles - previousPeriod :
                           previousPeriod - periodCycles;
        periodTolerance = previousPeriod >> 3U;
        if (periodTolerance < 8U)
        {
            periodTolerance = 8U;
        }
        if (inverted != phaseHistoryInverted ||
            periodDifference > periodTolerance)
        {
            phaseHistoryCount = 0U;
            phaseHistoryIndex = 0U;
        }
    }

    phaseHistoryInverted = inverted;
    phaseDeltaHistory[phaseHistoryIndex] = deltaTicks;
    phasePeriodHistory[phaseHistoryIndex] = periodCycles;
    phaseHistoryIndex++;
    if (phaseHistoryIndex >= PHASE_FILTER_SAMPLES)
    {
        phaseHistoryIndex = 0U;
    }
    if (phaseHistoryCount < PHASE_FILTER_SAMPLES)
    {
        phaseHistoryCount++;
    }

    filteredPhaseDeltaTicks = Waveform_MedianI32(phaseDeltaHistory,
                                                  phaseHistoryCount);
    filteredPhasePeriodCycles = Waveform_MedianU32(phasePeriodHistory,
                                                    phaseHistoryCount);
    minimumDelta = phaseDeltaHistory[0];
    maximumDelta = phaseDeltaHistory[0];
    for (index = 1U; index < phaseHistoryCount; index++)
    {
        if (phaseDeltaHistory[index] < minimumDelta)
        {
            minimumDelta = phaseDeltaHistory[index];
        }
        if (phaseDeltaHistory[index] > maximumDelta)
        {
            maximumDelta = phaseDeltaHistory[index];
        }
    }
    phaseJitterTicks = (uint32_t)((int64_t)maximumDelta - minimumDelta);
}

static void Waveform_UpdatePhaseDisplayStatus(uint8_t flags)
{
    uint8_t candidate;
    uint8_t reasonCode = (uint8_t)((flags & PHASE_REASON_MASK) >>
                                   PHASE_REASON_SHIFT);

    if ((flags & PHASE_FLAG_STABLE) != 0U)
    {
        candidate = PHASE_DISPLAY_STABLE;
    }
    else if ((flags & PHASE_FLAG_VALID) != 0U)
    {
        candidate = PHASE_DISPLAY_UNSTABLE;
    }
    else
    {
        candidate = PHASE_DISPLAY_WAIT;
    }

    if (candidate != phaseDisplayCandidate)
    {
        phaseDisplayCandidate = candidate;
        phaseDisplayCandidateCount = 1U;
    }
    else if (phaseDisplayCandidateCount < PHASE_STATE_CONFIRM_FRAMES)
    {
        phaseDisplayCandidateCount++;
    }

    if (phaseDisplayCandidateCount >= PHASE_STATE_CONFIRM_FRAMES)
    {
        phaseDisplayState = candidate;
    }

    if (phaseDisplayState == PHASE_DISPLAY_STABLE)
    {
        latchedPhaseReason = 0U;
    }
    else if (reasonCode != 0U)
    {
        latchedPhaseReason = reasonCode;
        latchedPhaseReasonTickMs = HAL_GetTick();
    }
}

static int32_t Waveform_PhaseTenths(int32_t deltaTicks, uint32_t periodTicks)
{
    int64_t scaled;

    if (periodTicks == 0U)
    {
        return 0;
    }
    scaled = (int64_t)deltaTicks * 3600;
    scaled += scaled >= 0 ? (int64_t)periodTicks / 2 :
                            -(int64_t)periodTicks / 2;
    scaled /= (int64_t)periodTicks;
    if (scaled > 9999)
    {
        return 9999;
    }
    if (scaled < -9999)
    {
        return -9999;
    }
    return (int32_t)scaled;
}

static const char *Waveform_PhaseReasonText(uint8_t reason)
{
    switch (reason)
    {
        case FPGA_UART_REASON_ACQUIRE:    return "捕获中";
        case FPGA_UART_REASON_X_LOSS:     return "信号丢失";
        case FPGA_UART_REASON_PERIOD:     return "周期跳变";
        case FPGA_UART_REASON_REF_LOW:    return "参考过低";
        case FPGA_UART_REASON_FB_LOW:     return "反馈过低";
        case FPGA_UART_REASON_P_CHANGE:   return "周期变化";
        case FPGA_UART_REASON_FB_TIMEOUT: return "反馈超时";
        case FPGA_UART_REASON_WINDOW:     return "窗口限制";
        case FPGA_UART_REASON_JITTER:     return "抖动过大";
        case FPGA_UART_REASON_POLARITY:   return "极性翻转";
        case FPGA_UART_REASON_OFF:        return "已关闭";
        default:                          return "无";
    }
}

static const char *Waveform_TaskTargetText(void)
{
    switch (controlProblem)
    {
        case 1U: return "直线";
        case 2U: return "圆形";
        case 3U: return "8字";
        case 4U: return "椭圆";
        default: return "视觉";
    }
}

static const char *Waveform_AutoTargetText(void)
{
    if (autoTarget == 2U)
    {
        return "圆形";
    }
    if (autoTarget == 3U)
    {
        return "8字";
    }
    return "直线";
}

static const char *Waveform_AutoStateText(void)
{
    switch (autoState)
    {
        case 1U: return "等待";
        case 2U: return "粗调";
        case 3U: return "细调";
        case 4U: return "跟踪";
        case 5U: return "锁定";
        case 6U: return "错误";
        default: return "就绪";
    }
}

/* 粗调/细调阶段的时间档位,紧跟阶段名用小字显示。 */
static const char *Waveform_AutoStageMsText(void)
{
    if (autoState == 2U)
    {
        if (autoStage == 0U) return "0.1MS";
        if (autoStage == 1U) return "0.5MS";
        if (autoStage == 2U) return "2MS";
        return "5MS";
    }
    return autoStage == 0U ? "3MS" : "7MS";
}

static const char *Waveform_AutoErrorText(void)
{
    switch (autoErrorCode)
    {
        case 1U: return "超出视距";
        case 2U: return "粗调失败";
        case 3U: return "相位不稳";
        case 4U: return "超时";
        case 5U: return "已取消";
        case 6U: return "摄像头故障";
        case 7U: return "PI离线";
        case 8U: return "FPGA超时";
        case 9U: return "FPGA拒绝";
        default: return "未知";
    }
}

static void Waveform_DrawStaticLayout(void)
{
    LCD_Clear(COLOR_BG);
    LCD_Fill(0U, 0U, 799U, 46U, COLOR_HEADER);
    LCD_Fill(0U, 47U, 799U, 49U, COLOR_ACCENT);
    Waveform_DrawText(16U, 15U, "李萨如数据监视器", COLOR_TITLE, 1U);

    Waveform_DrawPanel(FREQ_X1, FREQ_Y1, FREQ_X2, FREQ_Y2);
    Waveform_DrawPanel(PERIOD_X1, PERIOD_Y1, PERIOD_X2, PERIOD_Y2);
    Waveform_DrawPanel(PHASE_X1, PHASE_Y1, PHASE_X2, PHASE_Y2);
    Waveform_DrawPanel(AD_X1, AD_Y1, AD_X2, AD_Y2);
    Waveform_DrawPanel(UART_X1, UART_Y1, UART_X2, UART_Y2);
}

static void Waveform_DrawHeader(void)
{
    const char *linkText;
    uint16_t linkColor;
    char text[4];

    LCD_Fill(430U, 4U, 797U, 43U, COLOR_HEADER);
    /* 任务名:汉字与数字混排,数字小字底对齐(y 加大 9)。 */
    Waveform_DrawText(436U, 15U, "任务", COLOR_INFO, 1U);
    text[0] = (char)('0' + controlProblem);
    text[1] = '\0';
    Waveform_DrawText(478U, 24U, text, COLOR_INFO, 1U);
    if (controlProblem == 3U)
    {
        Waveform_DrawText(490U, 24U, "8", COLOR_INFO, 1U);
        Waveform_DrawText(502U, 15U, "字", COLOR_INFO, 1U);
    }
    else
    {
        Waveform_DrawText(490U, 15U, Waveform_TaskTargetText(),
                          COLOR_INFO, 1U);
    }

    if (controlProblem == 5U)
    {
        uint16_t stateColor = autoState == 6U ? COLOR_BAD : COLOR_PHASE;
        uint16_t cursor = 574U;

        if (autoTarget == 3U)
        {
            Waveform_DrawText(532U, 24U, "8", COLOR_TEXT, 1U);
            Waveform_DrawText(544U, 15U, "字", COLOR_TEXT, 1U);
        }
        else
        {
            Waveform_DrawText(532U, 15U, Waveform_AutoTargetText(),
                              COLOR_TEXT, 1U);
        }
        Waveform_DrawText(cursor, 15U, Waveform_AutoStateText(),
                          stateColor, 1U);
        cursor = (uint16_t)(cursor +
                 Waveform_TextWidth(Waveform_AutoStateText(), 1U));
        if (autoState == 2U || autoState == 3U)
        {
            Waveform_DrawText((uint16_t)(cursor + 6U), 24U,
                              Waveform_AutoStageMsText(), stateColor, 1U);
        }
        Waveform_DrawText(660U, 24U, "PI",
                          autoPiOnline != 0U ? COLOR_OK : COLOR_WARN, 1U);
        Waveform_DrawText(676U, 15U,
                          autoPiOnline != 0U ? "在线" : "离线",
                          autoPiOnline != 0U ? COLOR_OK : COLOR_WARN, 1U);
    }
    else
    {
        if (controlProblem == 4U)
        {
            Waveform_DrawText(532U, 15U, "自动", COLOR_PHASE, 1U);
            Waveform_DrawText(574U, 15U, "幅度", COLOR_MUTED, 1U);
            Waveform_UintToText(controlAmplitudePercent, text, 3U);
            Waveform_DrawText(614U, 24U, text, COLOR_TEXT, 1U);
            Waveform_DrawText(634U, 24U, "%", COLOR_MUTED, 1U);
            Waveform_DrawText(646U, 15U,
                              controlTxOk != 0U ? "发送正常" : "发送异常",
                              controlTxOk != 0U ? COLOR_OK : COLOR_BAD, 1U);
        }
        else
        {
            Waveform_DrawText(532U, 15U, "自动锁定", COLOR_PHASE, 1U);
            Waveform_DrawText(612U, 15U,
                              controlTxOk != 0U ? "控制正常" : "控制异常",
                              controlTxOk != 0U ? COLOR_OK : COLOR_BAD, 1U);
        }
    }

    if (frameAvailable == 0U)
    {
        linkText = "等待";
        linkColor = COLOR_WARN;
    }
    else if (linkTimedOut != 0U)
    {
        linkText = "链路断开";
        linkColor = COLOR_BAD;
    }
    else if ((signalFlags & PHASE_FLAG_SIGNAL_PRESENT) == 0U)
    {
        linkText = "无信号";
        linkColor = COLOR_WARN;
    }
    else
    {
        linkText = "链路在线";
        linkColor = COLOR_OK;
    }
    Waveform_DrawText((uint16_t)(797U - Waveform_TextWidth(linkText, 1U)),
                      15U, linkText, linkColor, 1U);
    headerDirty = 0U;
}

static void Waveform_DrawFrequencyPanel(void)
{
    uint32_t displayFrequency = frequencyHz;

    if (phaseHistoryCount != 0U && filteredPhasePeriodCycles != 0U)
    {
        displayFrequency = (uint32_t)(((uint64_t)ADC_CLOCK_HZ +
                                      filteredPhasePeriodCycles / 2U) /
                                     filteredPhasePeriodCycles);
    }
    Waveform_ClearPanelInterior(FREQ_X1, FREQ_Y1, FREQ_X2, FREQ_Y2);
    Waveform_DrawText(30U, 75U, "输入频率", COLOR_MUTED, 1U);

    if (frameAvailable != 0U && linkTimedOut == 0U &&
        (signalFlags & PHASE_FLAG_SIGNAL_PRESENT) != 0U)
    {
        Waveform_DrawUnsigned(30U, 101U, displayFrequency, "HZ",
                              COLOR_VALUE, 3U);
    }
    else
    {
        Waveform_DrawText(30U, 101U, "--------", COLOR_SUB, 3U);
    }

    if (controlProblem == 5U)
    {
        if (autoState == 6U)
        {
            Waveform_DrawText(30U, 142U, "错误", COLOR_BAD, 1U);
            Waveform_DrawText(72U, 142U, Waveform_AutoErrorText(),
                              COLOR_WARN, 1U);
        }
        else
        {
            Waveform_DrawText(30U, 145U, "F", COLOR_MUTED, 1U);
            Waveform_DrawUnsigned(44U, 145U,
                                  (autoFrequencyMilliHz + 500U) / 1000U,
                                  "HZ", COLOR_TEXT, 1U);
            Waveform_DrawText(146U, 145U, "DF", COLOR_MUTED, 1U);
            Waveform_DrawSigned(166U, 145U,
                                autoFrequencyCorrectionMilliHz,
                                7U, "MHZ", COLOR_TEXT, 1U);
            Waveform_DrawText(292U, 145U, "P", COLOR_MUTED, 1U);
            Waveform_DrawUnsigned(304U, 145U, autoMedianPoints, "",
                                  COLOR_TEXT, 1U);
            Waveform_DrawText(340U, 145U, "Q", COLOR_MUTED, 1U);
            Waveform_DrawUnsigned(352U, 145U, autoQuality, "",
                                  COLOR_TEXT, 1U);
        }
    }
    else
    {
        Waveform_DrawText(30U, 142U, "信号源", COLOR_MUTED, 1U);
        Waveform_DrawText(90U, 151U, "AD1", COLOR_TEXT, 1U);
        Waveform_DrawText(130U, 142U, "帧序号", COLOR_MUTED, 1U);
        Waveform_DrawUnsigned(190U, 151U, frameSequence, "", COLOR_TEXT, 1U);
    }
}

static void Waveform_DrawPeriodPanel(void)
{
    uint32_t displayPeriod = phaseHistoryCount != 0U ?
                             filteredPhasePeriodCycles : phasePeriodCycles;
    char commandText[3];
    char payloadText[26];
    uint8_t index;
    uint8_t cursor;

    Waveform_ClearPanelInterior(PERIOD_X1, PERIOD_Y1, PERIOD_X2, PERIOD_Y2);
    if (controlProblem == 5U)
    {
        Waveform_DrawText(412U, 84U, "PI", COLOR_MUTED, 1U);
        Waveform_DrawText(430U, 75U, "串口接收", COLOR_MUTED, 1U);
        if (autoPiRxValid == 0U)
        {
            Waveform_DrawText(412U, 106U, "等待数据", COLOR_WARN, 2U);
            return;
        }

        Waveform_ByteToHex(autoPiRxCommand, commandText);
        Waveform_DrawText(412U, 103U, "CMD", COLOR_MUTED, 1U);
        Waveform_DrawText(442U, 101U, commandText, COLOR_VALUE, 2U);
        Waveform_DrawText(488U, 103U, "SEQ", COLOR_MUTED, 1U);
        Waveform_DrawUnsigned(520U, 101U, autoPiRxSequence, "",
                              COLOR_VALUE, 2U);

        cursor = 0U;
        payloadText[cursor++] = 'P';
        for (index = 0U; index < 8U; index++)
        {
            payloadText[cursor++] = ' ';
            payloadText[cursor++] = Waveform_HexDigit(
                (uint8_t)(autoPiRxPayload[index] >> 4U));
            payloadText[cursor++] = Waveform_HexDigit(autoPiRxPayload[index]);
        }
        payloadText[cursor] = '\0';
        Waveform_DrawText(412U, 145U, payloadText, COLOR_TEXT, 1U);
        return;
    }

    Waveform_DrawText(412U, 75U, "周期", COLOR_MUTED, 1U);

    if (phaseTelemetryValid != 0U && displayPeriod != 0U)
    {
        Waveform_DrawUnsigned(412U, 101U, displayPeriod, "TICK",
                              COLOR_VALUE, 3U);
    }
    else
    {
        Waveform_DrawText(412U, 101U, "--------", COLOR_SUB, 3U);
    }

    Waveform_DrawText(412U, 142U, "采样分频", COLOR_MUTED, 1U);
    Waveform_DrawUnsigned(490U, 151U, sampleDiv, "", COLOR_TEXT, 1U);
    Waveform_DrawText(560U, 142U, "采样率", COLOR_MUTED, 1U);
    Waveform_DrawUnsigned(620U, 151U, sampleRateHz, "SPS",
                          COLOR_TEXT, 1U);
}

static void Waveform_DrawPhasePanel(void)
{
    int32_t displayTicks = phaseHistoryCount != 0U ?
                           filteredPhaseDeltaTicks : phaseDeltaTicks;
    uint32_t displayPeriod = phaseHistoryCount != 0U ?
                             filteredPhasePeriodCycles : phasePeriodCycles;
    int32_t phaseTenths = Waveform_PhaseTenths(displayTicks, displayPeriod);
    int32_t phaseNs = (int32_t)((int64_t)displayTicks * ADC_TICK_NS);
    uint32_t jitterNs = phaseJitterTicks * ADC_TICK_NS;
    uint32_t jitterTenths = displayPeriod == 0U ? 0U :
        (uint32_t)(((uint64_t)phaseJitterTicks * 3600U +
                    displayPeriod / 2U) / displayPeriod);
    uint8_t phaseReady = phaseTelemetryValid != 0U &&
                         (signalFlags & PHASE_FLAG_VALID) != 0U &&
                         displayPeriod != 0U;
    const char *qualityText;
    uint16_t qualityColor;

    Waveform_ClearPanelInterior(PHASE_X1, PHASE_Y1, PHASE_X2, PHASE_Y2);
    Waveform_DrawText(30U, 190U, "相位", COLOR_MUTED, 1U);
    Waveform_DrawText(72U, 199U, "AD2 - AD1", COLOR_MUTED, 1U);

    if (phaseReady != 0U)
    {
        Waveform_DrawSignedTenths(30U, 216U, phaseTenths, 3U, "°",
                                  COLOR_PHASE, 3U);
        Waveform_DrawText(300U, 211U, "节拍", COLOR_MUTED, 1U);
        Waveform_DrawSigned(342U, 211U, displayTicks, 5U, "",
                            COLOR_VALUE, 2U);
        Waveform_DrawText(300U, 247U, "时间", COLOR_MUTED, 1U);
        Waveform_DrawSigned(342U, 247U, phaseNs, 7U, "NS",
                            COLOR_VALUE, 2U);
    }
    else
    {
        Waveform_DrawText(30U, 216U, "---.-", COLOR_SUB, 3U);
        Waveform_DrawText(138U, 214U, "°", COLOR_SUB, 2U);
        Waveform_DrawText(300U, 211U, "节拍", COLOR_MUTED, 1U);
        Waveform_DrawText(342U, 220U, "------", COLOR_SUB, 1U);
        Waveform_DrawText(300U, 247U, "时间", COLOR_MUTED, 1U);
        Waveform_DrawText(342U, 256U, "------- NS", COLOR_SUB, 1U);
    }

    if (phaseDisplayState == PHASE_DISPLAY_STABLE)
    {
        qualityText = "已锁定";
        qualityColor = COLOR_OK;
    }
    else if (phaseDisplayState == PHASE_DISPLAY_UNSTABLE)
    {
        qualityText = "跟踪中";
        qualityColor = COLOR_WARN;
    }
    else
    {
        qualityText = "等待中";
        qualityColor = COLOR_WARN;
    }

    Waveform_DrawText(570U, 211U, "极性", COLOR_MUTED, 1U);
    Waveform_DrawText(612U, 211U,
                      (signalFlags & PHASE_FLAG_INVERTED) != 0U ?
                      "反相" : "正相", COLOR_PHASE, 1U);
    Waveform_DrawText(570U, 235U, "状态", COLOR_MUTED, 1U);
    Waveform_DrawText(612U, 235U, qualityText, qualityColor, 1U);
    Waveform_DrawText(570U, 259U, "延迟", COLOR_MUTED, 1U);
    if (phaseReady != 0U)
    {
        Waveform_DrawUnsigned(612U, 268U, appliedDelayTicks, "TICK",
                              COLOR_VALUE, 1U);
    }
    else
    {
        Waveform_DrawText(612U, 268U, "-----", COLOR_SUB, 1U);
    }
    Waveform_DrawText(570U, 283U, "原因", COLOR_MUTED, 1U);
    Waveform_DrawText(612U, 283U,
                      Waveform_PhaseReasonText(latchedPhaseReason),
                      latchedPhaseReason == 0U ? COLOR_TEXT : COLOR_WARN, 1U);

    Waveform_DrawText(30U, 291U, "抖动", COLOR_MUTED, 1U);
    if (phaseReady != 0U)
    {
        Waveform_DrawUnsigned(84U, 300U, phaseJitterTicks, "TICK",
                              COLOR_TEXT, 1U);
        Waveform_DrawUnsigned(190U, 300U, jitterNs, "NS", COLOR_TEXT, 1U);
        Waveform_DrawUnsigned(282U, 300U, jitterTenths, "0.1DEG",
                              COLOR_TEXT, 1U);
    }
    else
    {
        Waveform_DrawText(84U, 300U, "-- TICK   -- NS   -- 0.1DEG",
                          COLOR_SUB, 1U);
    }
}

static void Waveform_DrawAdPanel(void)
{
    uint32_t absoluteOffset = offsetMv < 0 ?
                              (uint32_t)(-(int64_t)offsetMv) :
                              (uint32_t)offsetMv;
    char text[5];

    Waveform_ClearPanelInterior(AD_X1, AD_Y1, AD_X2, AD_Y2);
    Waveform_DrawText(30U, 354U, "AD1", COLOR_MUTED, 1U);
    Waveform_DrawText(54U, 345U, "幅值", COLOR_MUTED, 1U);

    Waveform_DrawText(30U, 371U, "峰峰值", COLOR_MUTED, 1U);
    Waveform_DrawUnsigned(92U, 369U, peakToPeakMv, "MV",
                          COLOR_PHASE, 2U);
    Waveform_DrawText(205U, 371U, "有效值", COLOR_MUTED, 1U);
    Waveform_DrawUnsigned(267U, 369U, rmsMv, "MV",
                          COLOR_VALUE, 2U);

    Waveform_DrawText(30U, 407U, "偏置", COLOR_MUTED, 1U);
    Waveform_DrawText(72U, 405U, offsetMv < 0 ? "-" : "+",
                      COLOR_VALUE, 2U);
    Waveform_DrawUnsigned(86U, 405U, absoluteOffset, "MV",
                          COLOR_VALUE, 2U);

    Waveform_DrawText(205U, 407U, "原始码", COLOR_MUTED, 1U);
    Waveform_UintToText(ad1MinimumCode, text, 4U);
    Waveform_DrawText(265U, 416U, text, COLOR_TEXT, 1U);
    Waveform_DrawText(292U, 416U, "..", COLOR_MUTED, 1U);
    Waveform_UintToText(ad1MaximumCode, text, 4U);
    Waveform_DrawText(308U, 416U, text, COLOR_TEXT, 1U);

    Waveform_DrawText(30U, 443U, "信号", COLOR_MUTED, 1U);
    Waveform_DrawText(72U, 443U,
                      (signalFlags & PHASE_FLAG_SIGNAL_PRESENT) != 0U ?
                      "存在" : "缺失",
                      (signalFlags & PHASE_FLAG_SIGNAL_PRESENT) != 0U ?
                      COLOR_OK : COLOR_WARN, 1U);
}

static void Waveform_DrawUartTraceRow(uint16_t y, const char *label,
                                       const STM32_UART_TraceFrame *trace)
{
    char text[(STM32_UART_TRACE_BYTES * 3U) + 1U];
    uint8_t index;
    uint8_t cursor = 0U;

    Waveform_DrawText(412U, (uint16_t)(y + 9U), label, COLOR_TEXT, 1U);
    if (trace->status == STM32_UART_TRACE_EMPTY)
    {
        Waveform_DrawText(454U, y, "等待", COLOR_WARN, 1U);
        return;
    }

    for (index = 0U; index < trace->captured_length; index++)
    {
        if (index != 0U)
        {
            text[cursor++] = ' ';
        }
        text[cursor++] = Waveform_HexDigit((uint8_t)(trace->data[index] >> 4U));
        text[cursor++] = Waveform_HexDigit(trace->data[index]);
    }
    text[cursor] = '\0';
    Waveform_DrawText(454U, (uint16_t)(y + 9U), text, COLOR_VALUE, 1U);
    Waveform_DrawText(746U, (uint16_t)(y + 9U),
                      trace->status == STM32_UART_TRACE_OK ? "OK" : "ERR",
                      trace->status == STM32_UART_TRACE_OK ?
                      COLOR_OK : COLOR_BAD, 1U);
}

static void Waveform_DrawTask5UartPanel(void)
{
    STM32_UART_Trace trace;

    STM32_UART_GetTrace(&trace);

    Waveform_ClearPanelInterior(UART_X1, UART_Y1, UART_X2, UART_Y2);
    Waveform_DrawText(412U, 345U, "最近串口帧", COLOR_MUTED, 1U);
    Waveform_DrawUartTraceRow(365U, "U2 RX", &trace.usart2_rx);
    Waveform_DrawUartTraceRow(389U, "U1 TX", &trace.usart1_tx);
    Waveform_DrawUartTraceRow(413U, "U2 TX", &trace.usart2_tx);
    Waveform_DrawUartTraceRow(437U, "U1 RX", &trace.usart1_rx);
}

static void Waveform_DrawUartPanel(void)
{
    uint32_t frameErrors = uartStats.format_errors + uartStats.sequence_errors;
    uint32_t uartErrors = uartStats.uart_errors + uartStats.ring_overflows;
    uint32_t bytes = uartStats.bytes_received != 0U ?
                     uartStats.bytes_received : fallbackBytesReceived;
    uint32_t frames = uartStats.valid_frames != 0U ?
                      uartStats.valid_frames : fallbackValidFrames;
    uint32_t totalErrors = uartStats.crc_errors + frameErrors + uartErrors;

    if (totalErrors == 0U)
    {
        totalErrors = fallbackTotalErrors;
    }

    if (controlProblem == 5U)
    {
        Waveform_DrawTask5UartPanel();
        return;
    }

    Waveform_ClearPanelInterior(UART_X1, UART_Y1, UART_X2, UART_Y2);
    Waveform_DrawText(412U, 354U, "FPGA", COLOR_MUTED, 1U);
    Waveform_DrawText(442U, 345U, "串口链路", COLOR_MUTED, 1U);

    Waveform_DrawText(412U, 369U, "接收字节", COLOR_MUTED, 1U);
    Waveform_DrawUnsigned(490U, 378U, bytes, "", COLOR_VALUE, 1U);
    Waveform_DrawText(610U, 369U, "帧数", COLOR_MUTED, 1U);
    Waveform_DrawUnsigned(652U, 378U, frames, "", COLOR_OK, 1U);

    Waveform_DrawText(412U, 393U, "CRC错误", COLOR_MUTED, 1U);
    Waveform_DrawUnsigned(490U, 402U, uartStats.crc_errors, "",
                          uartStats.crc_errors == 0U ?
                          COLOR_TEXT : COLOR_BAD, 1U);
    Waveform_DrawText(610U, 393U, "帧错误", COLOR_MUTED, 1U);
    Waveform_DrawUnsigned(670U, 402U, frameErrors, "",
                          frameErrors == 0U ? COLOR_TEXT : COLOR_BAD, 1U);

    Waveform_DrawText(412U, 417U, "串口错误", COLOR_MUTED, 1U);
    Waveform_DrawUnsigned(490U, 426U, uartErrors, "",
                          uartErrors == 0U ? COLOR_TEXT : COLOR_BAD, 1U);
    Waveform_DrawText(610U, 417U, "总错误", COLOR_MUTED, 1U);
    Waveform_DrawUnsigned(670U, 426U, totalErrors, "",
                          totalErrors == 0U ? COLOR_TEXT : COLOR_BAD, 1U);

    Waveform_DrawText(412U, 441U, "最新序号", COLOR_MUTED, 1U);
    Waveform_DrawUnsigned(490U, 450U, frameSequence, "", COLOR_TEXT, 1U);
    Waveform_DrawText(610U, 441U, "帧龄", COLOR_MUTED, 1U);
    Waveform_DrawUnsigned(652U, 450U,
                          frameAvailable == 0U ? 0U :
                          HAL_GetTick() - lastFrameTickMs,
                          "MS", COLOR_TEXT, 1U);
}

static void Waveform_DrawDashboard(void)
{
    Waveform_DrawFrequencyPanel();
    Waveform_DrawPeriodPanel();
    Waveform_DrawPhasePanel();
    Waveform_DrawAdPanel();
    Waveform_DrawUartPanel();
    displayDirty = 0U;
    lastDisplayTickMs = HAL_GetTick();
}

static uint32_t Waveform_SelectFrequency(uint32_t gateFrequency,
                                         uint32_t periodCycles,
                                         uint8_t flags)
{
    if ((flags & PHASE_FLAG_SIGNAL_PRESENT) == 0U)
    {
        return 0U;
    }
    if (periodCycles >= 16U && periodCycles <= ADC_CLOCK_HZ)
    {
        return (uint32_t)(((uint64_t)ADC_CLOCK_HZ + periodCycles / 2U) /
                          periodCycles);
    }
    return gateFrequency;
}

void Waveform_Init(uint8_t touchAvailable)
{
    uint16_t index;

    (void)touchAvailable;
    framePending = 0U;
    frameAvailable = 0U;
    linkTimedOut = 0U;
    lastFrameTickMs = 0U;
    frequencyHz = 0U;
    sampleDiv = 0U;
    sampleRateHz = 0U;
    phasePeriodCycles = 0U;
    phaseDeltaTicks = 0;
    appliedDelayTicks = 0U;
    phaseTelemetryValid = 0U;
    signalFlags = 0U;
    frameSequence = 0U;
    peakToPeakMv = 0U;
    rmsMv = 0U;
    offsetMv = 0;
    ad1MinimumCode = 0U;
    ad1MaximumCode = 0U;
    phaseHistoryCount = 0U;
    phaseHistoryIndex = 0U;
    phaseHistoryInverted = 0U;
    filteredPhaseDeltaTicks = 0;
    filteredPhasePeriodCycles = 0U;
    phaseJitterTicks = 0U;
    phaseDisplayState = PHASE_DISPLAY_WAIT;
    phaseDisplayCandidate = PHASE_DISPLAY_WAIT;
    phaseDisplayCandidateCount = 0U;
    latchedPhaseReason = 0U;
    latchedPhaseReasonTickMs = HAL_GetTick();
    fallbackBytesReceived = 0U;
    fallbackValidFrames = 0U;
    fallbackTotalErrors = 0U;
    autoTarget = 1U;
    autoState = 0U;
    autoFrequencyMilliHz = 0U;
    autoFrequencyCorrectionMilliHz = 0;
    autoProbes = 0U;
    autoQuality = 0U;
    autoPiOnline = 0U;
    autoStage = 0U;
    autoMedianPoints = 0U;
    autoErrorCode = 0U;
    autoPiRxSequence = 0U;
    autoPiRxCommand = 0U;
    autoPiRxValid = 0U;
    for (index = 0U; index < 8U; index++)
    {
        autoPiRxPayload[index] = 0U;
    }
    for (index = 0U; index < SAMPLE_COUNT; index++)
    {
        samples[index] = 2048U;
        pendingSamples[index] = 2048U;
    }
    uartStats.bytes_received = 0U;
    uartStats.valid_frames = 0U;
    uartStats.crc_errors = 0U;
    uartStats.format_errors = 0U;
    uartStats.ring_overflows = 0U;
    uartStats.uart_errors = 0U;
    uartStats.sequence_errors = 0U;
    uartStats.last_frame_tick_ms = 0U;
    uartStats.last_sequence = 0U;

    Waveform_DrawStaticLayout();
    headerDirty = 1U;
    displayDirty = 1U;
    lastDisplayTickMs = 0U;
    Waveform_DrawHeader();
    Waveform_DrawDashboard();
}

void Waveform_SubmitFrame(const uint16_t inputSamples[WAVEFORM_SAMPLE_COUNT],
                          uint32_t inputFrequencyHz, uint32_t inputSampleDiv,
                          uint32_t inputPeriodCycles,
                          int32_t inputPhaseDeltaTicks,
                          uint32_t inputAppliedDelayTicks,
                          uint8_t inputTelemetryValid,
                          uint8_t flags, uint8_t sequence)
{
    uint16_t index;
    uint16_t value;

    if (inputSamples == NULL)
    {
        return;
    }

    for (index = 0U; index < SAMPLE_COUNT; index++)
    {
        value = (flags & PHASE_FLAG_SIGNAL_PRESENT) == 0U ? 512U :
                (inputSamples[index] > 1023U ? 1023U : inputSamples[index]);
        pendingSamples[index] = (uint16_t)((value << 2U) | (value >> 8U));
    }

    pendingFrequencyHz = inputFrequencyHz;
    pendingSampleDiv = inputSampleDiv;
    pendingPeriodCycles = inputPeriodCycles;
    pendingPhaseDeltaTicks = inputPhaseDeltaTicks;
    pendingAppliedDelayTicks = inputAppliedDelayTicks;
    pendingTelemetryValid = inputTelemetryValid;
    pendingFlags = flags;
    pendingSequence = sequence;
    framePending = 1U;

    if (inputTelemetryValid != 0U &&
        (flags & PHASE_FLAG_VALID) != 0U && inputPeriodCycles != 0U)
    {
        Waveform_UpdatePhaseHistory(inputPhaseDeltaTicks, inputPeriodCycles,
                                    flags);
    }
    Waveform_UpdatePhaseDisplayStatus(flags);
    lastFrameTickMs = HAL_GetTick();
}

void Waveform_Update(void)
{
    uint16_t index;
    uint8_t timeoutNow;

    timeoutNow = (frameAvailable != 0U &&
                  (HAL_GetTick() - lastFrameTickMs) > LINK_TIMEOUT_MS) ? 1U : 0U;
    if (timeoutNow != linkTimedOut)
    {
        linkTimedOut = timeoutNow;
        headerDirty = 1U;
        displayDirty = 1U;
    }

    if (latchedPhaseReason != 0U &&
        phaseDisplayState != PHASE_DISPLAY_STABLE &&
        (HAL_GetTick() - latchedPhaseReasonTickMs) >= PHASE_REASON_HOLD_MS)
    {
        latchedPhaseReason = 0U;
        displayDirty = 1U;
    }

    if (framePending != 0U)
    {
        for (index = 0U; index < SAMPLE_COUNT; index++)
        {
            samples[index] = pendingSamples[index];
        }
        signalFlags = pendingFlags;
        frameSequence = pendingSequence;
        phaseDeltaTicks = pendingPhaseDeltaTicks;
        phasePeriodCycles = pendingPeriodCycles;
        appliedDelayTicks = pendingAppliedDelayTicks;
        phaseTelemetryValid = pendingTelemetryValid;
        sampleDiv = (signalFlags & PHASE_FLAG_SIGNAL_PRESENT) != 0U ?
                    pendingSampleDiv : 0U;
        if (pendingPeriodCycles >= 64U &&
            pendingPeriodCycles <= ADC_CLOCK_HZ)
        {
            sampleDiv = (pendingPeriodCycles + 32U) >> 6U;
            if (sampleDiv == 0U)
            {
                sampleDiv = 1U;
            }
        }
        sampleRateHz = sampleDiv == 0U ? 0U : ADC_CLOCK_HZ / sampleDiv;
        frequencyHz = Waveform_SelectFrequency(pendingFrequencyHz,
                                               pendingPeriodCycles,
                                               signalFlags);
        if ((signalFlags & PHASE_FLAG_SIGNAL_PRESENT) != 0U)
        {
            Waveform_ComputeMeasurements();
        }
        else
        {
            peakToPeakMv = 0U;
            rmsMv = 0U;
            offsetMv = 0;
            ad1MinimumCode = 0U;
            ad1MaximumCode = 0U;
        }
        frameAvailable = 1U;
        linkTimedOut = 0U;
        framePending = 0U;
        headerDirty = 1U;
        displayDirty = 1U;
    }

    if (headerDirty != 0U)
    {
        Waveform_DrawHeader();
    }
    if (displayDirty != 0U &&
        (HAL_GetTick() - lastDisplayTickMs) >= DISPLAY_REFRESH_MS)
    {
        Waveform_DrawDashboard();
    }
}

void Waveform_SetLinkStats(uint32_t bytesReceived, uint32_t validFrames,
                           uint32_t totalErrors)
{
    fallbackBytesReceived = bytesReceived;
    fallbackValidFrames = validFrames;
    fallbackTotalErrors = totalErrors;
    FPGA_UART_GetStats(&uartStats);
    displayDirty = 1U;
}

void Waveform_SetControlState(uint8_t problem, uint8_t amplitudePercent,
                              uint8_t txOk)
{
    controlProblem = problem;
    controlAmplitudePercent = amplitudePercent;
    controlTxOk = txOk;
    headerDirty = 1U;
}

void Waveform_SetAutoState(uint8_t target, uint8_t state,
                           uint32_t inputAutoFrequencyMilliHz,
                           int32_t correctionMilliHz, uint8_t stage,
                           uint8_t medianPoints, uint8_t quality,
                           uint8_t piOnline, uint8_t errorCode)
{
    controlProblem = 5U;
    autoTarget = target;
    autoState = state;
    autoFrequencyMilliHz = inputAutoFrequencyMilliHz;
    autoFrequencyCorrectionMilliHz = correctionMilliHz;
    autoStage = stage;
    autoMedianPoints = medianPoints;
    autoQuality = quality;
    autoPiOnline = piOnline;
    autoErrorCode = errorCode;
    headerDirty = 1U;
    displayDirty = 1U;
}

void Waveform_ClearPiRxFrame(void)
{
    autoPiRxValid = 0U;
    displayDirty = 1U;
}

void Waveform_SetPiRxFrame(uint8_t sequence, uint8_t command,
                           const uint8_t payload[8])
{
    uint8_t index;

    autoPiRxSequence = sequence;
    autoPiRxCommand = command;
    for (index = 0U; index < 8U; index++)
    {
        autoPiRxPayload[index] = payload[index];
    }
    autoPiRxValid = 1U;
    displayDirty = 1U;
}

void Waveform_SetTouchAvailable(uint8_t touchAvailable)
{
    (void)touchAvailable;
}

void Waveform_HandleTouch(uint16_t x, uint16_t y)
{
    (void)x;
    (void)y;
}

void Waveform_ShowTouch(uint16_t x, uint16_t y)
{
    (void)x;
    (void)y;
}
