#include "lissajous_control.h"

#include "main.h"
#include "auto_control.h"
#include "usart.h"
#include "waveform.h"

#define KEY_BIT_UP      0x01U
#define KEY_BIT_DOWN    0x02U
#define KEY_BIT_LEFT    0x04U
#define KEY_BIT_RIGHT   0x08U

#define TASK5_HOLD_MS   1200UL

#define FPGA_MODE_DIRECT 0U
#define FPGA_MODE_CIRCLE 1U
#define FPGA_MODE_EIGHT  2U
#define FPGA_MODE_AMP    3U

typedef struct
{
    uint8_t problem;
    uint8_t amplitudeIndex;
    uint8_t txOk;
} LissajousControlState;

static LissajousControlState control = {1U, 1U, 0U};
static uint8_t lastRawKeys;
static uint8_t stableKeys;
static uint8_t previousStableKeys;
static uint8_t stableCount;
static uint32_t lastPollTickMs;
static uint32_t lastSendTickMs;
static uint32_t task5HoldTickMs;
static uint8_t task5HoldActive;
static uint8_t task5HoldHandled;
static uint8_t task5ReturnProblem = 4U;

static uint8_t Lissajous_Control_ReadRawKeys(void)
{
    uint8_t keys = 0U;

    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET)
    {
        keys |= KEY_BIT_UP;
    }
    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_RESET)
    {
        keys |= KEY_BIT_LEFT;
    }
    if (HAL_GPIO_ReadPin(GPIOH, GPIO_PIN_2) == GPIO_PIN_RESET)
    {
        keys |= KEY_BIT_DOWN;
    }
    if (HAL_GPIO_ReadPin(GPIOH, GPIO_PIN_3) == GPIO_PIN_RESET)
    {
        keys |= KEY_BIT_RIGHT;
    }
    return keys;
}

static uint8_t Lissajous_Control_Mode(void)
{
    if (control.problem == 1U)
    {
        return FPGA_MODE_DIRECT;
    }
    if (control.problem == 3U)
    {
        return FPGA_MODE_EIGHT;
    }
    if (control.problem == 4U)
    {
        return FPGA_MODE_AMP;
    }
    return FPGA_MODE_CIRCLE;
}

static uint8_t Lissajous_Control_AmplitudePercent(void)
{
    return (uint8_t)((control.amplitudeIndex + 1U) * 25U);
}

static void Lissajous_Control_Send(void)
{
    if (control.problem == 5U)
    {
        control.txOk = Auto_Control_IsPiOnline();
        Waveform_SetControlState(control.problem,
                                 Lissajous_Control_AmplitudePercent(),
                                 control.txOk);
        lastSendTickMs = HAL_GetTick();
        return;
    }
    control.txOk = FPGA_UART_SendControl(Lissajous_Control_Mode(),
                                          0,
                                          control.amplitudeIndex) == HAL_OK ?
                   1U : 0U;
    lastSendTickMs = HAL_GetTick();
    Waveform_SetControlState(control.problem,
                             Lissajous_Control_AmplitudePercent(),
                             control.txOk);
}

static void Lissajous_Control_PreviousProblem(void)
{
    control.problem = control.problem <= 1U ? 4U : (uint8_t)(control.problem - 1U);
}

static void Lissajous_Control_NextProblem(void)
{
    control.problem = control.problem >= 4U ? 1U : (uint8_t)(control.problem + 1U);
}

static void Lissajous_Control_ToggleTask5(void)
{
    if (control.problem == 5U)
    {
        Auto_Control_LeavePage();
        control.problem = task5ReturnProblem;
    }
    else
    {
        task5ReturnProblem = control.problem;
        control.problem = 5U;
        Auto_Control_EnterPage();
    }
    Lissajous_Control_Send();
}

static void Lissajous_Control_DecreaseValue(void)
{
    control.amplitudeIndex = control.amplitudeIndex == 0U ?
                             3U : (uint8_t)(control.amplitudeIndex - 1U);
}

static void Lissajous_Control_IncreaseValue(void)
{
    control.amplitudeIndex = control.amplitudeIndex >= 3U ?
                             0U : (uint8_t)(control.amplitudeIndex + 1U);
}

static void Lissajous_Control_HandlePress(uint8_t pressed)
{
    uint8_t changed = 0U;

    if (control.problem == 5U)
    {
        if ((pressed & KEY_BIT_LEFT) != 0U)
        {
            Auto_Control_StartTarget(AUTO_TARGET_DIAGONAL);
        }
        else if ((pressed & KEY_BIT_DOWN) != 0U)
        {
            Auto_Control_StartTarget(AUTO_TARGET_CIRCLE);
        }
        else if ((pressed & KEY_BIT_RIGHT) != 0U)
        {
            Auto_Control_StartTarget(AUTO_TARGET_EIGHT);
        }
        return;
    }

    if ((pressed & KEY_BIT_UP) != 0U)
    {
        Lissajous_Control_NextProblem();
        changed = 1U;
    }
    if ((pressed & KEY_BIT_DOWN) != 0U)
    {
        Lissajous_Control_PreviousProblem();
        changed = 1U;
    }
    if ((pressed & KEY_BIT_LEFT) != 0U)
    {
        // Tasks1-3 are FPGA-only automatic phase control. Their LEFT/RIGHT
        // presses intentionally have no effect.
        if (control.problem == 4U)
        {
            Lissajous_Control_DecreaseValue();
            changed = 1U;
        }
    }
    if ((pressed & KEY_BIT_RIGHT) != 0U)
    {
        if (control.problem == 4U)
        {
            Lissajous_Control_IncreaseValue();
            changed = 1U;
        }
    }

    if (changed != 0U)
    {
        Lissajous_Control_Send();
    }
}

void Lissajous_Control_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();

    gpio.Pin = GPIO_PIN_0;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Pin = GPIO_PIN_13;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOC, &gpio);

    gpio.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    HAL_GPIO_Init(GPIOH, &gpio);

    lastRawKeys = Lissajous_Control_ReadRawKeys();
    stableKeys = lastRawKeys;
    previousStableKeys = stableKeys;
    stableCount = 0U;
    lastPollTickMs = HAL_GetTick();
    task5HoldTickMs = 0U;
    task5HoldActive = 0U;
    task5HoldHandled = 0U;
    Lissajous_Control_Send();
}

void Lissajous_Control_Poll(void)
{
    uint8_t rawKeys;
    uint8_t pressed;
    uint8_t released;
    uint32_t now = HAL_GetTick();

    if ((now - lastPollTickMs) < 10U)
    {
        if (control.problem != 5U && (now - lastSendTickMs) >= 1000U)
        {
            Lissajous_Control_Send();
        }
        return;
    }
    lastPollTickMs = now;

    if (task5HoldActive != 0U && task5HoldHandled == 0U &&
        (stableKeys & KEY_BIT_UP) != 0U &&
        (now - task5HoldTickMs) >= TASK5_HOLD_MS)
    {
        task5HoldHandled = 1U;
        Lissajous_Control_ToggleTask5();
    }

    rawKeys = Lissajous_Control_ReadRawKeys();
    if (rawKeys == lastRawKeys)
    {
        if (stableCount < 3U)
        {
            stableCount++;
        }
    }
    else
    {
        stableCount = 0U;
        lastRawKeys = rawKeys;
    }

    if (stableCount >= 2U && rawKeys != stableKeys)
    {
        previousStableKeys = stableKeys;
        stableKeys = rawKeys;
        pressed = (uint8_t)(stableKeys & (uint8_t)~previousStableKeys);
        released = (uint8_t)(previousStableKeys & (uint8_t)~stableKeys);

        if ((pressed & KEY_BIT_UP) != 0U &&
            (control.problem == 4U || control.problem == 5U))
        {
            task5HoldTickMs = now;
            task5HoldActive = 1U;
            task5HoldHandled = 0U;
            pressed = (uint8_t)(pressed & (uint8_t)~KEY_BIT_UP);
        }
        if (pressed != 0U)
        {
            Lissajous_Control_HandlePress(pressed);
        }
        if ((released & KEY_BIT_UP) != 0U && task5HoldActive != 0U)
        {
            if (task5HoldHandled == 0U)
            {
                Lissajous_Control_HandlePress(KEY_BIT_UP);
            }
            task5HoldActive = 0U;
            task5HoldHandled = 0U;
        }
    }

    if (control.problem != 5U && (now - lastSendTickMs) >= 1000U)
    {
        Lissajous_Control_Send();
    }
}
