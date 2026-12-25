#if PLATFORM_OPL1000

#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "../../new_pins.h"
#include "../hal_pins.h"
#include "hal_pin.h"
#include "hal_pin_def.h"
#include "hal_pwm.h"
#include "hal_vic.h"

#define OPENOPL1000_GPIO_MAX 24

static uint32_t s_outputMask;
static uint32_t s_pwmMask;
static uint32_t s_pwmFreq[6];
static uint8_t s_pwmDuty[6];
static uint8_t s_pwmInactiveLevel[6];
static uint32_t s_pwmPendingMask;
static uint8_t s_pwmInitDone;

static int OpenOPL1000_PinValid(int index)
{
    return index >= 0 && index < OPENOPL1000_GPIO_MAX;
}

static int OpenOPL1000_PinGpioCapable(int index)
{
    return (index >= 2 && index <= 11) || index == 18 || index == 19 || index == 22 || index == 23;
}

static E_GpioIdx_t OpenOPL1000_PinToGpio(int index)
{
    return (E_GpioIdx_t)index;
}

int PIN_GetPWMIndexForPinIndex(int pin)
{
    switch (pin)
    {
    case 23: return 0;
    case 22: return 1;
    case 21: return 2;
    case 20: return 3;
    case 19: return 4;
    case 18: return 5;
    default: return -1;
    }
}

static uint8_t OpenOPL1000_PinToPwmMask(int index)
{
    int pwmIndex = PIN_GetPWMIndexForPinIndex(index);
    if (pwmIndex < 0) return 0;
    return (uint8_t)(1u << pwmIndex);
}

static E_PIN_TYPE OpenOPL1000_PinToPwmType(int index)
{
    switch (PIN_GetPWMIndexForPinIndex(index))
    {
    case 0: return PIN_TYPE_PWM_0;
    case 1: return PIN_TYPE_PWM_1;
    case 2: return PIN_TYPE_PWM_2;
    case 3: return PIN_TYPE_PWM_3;
    case 4: return PIN_TYPE_PWM_4;
    case 5: return PIN_TYPE_PWM_5;
    default: return PIN_TYPE_NONE;
    }
}

static void OpenOPL1000_PWM_InitOnce(void)
{
    if (s_pwmInitDone) return;
    Hal_Pwm_Init();
    Hal_Pwm_ClockSourceSet(HAL_PWM_CLK_22M);
    s_pwmInitDone = 1;
}

static const char *OpenOPL1000_GetPinLabel(int index)
{
    switch (index)
    {
    case 0:  return "IO0 (DBG_TX)";
    case 1:  return "IO1 (DBG_RX)";
    case 2:  return "IO2 (AUX2/UART0_TX)";
    case 3:  return "IO3 (AUX3/UART0_RX)";
    case 4:  return "IO4 (AUX4/UART1_TX)";
    case 5:  return "IO5 (AUX5/UART1_RX)";
    case 6:  return "IO6 (AUX6/UART0_TX)";
    case 7:  return "IO7 (AUX7/UART0_RX)";
    case 8:  return "IO8 (UART1_TX/AUX8)";
    case 9:  return "IO9 (UART1_RX/AUX9)";
    case 10: return "IO10 (AUX10/UART0_TX)";
    case 11: return "IO11 (AUX11/UART0_RX)";
    case 12: return "IO12 (SPI0_CS/AUX12)";
    case 13: return "IO13 (SPI0_CLK/AUX13)";
    case 14: return "IO14 (SPI0_IO0/AUX14)";
    case 15: return "IO15 (SPI0_IO1/AUX15)";
    case 16: return "IO16 (SPI0_IO2)";
    case 17: return "IO17 (SPI0_IO3)";
    case 18: return "IO18 (PWM5)";
    case 19: return "IO19 (PWM4)";
    case 20: return "IO20 (PWM3/ICE_M3_DAT)";
    case 21: return "IO21 (PWM2/ICE_M3_CLK)";
    case 22: return "IO22 (PWM1)";
    case 23: return "IO23 (PWM0)";
    default: return "";
    }
}

void HAL_PIN_SetOutputValue(int index, int iVal)
{
    E_GpioLevel_t level;

    if (!OpenOPL1000_PinGpioCapable(index)) return;

    level = iVal ? GPIO_LEVEL_HIGH : GPIO_LEVEL_LOW;
    if ((s_outputMask & (1u << index)) == 0)
    {
        Hal_Pin_ConfigSet((uint8_t)index,
                          iVal ? PIN_TYPE_GPIO_OUTPUT_HIGH : PIN_TYPE_GPIO_OUTPUT_LOW,
                          PIN_DRIVING_FLOAT);
        s_outputMask |= (1u << index);
        return;
    }

    Hal_Vic_GpioOutput(OpenOPL1000_PinToGpio(index), level);
}

int HAL_PIN_ReadDigitalInput(int index)
{
    if (!OpenOPL1000_PinGpioCapable(index)) return 0;
    return Hal_Vic_GpioInput(OpenOPL1000_PinToGpio(index)) == GPIO_LEVEL_HIGH;
}

void HAL_PIN_Setup_Input_Pulldown(int index)
{
    if (!OpenOPL1000_PinGpioCapable(index)) return;
    s_outputMask &= ~(1u << index);
    Hal_Pin_ConfigSet((uint8_t)index, PIN_TYPE_GPIO_INPUT, PIN_DRIVING_LOW);
}

void HAL_PIN_Setup_Input_Pullup(int index)
{
    if (!OpenOPL1000_PinGpioCapable(index)) return;
    s_outputMask &= ~(1u << index);
    Hal_Pin_ConfigSet((uint8_t)index, PIN_TYPE_GPIO_INPUT, PIN_DRIVING_HIGH);
}

void HAL_PIN_Setup_Input(int index)
{
    if (!OpenOPL1000_PinGpioCapable(index)) return;
    s_outputMask &= ~(1u << index);
    Hal_Pin_ConfigSet((uint8_t)index, PIN_TYPE_GPIO_INPUT, PIN_DRIVING_FLOAT);
}

void HAL_PIN_Setup_Output_Initial(int index, int value)
{
    if (!OpenOPL1000_PinGpioCapable(index)) return;
    /* Set the initial level as part of mux setup to avoid pulsing inverted relays. */
    Hal_Pin_ConfigSet((uint8_t)index,
                      value ? PIN_TYPE_GPIO_OUTPUT_HIGH : PIN_TYPE_GPIO_OUTPUT_LOW,
                      PIN_DRIVING_FLOAT);
    s_outputMask |= (1u << index);
}

void HAL_PIN_Setup_Output(int index)
{
    HAL_PIN_Setup_Output_Initial(index, 0);
}

void HAL_PIN_PWM_Stop(int index)
{
    int pwmIndex = PIN_GetPWMIndexForPinIndex(index);
    uint8_t pwmMask = OpenOPL1000_PinToPwmMask(index);

    if (pwmIndex < 0 || !OpenOPL1000_PinGpioCapable(index)) return;

    OpenOPL1000_PWM_InitOnce();
    Hal_Pwm_Disable(pwmMask);
    s_pwmMask &= ~((uint32_t)pwmMask);
    s_pwmPendingMask &= ~((uint32_t)pwmMask);
    s_pwmFreq[pwmIndex] = 0;
    s_pwmDuty[pwmIndex] = 0;
    s_outputMask |= (1u << index);
    Hal_Pin_ConfigSet((uint8_t)index,
                      s_pwmInactiveLevel[pwmIndex] ? PIN_TYPE_GPIO_OUTPUT_HIGH : PIN_TYPE_GPIO_OUTPUT_LOW,
                      PIN_DRIVING_FLOAT);
}

void HAL_PIN_PWM_Start(int index, int freq)
{
    int pwmIndex = PIN_GetPWMIndexForPinIndex(index);
    if (pwmIndex < 0 || !OpenOPL1000_PinGpioCapable(index)) return;
    (void)HAL_PIN_PWM_StartInitial(index, freq, s_pwmDuty[pwmIndex],
                                   s_pwmInactiveLevel[pwmIndex]);
}

int HAL_PIN_PWM_StartInitial(int index, int freq, float value, int inactiveLevel)
{
    int pwmIndex = PIN_GetPWMIndexForPinIndex(index);
    uint8_t pwmMask = OpenOPL1000_PinToPwmMask(index);
    E_PIN_TYPE pwmType = OpenOPL1000_PinToPwmType(index);
    uint8_t duty;

    if (pwmIndex < 0 || !OpenOPL1000_PinGpioCapable(index)) return 0;
    if (freq <= 0) freq = 1000;
    if (!(value >= 0)) value = 0;
    if (value > 100) value = 100;
    duty = (uint8_t)(value + 0.5f);

    if ((s_pwmMask & (uint32_t)pwmMask) != 0)
        Hal_Pwm_Disable(pwmMask);
    s_pwmMask &= ~((uint32_t)pwmMask);
    s_pwmFreq[pwmIndex] = 0;
    s_pwmDuty[pwmIndex] = 0;
    s_pwmInactiveLevel[pwmIndex] = inactiveLevel ? 1 : 0;
    s_pwmFreq[pwmIndex] = (uint32_t)freq;
    s_pwmPendingMask |= (uint32_t)pwmMask;

    /* Establish the inactive level before any PWM setup can fail. */
    HAL_PIN_Setup_Output_Initial(index, inactiveLevel);
    OpenOPL1000_PWM_InitOnce();
    if (Hal_Pwm_SimpleConfigSet(pwmMask, duty, (uint32_t)freq) != HAL_PWM_RET_PASS)
        return 0;

    Hal_Pin_ConfigSet((uint8_t)index, pwmType, PIN_DRIVING_FLOAT);
    Hal_Pwm_Enable(pwmMask);
    s_pwmDuty[pwmIndex] = duty;
    s_pwmFreq[pwmIndex] = (uint32_t)freq;
    s_pwmMask |= (uint32_t)pwmMask;
    s_pwmPendingMask &= ~((uint32_t)pwmMask);
    s_outputMask &= ~(1u << index);
    return 1;
}

int HAL_PIN_PWM_Apply(int index, float value)
{
    int pwmIndex = PIN_GetPWMIndexForPinIndex(index);
    uint8_t pwmMask = OpenOPL1000_PinToPwmMask(index);
    uint8_t duty;
    uint32_t freq;

    if (pwmIndex < 0 || !OpenOPL1000_PinGpioCapable(index)) return 0;
    if (!(value >= 0)) value = 0;
    if (value > 100) value = 100;

    duty = (uint8_t)(value + 0.5f); /* SDK expects percent */
    freq = s_pwmFreq[pwmIndex] ? s_pwmFreq[pwmIndex] : 1000;

    if ((s_pwmMask & (uint32_t)pwmMask) == 0 &&
        (s_pwmPendingMask & (uint32_t)pwmMask) == 0) return 0;

    OpenOPL1000_PWM_InitOnce();
    if (Hal_Pwm_SimpleConfigSet(pwmMask, duty, freq) != HAL_PWM_RET_PASS) return 0;
    if ((s_pwmMask & (uint32_t)pwmMask) == 0)
    {
        Hal_Pin_ConfigSet((uint8_t)index, OpenOPL1000_PinToPwmType(index), PIN_DRIVING_FLOAT);
        Hal_Pwm_Enable(pwmMask);
        s_pwmMask |= (uint32_t)pwmMask;
        s_pwmPendingMask &= ~((uint32_t)pwmMask);
        s_outputMask &= ~(1u << index);
    }
    s_pwmDuty[pwmIndex] = duty;
    return 1;
}

void HAL_PIN_PWM_Update(int index, float value)
{
    (void)HAL_PIN_PWM_Apply(index, value);
}

int HAL_PIN_CanThisPinBePWM(int index)
{
    return PIN_GetPWMIndexForPinIndex(index) >= 0 && OpenOPL1000_PinGpioCapable(index);
}

int HAL_PIN_CanThisPinBeGPIO(int index)
{
    return OpenOPL1000_PinGpioCapable(index);
}

const char *HAL_PIN_GetPinNameAlias(int index)
{
    if (!OpenOPL1000_PinValid(index)) return "";
    return OpenOPL1000_GetPinLabel(index);
}

int HAL_PIN_Find(const char *name)
{
    int pin;
    if (name == 0) return -1;
    if (sscanf(name, "IO%d", &pin) == 1 && OpenOPL1000_PinGpioCapable(pin)) return pin;
    if (sscanf(name, "P%d", &pin) == 1 && OpenOPL1000_PinGpioCapable(pin)) return pin;
    return -1;
}

void HAL_AttachInterrupt(int pinIndex, OBKInterruptType mode, OBKInterruptHandler function)
{
    (void)pinIndex;
    (void)mode;
    (void)function;
}

void HAL_DetachInterrupt(int pinIndex)
{
    (void)pinIndex;
}

unsigned int HAL_GetGPIOPin(int index)
{
    return OpenOPL1000_PinGpioCapable(index) ? (unsigned int)index : 0;
}

#endif
