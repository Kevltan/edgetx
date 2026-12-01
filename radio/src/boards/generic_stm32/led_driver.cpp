/*
 * Copyright (C) EdgeTX
 *
 * Based on code named
 *   opentx - https://github.com/opentx/opentx
 *   th9x - http://code.google.com/p/th9x
 *   er9x - http://code.google.com/p/er9x
 *   gruvin9x - http://code.google.com/p/gruvin9x
 *
 * License GPLv2: http://www.gnu.org/licenses/gpl-2.0.html
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#include "hal/gpio.h"
#include "hal/rgbleds.h"
#include "stm32_gpio.h"
#if defined(POWER_LED_AMBER_WARNING)
#include "stm32_timer.h"
#endif
#include "boards/generic_stm32/rgb_leds.h"
#include "board.h"

#define __weak __attribute__((weak))

#define GET_RED(color) (((color) & 0xFF0000) >>16)
#define GET_GREEN(color) (((color) & 0x00FF00) >> 8)
#define GET_BLUE(color) ((color) & 0x0000FF)

#if !defined(GPIO_LED_GPIO_ON)
#define GPIO_LED_GPIO_ON              gpio_set
#define GPIO_LED_GPIO_OFF             gpio_clear
#endif

#if defined(FUNCTION_SWITCHES) && !defined(FUNCTION_SWITCHES_RGB_LEDS)
static const uint32_t fsLeds[] = {FSLED_GPIO_PIN_1, FSLED_GPIO_PIN_2,
				  FSLED_GPIO_PIN_3, FSLED_GPIO_PIN_4,
				  FSLED_GPIO_PIN_5, FSLED_GPIO_PIN_6};
#endif

__weak void ledInit()
{
#if defined(LED_GREEN_GPIO)
  gpio_init(LED_GREEN_GPIO, GPIO_OUT, GPIO_PIN_SPEED_LOW);
#endif

#if defined(LED_RED_GPIO)
  gpio_init(LED_RED_GPIO, GPIO_OUT, GPIO_PIN_SPEED_LOW);
#endif

#if defined(LED_RED2_GPIO)
  gpio_init(LED_RED2_GPIO, GPIO_OUT, GPIO_PIN_SPEED_LOW);
#endif

#if defined(LED_BLUE_GPIO)
  gpio_init(LED_BLUE_GPIO, GPIO_OUT, GPIO_PIN_SPEED_LOW);
#endif

#if defined(FUNCTION_SWITCHES) && !defined(FUNCTION_SWITCHES_RGB_LEDS)
  for (size_t i = 0; i < DIM(fsLeds); i++) {
    gpio_init(fsLeds[i], GPIO_OUT, GPIO_PIN_SPEED_LOW);
  }
#endif
}

#if defined(FUNCTION_SWITCHES_RGB_LEDS)
__weak void fsLedRGB(uint8_t index, uint32_t color)
{
  rgbSetLedColor(index, GET_RED(color), GET_GREEN(color), GET_BLUE(color));
  rgbLedColorApply();
}

uint8_t getRGBColorIndex(uint32_t color)
{
  for (uint8_t i = 0; i < (sizeof(colorTable) / sizeof(colorTable[0])); i++) {
    if (color == colorTable[i])
      return(i + 1);
  }
  return 0; // Custom value set with Companion
}
#elif defined(FUNCTION_SWITCHES)
__weak void fsLedOff(uint8_t index)
{
  gpio_clear(fsLeds[index]);
}

__weak void fsLedOn(uint8_t index)
{
  gpio_set(fsLeds[index]);
}

__weak bool fsLedState(uint8_t index)
{
  return gpio_read(fsLeds[index]) ? true : false;
}
#endif

__weak void ledOff()
{
#if defined(LED_RED_GPIO)
  GPIO_LED_GPIO_OFF(LED_RED_GPIO);
#endif
#if defined(LED_RED2_GPIO)
  GPIO_LED_GPIO_OFF(LED_RED2_GPIO);
#endif
#if defined(LED_BLUE_GPIO)
  GPIO_LED_GPIO_OFF(LED_BLUE_GPIO);
#endif
#if defined(LED_GREEN_GPIO)
  GPIO_LED_GPIO_OFF(LED_GREEN_GPIO);
#endif
}

__weak void ledRed()
{
  ledOff();
#if defined(LED_RED_GPIO)
  GPIO_LED_GPIO_ON(LED_RED_GPIO);
#endif
#if defined(LED_RED2_GPIO)
  GPIO_LED_GPIO_ON(LED_RED2_GPIO);
#endif
}

__weak void ledGreen()
{
  ledOff();
#if defined(LED_GREEN_GPIO)
  GPIO_LED_GPIO_ON(LED_GREEN_GPIO);
#endif
}

__weak void ledBlue()
{
  ledOff();
#if defined(LED_BLUE_GPIO)
  GPIO_LED_GPIO_ON(LED_BLUE_GPIO);
#endif
}

// The power-button RGB LED uses GPIO-only pins (PI8, PI11 and PI10), so
// it cannot use the timer's hardware PWM outputs. TIM4 is unused on the
// TX15/TX16S MK3 and provides a 1 kHz software-PWM timebase using compare
// interrupts. This avoids adding work to the system 1 ms interrupt.
#if defined(POWER_LED_AMBER_WARNING)
namespace {
constexpr uint16_t POWER_LED_PWM_PERIOD_US = 1000;
constexpr uint16_t POWER_LED_ORANGE_RED_US = POWER_LED_PWM_PERIOD_US;
constexpr uint16_t POWER_LED_ORANGE_GREEN_US = 600; // Initial optical calibration
constexpr uint16_t POWER_LED_ORANGE_BLUE_US = 0;

static void ledWarningPwmStart()
{
  stm32_timer_enable_clock(TIM4);

  TIM4->CR1 = 0;
  TIM4->DIER = 0;
  TIM4->CCER = 0;
  TIM4->CCMR1 = 0;
  TIM4->CCMR2 = 0;
  TIM4->PSC = (PERI1_FREQUENCY * TIMER_MULT_APB1) / 1000000 - 1;
  TIM4->ARR = POWER_LED_PWM_PERIOD_US - 1;
  TIM4->CCR1 = POWER_LED_ORANGE_RED_US;
  TIM4->CCR2 = POWER_LED_ORANGE_GREEN_US;
  TIM4->CCR3 = POWER_LED_ORANGE_BLUE_US;
  TIM4->CNT = 0;
  TIM4->EGR = TIM_EGR_UG;
  TIM4->SR = 0;

  uint32_t interruptMask = TIM_DIER_UIE;
  if (POWER_LED_ORANGE_RED_US > 0 &&
      POWER_LED_ORANGE_RED_US < POWER_LED_PWM_PERIOD_US)
    interruptMask |= TIM_DIER_CC1IE;
  if (POWER_LED_ORANGE_GREEN_US > 0 &&
      POWER_LED_ORANGE_GREEN_US < POWER_LED_PWM_PERIOD_US)
    interruptMask |= TIM_DIER_CC2IE;
  if (POWER_LED_ORANGE_BLUE_US > 0 &&
      POWER_LED_ORANGE_BLUE_US < POWER_LED_PWM_PERIOD_US)
    interruptMask |= TIM_DIER_CC3IE;

  TIM4->DIER = interruptMask;
  NVIC_ClearPendingIRQ(TIM4_IRQn);
  NVIC_SetPriority(TIM4_IRQn, 7);
  NVIC_EnableIRQ(TIM4_IRQn);
  TIM4->CR1 = TIM_CR1_CEN | TIM_CR1_URS;
}

static void ledWarningPwmStop()
{
  TIM4->CR1 = 0;
  TIM4->DIER = 0;
  NVIC_DisableIRQ(TIM4_IRQn);
  NVIC_ClearPendingIRQ(TIM4_IRQn);
  stm32_timer_disable_clock(TIM4);
}
} // namespace

extern "C" void TIM4_IRQHandler()
{
  const uint32_t status = TIM4->SR;

  if (status & TIM_SR_UIF) {
    TIM4->SR &= ~TIM_SR_UIF;
    if (POWER_LED_ORANGE_RED_US > 0)
      GPIO_LED_GPIO_ON(LED_RED_GPIO);
    if (POWER_LED_ORANGE_GREEN_US > 0)
      GPIO_LED_GPIO_ON(LED_GREEN_GPIO);
    if (POWER_LED_ORANGE_BLUE_US > 0)
      GPIO_LED_GPIO_ON(LED_BLUE_GPIO);
  }

  if (status & TIM_SR_CC1IF) {
    TIM4->SR &= ~TIM_SR_CC1IF;
    GPIO_LED_GPIO_OFF(LED_RED_GPIO);
  }
  if (status & TIM_SR_CC2IF) {
    TIM4->SR &= ~TIM_SR_CC2IF;
    GPIO_LED_GPIO_OFF(LED_GREEN_GPIO);
  }
  if (status & TIM_SR_CC3IF) {
    TIM4->SR &= ~TIM_SR_CC3IF;
    GPIO_LED_GPIO_OFF(LED_BLUE_GPIO);
  }
}
#endif

// Temporarily override the normal power LED colour while the Orange LED
// Special Function is active. Restore the board's original colour on release.
__weak void ledSetWarning(bool active)
{
  static bool warningActive = false;
#if defined(LED_RED_GPIO)
  static bool previousRed = false;
#endif
#if defined(LED_GREEN_GPIO)
  static bool previousGreen = false;
#endif
#if defined(LED_BLUE_GPIO)
  static bool previousBlue = false;
#endif

  if (active) {
    if (!warningActive) {
      warningActive = true;
#if defined(LED_RED_GPIO)
      previousRed = gpio_read(LED_RED_GPIO);
#endif
#if defined(LED_GREEN_GPIO)
      previousGreen = gpio_read(LED_GREEN_GPIO);
#endif
#if defined(LED_BLUE_GPIO)
      previousBlue = gpio_read(LED_BLUE_GPIO);
#endif
      ledOff();
#if defined(POWER_LED_AMBER_WARNING)
      ledWarningPwmStart();
#else
#if defined(LED_RED_GPIO)
      GPIO_LED_GPIO_ON(LED_RED_GPIO);
#endif
#if defined(LED_GREEN_GPIO)
      GPIO_LED_GPIO_ON(LED_GREEN_GPIO);
#endif
#endif
    }
  } else if (warningActive) {
    warningActive = false;
#if defined(POWER_LED_AMBER_WARNING)
    ledWarningPwmStop();
#endif
    ledOff();
#if defined(LED_RED_GPIO)
    if (previousRed) GPIO_LED_GPIO_ON(LED_RED_GPIO);
#endif
#if defined(LED_GREEN_GPIO)
    if (previousGreen) GPIO_LED_GPIO_ON(LED_GREEN_GPIO);
#endif
#if defined(LED_BLUE_GPIO)
    if (previousBlue) GPIO_LED_GPIO_ON(LED_BLUE_GPIO);
#endif
  }
}

#if defined(FUNCTION_SWITCHES_RGB_LEDS)
__weak uint32_t fsGetLedRGB(uint8_t index)
{
  return rgbGetLedColor(index + CFS_LED_STRIP_START);
}
#endif
