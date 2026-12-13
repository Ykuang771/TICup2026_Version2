#include "gray_mux.h"
#include "main.h"

volatile uint32_t gray_raw[8], gray_raw_bits, gray_scan_count;
volatile uint32_t gray_frame_tick;
static uint32_t channel, selected_tick, pending_bits;

static void select_channel(uint32_t address)
{
  /* PF5=AD0, PF6=AD1, PF4=AD2. Change all three bits in one write. */
  uint32_t pins = GRAY_AD0_Pin | GRAY_AD1_Pin | GRAY_AD2_Pin;
  uint32_t high = ((address & 1U) ? GRAY_AD0_Pin : 0U) |
      ((address & 2U) ? GRAY_AD1_Pin : 0U) |
      ((address & 4U) ? GRAY_AD2_Pin : 0U);
  GPIOF->BSRR = high | ((pins & ~high) << 16U);
}

void GrayMux_Init(void)
{
  channel = 0U;
  pending_bits = 0U;
  select_channel(channel);
  selected_tick = HAL_GetTick();
}

void GrayMux_Task(void)
{
  uint32_t now = HAL_GetTick();
  /* Allow >=1ms after switching; do not block motor control. */
  if ((now - selected_tick) < 1U) return;
  uint32_t level = HAL_GPIO_ReadPin(GRAY_OUT_GPIO_Port, GRAY_OUT_Pin) == GPIO_PIN_SET;
  gray_raw[channel] = level;
  pending_bits = (pending_bits & ~(1U << channel)) | (level << channel);
  channel++;
  if (channel == 8U)
  {
    gray_raw_bits = pending_bits;
    gray_frame_tick = now;
    gray_scan_count++;
    channel = 0U;
  }
  select_channel(channel);
  selected_tick = now;
}
