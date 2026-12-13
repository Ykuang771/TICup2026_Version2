#include "absolute_reference.h"
#include "tim.h"

uint32_t AbsoluteReference_HardwareInit(void)
{
  const uint32_t *uid = (const uint32_t *)UID_BASE;
  uint32_t id[3] = {uid[0], uid[1], uid[2]};
  AbsoluteReference_Init(id);
  if (!absolute_record_valid) return 0U; /* Fail closed in position controller; no motion. */
  /* PC6 CH1 direct rising / CH2 indirect falling. Configured by MX_TIM8_Init. */
  __HAL_TIM_CLEAR_FLAG(&htim8, TIM_FLAG_CC1 | TIM_FLAG_CC2 | TIM_FLAG_CC1OF | TIM_FLAG_CC2OF);
  if (HAL_TIM_IC_Start(&htim8, TIM_CHANNEL_2) != HAL_OK) return 1U;
  if (HAL_TIM_IC_Start_IT(&htim8, TIM_CHANNEL_1) != HAL_OK) return 1U;
  return 0U;
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if ((htim->Instance == TIM8) && (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1))
  {
    uint32_t flags = htim->Instance->SR;
    uint32_t period = htim->Instance->CCR1;
    uint32_t high = htim->Instance->CCR2;
    /* At the rising edge both captures describe the preceding complete frame. */
    __HAL_TIM_CLEAR_FLAG(htim, TIM_FLAG_CC2 | TIM_FLAG_CC1OF | TIM_FLAG_CC2OF);
    if (!(flags & TIM_FLAG_CC2) || (flags & (TIM_FLAG_CC1OF | TIM_FLAG_CC2OF))) period = 0U;
    AbsoluteReference_AcceptCapture(period, high, HAL_GetTick());
  }
}
