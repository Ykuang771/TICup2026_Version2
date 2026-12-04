/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    i2c.c
  * @brief   This file provides code for the configuration
  *          of the I2C instances.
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
#include "i2c.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;

/* I2C1 init function */
void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}
/* I2C2 init function */
void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 36;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

void HAL_I2C_MspInit(I2C_HandleTypeDef* i2cHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(i2cHandle->Instance==I2C1)
  {
  /* USER CODE BEGIN I2C1_MspInit 0 */

  /* USER CODE END I2C1_MspInit 0 */

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**I2C1 GPIO Configuration
    PB8     ------> I2C1_SCL
    PB9     ------> I2C1_SDA
    */
    GPIO_InitStruct.Pin = OLED_SCL_Pin|OLED_SDA_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* I2C1 clock enable */
    __HAL_RCC_I2C1_CLK_ENABLE();
  /* USER CODE BEGIN I2C1_MspInit 1 */

  /* USER CODE END I2C1_MspInit 1 */
  }
  else if(i2cHandle->Instance==I2C2)
  {
  /* USER CODE BEGIN I2C2_MspInit 0 */

  /* USER CODE END I2C2_MspInit 0 */

    __HAL_RCC_GPIOF_CLK_ENABLE();
    /**I2C2 GPIO Configuration
    PF0     ------> I2C2_SDA
    PF1     ------> I2C2_SCL
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF4_I2C2;
    HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

    /* I2C2 clock enable */
    __HAL_RCC_I2C2_CLK_ENABLE();

    /* I2C2 interrupt Init */
    HAL_NVIC_SetPriority(I2C2_EV_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(I2C2_EV_IRQn);
    HAL_NVIC_SetPriority(I2C2_ER_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(I2C2_ER_IRQn);
  /* USER CODE BEGIN I2C2_MspInit 1 */

  /* USER CODE END I2C2_MspInit 1 */
  }
}

void HAL_I2C_MspDeInit(I2C_HandleTypeDef* i2cHandle)
{

  if(i2cHandle->Instance==I2C1)
  {
  /* USER CODE BEGIN I2C1_MspDeInit 0 */

  /* USER CODE END I2C1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_I2C1_CLK_DISABLE();

    /**I2C1 GPIO Configuration
    PB8     ------> I2C1_SCL
    PB9     ------> I2C1_SDA
    */
    HAL_GPIO_DeInit(OLED_SCL_GPIO_Port, OLED_SCL_Pin);

    HAL_GPIO_DeInit(OLED_SDA_GPIO_Port, OLED_SDA_Pin);

  /* USER CODE BEGIN I2C1_MspDeInit 1 */

  /* USER CODE END I2C1_MspDeInit 1 */
  }
  else if(i2cHandle->Instance==I2C2)
  {
  /* USER CODE BEGIN I2C2_MspDeInit 0 */

  /* USER CODE END I2C2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_I2C2_CLK_DISABLE();

    /**I2C2 GPIO Configuration
    PF0     ------> I2C2_SDA
    PF1     ------> I2C2_SCL
    */
    HAL_GPIO_DeInit(GPIOF, GPIO_PIN_0);

    HAL_GPIO_DeInit(GPIOF, GPIO_PIN_1);

    /* I2C2 interrupt Deinit */
    HAL_NVIC_DisableIRQ(I2C2_EV_IRQn);
    HAL_NVIC_DisableIRQ(I2C2_ER_IRQn);
  /* USER CODE BEGIN I2C2_MspDeInit 1 */

  /* USER CODE END I2C2_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */


/* Camera frame receiver, maintained here with I2C2 setup. */
#include "vision_i2c.h"
#include "i2c.h"

/* Camera master writes exactly one AA55 + payload + XOR frame per transaction.
 * No memory-register prefix. Camera-side transport must also be changed to I2C.
 */
volatile uint32_t vision_frame_count, vision_bad_frames, vision_bus_errors;
volatile uint32_t vision_restarts, vision_online, vision_valid;
volatile uint32_t vision_quality, vision_camera_tick, vision_received_tick;
volatile int32_t vision_position_cmx100, vision_velocity_pixel_sx10;
static uint8_t rx[VISION_FRAME_BYTES], read_reply;
static volatile uint32_t rx_active, rx_complete, recover_pending, started_tick;

static int32_t signed16(const uint8_t *p)
{
  uint32_t value = (uint32_t)p[0] | ((uint32_t)p[1] << 8U);
  return value < 32768U ? (int32_t)value : (int32_t)value - 65536;
}

static void publish_frame(void)
{
  uint8_t checksum = 0U;
  for (uint32_t i = 0; i < VISION_FRAME_BYTES - 1U; i++) checksum ^= rx[i];
  if (rx[0] != 0xaaU || rx[1] != 0x55U || checksum != rx[12] ||
      rx[2] > 1U || rx[7] > 100U)
  { vision_bad_frames++; return; }
  /* Called only at STOP after a complete transaction, before rearming RX. */
  vision_valid = rx[2];
  vision_position_cmx100 = rx[2] ? signed16(rx + 3) : 0;
  vision_velocity_pixel_sx10 = rx[2] ? signed16(rx + 5) : 0;
  vision_quality = rx[2] ? rx[7] : 0U;
  vision_camera_tick = (uint32_t)rx[8] | ((uint32_t)rx[9] << 8U) |
      ((uint32_t)rx[10] << 16U) | ((uint32_t)rx[11] << 24U);
  vision_received_tick = HAL_GetTick();
  vision_frame_count++;
  vision_online = 1U;
}

void VisionI2C_Init(void)
{
  if (HAL_I2C_EnableListen_IT(&hi2c2) != HAL_OK) recover_pending = 1U;
}

void HAL_I2C_AddrCallback(I2C_HandleTypeDef *bus, uint8_t direction, uint16_t address)
{
  (void)address;
  if (bus->Instance != I2C2) return;
  if (rx_active) vision_bad_frames++;
  rx_complete = 0U;
  rx_active = direction == I2C_DIRECTION_TRANSMIT;
  started_tick = HAL_GetTick();
  HAL_StatusTypeDef result;
  if (rx_active)
    result = HAL_I2C_Slave_Seq_Receive_IT(bus, rx, sizeof(rx), I2C_FIRST_AND_LAST_FRAME);
  else
    result = HAL_I2C_Slave_Seq_Transmit_IT(bus, &read_reply, 1U, I2C_FIRST_AND_LAST_FRAME);
  if (result != HAL_OK) recover_pending = 1U;
}

void HAL_I2C_SlaveRxCpltCallback(I2C_HandleTypeDef *bus)
{
  if (bus->Instance == I2C2 && bus->XferCount == 0U) rx_complete = 1U;
}

void HAL_I2C_ListenCpltCallback(I2C_HandleTypeDef *bus)
{
  if (bus->Instance != I2C2) return;
  if (rx_active)
  {
    if (rx_complete && !recover_pending) publish_frame();
    else vision_bad_frames++;
  }
  rx_active = 0U;
  rx_complete = 0U;
  if (HAL_I2C_EnableListen_IT(bus) != HAL_OK) recover_pending = 1U;
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *bus)
{
  if (bus->Instance != I2C2) return;
  /* NACK after the dummy read reply is the normal end of a master read. */
  if (!rx_active && bus->ErrorCode == HAL_I2C_ERROR_AF) return;
  vision_bus_errors++;
  recover_pending = 1U;
}

void VisionI2C_Task(void)
{
  /* Keep timestamp/state checks atomic against address and STOP callbacks. */
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  uint32_t now = HAL_GetTick();
  if (vision_online && (now - vision_received_tick) > 300U)
  {
    vision_online = 0U;
    vision_valid = 0U;
  }
  if (rx_active && (now - started_tick) > 50U) recover_pending = 1U;
  if (!recover_pending) { __set_PRIMASK(primask); return; }
  /* Abort incomplete/error transactions outside the ISR. No blocking receive. */
  rx_active = 0U;
  rx_complete = 0U;
  recover_pending = 0U;
  (void)HAL_I2C_DeInit(&hi2c2);
  if (HAL_I2C_Init(&hi2c2) != HAL_OK || HAL_I2C_EnableListen_IT(&hi2c2) != HAL_OK)
    recover_pending = 1U;
  vision_restarts++;
  __set_PRIMASK(primask);
}
