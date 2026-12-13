#include "vision_i2c.h"
#include "i2c.h"
#include "main.h"

/* Camera master writes exactly one AA55 + payload + XOR frame per transaction.
 * Includes STM32F4 I2C2 hardware RCC reset recovery and suspend/resume around
 * blocking Flash erase so STM32 never stretches SCL and stalls MaixCAM2 I2C7.
 */
volatile uint32_t vision_frame_count, vision_bad_frames, vision_bus_errors;
volatile uint32_t vision_restarts, vision_online, vision_valid;
volatile uint32_t vision_quality, vision_camera_tick, vision_received_tick;
volatile int32_t vision_position_cmx100, vision_velocity_pixel_sx10;
static uint8_t rx[VISION_FRAME_BYTES], read_reply;
static volatile uint32_t rx_active, rx_complete, recover_pending, started_tick;
static uint32_t busy_tick, busy_tracking, last_reset_tick;

static int32_t signed16(const uint8_t *p)
{
  uint32_t value = (uint32_t)p[0] | ((uint32_t)p[1] << 8U);
  return value < 32768U ? (int32_t)value : (int32_t)value - 65536;
}

static void hardware_reset_i2c2(void)
{
  rx_active = 0U;
  rx_complete = 0U;
  recover_pending = 0U;
  (void)HAL_I2C_DeInit(&hi2c2);
  __HAL_RCC_I2C2_FORCE_RESET();
  __NOP(); __NOP(); __NOP(); __NOP();
  __HAL_RCC_I2C2_RELEASE_RESET();
  if (HAL_I2C_Init(&hi2c2) != HAL_OK || HAL_I2C_EnableListen_IT(&hi2c2) != HAL_OK)
    recover_pending = 1U;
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
  uint32_t now = HAL_GetTick();
  busy_tracking = 0U;
  busy_tick = last_reset_tick = now;
  /* Force a clean peripheral reset at boot to clear any power-up BUSY latch. */
  hardware_reset_i2c2();
}

void VisionI2C_Suspend(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  rx_active = 0U;
  rx_complete = 0U;
  recover_pending = 0U;
  busy_tracking = 0U;
  (void)HAL_I2C_DeInit(&hi2c2);
  /* Keep SDA/SCL gently pulled up as high-Z inputs while Flash erases so the
   * bus never floats and STM32 never stretches SCL or ACKs while CPU stalls. */
  GPIO_InitTypeDef gpio = {0};
  gpio.Pin = VISION_SDA_Pin | VISION_SCL_Pin;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOF, &gpio);
  __set_PRIMASK(primask);
}

void VisionI2C_Resume(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  uint32_t now = HAL_GetTick();
  busy_tracking = 0U;
  busy_tick = last_reset_tick = now;
  hardware_reset_i2c2();
  __set_PRIMASK(primask);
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
  /* STM32F407 I2C2 requires a fast RCC reset after BERR/OVR to clear internal
   * shift-register / BUSY latch before the next camera frame (~25 ms later). */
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

  /* Detect STM32F4 I2C2 SR2.BUSY latch-up (normal 13-byte frame takes ~1.3 ms). */
  if (__HAL_I2C_GET_FLAG(&hi2c2, I2C_FLAG_BUSY))
  {
    if (!busy_tracking) { busy_tracking = 1U; busy_tick = now; }
    else if ((now - busy_tick) >= 100U && (now - last_reset_tick) >= 200U)
    {
      recover_pending = 1U;
      busy_tracking = 0U;
    }
  }
  else
  {
    busy_tracking = 0U;
  }

  /* If offline for >1.5 s, periodically reset I2C2 to cleanly re-sync with MaixCAM2. */
  if (!vision_online && (now - last_reset_tick) >= 1500U)
  {
    recover_pending = 1U;
  }

  if (!recover_pending) { __set_PRIMASK(primask); return; }
  hardware_reset_i2c2();
  last_reset_tick = now;
  busy_tracking = 0U;
  vision_restarts++;
  __set_PRIMASK(primask);
}
