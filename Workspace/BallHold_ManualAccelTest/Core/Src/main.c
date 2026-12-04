/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Manual acceleration disturbance-rejection ball-hold firmware
  ******************************************************************************
  */
/* USER CODE END Header */
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* USER CODE BEGIN Includes */
#include "stepper.h"
#include "stepper_position.h"
#include "absolute_reference.h"
#include "ball_beam.h"
#include "vision_i2c.h"
#include "race_display.h"
/* USER CODE END Includes */

/* USER CODE BEGIN PV */
volatile uint32_t stepper_firmware_version = 2026120410U;
volatile uint32_t stepper_uptime_ms;
const BallBeamCalibration ball_calibration = {
  BALL_CALIBRATION_VERIFIED, BALL_MOTOR_TO_BALL_SIGN,
  BALL_MOTOR_DEG_PER_BEAM_DEG, BALL_BACKLASH_MOTOR_DEG,
  BALL_MOTOR_LIMIT_DEG, BALL_MAX_STEP_HZ
};

typedef struct { uint32_t raw, stable, tick, released; } KeyDebounce;
static KeyDebounce run_key, mode_key;
/* USER CODE END PV */

void SystemClock_Config(void);

/* USER CODE BEGIN 0 */
static void Key_Init(KeyDebounce *k, GPIO_TypeDef *port, uint16_t pin, uint32_t now)
{
  k->raw = k->stable = (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_SET) ? 1U : 0U;
  k->released = k->raw;
  k->tick = now;
}

static uint32_t Key_Pressed(KeyDebounce *k, GPIO_TypeDef *port, uint16_t pin, uint32_t now)
{
  uint32_t raw = (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_SET) ? 1U : 0U;
  if (raw != k->raw) { k->raw = raw; k->tick = now; }
  if (raw != k->stable && (now - k->tick) >= 30U) {
    k->stable = raw;
    if (raw) k->released = 1U;
    else if (k->released) { k->released = 0U; return 1U; }
  }
  return 0U;
}
/* USER CODE END 0 */

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_I2C2_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM6_Init();
  MX_TIM7_Init();
  MX_TIM8_Init();
  MX_TIM9_Init();
  MX_USART6_UART_Init();
  MX_TIM2_Init();

  /* USER CODE BEGIN 2 */
  /* Wheels stay permanently disabled (MOTOR_STBY low) in this manual-accel test project. */
  HAL_GPIO_WritePin(GPIOD, MOTOR_STBY_Pin | MOTOR_L_IN1_Pin | MOTOR_L_IN2_Pin |
                    MOTOR_R_IN1_Pin | MOTOR_R_IN2_Pin, GPIO_PIN_RESET);

  stepper_firmware_version = 2026120410U;
  (void)HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  (void)HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  VisionI2C_Init();
  if (Stepper_Init() != HAL_OK) Error_Handler();
  if (AbsoluteReference_HardwareInit() != 0U) Error_Handler();
  StepperPosition_Init();

  uint32_t boot_tick = HAL_GetTick();
  Key_Init(&run_key, KEY_START_GPIO_Port, KEY_START_Pin, boot_tick);
  Key_Init(&mode_key, KEY_MODE_GPIO_Port, KEY_MODE_Pin, boot_tick);
  BallBeam_Init(boot_tick);
  /* USER CODE END 2 */

  while (1)
  {
    uint32_t now = HAL_GetTick();
    VisionI2C_Task();
    Stepper_Task();
    AbsoluteReference_Task(now);

    if (Key_Pressed(&run_key, KEY_START_GPIO_Port, KEY_START_Pin, now)) {
      if (ball_stage == BALL_HOLD_TARGET) BallBeam_StopToIdle(now);
      else BallBeam_LockAndStart(now);
    }
    if (Key_Pressed(&mode_key, KEY_MODE_GPIO_Port, KEY_MODE_Pin, now)) {
      BallBeam_StopToIdle(now);
    }

    BallBeam_Task(now);
    RaceDisplay_Task();

    stepper_uptime_ms = now;
    HAL_Delay(1U);
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

void Error_Handler(void)
{
  Stepper_EmergencyStop();
  HAL_GPIO_WritePin(GPIOD, MOTOR_STBY_Pin | MOTOR_L_IN1_Pin | MOTOR_L_IN2_Pin |
                    MOTOR_R_IN1_Pin | MOTOR_R_IN2_Pin, GPIO_PIN_RESET);
  __disable_irq();
  while (1)
  {
  }
}
