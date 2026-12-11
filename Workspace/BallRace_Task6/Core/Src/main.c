/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stepper.h"
#include "stepper_position.h"
#include "absolute_reference.h"
#include "ball_beam.h"
#include "wheel_test.h"
#include "gray_mux.h"
#include "vision_i2c.h"
#include "line_follow.h"
#include "race_display.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#ifndef APP_TE5ST_STEPPER
#define APP_TEST_STEPPER         0
#endif
#ifndef APP_TEST_WHEELS
#define APP_TEST_WHEELS          0
#endif
#ifndef APP_LINE_FOLLOW
#define APP_LINE_FOLLOW (!APP_TEST_WHEELS && !APP_TEST_STEPPER)
#endif
#if (APP_TEST_WHEELS + APP_TEST_STEPPER + APP_LINE_FOLLOW) > 1
#error "Select only one motor control mode"
#endif
#if !APP_TEST_STEPPER && !APP_TEST_WHEELS && !APP_LINE_FOLLOW
#define LEFT_TEST_WAIT_MS       3000U
#define LEFT_TEST_RAMP_MS       8000U
#define LEFT_TEST_HOLD_MS       2000U
#define LEFT_TEST_SAMPLE_MS     20U
#define LEFT_TEST_MAX_PERMILLE  500U
#endif

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
#ifndef BALL_FIRMWARE_VERSION
#define BALL_FIRMWARE_VERSION 2026121102U
#endif
volatile uint32_t stepper_firmware_version = BALL_FIRMWARE_VERSION;
volatile uint32_t stepper_uptime_ms;
const BallBeamCalibration ball_calibration = {
  BALL_CALIBRATION_VERIFIED, BALL_MOTOR_TO_BALL_SIGN,
  BALL_MOTOR_DEG_PER_BEAM_DEG, BALL_BACKLASH_MOTOR_DEG,
  BALL_MOTOR_LIMIT_DEG, BALL_MAX_STEP_HZ
};
#if !APP_TEST_STEPPER && !APP_TEST_WHEELS && !APP_LINE_FOLLOW
/* CubeIDE Live Expressions: 0=wait, 1=up, 2=hold, 3=down, 4=done. */
volatile uint32_t left_test_state = 0U;
volatile uint32_t left_pwm_permille = 0U;
volatile uint32_t left_encoder_count = 0U;
volatile int32_t left_encoder_delta = 0;
volatile int64_t left_encoder_position = 0;
static uint32_t left_phase_tick;
static uint32_t left_sample_tick;
static uint32_t left_previous_count;
static uint8_t left_motor_armed = 0U;
#endif

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
#if !APP_TEST_STEPPER && !APP_TEST_WHEELS && !APP_LINE_FOLLOW
static void LeftMotor_TestInit(void);
static void LeftMotor_TestTask(void);
static void LeftMotor_Stop(void);
#endif

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#if !APP_TEST_STEPPER && !APP_TEST_WHEELS && !APP_LINE_FOLLOW
static void LeftMotor_SetDuty(uint32_t permille)
{
  if (permille > LEFT_TEST_MAX_PERMILLE)
  {
    permille = LEFT_TEST_MAX_PERMILLE;
  }
  left_pwm_permille = permille;
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1,
      ((__HAL_TIM_GET_AUTORELOAD(&htim1) + 1U) * permille) / 1000U);
}

static void LeftMotor_Stop(void)
{
  HAL_GPIO_WritePin(MOTOR_STBY_GPIO_Port, MOTOR_STBY_Pin, GPIO_PIN_RESET);
  LeftMotor_SetDuty(0U);
  HAL_GPIO_WritePin(MOTOR_L_IN1_GPIO_Port, MOTOR_L_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_L_IN2_GPIO_Port, MOTOR_L_IN2_Pin, GPIO_PIN_RESET);
  (void)HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
  left_motor_armed = 0U;
}

static void LeftMotor_TestInit(void)
{
  /* Only TIM1 CH1 (left wheel) is started. TIM9 and the right wheel stay off. */
  HAL_GPIO_WritePin(MOTOR_STBY_GPIO_Port, MOTOR_STBY_Pin, GPIO_PIN_RESET);
  LeftMotor_SetDuty(0U);
  __HAL_TIM_SET_COUNTER(&htim2, 0U);
  if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK)
  {
    Error_Handler();
  }
  left_previous_count = __HAL_TIM_GET_COUNTER(&htim2);
  left_phase_tick = HAL_GetTick();
  left_sample_tick = left_phase_tick;
}

static void LeftMotor_TestTask(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t elapsed = now - left_phase_tick;

  if ((now - left_sample_tick) >= LEFT_TEST_SAMPLE_MS)
  {
    uint32_t count = __HAL_TIM_GET_COUNTER(&htim2);
    uint32_t difference = count - left_previous_count;
    /* Interpret modular 32-bit counter subtraction, including reverse motion. */
    left_encoder_delta = difference <= INT32_MAX ? (int32_t)difference
        : (int32_t)((int64_t)difference - 4294967296LL);
    left_encoder_count = count;
    left_encoder_position += left_encoder_delta;
    left_previous_count = count;
    left_sample_tick = now;
  }

  switch (left_test_state)
  {
    case 0U:
      if (elapsed >= LEFT_TEST_WAIT_MS)
      {
        HAL_GPIO_WritePin(MOTOR_L_IN1_GPIO_Port, MOTOR_L_IN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MOTOR_L_IN2_GPIO_Port, MOTOR_L_IN2_Pin, GPIO_PIN_RESET);
        if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
        {
          Error_Handler();
        }
        left_motor_armed = 1U;
        HAL_GPIO_WritePin(MOTOR_STBY_GPIO_Port, MOTOR_STBY_Pin, GPIO_PIN_SET);
        left_phase_tick = now;
        left_test_state = 1U;
      }
      break;
    case 1U:
      if (elapsed >= LEFT_TEST_RAMP_MS)
      {
        LeftMotor_SetDuty(LEFT_TEST_MAX_PERMILLE);
        left_phase_tick = now;
        left_test_state = 2U;
      }
      else
      {
        LeftMotor_SetDuty((elapsed * LEFT_TEST_MAX_PERMILLE) / LEFT_TEST_RAMP_MS);
      }
      break;
    case 2U:
      if (elapsed >= LEFT_TEST_HOLD_MS)
      {
        left_phase_tick = now;
        left_test_state = 3U;
      }
      break;
    case 3U:
      if (elapsed >= LEFT_TEST_RAMP_MS)
      {
        LeftMotor_Stop();
        left_test_state = 4U;
      }
      else
      {
        LeftMotor_SetDuty(LEFT_TEST_MAX_PERMILLE
            - (elapsed * LEFT_TEST_MAX_PERMILLE) / LEFT_TEST_RAMP_MS);
      }
      break;
    default:
      /* One shot: reset or power-cycle to repeat. Encoder sampling continues. */
      break;
  }
}

#endif
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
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
  GrayMux_Init();
  VisionI2C_Init();
#if APP_LINE_FOLLOW
  LineFollow_Init();
  /* Stepper_Init runs after LineFollow_Init so it reclaims STEP_PULSE (PE6/TIM9_CH2). */
  stepper_firmware_version = BALL_FIRMWARE_VERSION;
  if (Stepper_Init() != HAL_OK) Error_Handler();
  if (AbsoluteReference_HardwareInit() != 0U) Error_Handler();
  StepperPosition_Init();
  BallBeam_Init(HAL_GetTick());
#elif APP_TEST_WHEELS
  Wheel_TestInit();
#else
  LeftMotor_TestInit();
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();
    GrayMux_Task();
    VisionI2C_Task();
#if APP_LINE_FOLLOW
    LineFollow_Task();
    Stepper_Task();
    AbsoluteReference_Task(now);
    BallBeam_Task(now);
    RaceDisplay_Task();
#elif APP_TEST_WHEELS
    Wheel_TestTask();
#else
    LeftMotor_TestTask();
#endif
    stepper_uptime_ms = now;
    while (HAL_GetTick() == now) { }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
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

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
#if APP_TEST_WHEELS || APP_LINE_FOLLOW
  Wheel_TestEmergencyStop();
  Stepper_EmergencyStop();
#else
  if (left_motor_armed != 0U)
  {
    LeftMotor_Stop();
  }
  Stepper_EmergencyStop();
#endif
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
