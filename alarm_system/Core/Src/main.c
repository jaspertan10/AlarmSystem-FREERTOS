/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
//#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"

#include <stdio.h>
#include <string.h>

#include "stm32l475e_iot01_tsensor.h"
#include "stm32l475e_iot01_accelero.h"
/* USER CODE END Includes */


/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
	DISARMED,
	ARMED,
	ALARM
} State_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* Wi-Fi config */
#define SSID                  "Jatan"
#define PASSWORD              "tanja1000"
#define PORT                  80
#define SOCKET                0
#define WIFI_WRITE_TIMEOUT    10000
#define WIFI_READ_TIMEOUT     10000

/* Feature toggles */
#define TERMINAL_USE

/* Logging */
#ifdef TERMINAL_USE
#define LOG(a) printf a
#else
#define LOG(a)
#endif

/* USER CODE END PD */


/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
DFSDM_Channel_HandleTypeDef hdfsdm1_channel1;

I2C_HandleTypeDef hi2c2;

QSPI_HandleTypeDef hqspi;

SPI_HandleTypeDef hspi3;

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart3;

PCD_HandleTypeDef hpcd_USB_OTG_FS;

/* Definitions for defaultTask */
//osThreadId_t defaultTaskHandle;
//const osThreadAttr_t defaultTask_attributes = {
//  .name = "defaultTask",
//  .stack_size = 128 * 4,
//  .priority = (osPriority_t) osPriorityNormal,
//};


/* USER CODE BEGIN PV */

/* RTOS handles */
TaskHandle_t defaultTaskHandle  = NULL;
TaskHandle_t stateTaskHandle    = NULL;
TaskHandle_t accelTaskHandle    = NULL;
TaskHandle_t alarmLEDTaskHandle = NULL;

SemaphoreHandle_t changeStateSem = NULL;
TimerHandle_t alarmTimer;

/* Wi-Fi / web server globals */
static uint8_t  IP_Addr[4];
static int      LedState = 0;

/* Alarm system globals */
volatile static State_t  current_state = DISARMED;
volatile static uint8_t  door_moved = 0;

static int16_t baseAcc[3];
static uint8_t baseSet = 0;

/* Helpers */
static int16_t iabs16(int16_t x);

/* USER CODE END PV */


/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DFSDM1_Init(void);
static void MX_I2C2_Init(void);
static void MX_QUADSPI_Init(void);
static void MX_SPI3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USB_OTG_FS_PCD_Init(void);
static void MX_TIM3_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */

/* printf retargeting (UART) */
#if defined (TERMINAL_USE)
#ifdef __GNUC__
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif /* __GNUC__ */
#endif /* TERMINAL_USE */

/* Wi-Fi / web server */
static WIFI_Status_t SendWebPage(uint8_t ledIsOn, int temperature, State_t state);

static int  wifi_start(void);
static int  wifi_connect(void);
static int  wifi_server(void);
static bool WebServerProcess(void);
static WIFI_Status_t send_chunk(const char *s);

/* Tasks */
static void state_task(void *argument);
static void accel_task(void *argument);
static void alarm_led_task(void *argument);

/* Timer callback */
void alarmTimerCallback(TimerHandle_t xTimer);

/* Buzzer control */
static void buzzer_on(void);
static void buzzer_off(void);

/* LED helpers */
void disarm_led_off(void);
void disarm_led_on(void);

void arm_led_off(void);
void arm_led_on(void);

void alarm_led_off(void);
void alarm_led_on(void);

/* USER CODE END PFP */


/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_DFSDM1_Init();
  MX_I2C2_Init();
  MX_QUADSPI_Init();
  MX_SPI3_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  MX_USB_OTG_FS_PCD_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */

  BSP_TSENSOR_Init();
  BSP_ACCELERO_Init();


  /* USER CODE END 2 */

  /* Init scheduler */
  //osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  changeStateSem = xSemaphoreCreateBinary();
  configASSERT(changeStateSem != NULL);
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  alarmTimer = xTimerCreate("alarmTimer", pdMS_TO_TICKS(10000), pdFALSE, NULL, alarmTimerCallback);
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  //defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */

  BaseType_t xReturned = xTaskCreate(StartDefaultTask, "Default Task New", 1024, NULL, 1, &defaultTaskHandle);
  if (xReturned != pdPASS)
  {
	  LOG(("ERROR: Default Task Create\n"));
	  Error_Handler();
  }

  xReturned = xTaskCreate(state_task, "State Task New", 512, NULL, 2, &stateTaskHandle);
  if (xReturned != pdPASS)
  {
	  LOG(("ERROR: State Task Create\n"));
	  Error_Handler();
  }

  xReturned = xTaskCreate(alarm_led_task, "Alarm LED Task New", 128, NULL, 2, &alarmLEDTaskHandle);
  if (xReturned != pdPASS)
  {
	  LOG(("ERROR: Alarm LED Task Create\n"));
	  Error_Handler();
  }
  vTaskSuspend(alarmLEDTaskHandle);

  xReturned = xTaskCreate(accel_task, "Accel Task New", 256, NULL, 2, &accelTaskHandle);
  if (xReturned != pdPASS)
  {
	  LOG(("ERROR: Accel Task Create\n"));
	  Error_Handler();
  }
  vTaskSuspend(accelTaskHandle); //only start task when in ARMED state

  vTaskStartScheduler();
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  //osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSE|RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable MSI Auto calibration
  */
  HAL_RCCEx_EnableMSIPLLMode();
}

/**
  * @brief DFSDM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DFSDM1_Init(void)
{

  /* USER CODE BEGIN DFSDM1_Init 0 */

  /* USER CODE END DFSDM1_Init 0 */

  /* USER CODE BEGIN DFSDM1_Init 1 */

  /* USER CODE END DFSDM1_Init 1 */
  hdfsdm1_channel1.Instance = DFSDM1_Channel1;
  hdfsdm1_channel1.Init.OutputClock.Activation = ENABLE;
  hdfsdm1_channel1.Init.OutputClock.Selection = DFSDM_CHANNEL_OUTPUT_CLOCK_SYSTEM;
  hdfsdm1_channel1.Init.OutputClock.Divider = 2;
  hdfsdm1_channel1.Init.Input.Multiplexer = DFSDM_CHANNEL_EXTERNAL_INPUTS;
  hdfsdm1_channel1.Init.Input.DataPacking = DFSDM_CHANNEL_STANDARD_MODE;
  hdfsdm1_channel1.Init.Input.Pins = DFSDM_CHANNEL_FOLLOWING_CHANNEL_PINS;
  hdfsdm1_channel1.Init.SerialInterface.Type = DFSDM_CHANNEL_SPI_RISING;
  hdfsdm1_channel1.Init.SerialInterface.SpiClock = DFSDM_CHANNEL_SPI_CLOCK_INTERNAL;
  hdfsdm1_channel1.Init.Awd.FilterOrder = DFSDM_CHANNEL_FASTSINC_ORDER;
  hdfsdm1_channel1.Init.Awd.Oversampling = 1;
  hdfsdm1_channel1.Init.Offset = 0;
  hdfsdm1_channel1.Init.RightBitShift = 0x00;
  if (HAL_DFSDM_ChannelInit(&hdfsdm1_channel1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DFSDM1_Init 2 */

  /* USER CODE END DFSDM1_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x10D19CE4;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief QUADSPI Initialization Function
  * @param None
  * @retval None
  */
static void MX_QUADSPI_Init(void)
{

  /* USER CODE BEGIN QUADSPI_Init 0 */

  /* USER CODE END QUADSPI_Init 0 */

  /* USER CODE BEGIN QUADSPI_Init 1 */

  /* USER CODE END QUADSPI_Init 1 */
  /* QUADSPI parameter configuration*/
  hqspi.Instance = QUADSPI;
  hqspi.Init.ClockPrescaler = 2;
  hqspi.Init.FifoThreshold = 4;
  hqspi.Init.SampleShifting = QSPI_SAMPLE_SHIFTING_HALFCYCLE;
  hqspi.Init.FlashSize = 23;
  hqspi.Init.ChipSelectHighTime = QSPI_CS_HIGH_TIME_1_CYCLE;
  hqspi.Init.ClockMode = QSPI_CLOCK_MODE_0;
  if (HAL_QSPI_Init(&hqspi) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN QUADSPI_Init 2 */

  /* USER CODE END QUADSPI_Init 2 */

}

/**
  * @brief SPI3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI3_Init(void)
{

  /* USER CODE BEGIN SPI3_Init 0 */

  /* USER CODE END SPI3_Init 0 */

  /* USER CODE BEGIN SPI3_Init 1 */

  /* USER CODE END SPI3_Init 1 */
  /* SPI3 parameter configuration*/
  hspi3.Instance = SPI3;
  hspi3.Init.Mode = SPI_MODE_MASTER;
  hspi3.Init.Direction = SPI_DIRECTION_2LINES;
  hspi3.Init.DataSize = SPI_DATASIZE_4BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi3.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 7;
  hspi3.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi3.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */

  /* USER CODE END SPI3_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 80-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 500-1;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 250;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief USB_OTG_FS Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_OTG_FS_PCD_Init(void)
{

  /* USER CODE BEGIN USB_OTG_FS_Init 0 */

  /* USER CODE END USB_OTG_FS_Init 0 */

  /* USER CODE BEGIN USB_OTG_FS_Init 1 */

  /* USER CODE END USB_OTG_FS_Init 1 */
  hpcd_USB_OTG_FS.Instance = USB_OTG_FS;
  hpcd_USB_OTG_FS.Init.dev_endpoints = 6;
  hpcd_USB_OTG_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_OTG_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_OTG_FS.Init.Sof_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.lpm_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.battery_charging_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.use_dedicated_ep1 = DISABLE;
  hpcd_USB_OTG_FS.Init.vbus_sensing_enable = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_OTG_FS) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_OTG_FS_Init 2 */

  /* USER CODE END USB_OTG_FS_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, M24SR64_Y_RF_DISABLE_Pin|M24SR64_Y_GPO_Pin|ISM43362_RST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, DISARM_GREEN_LED_Pin|ARD_D10_Pin|PENDING_CODE_LED_Pin|SPBTLE_RF_RST_Pin
                          |ARD_D9_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, ARD_D8_Pin|ISM43362_BOOT0_Pin|ISM43362_WAKEUP_Pin|LED2_Pin
                          |SPSGRF_915_SDN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, USB_OTG_FS_PWR_EN_Pin|ARM_RED_LED_Pin|PMOD_RESET_Pin|STSAFE_A100_RESET_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SPBTLE_RF_SPI3_CSN_GPIO_Port, SPBTLE_RF_SPI3_CSN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, VL53L0X_XSHUT_Pin|LED3_WIFI__LED4_BLE_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SPSGRF_915_SPI3_CSN_GPIO_Port, SPSGRF_915_SPI3_CSN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(ISM43362_SPI3_CSN_GPIO_Port, ISM43362_SPI3_CSN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : M24SR64_Y_RF_DISABLE_Pin M24SR64_Y_GPO_Pin ISM43362_RST_Pin ISM43362_SPI3_CSN_Pin */
  GPIO_InitStruct.Pin = M24SR64_Y_RF_DISABLE_Pin|M24SR64_Y_GPO_Pin|ISM43362_RST_Pin|ISM43362_SPI3_CSN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : USB_OTG_FS_OVRCR_EXTI3_Pin SPSGRF_915_GPIO3_EXTI5_Pin SPBTLE_RF_IRQ_EXTI6_Pin ISM43362_DRDY_EXTI1_Pin */
  GPIO_InitStruct.Pin = USB_OTG_FS_OVRCR_EXTI3_Pin|SPSGRF_915_GPIO3_EXTI5_Pin|SPBTLE_RF_IRQ_EXTI6_Pin|ISM43362_DRDY_EXTI1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : BUTTON_EXTI13_Pin */
  GPIO_InitStruct.Pin = BUTTON_EXTI13_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BUTTON_EXTI13_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_A5_Pin ARD_A4_Pin ARD_A3_Pin ARD_A2_Pin
                           ARD_A1_Pin ARD_A0_Pin */
  GPIO_InitStruct.Pin = ARD_A5_Pin|ARD_A4_Pin|ARD_A3_Pin|ARD_A2_Pin
                          |ARD_A1_Pin|ARD_A0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG_ADC_CONTROL;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : ARM_BUTTON_Pin */
  GPIO_InitStruct.Pin = ARM_BUTTON_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(ARM_BUTTON_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : DISARM_GREEN_LED_Pin PENDING_CODE_LED_Pin */
  GPIO_InitStruct.Pin = DISARM_GREEN_LED_Pin|PENDING_CODE_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D10_Pin SPBTLE_RF_RST_Pin ARD_D9_Pin */
  GPIO_InitStruct.Pin = ARD_D10_Pin|SPBTLE_RF_RST_Pin|ARD_D9_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : USER_SW_0_Pin */
  GPIO_InitStruct.Pin = USER_SW_0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_SW_0_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D13_Pin ARD_D12_Pin ARD_D11_Pin */
  GPIO_InitStruct.Pin = ARD_D13_Pin|ARD_D12_Pin|ARD_D11_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D8_Pin ISM43362_BOOT0_Pin ISM43362_WAKEUP_Pin LED2_Pin
                           SPSGRF_915_SDN_Pin SPSGRF_915_SPI3_CSN_Pin */
  GPIO_InitStruct.Pin = ARD_D8_Pin|ISM43362_BOOT0_Pin|ISM43362_WAKEUP_Pin|LED2_Pin
                          |SPSGRF_915_SDN_Pin|SPSGRF_915_SPI3_CSN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : LPS22HB_INT_DRDY_EXTI0_Pin LSM6DSL_INT1_EXTI11_Pin HTS221_DRDY_EXTI15_Pin PMOD_IRQ_EXTI12_Pin */
  GPIO_InitStruct.Pin = LPS22HB_INT_DRDY_EXTI0_Pin|LSM6DSL_INT1_EXTI11_Pin|HTS221_DRDY_EXTI15_Pin|PMOD_IRQ_EXTI12_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : USB_OTG_FS_PWR_EN_Pin SPBTLE_RF_SPI3_CSN_Pin PMOD_RESET_Pin STSAFE_A100_RESET_Pin */
  GPIO_InitStruct.Pin = USB_OTG_FS_PWR_EN_Pin|SPBTLE_RF_SPI3_CSN_Pin|PMOD_RESET_Pin|STSAFE_A100_RESET_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : ARM_RED_LED_Pin */
  GPIO_InitStruct.Pin = ARM_RED_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(ARM_RED_LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : VL53L0X_XSHUT_Pin LED3_WIFI__LED4_BLE_Pin */
  GPIO_InitStruct.Pin = VL53L0X_XSHUT_Pin|LED3_WIFI__LED4_BLE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : VL53L0X_GPIO1_EXTI7_Pin LSM3MDL_DRDY_EXTI8_Pin */
  GPIO_InitStruct.Pin = VL53L0X_GPIO1_EXTI7_Pin|LSM3MDL_DRDY_EXTI8_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PMOD_SPI2_SCK_Pin */
  GPIO_InitStruct.Pin = PMOD_SPI2_SCK_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
  HAL_GPIO_Init(PMOD_SPI2_SCK_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PMOD_UART2_CTS_Pin PMOD_UART2_RTS_Pin PMOD_UART2_TX_Pin PMOD_UART2_RX_Pin */
  GPIO_InitStruct.Pin = PMOD_UART2_CTS_Pin|PMOD_UART2_RTS_Pin|PMOD_UART2_TX_Pin|PMOD_UART2_RX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : USER_SW_1_Pin */
  GPIO_InitStruct.Pin = USER_SW_1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_SW_1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D15_Pin ARD_D14_Pin */
  GPIO_InitStruct.Pin = ARD_D15_Pin|ARD_D14_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  HAL_NVIC_SetPriority(EXTI1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void alarmTimerCallback(TimerHandle_t xTimer)
{
  // code that runs after 10 seconds
  if (current_state == ALARM)
  {
    vTaskResume(alarmLEDTaskHandle);
    buzzer_on();
  }
}

static void alarm_led_task(void *argument)
{
  const TickType_t period = pdMS_TO_TICKS(200);
  TickType_t lastWakeTime = xTaskGetTickCount();

  for (;;)
  {
    HAL_GPIO_TogglePin(ARM_RED_LED_GPIO_Port, ARM_RED_LED_Pin);
    vTaskDelayUntil(&lastWakeTime, period);
  }
}

static void state_task(void *argument)
{
  current_state = DISARMED;
  disarm_led_on();
  arm_led_off();
  alarm_led_off();

  for (;;)
  {
    if (xSemaphoreTake(changeStateSem, pdMS_TO_TICKS(20)) == pdTRUE)
    {
      if (current_state == DISARMED)
      {
        current_state = ARMED;
        door_moved = 0;
        baseSet = 0;

        disarm_led_off();
        arm_led_on();
        vTaskResume(accelTaskHandle);
      }
      else if (current_state == ARMED)
      {
        current_state = DISARMED;

        vTaskSuspend(accelTaskHandle);
        disarm_led_on();
        arm_led_off();
      }
    }

    if ((current_state == ARMED) && (door_moved == 1))
    {
      current_state = ALARM;
      door_moved = 0;

      vTaskSuspend(accelTaskHandle);
      disarm_led_off();
      arm_led_off();
      alarm_led_on();

      xTimerStop(alarmTimer, 0); // restart
      xTimerStart(alarmTimer, 0);

      while (current_state == ALARM)
      {
        if ((HAL_GPIO_ReadPin(USER_SW_0_GPIO_Port, USER_SW_0_Pin) == 1) &&
            (HAL_GPIO_ReadPin(USER_SW_1_GPIO_Port, USER_SW_1_Pin) == 1))
        {
          xTimerStop(alarmTimer, 0);
          vTaskSuspend(alarmLEDTaskHandle);

          arm_led_off();
          alarm_led_off();
          disarm_led_on();

          current_state = DISARMED;
          buzzer_off();
          break;
        }

        vTaskDelay(10); // poll rate
      }
    }
  }
}

static void accel_task(void *argument)
{
  int16_t a[3];
  TickType_t lastWake = xTaskGetTickCount();

  // Sample rate: 10 Hz
  const TickType_t period = pdMS_TO_TICKS(100);

  // Tune this later. Start around 800 and adjust.
  const int16_t THRESH = 800;

  for (;;)
  {
    BSP_ACCELERO_AccGetXYZ(a);

    if (!baseSet)
    {
      // Door should be closed/at-rest at boot
      baseAcc[0] = a[0];
      baseAcc[1] = a[1];
      baseAcc[2] = a[2];
      baseSet = 1;
    }
    else
    {
      int16_t dx = iabs16(a[0] - baseAcc[0]);
      int16_t dy = iabs16(a[1] - baseAcc[1]);
      int16_t dz = iabs16(a[2] - baseAcc[2]);

      if (dx > THRESH || dy > THRESH || dz > THRESH)
      {
        door_moved = 1;

        // update baseline so it doesn't keep triggering forever
        baseAcc[0] = a[0];
        baseAcc[1] = a[1];
        baseAcc[2] = a[2];
      }
    }

    vTaskDelayUntil(&lastWake, period);
  }
}

/* ---------- Buzzer ---------- */

static void buzzer_on(void)
{
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4); // PB1 = TIM3_CH4
}

static void buzzer_off(void)
{
  HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_4);
}

/* ---------- LEDs ---------- */

void disarm_led_off(void)
{
  HAL_GPIO_WritePin(DISARM_GREEN_LED_GPIO_Port, DISARM_GREEN_LED_Pin, 0);
}

void disarm_led_on(void)
{
  HAL_GPIO_WritePin(DISARM_GREEN_LED_GPIO_Port, DISARM_GREEN_LED_Pin, 1);
}

void alarm_led_off(void)
{
  HAL_GPIO_WritePin(ARM_RED_LED_GPIO_Port, ARM_RED_LED_Pin, 0);
}

void alarm_led_on(void)
{
  HAL_GPIO_WritePin(ARM_RED_LED_GPIO_Port, ARM_RED_LED_Pin, 1);
}

void arm_led_off(void)
{
  HAL_GPIO_WritePin(PENDING_CODE_LED_GPIO_Port, PENDING_CODE_LED_Pin, 0);
}

void arm_led_on(void)
{
  HAL_GPIO_WritePin(PENDING_CODE_LED_GPIO_Port, PENDING_CODE_LED_Pin, 1);
}

/* ---------- Helpers ---------- */

static int16_t iabs16(int16_t x)
{
  return (x < 0) ? -x : x;
}

/* ---------- Wi-Fi ---------- */

static int wifi_start(void)
{
  uint8_t MAC_Addr[6];

  /* Initialize and use WIFI module */
  if (WIFI_Init() == WIFI_STATUS_OK)
  {
    LOG(("ES-WIFI Initialized.\n"));
    if (WIFI_GetMAC_Address(MAC_Addr, sizeof(MAC_Addr)) == WIFI_STATUS_OK)
    {
      LOG(("> eS-WiFi module MAC Address : %02X:%02X:%02X:%02X:%02X:%02X\n",
           MAC_Addr[0], MAC_Addr[1], MAC_Addr[2], MAC_Addr[3], MAC_Addr[4], MAC_Addr[5]));
    }
    else
    {
      LOG(("> ERROR : CANNOT get MAC address\n"));
      return -1;
    }
  }
  else
  {
    return -1;
  }

  return 0;
}

int wifi_connect(void)
{
  wifi_start();

  LOG(("\nConnecting to %s , %s\n", SSID, PASSWORD));
  if (WIFI_Connect(SSID, PASSWORD, WIFI_ECN_WPA2_PSK) == WIFI_STATUS_OK)
  {
    if (WIFI_GetIP_Address(IP_Addr, sizeof(IP_Addr)) == WIFI_STATUS_OK)
    {
      LOG(("> es-wifi module connected: got IP Address : %d.%d.%d.%d\n",
           IP_Addr[0], IP_Addr[1], IP_Addr[2], IP_Addr[3]));
    }
    else
    {
      LOG((" ERROR : es-wifi module CANNOT get IP address\n"));
      return -1;
    }
  }
  else
  {
    LOG(("ERROR : es-wifi module NOT connected\n"));
    return -1;
  }

  return 0;
}

int wifi_server(void)
{
  bool StopServer = false;

  LOG(("\nRunning HTML Server test\n"));
  if (wifi_connect() != 0) return -1;

  if (WIFI_STATUS_OK != WIFI_StartServer(SOCKET, WIFI_TCP_PROTOCOL, 1, "", PORT))
  {
    LOG(("ERROR: Cannot start server.\n"));
  }

  LOG(("Server is running and waiting for an HTTP Client connection to %d.%d.%d.%d\n",
       IP_Addr[0], IP_Addr[1], IP_Addr[2], IP_Addr[3]));

  do
  {
    uint8_t  RemoteIP[4];
    uint16_t RemotePort;

    while (WIFI_STATUS_OK != WIFI_WaitServerConnection(SOCKET, 1000, RemoteIP, sizeof(RemoteIP), &RemotePort))
    {
      LOG(("Waiting connection to  %d.%d.%d.%d\n", IP_Addr[0], IP_Addr[1], IP_Addr[2], IP_Addr[3]));
    }

    LOG(("Client connected %d.%d.%d.%d:%d\n", RemoteIP[0], RemoteIP[1], RemoteIP[2], RemoteIP[3], RemotePort));

    StopServer = WebServerProcess();

    if (WIFI_CloseServerConnection(SOCKET) != WIFI_STATUS_OK)
    {
      LOG(("ERROR: failed to close current Server connection\n"));
      return -1;
    }
  } while (StopServer == false);

  if (WIFI_STATUS_OK != WIFI_StopServer(SOCKET))
  {
    LOG(("ERROR: Cannot stop server.\n"));
  }

  LOG(("Server is stop\n"));
  return 0;
}

static bool WebServerProcess(void)
{
  int  temp;
  uint16_t respLen;
  static   uint8_t resp[1024];
  bool     stopserver = false;

  if (WIFI_STATUS_OK == WIFI_ReceiveData(SOCKET, resp, 1000, &respLen, WIFI_READ_TIMEOUT))
  {
    if (respLen >= sizeof(resp)) respLen = sizeof(resp) - 1;
    resp[respLen] = '\0';

    LOG(("get %d byte from server\n", respLen));

    if (respLen > 0)
    {
      if (strstr((char *)resp, "GET")) /* GET: put web page */
      {
        temp = (int)BSP_TSENSOR_ReadTemp();

        if (SendWebPage(LedState, temp, current_state) != WIFI_STATUS_OK)
        {
          LOG(("> ERROR : Cannot send web page\n"));
        }
        else
        {
          LOG(("Send page after GET command\n"));
        }
      }
      else if (strstr((char *)resp, "POST")) /* POST: received info */
      {
        LOG(("Post request\n"));

        if (strstr((char *)resp, "radio"))
        {
          if (strstr((char *)resp, "radio=0"))
          {
            LedState = 0;
            BSP_LED_Off(LED2);
          }
          else if (strstr((char *)resp, "radio=1"))
          {
            LedState = 1;
            BSP_LED_On(LED2);
          }


          temp = (int)BSP_TSENSOR_ReadTemp();
        }

        if (strstr((char *)resp, "toggle_arm=1"))
        {
            if (current_state != ALARM)
            {
                xSemaphoreGive(changeStateSem);
            }
        }

        /* ---------- Remote alarm disarm ---------- */
        if (strstr((char *)resp, "disarm_alarm=1"))
        {
          if (current_state == ALARM)
          {
            /* Stop alarm effects */
            xTimerStop(alarmTimer, 0);
            vTaskSuspend(alarmLEDTaskHandle);
            buzzer_off();

            /* Restore DISARMED indicators */
            alarm_led_off();
            arm_led_off();
            disarm_led_on();

            /* Transition state */
            current_state = DISARMED;
          }
        }



        if (strstr((char *)resp, "stop_server"))
        {
          if (strstr((char *)resp, "stop_server=0"))
          {
            stopserver = false;
          }
          else if (strstr((char *)resp, "stop_server=1"))
          {
            stopserver = true;
          }
        }

        temp = (int)BSP_TSENSOR_ReadTemp();

        if (SendWebPage(LedState, temp, current_state) != WIFI_STATUS_OK)
        {
          LOG(("> ERROR : Cannot send web page\n"));
        }
        else
        {
          LOG(("Send Page after POST command\n"));
        }
      }
    }
  }
  else
  {
    LOG(("Client close connection\n"));
  }

  return stopserver;
}

static WIFI_Status_t send_chunk(const char *s)
{
  uint16_t sent;
  return WIFI_SendData(0, (uint8_t *)s, (uint16_t)strlen(s), &sent, WIFI_WRITE_TIMEOUT);
}

static WIFI_Status_t SendWebPage(uint8_t ledIsOn, int temperature, State_t state)
{
  const char *stateText  = "UNKNOWN";
  const char *stateColor = "#94a3b8";

  if (state == DISARMED)      { stateText = "DISARMED"; stateColor = "#22c55e"; }
  else if (state == ARMED)    { stateText = "ARMED";    stateColor = "#f59e0b"; }
  else if (state == ALARM)    { stateText = "ALARM";    stateColor = "#ef4444"; }

  WIFI_Status_t ret;

  /* ---------- HTTP header ---------- */
  ret = send_chunk(
    "HTTP/1.0 200 OK\r\n"
    "Content-Type:text/html\r\n"
    "Pragma:no-cache\r\n"
    "Cache-Control:no-store\r\n\r\n");
  if (ret != WIFI_STATUS_OK) return ret;

  /* ---------- HTML head + CSS ---------- */
  ret = send_chunk(
    "<!doctype html><html><head>"
    "<meta name=viewport content='width=device-width,initial-scale=1'>"
    "<title>TANJA Alarm System</title>"
    "<style>"
    "body{font-family:system-ui,Arial;margin:0;background:#0b1220;color:#e7eefc}"
    ".c{max-width:520px;margin:16px auto;padding:14px;background:#111b2e;border:1px solid #22304a;border-radius:14px}"
    ".h{display:flex;justify-content:space-between;align-items:center}"
    ".status{display:flex;align-items:center;gap:8px;font-size:12px;opacity:.85}"
    ".pill{padding:6px 10px;border-radius:999px;font-weight:800;font-size:12px;border:1px solid rgba(255,255,255,.15);opacity:1}"
    ".g{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-top:10px}"
    ".b{background:#0e1730;border:1px solid #22304a;border-radius:12px;padding:10px}"
    ".k{opacity:.75;font-size:12px}"
    ".v{font-size:20px;font-weight:900;margin-top:4px}"
    "button{width:100%;margin-top:10px;padding:12px;border-radius:12px;border:1px solid #2a3a5a;background:#1a2a4a;color:#e7eefc;font-weight:900}"
    ".row{margin-top:10px;display:flex;gap:12px;flex-wrap:wrap;align-items:center}"
    "</style></head><body><div class=c>");
  if (ret != WIFI_STATUS_OK) return ret;

  /* ---------- Header + Status pill ---------- */
  {
    char buf[320];
    int n = snprintf(buf, sizeof(buf),
      "<div class=h>"
        "<div style='font-weight:900'>TANJA Alarm System</div>"
        "<div class=status><span>Status:</span>"
          "<div class=pill style='color:%s'>%s</div>"
        "</div>"
      "</div>",
      stateColor, stateText);

    if (n < 0) return WIFI_STATUS_ERROR;
    if (n >= (int)sizeof(buf)) n = (int)sizeof(buf) - 1;

    ret = send_chunk(buf);
    if (ret != WIFI_STATUS_OK) return ret;
  }

  /* ---------- Tiles (Temperature + LED) ---------- */
  {
    char buf[320];
    int n = snprintf(buf, sizeof(buf),
      "<div class=g>"
        "<div class=b><div class=k>Temperature</div><div class=v>%d&deg;C</div></div>"
        "<div class=b><div class=k>LED2</div><div class=v>%s</div></div>"
      "</div>",
      temperature, ledIsOn ? "ON" : "OFF");

    if (n < 0) return WIFI_STATUS_ERROR;
    if (n >= (int)sizeof(buf)) n = (int)sizeof(buf) - 1;

    ret = send_chunk(buf);
    if (ret != WIFI_STATUS_OK) return ret;
  }

  /* ---------- Toggle Arm/Disarm button ---------- */
  ret = send_chunk(
    "<form method='POST'>"
      "<input type='hidden' name='toggle_arm' value='1'>"
      "<button type='submit'>Toggle Arm / Disarm</button>"
    "</form>");
  if (ret != WIFI_STATUS_OK) return ret;


  /* ---------- Remote Disarm (ALARM only) ---------- */
  if (state == ALARM)
  {
    ret = send_chunk(
      "<form method='POST'>"
        "<input type='hidden' name='disarm_alarm' value='1'>"
        "<button type='submit' style='background:#7f1d1d;border-color:#991b1b'>"
          "DISARM ALARM"
        "</button>"
      "</form>");
    if (ret != WIFI_STATUS_OK) return ret;
  }


  /* ---------- LED radio controls ---------- */
  {
    char buf[420];
    int n = snprintf(buf, sizeof(buf),
      "<form method='POST' class='row'>"
        "<label><input type='radio' name='radio' value='0' %s> Off</label>"
        "<label><input type='radio' name='radio' value='1' %s> On</label>"
        "<button type='submit' style='max-width:140px'>Apply</button>"
      "</form>",
      ledIsOn ? "" : "checked",
      ledIsOn ? "checked" : "");

    if (n < 0) return WIFI_STATUS_ERROR;
    if (n >= (int)sizeof(buf)) n = (int)sizeof(buf) - 1;

    ret = send_chunk(buf);
    if (ret != WIFI_STATUS_OK) return ret;
  }

  /* ---------- Footer ---------- */
  return send_chunk("</div></body></html>");
}






/* ---------- printf retarget ---------- */
#if defined (TERMINAL_USE)
PUTCHAR_PROTOTYPE
{
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 0xFFFF);
  return ch;
}
#endif

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t* file, uint32_t)
{
}
#endif

/* ---------- EXTI callback ---------- */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == ARM_BUTTON_Pin)
  {
    static TickType_t lastTick = 0;
    const TickType_t debounce = pdMS_TO_TICKS(50); // 30–80ms typical

    TickType_t now = xTaskGetTickCountFromISR();
    if ((now - lastTick) >= debounce)
    {
      lastTick = now;

      BaseType_t xHigherPriorityTaskWoken = pdFALSE;
      xSemaphoreGiveFromISR(changeStateSem, &xHigherPriorityTaskWoken);
      portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
    return;
  }

  if (GPIO_Pin == GPIO_PIN_1)
  {
    SPI_WIFI_ISR();
  }
}

/* ---------- IRQ handlers ---------- */
void SPI3_IRQHandler(void)
{
  HAL_SPI_IRQHandler(&hspi); // NOTE: leaving as-is to avoid changing behavior
}

/* USER CODE END 4 */


/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  for(;;)
  {
	uint8_t buffer[40] = "Starting wifi in default task";
	HAL_UART_Transmit(&huart1, buffer, sizeof(buffer), 100);
	wifi_server();
	vTaskDelay(1000);
  }
  /* USER CODE END 5 */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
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
