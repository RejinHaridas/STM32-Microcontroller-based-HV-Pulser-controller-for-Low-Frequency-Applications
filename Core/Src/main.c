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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "string.h"
#include "stdio.h"
#include "rtz_pulse_1.h"
#include "stdbool.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define TIM1_CLK_HZ     84000000UL   /* APB2 timer clock (168MHz/2 or 84MHz) */
#define TARGET_PRF_HZ   1000000UL    /* Desired pulse repetition frequency    */
#define PHASE_COUNT     4            /* Number of phases per RTZ pulse        */

/* Each TIM1 period = one phase. PRF = CLK / (PSC+1) / (ARR+1) / PHASE_COUNT */
#define PSC_VAL         0            /* Prescaler: 0 → timer runs at full CLK */
#define ARR_VAL  ((TIM1_CLK_HZ / (PSC_VAL + 1) / TARGET_PRF_HZ / PHASE_COUNT) - 1)

#define CCR_HIGH   (ARR_VAL + 1)    /* Forces output HIGH the entire period  */
#define CCR_LOW    0                /* Forces output LOW  the entire period  */

#define RX_BUF_SIZE 64
#define UPDATE_DEBOUNCE_MS  1000   // Only accept update every 50ms


#define FREQ_MIN_HZ     100000UL
#define FREQ_MAX_HZ    1000000UL
#define FREQ_STEP_HZ    100000UL
#define FREQ_STEP_MS    100
#define BUFFER_SIZE		32
#define BURST_MAX		10
//uint8_t UART1_rxBuffer[12] = {0};
volatile uint32_t pulse_freq  = 0;
volatile uint32_t pulse_burst = 4;
volatile uint32_t pulse_mode  = 1;
volatile uint32_t pulse_prf	  = 0;
volatile uint32_t operating_mode= 0;

uint8_t rx_buffer[32];
volatile bool rx_complete = false ;

/*

typedef enum {
    MODE_RTZ_POS= 0,  // +HV-0V--HV-0V (4 phases)
    MODE_RTZ_NEG= 1,  // +HV---HV (2 phases)
    MODE_NRZ_POS= 2,  // Short pulse trains
    MODE_NRZ_NEG= 3   // Continuous wave
} pulse_mode_t;
*/
/*
volatile pulse_mode_t current_mode = MODE_RTZ_POS;
volatile pulse_mode_t next_mode = MODE_RTZ_POS;*/
volatile uint8_t mode_updated = 0;
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
DMA_HandleTypeDef hdma_tim1_up;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
/*
static char rx_buffer[RX_BUF_SIZE];
static uint16_t rx_index = 0;
*/
/*
static volatile int duty = 50, freq_khz = 1000, burst = 4;  // Initial GUI values
uint32_t timer ;
*/
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
void Mode_Shutdown(void);
void Mode_Octal_3_level(void);
void Mode_Octal_5_level(void);
void Mode_Transmit_Disable(void);
void Current_Control_2A(void);
void Current_Control_1_5A(void);
void Current_Control_1A(void);
void Current_Control_0_5A(void);
void update_ultrasound_timers(void);
void RTZ_Stop(void);
void RTZ_Start(void);
void parse_frequency(void);
void __delay(uint32_t);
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
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  Mode_Octal_3_level();
  Current_Control_1A();

  //RTZ_SetFrequency(1000000);



  //  HAL_TIM_Base_Start_IT(&htim4);
  HAL_TIM_Base_Start_IT(&htim3);

  RTZ_Init();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
//  uint32_t test;
//  uint8_t t;
  while (1)
  {
	  if (HAL_UART_Receive(&huart2, rx_buffer, 29,100) == HAL_OK)
	  {
	  parse_frequency();
	  memset(rx_buffer, 0, sizeof(rx_buffer));  // Clear after parse
	  RTZ_SetFrequency(pulse_freq,pulse_burst,pulse_mode,pulse_prf,operating_mode);
	  }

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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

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
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 20;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_ENABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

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

  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 199;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_EXTERNAL1;
  sSlaveConfig.InputTrigger = TIM_TS_ITR0;
  if (HAL_TIM_SlaveConfigSynchro(&htim3, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 83;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 1999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream5_IRQn);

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, CC0_Pin|CC1_Pin|MODE1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Indiication_GPIO_Port, Indiication_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(MODE0_GPIO_Port, MODE0_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : CC0_Pin CC1_Pin MODE1_Pin */
  GPIO_InitStruct.Pin = CC0_Pin|CC1_Pin|MODE1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : Indiication_Pin */
  GPIO_InitStruct.Pin = Indiication_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Indiication_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : MODE0_Pin */
  GPIO_InitStruct.Pin = MODE0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(MODE0_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void Mode_Shutdown(void)
{
	//The PA0 and PA1 bits are set to 0 and 0
	GPIOB->BSRR |= (1 << 21);
	GPIOC->BSRR |= (1 << 23);
}

void Mode_Octal_3_level(void)
{
	//The PA0 and PA1 bits are set to 1 and 0
	GPIOB->BSRR |=  (1 << 5); //PB5
	GPIOC->BSRR |=  (1 << 23);//PC7
}

void Mode_Octal_5_level(void)
{
	//The PA0 and PA1 bits are set to 0 and 1
	GPIOB->BSRR |=  (1 << 21);
	GPIOC->BSRR |=  (1 << 7);
}

void Mode_Transmit_Disable(void)
{
	//The PA0 and PA1 bits are set to 1 and 1
	GPIOB->BSRR |=  (1 << 5);
	GPIOC->BSRR |=  (1 << 7);
}

void Current_Control_1A(void)
{
	GPIOC->BSRR |= (1 << 16); // CC0
	GPIOC->BSRR |= (1 << 1 ); // CC1
}

/*Stoping the Pulse*/
void RTZ_Stop(void)
{
    __HAL_TIM_DISABLE_DMA(&htim1, TIM_DMA_UPDATE);
    /* 2. Stop DMA stream */
    HAL_DMA_Abort(&hdma_tim1_up);
    /* 5. Force outputs low */
    TIM1->CCR1 = 0;
    TIM1->CCR2 = 0;
    TIM1->CCR3 = 0;
    /* 3. Stop PWM outputs */
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3);
    /* 4. Stop burst counter timer */
    HAL_TIM_Base_Stop_IT(&htim3);k
}

// Parsing function updates global
void parse_frequency(void)
{
    int i = 0;

    // ── Parse Frequency (F) ───────────────────────────────
    while (i < 25 && rx_buffer[i] != 'F') i++;

    if (i < 25)
    {
        i++;
        pulse_freq = 0;
        while (i < 25 && rx_buffer[i] >= '0' && rx_buffer[i] <= '9')
        {
            pulse_freq = pulse_freq * 10 + (rx_buffer[i++] - '0');
        }
    }

    // ── Parse Burst (B) ───────────────────────────────────
    i = 0;
    while (i < 25 && rx_buffer[i] != 'B') i++;

    if (i < 25)
    {
        i++;
        pulse_burst = 0;
        while (i < 25 && rx_buffer[i] >= '0' && rx_buffer[i] <= '9')
        {
            pulse_burst = pulse_burst * 10 + (rx_buffer[i++] - '0');
        }
    }

    // ── Parse PRF (P) ───────────────────────────────────
    i = 0;
    while (i < 25 && rx_buffer[i] != 'P') i++;

    if (i < 25)
    {
        i++;
        pulse_prf = 0;
        while (i < 25 && rx_buffer[i] >= '0' && rx_buffer[i] <= '9')
        {
            pulse_prf = pulse_prf * 10 + (rx_buffer[i++] - '0');
        }
    }

    // -- Mode Selection------------------------------------
    // NEW: Parse Mode (M0=RTZ, M1=NRZ, M2=Burst, M3=CW)
    i = 0;
    while (i < 27 && rx_buffer[i] != 'T') i++;
    if (i < 27)
    {
        i++;
        pulse_mode = rx_buffer[i] - '0';  // M0,M1,M2,M3
        mode_updated = 1;

    }

    // -- Operating Mode Selection------------------------------------

    while (i < 29 && rx_buffer[i] != 'M') i++;
    if (i < 29)
    {
        i++;
        operating_mode = rx_buffer[i] - '0';  // M0,M1,M2,M3

    }

    // ── Sanity Checks ─────────────────────────────────────
    if (pulse_freq  < 100000 || pulse_freq  > 1000000)
    	{
    	pulse_freq  = 1000000;
    	}
    if (pulse_burst < 1      || pulse_burst > BURST_MAX ) {
    	pulse_burst = 4;
    	}
    if (pulse_mode < 1      	 || pulse_mode 	> 4 ) {
    	pulse_mode = 1;
    	}
    if (pulse_prf < 100      	 || pulse_prf 	> 1000 ) {
    	pulse_prf = 100;
    	}
    if (operating_mode < 1      ||  operating_mode > 4 ) {
    	operating_mode = 1;
    	}
}


/*void __delay(uint32_t time){
	for ( uint32_t i = 0 ; i < time ; i++ ){

	}
}*/
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if(htim->Instance == TIM3)
  {
    // CRITICAL: FULL DMA SHUTDOWN FIRST
/*

    TIM1->DIER &= ~TIM_DIER_UDE;        // 1. No new requests

    DMA2_Stream5->CR &= ~DMA_SxCR_EN;   // 2. DISABLE STREAM NOW
    while(DMA2_Stream5->CR & DMA_SxCR_EN); // 3. Wait disabled


    // NOW DMA CAN'T INTERFERE - Safe to write CCRs
    TIM1->CCR1 = CCR_LOW;               // Zero CH1
    TIM1->CCR2 = CCR_LOW;               // Zero CH2
    TIM1->CNT = 0;
    TIM1->CR1 &= ~TIM_CR1_CEN;          // Stop timer
*/

	RTZ_Start();
//    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5,GPIO_PIN_SET);
  }

  /*else if(htim->Instance == TIM4)
  {
    // CLEAN RESTART - Zero state first
    __HAL_TIM_SET_COUNTER(&htim1, 0);
    __HAL_TIM_SET_COUNTER(&htim3, 0);

    TIM1->CCR1 = CCR_LOW;               // Zero CH1
    TIM1->CCR2 = CCR_LOW;               // Zero CH2

    // DMA RESET (safe since stream disabled)
    RTZ_Resume();                        // UDE=1 + CEN=1

    // Re-enable DMA THEN timer
    DMA2_Stream5->CR |= DMA_SxCR_EN;     // Start DMA
    __HAL_TIM_ENABLE(&htim3);
  }
*/}

/* USER CODE BEGIN 4 */

void HAL_DMA_XferCpltCallback(DMA_HandleTypeDef *hdma)
{
    if(hdma == &hdma_tim1_up)
    {
        RTZ_Stop();
//        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
    }
}


/*void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if(huart == &huart2)
	{
	    // STOP TIM3 INTERRUPT IMMEDIATELY
		HAL_NVIC_DisableIRQ(TIM3_IRQn);
	    HAL_TIM_Base_Stop_IT(&htim3);  // Disables IT + Stops timer
	    __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);

	    // Clear UART errors + Restart RX
	    __HAL_UART_CLEAR_FLAG(&huart2, UART_FLAG_ORE | UART_FLAG_NE | UART_FLAG_PE | UART_FLAG_FE);
		//	HAL_UART_Transmit(&huart2, rx_buffer, 12, HAL_MAX_DELAY);
		rx_complete = true;
		parse_frequency();
		memset(rx_buffer, 0, sizeof(rx_buffer));  // Clear after parse
		RTZ_SetFrequency(pulse_freq);

	    // Step 3: Reset TIM3 counter and restart cleanly
	    __HAL_TIM_SET_COUNTER(&htim3, 0);
	    __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);
	    HAL_TIM_Base_Start_IT(&htim3);
	    HAL_NVIC_EnableIRQ(TIM3_IRQn);

	    //	HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
		HAL_UART_Receive_IT(&huart2, rx_buffer, 12);
	}
}*/

/* USER CODE END 4 */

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
