/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Progetto Levitating Ball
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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "vl53l1x.h"
#include "pid.h"
#include "potentiometer.h"
#include "ina219.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
/* --- FLAG DI SINCRONIZZAZIONE (volatile perché modificate/lette tra ISR e main) --- */

// Limiti fisici del tubo per la pallina levitante (in mm)
const float SETPOINT_MIN_MM = 40.0f;   // Posizione minima desiderata (fondo tubo)
const float SETPOINT_MAX_MM = 450.0f;  // Posizione massima desiderata (cima tubo)
volatile float setpoint_mm = 50.0f;             // Setpoint effettivo usato dal PID
volatile uint16_t setpoint  ;
volatile uint8_t loop_flag = 0;   // Alzata a 1 ogni 26ms dall'interrupt di TIM6
uint8_t print_flag = 0;           // Alzata a 1 ogni 10 cicli (200ms) per la telemetria
uint16_t print_counter = 0;       // Contatore secondario per rallentare le stampe

volatile uint16_t sensor_id = 0; //deve diventare 0xEACC (debug)
volatile uint8_t  sensor_ok = 0; // deve diventare 1 (debug)
volatile uint16_t distance_mm = 0; // i millimetri letti in tempo reale

PID_Controller fan_pid;

volatile float duty_output = 0.0f;
volatile uint32_t ccr_applied = 0;

volatile uint8_t  ina_ok = 0;         // deve diventare 1 in Live Watch
volatile uint16_t bus_voltage_mv = 0; // tensione ventola in mV (es. ~12000)
volatile int16_t  current_ma = 0;     // corrente ventola in mA

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM6_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C1_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART2_UART_Init(void);
static uint32_t t_start_ramp = 0;
/* USER CODE BEGIN PFP */
void Read_Sensors(void);
void Compute_PID(void);
void Update_Actuators(void);
void Print_Telemetry(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// Reindirizzamento di printf per funzionare sia su SWV/ITM sia su UART
int __io_putchar(int ch) {
    ITM_SendChar(ch);
    return ch;
}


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
  MX_TIM6_Init();
  MX_TIM2_Init();
  MX_I2C1_Init();
  MX_ADC1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  /* --- INIZIALIZZAZIONE E AVVIO SERVIZI (Prima del while) --- */
    // Avvia l'acquisizione continua del potenziometro in DMA
  	   Potentiometer_Init(&hadc1);

    // 1. Imposta un duty cycle di test (es. 50% con ARR = 419999 -> CCR = 210000)
      __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);

      // 2. Avvia la generazione PWM hardware sul canale 1 (PA5)
      HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);


      sensor_id = VL53L1X_CheckID(&hi2c1);
      if (sensor_id == 0xEACC) {
          sensor_ok = VL53L1X_Init(&hi2c1);
      }
      ina_ok = INA219_Init(&hi2c1);



      // Inizializzazione del PID
      // Ts = 0.0266f (37.5 Hz con ARR=265, PSC=8399)
      // out_min = 0.000f (4.5% soglia di spunto ventola)
      // out_max = 0.180f (18.0% tetto massimo per non sparare la sfera fuori dal tubo)
      // Guadagni iniziali indicativi da rifinire al banco: Kp=0.0008f, Ki=0.0002f, Kd=0.0001f
      PID_Init(&fan_pid, 0.0013f, 0.000160f, 0.00070f, 0.0266f, 0.000f, 1.0000f);

      HAL_TIM_Base_Start_IT(&htim6);


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {




	  /* Controllo ad anello chiuso  */
	  if (loop_flag == 1)
	      {
	          loop_flag = 0; // Reset immediato della flag

	          Read_Sensors();
	          Compute_PID();
	          Print_Telemetry();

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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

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
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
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
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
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

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 419999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 2000;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 8399;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 265;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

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
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */


float Generate_APRBS_Setpoint(void)
{
    static uint16_t lfsr = 0x5B3Cu;       // Seme pseudo-casuale non nullo 0xACE1u(train)   0x5B3Cu(validation)
    static uint16_t hold_counter = 0;
    static uint16_t hold_target = 110;    // ~2.9 s iniziali (110 * 26.6 ms)
    static float current_sp = 250.0f;

    if (++hold_counter >= hold_target)
    {
        hold_counter = 0;

        // Avanza LFSR a 16 bit
        uint16_t bit = ((lfsr >> 0) ^ (lfsr >> 2) ^ (lfsr >> 3) ^ (lfsr >> 5)) & 1u;
        lfsr = (lfsr >> 1) | (bit << 15);

        // Ampiezza casuale tra 120 mm e 380 mm (evita urti sui finecorsa 40/450 mm)
        float norm_amp = (float)(lfsr & 0x03FFu) / 1023.0f; // [0.0 .. 1.0]
        current_sp = 100.0f + norm_amp * (400.0f - 100.0f);

        // Durata mantenimento casuale tra 95 e 225 cicli (~2.5 s .. 6.0 s)
        hold_target = 150u + ((lfsr >> 10) * 300u) / 63u;
    }

    return current_sp;
}

void Read_Sensors(void)
{
	// Aggiornamento del setpoint tramite modulo dedicato
	 //setpoint_mm = Potentiometer_GetSetpoint(SETPOINT_MIN_MM, SETPOINT_MAX_MM);
	 //setpoint_mm = Generate_APRBS_Setpoint();
	 setpoint_mm =0.0f;
	//printf("Setpoint: %.1f cm \n", (setpoint_mm + 15)/10);
	 setpoint =  (uint16_t) (setpoint_mm + 0);


	if (sensor_ok && VL53L1X_DataReady(&hi2c1)) {
		          distance_mm = VL53L1X_GetDistanceMM(&hi2c1);
		      }
   // printf("VL53L1X ID: 0x%04X, Distanza: %d mm\r\n", sensor_id, distance_mm);
	// printf("%d;%d\n", setpoint, distance_mm);

	if (ina_ok) {
	INA219_ReadAll(&hi2c1, (uint16_t *)&bus_voltage_mv, (int16_t *)&current_ma);
	}

}



void Compute_PID(void)
{
			// Calcolo dell'azione di controllo PID
	     //   duty_output = PID_Update(&fan_pid, (float)setpoint_mm, (float)distance_mm);

	        // Attuazione sul PWM (TIM2 ARR = 419999 -> base 420000 passi)
	     //   ccr_applied = (uint32_t)(duty_output * 420000.0f);
	      //  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, ccr_applied);
	      //  printf("Duty: %.3f | CCR: %lu\n", duty_output, ccr_applied); no

	// --- TEST RAMPA STATICA VENTOLA (0% -> 25%, +1% ogni 1500 ms) ---
	static uint32_t t_start_ramp = 0;
		if (t_start_ramp == 0) {
		    t_start_ramp = HAL_GetTick();
		}

		uint32_t elapsed_ms = HAL_GetTick() - t_start_ramp;
		uint32_t step = elapsed_ms / 5000;          // Un gradino ogni 5 s

		float duty = 0.22f - (float)step * 0.01f;   // Parte dal 22% e scende di 1% per step
		if (duty < 0.0f) {
		    duty = 0.0f;                            // Fondo scala a 0%
		}

	ccr_applied = (uint32_t)(duty * 420000.0f);
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, ccr_applied); // <-- usa il tuo handle/canale timer attuale

}

/**
  * @brief  Callback del Timer a 37 Hz (scatta esattamente ogni 26 ms).
  *
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        loop_flag = 1;
    }
}


void Print_Telemetry(void)
{
    static char tx_buf[64]; // OBBLIGATORIO static: in modalità IT deve restare valido dopo l'uscita dalla funzione

    // Controlla che la UART non sia ancora occupata da un invio precedente
    if (huart2.gState == HAL_UART_STATE_READY)
    {
        int len = snprintf(tx_buf, sizeof(tx_buf), "%lu,%u,%u,%lu,%u,%d\r\n",
                           HAL_GetTick(), setpoint, distance_mm, ccr_applied,bus_voltage_mv,current_ma);
        if (len > 0)
        {
            HAL_UART_Transmit_IT(&huart2, (uint8_t*)tx_buf, (uint16_t)len);
        }
    }
}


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
