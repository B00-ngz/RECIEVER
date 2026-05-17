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
#include "stm32f429i_discovery_lcd.h"
#include "arm_math.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_SAMPLES 400
#define ADC_BUFFER ((ADC_SAMPLES))   /* triple interleaved mode, 2 samples per word */
#define DAC_BUFFER ((ADC_SAMPLES))     /* match ADC block size */

// #define ENV_ALPHA           0.01300467f   /* envelope LPF, fc=5kHz@2.4MHz  */
#define THRESH_FACTOR       0.50f         /* threshold = 50% of peak        */
#define PEAK_DECAY          0.99999f      /* peak detector decay per sample */
 
#define ENV_ALPHA     0.00277f   // 1 kHz cutoff
// #define PEAK_DECAY    0.9995f
// #define THRESH_FACTOR 0.5f
/* Morse timing in 10 ms ticks (25 WPM, dot=100ms=10 ticks) */
#define DOT_MIN             1
#define DOT_MAX             3
#define DASH_MIN            4
#define DASH_MAX            12
#define LETTER_GAP          3
#define WORD_GAP            7



#define SYMBOL_MAX          8
#define MSG_MAX             64
#define LCD_LINE_LEN        28

static float32_t ookEnv = 0.0f;
static float32_t ookAC  = 0.0f;
#define OOK_ALPHA 0.0001f  

/* In your private variables section */
static float32_t envAttack = 1.0f;    /* instant attack */
static float32_t envDecay  = 0.00277f; /* RC release, tune to your Fs */
/* IIR filter: 4 biquad sections */
#define BPF_STAGES          11

#define FS        3600000
#define TICK_10MS (FS / 100)   // 10 ms
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;
ADC_HandleTypeDef hadc3;
DMA_HandleTypeDef hdma_adc1;

CRC_HandleTypeDef hcrc;

DAC_HandleTypeDef hdac;
DMA_HandleTypeDef hdma_dac2;

DMA2D_HandleTypeDef hdma2d;

I2C_HandleTypeDef hi2c3;

LTDC_HandleTypeDef hltdc;

SPI_HandleTypeDef hspi5;

TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart1;

SDRAM_HandleTypeDef hsdram1;

/* USER CODE BEGIN PV */
__IO uint32_t ADC_CDR[ADC_SAMPLES];
volatile uint8_t ADC_Flag=0;
volatile uint16_t ADC_OUT[ADC_BUFFER];

uint32_t dac_buffer[DAC_BUFFER];
static float32_t blockPeak = 0.0f;

// static const float32_t bpfCoeffs[BPF_STAGES * 5] =
// {
//      4.40141463e-25f,  8.80282926e-25f,  4.40141463e-25f,
//     -1.17138879f,      9.92824177e-01f,

//      1.00000000f,      2.00000000f,      1.00000000f,
//     -1.16761995f,      9.93101751e-01f,

//      1.00000000f,      2.00000000f,      1.00000000f,
//     -1.17548438f,      9.93126025e-01f,

//      1.00000000f,      2.00000000f,      1.00000000f,
//     -1.16448360f,      9.93939567e-01f,

//      1.00000000f,      2.00000000f,      1.00000000f,
//     -1.17957827f,      9.93980443e-01f,

//      1.00000000f,      0.00000000f,     -1.00000000f,
//     -1.16223786f,      9.95272941e-01f,

//      1.00000000f,     -2.00000000f,      1.00000000f,
//     -1.18334490f,      9.95317478e-01f,

//      1.00000000f,     -2.00000000f,      1.00000000f,
//     -1.16107111f,      9.96995943e-01f,

//      1.00000000f,     -2.00000000f,      1.00000000f,
//     -1.18648605f,      9.97030005e-01f,

//      1.00000000f,     -2.00000000f,      1.00000000f,
//     -1.16108471f,      9.98969335e-01f,

//      1.00000000f,     -2.00000000f,      1.00000000f,
//     -1.18875286f,      9.98982058e-01f
// };

static const float32_t bpfCoeffs[BPF_STAGES * 5] =
{
     4.40141463e-25f,  8.80282926e-25f,  4.40141463e-25f,
     1.17138879f,     -9.92824177e-01f,

     1.00000000f,      2.00000000f,      1.00000000f,
     1.16761995f,     -9.93101751e-01f,

     1.00000000f,      2.00000000f,      1.00000000f,
     1.17548438f,     -9.93126025e-01f,

     1.00000000f,      2.00000000f,      1.00000000f,
     1.16448360f,     -9.93939567e-01f,

     1.00000000f,      2.00000000f,      1.00000000f,
     1.17957827f,     -9.93980443e-01f,

     1.00000000f,      0.00000000f,     -1.00000000f,
     1.16223786f,     -9.95272941e-01f,

     1.00000000f,     -2.00000000f,      1.00000000f,
     1.18334490f,     -9.95317478e-01f,

     1.00000000f,     -2.00000000f,      1.00000000f,
     1.16107111f,     -9.96995943e-01f,

     1.00000000f,     -2.00000000f,      1.00000000f,
     1.18648605f,     -9.97030005e-01f,

     1.00000000f,     -2.00000000f,      1.00000000f,
     1.16108471f,     -9.98969335e-01f,

     1.00000000f,     -2.00000000f,      1.00000000f,
     1.18875286f,     -9.98982058e-01f
};

// static const float32_t bpfCoeffs[BPF_STAGES * 5] =
// {
//     /* b0, b1, b2, a1, a2 */

//      1.0f,  2.0f,  1.0f, -1.17138879f, 0.99282418f,
//      1.0f,  2.0f,  1.0f, -1.16761995f, 0.99310175f,
//      1.0f,  2.0f,  1.0f, -1.17548438f, 0.99312603f,
//      1.0f,  2.0f,  1.0f, -1.16448360f, 0.99393957f,
//      1.0f,  2.0f,  1.0f, -1.17957827f, 0.99398044f,

//      1.0f,  0.0f, -1.0f, -1.16223786f, 0.99527294f,

//      1.0f, -2.0f,  1.0f, -1.18334490f, 0.99531748f,
//      1.0f, -2.0f,  1.0f, -1.16107111f, 0.99699594f,
//      1.0f, -2.0f,  1.0f, -1.18648605f, 0.99703001f,
//      1.0f, -2.0f,  1.0f, -1.16108471f, 0.99896934f,
//      1.0f, -2.0f,  1.0f, -1.18875286f, 0.99898206f
// };

/* CMSIS biquad instance and state buffer (2 state vars per section) */
static arm_biquad_cascade_df2T_instance_f32 bpfInst;
static float32_t bpfState[BPF_STAGES * 2];
 
/* Processing buffers */
static float32_t inputBuf[ADC_BUFFER];
static float32_t bpfOutBuf[ADC_BUFFER];

/* Envelope detector state */
static float32_t envState  = 0.0f;
static float32_t envPeak   = 0.0f;
static float32_t envThresh = 0.0f;
 
/* Morse FSM */
typedef enum { LEVEL_LOW = 0, LEVEL_HIGH = 1 } Level_t;
static Level_t   morseLevel = LEVEL_LOW;
static uint32_t  levelTicks = 0;
static uint32_t  lastTick10 = 0;
 
/* Morse symbol accumulator */
static char  symbolBuf[SYMBOL_MAX + 1];
static int   symbolIdx = 0;
 
/* Decoded message */
static char  msgBuf[MSG_MAX + 1];
static int   msgIdx  = 0;
static int   lcdDirty = 0;
 
/* ------------------------------------------------------------------
 * Morse binary tree
 * Navigation: dot -> left child (idx*2), dash -> right child (idx*2+1)
 * Root is index 1. Index 0 unused.
 * Matches the tree on slide 9 of the pre-practical lecture.
 * ------------------------------------------------------------------*/
static const char morseTree[64] = {
    /*  0    1    2    3    4    5    6    7  */
        0,   0,  'E', 'T', 'I', 'A', 'N', 'M',
    /*  8    9   10   11   12   13   14   15  */
       'S', 'U', 'R', 'W', 'D', 'K', 'G', 'O',
    /* 16   17   18   19   20   21   22   23  */
       'H', 'V', 'F',  0,  'L',  0,  'P', 'J',
    /* 24   25   26   27   28   29   30   31  */
       'B', 'X', 'C', 'Y', 'Z', 'Q',  0,   0,
    /* 32   33   34   35   36   37   38   39  */
       '5', '4',  0,  '3',  0,   0,   0,  '2',
    /* 40   41   42   43   44   45   46   47  */
        0,   0,   0,   0,   0,   0,   0,  '1',
    /* 48   49   50   51   52   53   54   55  */
       '6',  0,   0,   0,   0,   0,  '7',  0,
    /* 56   57   58   59   60   61   62   63  */
        0,   0,  '8',  0,  '9',  0,  '0',  0
};


static float32_t dcBias = 2048.0f;

static uint32_t sampleCounter = 0;

static float32_t envBuf[ADC_BUFFER];
static float32_t OOKBuf[ADC_BUFFER];
static float32_t ookDc = 2000.0f;
#define OOK_DC_ALPHA  0.0000001f

/* In your private variables — replace the Symbol_Timing state */
static uint32_t sampleHigh  = 0;   /* samples signal has been HIGH */
static uint32_t sampleLow   = 0;   /* samples signal has been LOW  */
static uint8_t  prevBit     = 0;   /* previous threshold state */

#define SAMPLES_PER_TICK  (FS / 100)   /* samples in 10ms at 3.6 MHz */

static uint8_t dacBit = 0;   /* current binary DAC output state */
#define FIXED_THRESH   90.0f   /* tune this to your signal level */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_ADC2_Init(void);
static void MX_ADC3_Init(void);
static void MX_DAC_Init(void);
static void MX_DMA2D_Init(void);
static void MX_FMC_Init(void);
static void MX_I2C3_Init(void);
static void MX_SPI5_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM6_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_CRC_Init(void);
static void MX_LTDC_Init(void);
/* USER CODE BEGIN PFP */
void Unpack_TripleADC(uint32_t *dma, uint16_t *out, uint32_t n_words);

static void Remove_DC(void);
static void DAC_FillBuffer(void);
// static void Bandpass_Filter(void);
static void Envelope_And_Peak(void);
static void Morse_Decode(void);
static void Symbol_Timing(float32_t envVal);
static void Morse_WordDone(void);
static void OOK_Envelope(void);
static void Symbol_Timing_Samples(uint8_t bit);
static void LCD_UpdateMessage(void);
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
  // MX_ADC1_Init();
  // MX_ADC2_Init();
  // MX_ADC3_Init();
  // MX_DAC_Init();
  MX_DMA2D_Init();
  MX_FMC_Init();
  MX_I2C3_Init();
  MX_SPI5_Init();
  MX_TIM3_Init();
  // MX_TIM6_Init();
  MX_USART1_UART_Init();
  // MX_CRC_Init();
  MX_LTDC_Init();


  /* USER CODE BEGIN 2 */

  BSP_LCD_Init();
  BSP_LCD_LayerDefaultInit(0, LCD_FRAME_BUFFER);
  BSP_LCD_SelectLayer(0);

  BSP_LCD_Clear(LCD_COLOR_BLACK);
  BSP_LCD_SetBackColor(LCD_COLOR_BLACK);
  BSP_LCD_SetTextColor(LCD_COLOR_GREEN);

  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_ADC3_Init();
  MX_CRC_Init();
  MX_DAC_Init();
  MX_TIM6_Init();
  // HAL_ADC_Start(&hadc1);
  HAL_ADC_Start(&hadc2);
  HAL_ADC_Start(&hadc3);
  HAL_ADCEx_MultiModeStart_DMA(&hadc1,(uint32_t*)&ADC_CDR,ADC_BUFFER);

  HAL_DAC_Start_DMA(&hdac, DAC_CHANNEL_2,(uint32_t*)dac_buffer,DAC_BUFFER,DAC_ALIGN_12B_R);

  HAL_TIM_Base_Start(&htim3);
  HAL_TIM_Base_Start(&htim6);

  arm_biquad_cascade_df2T_init_f32(&bpfInst,BPF_STAGES,(float32_t *)bpfCoeffs,bpfState);



  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    if (ADC_Flag)
    {
        ADC_Flag = 0;

        /* Step 1: Unpack ADC */
        Unpack_TripleADC((uint32_t*)ADC_CDR,(uint16_t*)ADC_OUT, ADC_BUFFER);

        /* Step 2: DSP chain */
        Remove_DC();
        // arm_biquad_cascade_df2T_f32(&bpfInst,inputBuf,bpfOutBuf,ADC_BUFFER);
        Envelope_And_Peak();
        OOK_Envelope();
        // Morse_Decode();
        /* Step 3: Send to DAC */
        DAC_FillBuffer();
        LCD_UpdateMessage();
    }
    // LCD_UpdateMessage();
    }
    
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */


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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 144;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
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

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T3_TRGO;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_TRIPLEMODE_INTERL;
  multimode.DMAAccessMode = ADC_DMAACCESSMODE_2;
  multimode.TwoSamplingDelay = ADC_TWOSAMPLINGDELAY_5CYCLES;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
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
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.ScanConvMode = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief ADC3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC3_Init(void)
{

  /* USER CODE BEGIN ADC3_Init 0 */

  /* USER CODE END ADC3_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC3_Init 1 */

  /* USER CODE END ADC3_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc3.Instance = ADC3;
  hadc3.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc3.Init.Resolution = ADC_RESOLUTION_12B;
  hadc3.Init.ScanConvMode = DISABLE;
  hadc3.Init.ContinuousConvMode = DISABLE;
  hadc3.Init.DiscontinuousConvMode = DISABLE;
  hadc3.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc3.Init.NbrOfConversion = 1;
  hadc3.Init.DMAContinuousRequests = DISABLE;
  hadc3.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc3) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC3_Init 2 */

  /* USER CODE END ADC3_Init 2 */

}

/**
  * @brief CRC Initialization Function
  * @param None
  * @retval None
  */
static void MX_CRC_Init(void)
{

  /* USER CODE BEGIN CRC_Init 0 */

  /* USER CODE END CRC_Init 0 */

  /* USER CODE BEGIN CRC_Init 1 */

  /* USER CODE END CRC_Init 1 */
  hcrc.Instance = CRC;
  if (HAL_CRC_Init(&hcrc) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CRC_Init 2 */

  /* USER CODE END CRC_Init 2 */

}

/**
  * @brief DAC Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC_Init(void)
{

  /* USER CODE BEGIN DAC_Init 0 */

  /* USER CODE END DAC_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC_Init 1 */

  /* USER CODE END DAC_Init 1 */

  /** DAC Initialization
  */
  hdac.Instance = DAC;
  if (HAL_DAC_Init(&hdac) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT2 config
  */
  sConfig.DAC_Trigger = DAC_TRIGGER_T6_TRGO;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  if (HAL_DAC_ConfigChannel(&hdac, &sConfig, DAC_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC_Init 2 */

  /* USER CODE END DAC_Init 2 */

}

/**
  * @brief DMA2D Initialization Function
  * @param None
  * @retval None
  */
static void MX_DMA2D_Init(void)
{

  /* USER CODE BEGIN DMA2D_Init 0 */

  /* USER CODE END DMA2D_Init 0 */

  /* USER CODE BEGIN DMA2D_Init 1 */

  /* USER CODE END DMA2D_Init 1 */
  hdma2d.Instance = DMA2D;
  hdma2d.Init.Mode = DMA2D_M2M;
  hdma2d.Init.ColorMode = DMA2D_OUTPUT_RGB565;
  hdma2d.Init.OutputOffset = 0;
  hdma2d.LayerCfg[1].InputOffset = 0;
  hdma2d.LayerCfg[1].InputColorMode = DMA2D_INPUT_RGB565;
  hdma2d.LayerCfg[1].AlphaMode = DMA2D_NO_MODIF_ALPHA;
  hdma2d.LayerCfg[1].InputAlpha = 0;
  if (HAL_DMA2D_Init(&hdma2d) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DMA2D_ConfigLayer(&hdma2d, 1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DMA2D_Init 2 */

  /* USER CODE END DMA2D_Init 2 */

}

/**
  * @brief I2C3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C3_Init(void)
{

  /* USER CODE BEGIN I2C3_Init 0 */

  /* USER CODE END I2C3_Init 0 */

  /* USER CODE BEGIN I2C3_Init 1 */

  /* USER CODE END I2C3_Init 1 */
  hi2c3.Instance = I2C3;
  hi2c3.Init.ClockSpeed = 100000;
  hi2c3.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c3, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c3, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C3_Init 2 */

  /* USER CODE END I2C3_Init 2 */

}

/**
  * @brief LTDC Initialization Function
  * @param None
  * @retval None
  */
static void MX_LTDC_Init(void)
{

  /* USER CODE BEGIN LTDC_Init 0 */

  /* USER CODE END LTDC_Init 0 */

  LTDC_LayerCfgTypeDef pLayerCfg = {0};
  LTDC_LayerCfgTypeDef pLayerCfg1 = {0};

  /* USER CODE BEGIN LTDC_Init 1 */

  /* USER CODE END LTDC_Init 1 */
  hltdc.Instance = LTDC;
  hltdc.Init.HSPolarity = LTDC_HSPOLARITY_AL;
  hltdc.Init.VSPolarity = LTDC_VSPOLARITY_AL;
  hltdc.Init.DEPolarity = LTDC_DEPOLARITY_AL;
  hltdc.Init.PCPolarity = LTDC_PCPOLARITY_IPC;
  hltdc.Init.HorizontalSync = 7;
  hltdc.Init.VerticalSync = 3;
  hltdc.Init.AccumulatedHBP = 14;
  hltdc.Init.AccumulatedVBP = 5;
  hltdc.Init.AccumulatedActiveW = 334;
  hltdc.Init.AccumulatedActiveH = 245;
  hltdc.Init.TotalWidth = 340;
  hltdc.Init.TotalHeigh = 247;
  hltdc.Init.Backcolor.Blue = 0;
  hltdc.Init.Backcolor.Green = 0;
  hltdc.Init.Backcolor.Red = 0;
  if (HAL_LTDC_Init(&hltdc) != HAL_OK)
  {
    Error_Handler();
  }
  pLayerCfg.WindowX0 = 0;
  pLayerCfg.WindowX1 = 0;
  pLayerCfg.WindowY0 = 0;
  pLayerCfg.WindowY1 = 0;
  pLayerCfg.PixelFormat = LTDC_PIXEL_FORMAT_ARGB8888;
  pLayerCfg.Alpha = 0;
  pLayerCfg.Alpha0 = 0;
  pLayerCfg.BlendingFactor1 = LTDC_BLENDING_FACTOR1_CA;
  pLayerCfg.BlendingFactor2 = LTDC_BLENDING_FACTOR2_CA;
  pLayerCfg.FBStartAdress = 0;
  pLayerCfg.ImageWidth = 0;
  pLayerCfg.ImageHeight = 0;
  pLayerCfg.Backcolor.Blue = 0;
  pLayerCfg.Backcolor.Green = 0;
  pLayerCfg.Backcolor.Red = 0;
  if (HAL_LTDC_ConfigLayer(&hltdc, &pLayerCfg, 0) != HAL_OK)
  {
    Error_Handler();
  }
  pLayerCfg1.WindowX0 = 0;
  pLayerCfg1.WindowX1 = 0;
  pLayerCfg1.WindowY0 = 0;
  pLayerCfg1.WindowY1 = 0;
  pLayerCfg1.PixelFormat = LTDC_PIXEL_FORMAT_ARGB8888;
  pLayerCfg1.Alpha = 0;
  pLayerCfg1.Alpha0 = 0;
  pLayerCfg1.BlendingFactor1 = LTDC_BLENDING_FACTOR1_CA;
  pLayerCfg1.BlendingFactor2 = LTDC_BLENDING_FACTOR2_CA;
  pLayerCfg1.FBStartAdress = 0;
  pLayerCfg1.ImageWidth = 0;
  pLayerCfg1.ImageHeight = 0;
  pLayerCfg1.Backcolor.Blue = 0;
  pLayerCfg1.Backcolor.Green = 0;
  pLayerCfg1.Backcolor.Red = 0;
  if (HAL_LTDC_ConfigLayer(&hltdc, &pLayerCfg1, 1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LTDC_Init 2 */

  /* USER CODE END LTDC_Init 2 */

}

/**
  * @brief SPI5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI5_Init(void)
{

  /* USER CODE BEGIN SPI5_Init 0 */

  /* USER CODE END SPI5_Init 0 */

  /* USER CODE BEGIN SPI5_Init 1 */

  /* USER CODE END SPI5_Init 1 */
  /* SPI5 parameter configuration*/
  hspi5.Instance = SPI5;
  hspi5.Init.Mode = SPI_MODE_MASTER;
  hspi5.Init.Direction = SPI_DIRECTION_2LINES;
  hspi5.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi5.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi5.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi5.Init.NSS = SPI_NSS_SOFT;
  hspi5.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi5.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi5.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi5.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi5.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi5) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI5_Init 2 */

  /* USER CODE END SPI5_Init 2 */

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

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 30-1;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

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
  htim6.Init.Prescaler = 0;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 10-1;               //Update rate  of DAC limited to 1Msps
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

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
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

}

/* FMC initialization function */
static void MX_FMC_Init(void)
{

  /* USER CODE BEGIN FMC_Init 0 */

  /* USER CODE END FMC_Init 0 */

  FMC_SDRAM_TimingTypeDef SdramTiming = {0};

  /* USER CODE BEGIN FMC_Init 1 */

  /* USER CODE END FMC_Init 1 */

  /** Perform the SDRAM1 memory initialization sequence
  */
  hsdram1.Instance = FMC_SDRAM_DEVICE;
  /* hsdram1.Init */
  hsdram1.Init.SDBank = FMC_SDRAM_BANK2;
  hsdram1.Init.ColumnBitsNumber = FMC_SDRAM_COLUMN_BITS_NUM_8;
  hsdram1.Init.RowBitsNumber = FMC_SDRAM_ROW_BITS_NUM_11;
  hsdram1.Init.MemoryDataWidth = FMC_SDRAM_MEM_BUS_WIDTH_16;
  hsdram1.Init.InternalBankNumber = FMC_SDRAM_INTERN_BANKS_NUM_4;
  hsdram1.Init.CASLatency = FMC_SDRAM_CAS_LATENCY_1;
  hsdram1.Init.WriteProtection = FMC_SDRAM_WRITE_PROTECTION_DISABLE;
  hsdram1.Init.SDClockPeriod = FMC_SDRAM_CLOCK_DISABLE;
  hsdram1.Init.ReadBurst = FMC_SDRAM_RBURST_DISABLE;
  hsdram1.Init.ReadPipeDelay = FMC_SDRAM_RPIPE_DELAY_0;
  /* SdramTiming */
  SdramTiming.LoadToActiveDelay = 16;
  SdramTiming.ExitSelfRefreshDelay = 16;
  SdramTiming.SelfRefreshTime = 16;
  SdramTiming.RowCycleDelay = 16;
  SdramTiming.WriteRecoveryTime = 16;
  SdramTiming.RPDelay = 16;
  SdramTiming.RCDDelay = 16;

  if (HAL_SDRAM_Init(&hsdram1, &SdramTiming) != HAL_OK)
  {
    Error_Handler( );
  }

  /* USER CODE BEGIN FMC_Init 2 */

  /* USER CODE END FMC_Init 2 */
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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
  //HAL_GPIO_WritePin(GPIOG,GPIO_PIN_13,GPIO_PIN_SET);
  ADC_Flag=1; 
}

void Unpack_TripleADC(uint32_t *dma, uint16_t *out, uint32_t n_words)
{
    uint32_t k = 0;

    for (uint32_t i = 0; i < n_words; i ++)
    {
                                                 //|1st requet|2nd request
        out[k++] = (uint16_t)(dma[i] & 0xFFFF);  // ADC1      | ADC3
        out[k++] = (uint16_t)(dma[i] >> 16);     // ADC2      | ADC1

      
    }
}

// void Unpack_TripleADC(uint32_t *dma, uint16_t *out, uint32_t n_words)
// {
//     // n_words must be even; produces (n_words/2)*3 samples
//     uint32_t k = 0;
//     for (uint32_t i = 0; i < n_words; i += 2)
//     {
//         out[k++] = (uint16_t)(dma[i]   & 0xFFFF);  // ADC1
//         out[k++] = (uint16_t)(dma[i]   >> 16);     // ADC2
//         out[k++] = (uint16_t)(dma[i+1] & 0xFFFF);  // ADC3
//     }
// }

#define DC_ALPHA 0.00001f

static void Remove_DC(void)
{
    for (int i = 0; i < ADC_BUFFER; i++)
    {
        float32_t x = (float32_t)ADC_OUT[i];
        dcBias = (1.0f - DC_ALPHA) * dcBias + DC_ALPHA * x;
        inputBuf[i] = x;
    }
}

static void Envelope_And_Peak(void)
{
    for (int i = 0; i < ADC_BUFFER; i++)
    {
        /* Rectify */
        float32_t rect = fabsf(inputBuf[i]);

        /* Attack / decay envelope follower */
        if (rect > envState)
            envState += envAttack * (rect - envState);  /* fast attack */
        else
            envState += envDecay  * (rect - envState);  /* slow decay  */

        envBuf[i] = envState;

        /* Peak tracker for threshold */
        if (envState > envPeak)
            envPeak = envState;
        else
            envPeak *= PEAK_DECAY;
    }

    envThresh = THRESH_FACTOR * envPeak;
}

// static void Envelope_And_Peak(void)
// {
//     blockPeak = 0.0f;

//     for (int i = 0; i < ADC_BUFFER; i++)
//     {
//         float32_t rect = fabsf(bpfOutBuf[i]);

//         envState = ENV_ALPHA * rect +(1.0f - ENV_ALPHA) * envState;

//         envBuf[i] = envState;  

//         // if (envState > envPeak)
//         //     envPeak = envState;
//         // else
//         //     envPeak *= PEAK_DECAY;

//         // if (envState > blockPeak)
//         //     blockPeak = envState;
//     }

//     // envThresh = THRESH_FACTOR * envPeak;
// }

static void Morse_Decode(void)
{
    if (symbolIdx == 0) return;

    symbolBuf[symbolIdx] = '\0';

    int idx = 1;

    for (int i = 0; symbolBuf[i] != '\0'; i++)
    {
        if (symbolBuf[i] == '.')
            idx = idx * 2;
        else if (symbolBuf[i] == '-')
            idx = idx * 2 + 1;
        else
            return;

        if (idx >= 64) return;
    }

    char decoded = morseTree[idx];

    if (decoded != 0 && msgIdx < MSG_MAX - 1)
    {
        msgBuf[msgIdx++] = decoded;
        msgBuf[msgIdx] = '\0';
        lcdDirty = 1;
    }

    /* Reset symbol buffer */
    symbolIdx = 0;
    memset(symbolBuf, 0, sizeof(symbolBuf));
}

static void LCD_UpdateMessage(void)
{
    if (!lcdDirty) return;
    lcdDirty = 0;

    /* Clear the message area */
    BSP_LCD_SetTextColor(LCD_COLOR_BLACK);
    BSP_LCD_FillRect(0, 0, BSP_LCD_GetXSize(), BSP_LCD_GetYSize());

    BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
    BSP_LCD_SetBackColor(LCD_COLOR_BLACK);
    BSP_LCD_SetFont(&Font16);

    /* Split msgBuf across lines (LCD is 28 chars wide per your LCD_LINE_LEN) */
    char line[LCD_LINE_LEN + 1];
    int  msgLen  = msgIdx;
    int  lineNum = 0;
    int  charPos = 0;

    while (charPos < msgLen)
    {
        int remaining = msgLen - charPos;
        int copyLen   = (remaining > LCD_LINE_LEN) ? LCD_LINE_LEN : remaining;

        memset(line, 0, sizeof(line));
        memcpy(line, &msgBuf[charPos], copyLen);

        BSP_LCD_DisplayStringAtLine(lineNum, (uint8_t *)line);

        charPos += copyLen;
        lineNum++;

        /* Stop if we run out of screen lines */
        if (lineNum >= (BSP_LCD_GetYSize() / 16)) break;
    }

    /* If buffer full, reset for next message */
    if (msgIdx >= MSG_MAX - 1)
    {
        msgIdx = 0;
        memset(msgBuf, 0, sizeof(msgBuf));
    }
}

static void Symbol_Timing(float32_t envVal)
{
    static uint8_t high = 0;
    static uint8_t prevHigh = 0;

    /* Threshold detection */
    high = (envVal > envThresh) ? 1 : 0;

    if (high == prevHigh)
    {
        levelTicks++;
    }
    else
    {
        /* ===== EDGE DETECTED ===== */

        if (prevHigh == 1)
        {
            /* HIGH → LOW (end of tone) */

            if (levelTicks >= DOT_MIN && levelTicks <= DOT_MAX)
            {
                if (symbolIdx < SYMBOL_MAX)
                    symbolBuf[symbolIdx++] = '.';
            }
            else if (levelTicks >= DASH_MIN && levelTicks <= DASH_MAX)
            {
                if (symbolIdx < SYMBOL_MAX)
                    symbolBuf[symbolIdx++] = '-';
            }
            /* else: ignore noise */
        }
        else
        {
            /* LOW → HIGH (gap ended) */

            if (levelTicks >= WORD_GAP)
            {
                Morse_Decode();      // finish letter
                Morse_WordDone();    // add space
            }
            else if (levelTicks >= LETTER_GAP)
            {
                Morse_Decode();      // finish letter
            }
        }

        levelTicks = 1;
        prevHigh = high;
    }
}

static void Symbol_Timing_Samples(uint8_t bit)
{
    if (bit == prevBit)
    {
        if (bit) sampleHigh++;
        else     sampleLow++;
        return;
    }

    /* Edge detected — update DAC output immediately */
    dacBit = bit;   /* 1 = HIGH (4095), 0 = LOW (0) */

    if (prevBit == 1)
    {
        uint32_t ticks = sampleHigh / SAMPLES_PER_TICK;

        // if (ticks >= DOT_MIN && ticks <= DOT_MAX)
        //     if (symbolIdx < SYMBOL_MAX) symbolBuf[symbolIdx++] = '.';
        // else if (ticks >= DASH_MIN && ticks <= DASH_MAX)
        //     if (symbolIdx < SYMBOL_MAX) symbolBuf[symbolIdx++] = '-';

        if (ticks >= DOT_MIN && ticks <= DOT_MAX)
        {
            if (symbolIdx < SYMBOL_MAX) symbolBuf[symbolIdx++] = '.';
        }
        else if (ticks >= DASH_MIN && ticks <= DASH_MAX)
        {
            if (symbolIdx < SYMBOL_MAX) symbolBuf[symbolIdx++] = '-';
        }

        sampleHigh = 0;
        sampleLow  = 1;
    }
    else
    {
        uint32_t ticks = sampleLow / SAMPLES_PER_TICK;

        if (ticks >= WORD_GAP)      { Morse_Decode(); Morse_WordDone(); }
        else if (ticks >= LETTER_GAP) { Morse_Decode(); }

        
        sampleLow  = 0;
        sampleHigh = 1;
    }

    prevBit = bit;
}

// static void Symbol_Timing_Samples(uint8_t bit)
// {
//     if (bit == prevBit)
//     {
//         /* Accumulate in the right counter */
//         if (bit) sampleHigh++;
//         else     sampleLow++;
//         return;
//     }

//     /* ===== EDGE DETECTED ===== */
//     if (prevBit == 1)
//     {
//         /* HIGH -> LOW: classify the tone duration */
//         uint32_t ticks = sampleHigh / SAMPLES_PER_TICK;

//         if (ticks >= DOT_MIN && ticks <= DOT_MAX)
//         {
//             if (symbolIdx < SYMBOL_MAX)
//                 symbolBuf[symbolIdx++] = '.';
//         }
//         else if (ticks >= DASH_MIN && ticks <= DASH_MAX)
//         {
//             if (symbolIdx < SYMBOL_MAX)
//                 symbolBuf[symbolIdx++] = '-';
//         }
//         /* else noise/glitch — ignore */

//         sampleHigh = 0;
//         sampleLow  = 1;   /* count this first LOW sample */
//     }
//     else
//     {
//         /* LOW -> HIGH: classify the gap duration */
//         uint32_t ticks = sampleLow / SAMPLES_PER_TICK;

//         if (ticks >= WORD_GAP)
//         {
//             Morse_Decode();
//             Morse_WordDone();
//         }
//         else if (ticks >= LETTER_GAP)
//         {
//             Morse_Decode();
//         }
//         /* else: intra-symbol gap — do nothing */

//         sampleLow  = 0;
//         sampleHigh = 1;   /* count this first HIGH sample */
//     }

//     prevBit = bit;
// }

static void DAC_FillBuffer(void)
{
    for (int i = 0; i < DAC_BUFFER; i++)
    {
        float32_t x = ookAC;   // demodulated signal

        /* Scale and bias to DAC range (12-bit) */
        float32_t y = (x*4096.0f)+ 2048.0f;  // adjust gain and bias as needed

        /* Clamp */
        // if (y > 4095.0f) y = 4095.0f;
        // if (y < 0.0f)    y = 0.0f;

        dac_buffer[i] = (uint32_t)x;

        // /* Feed Morse timing at slower rate */
        // if ((sampleCounter++ % TICK_10MS) == 0)
        // {
        //     Symbol_Timing(x);
        // }
    }
}

static void Morse_WordDone(void)
{
    if (msgIdx < MSG_MAX - 1)
    {
        msgBuf[msgIdx++] = ' ';
        msgBuf[msgIdx] = '\0';
        lcdDirty = 1;
    }
}

// static void OOK_Envelope(void)
// {
//     for (int i = 0; i < ADC_BUFFER; i++)
//     {
//         float32_t x = envBuf[i];

//         if (x > ookEnv)
//             ookEnv = x;
//         else
//             ookEnv += OOK_ALPHA * (x - ookEnv);

//         /* Threshold decision + decoder */
//         uint8_t bit = (ookEnv > FIXED_THRESH) ? 1 : 0;
//         Symbol_Timing_Samples(bit);

//         /* Binary output: write current state every sample */
//         OOKBuf[i] = dacBit ? 4095.0f : 0.0f;
//     }
// }

static void OOK_Envelope(void)
{
    for (int i = 0; i < ADC_BUFFER; i++)
    {
        float32_t x = envBuf[i];

        /* OOK envelope follower */
        if (x > ookEnv)
            ookEnv = x;
        else
            ookEnv += OOK_ALPHA * (x - ookEnv);

        /* ===== DC removal ===== */
        ookDc += OOK_DC_ALPHA * (ookEnv - ookDc);

        ookAC = ookEnv - ookDc;

        /* Threshold decision */
        uint8_t bit = (ookAC > FIXED_THRESH) ? 1 : 0;

        Symbol_Timing_Samples(bit);

        /* DAC output */
        OOKBuf[i] = bit ? 4095.0f : 0.0f;
    }
}
// static void OOK_Envelope(void)
// {
//     for (int i = 0; i < ADC_BUFFER; i++)
//     {
//         float32_t x = envBuf[i];   // demodulated tone

//         /* Peak detector with slow decay */
//         if (x > ookEnv)
//             ookEnv = x;  // fast attack
//         else
//             ookEnv += OOK_ALPHA * (x - ookEnv); // slow decay

//         OOKBuf[i] = ookEnv;  // overwrite OR use separate buffer
//     }
// }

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
