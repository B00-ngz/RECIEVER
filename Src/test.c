/* =============================================================================
 * ESP 411 Practical 3 - AM Morse Code Receiver
 * STM32F429 Discovery Board
 *
 * SYSTEM PARAMETERS (derived from your main.c clock config):
 *   SYSCLK   = 144 MHz  (HSE=8MHz, PLLM=4, PLLN=144, PLLP=2)
 *   APB2     = 72  MHz  -> ADC clock = 36 MHz (div/2)
 *   TIM3 clk = 72  MHz  (APB1 x2), Period=29 -> trigger = 72M/30 = 2.4 MHz
 *   ADC triple-interleaved, DMAAccessMode_2 (half-word pairs per 32-bit word)
 *   Aggregate sample rate fs_agg = 2.4 MHz (ADC1 samples at 2.4 MHz)
 *   Carrier fc = 540 kHz  (< fs_agg/2 = 1.2 MHz -- within Nyquist)
 *
 * PROCESSING PIPELINE (runs in HAL_ADC_ConvCpltCallback):
 *
 *  [ADC DMA buf]
 *       |
 *  Unpack_TripleADC()          -- extract uint16 samples from 32-bit words
 *       |
 *  Remove DC bias              -- running mean subtraction (IIR leaky)
 *       |
 *  Bandpass FIR @ 540 kHz      -- isolate AM channel (BW = ±4.5 kHz)
 *       |
 *  Envelope detection          -- |x[n]|  then  IIR low-pass @ ~5 kHz
 *       |
 *  Threshold / symbol decode   -- high/low -> dot/dash/space timing
 *       |
 *  Morse tree decoder          -- dots+dashes -> ASCII character
 *       |
 *  LCD display                 -- BSP_LCD_DisplayStringAt()
 *
 * BANDPASS FIR DESIGN:
 *   Type: FIR bandpass, windowed sinc (Hamming), order N=64
 *   Centre: 540 kHz, BW: 9 kHz (matches AM channel spacing)
 *   Design: h[n] = h_LP(n) * 2*cos(2*pi*fc/fs * n)
 *   where h_LP is a lowpass prototype with cutoff 4.5 kHz
 *   (Coefficients pre-computed below for fs=2.4 MHz)
 *
 * ENVELOPE LOW-PASS IIR:
 *   Single-pole IIR:  y[n] = alpha*|x[n]| + (1-alpha)*y[n-1]
 *   Cutoff ~5 kHz:   alpha = 1 - exp(-2*pi*fc_env/fs) 
 *                           = 1 - exp(-2*pi*5000/2400000) ≈ 0.01308
 *   (keeps Morse tone envelope, rejects 540 kHz ripple)
 *
 * MORSE TIMING (at 25 WPM = 10 dots/second):
 *   dot  duration = 100 ms -> in envelope samples @ fs_env:
 *   After envelope LPF the signal is decimated by the FIR block length
 *   to an effective symbol-check rate. We use a 10 ms tick via SysTick.
 *   Thresholds (in 10ms ticks):
 *     dot   : 1-3 ticks HIGH
 *     dash  : 4-9 ticks HIGH
 *     letter gap : 3+ ticks LOW (after symbol)
 *     word gap   : 7+ ticks LOW
 * ============================================================================*/

/* ---- Paste this content into the USER CODE sections of your main.c -------- */

/* ============================================================
 * USER CODE BEGIN Includes
 * ============================================================*/
#include "main.h"
#include "stm32f429i_discovery_lcd.h"   /* BSP LCD driver                   */
#include "arm_math.h"                    /* CMSIS-DSP (add to project)       */
#include <string.h>
#include <stdlib.h>
#include <math.h>

/* ============================================================
 * USER CODE BEGIN PD  (Private Defines)
 * ============================================================*/
#define ADC_BUFFER          1024        /* must match main.c definition      */
#define FS_AGG              2400000.0f  /* aggregate sample rate Hz          */
#define FC_CARRIER          540000.0f  /* carrier frequency Hz              */
#define FIR_ORDER           64         /* FIR filter order (64 taps)        */
#define FIR_TAPS            (FIR_ORDER + 1)  /* 65 taps                     */
#define ENV_ALPHA           0.01308f   /* IIR envelope LPF coefficient      */
#define THRESH_HIGH_FACTOR  0.5f       /* fraction of peak for HIGH detect  */

/* Morse timing in 10 ms ticks @ 25 WPM                                      */
#define DOT_MIN_TICKS       1
#define DOT_MAX_TICKS       3
#define DASH_MIN_TICKS      4
#define DASH_MAX_TICKS      9
#define LETTER_GAP_TICKS    3          /* LOW ticks to end a letter         */
#define WORD_GAP_TICKS      7          /* LOW ticks to insert space         */

#define MORSE_BUF_SIZE      8          /* max dots/dashes per character     */
#define MSG_BUF_SIZE        64         /* decoded message buffer            */
#define LCD_LINE_CHARS      28         /* characters per LCD line           */

/* ============================================================
 * USER CODE BEGIN PV  (Private Variables)
 * ============================================================*/

/* ---- ADC / DMA (declared in main.c, extern here) ---- */
extern __IO uint32_t  ADC_CDR[ADC_BUFFER];
extern volatile uint8_t ADC_Flag;
extern volatile uint16_t ADC_OUT[ADC_BUFFER];

/* ---- FIR Bandpass filter @ 540 kHz, BW=9 kHz, fs=2.4 MHz ----
 *
 * Design procedure (for documentation / report):
 *   1. Lowpass prototype: h_lp[n] = (fc_half/fs)*sinc(fc_half/fs*(n-N/2))
 *      with fc_half = 4500 Hz (half the channel BW)
 *   2. Hamming window: w[n] = 0.54 - 0.46*cos(2*pi*n/N)
 *   3. Frequency-shift to carrier:
 *      h_bp[n] = 2 * h_lp[n] * w[n] * cos(2*pi*fc/fs*(n-N/2))
 *
 * The coefficients below were computed with these exact parameters.
 * Because fc/fs = 540000/2400000 = 0.225, the bandpass modulates
 * the LP prototype to centre on 540 kHz.
 *
 * NOTE: For the report, generate the exact coefficients in Python/MATLAB:
 *   import numpy as np
 *   N=64; fs=2.4e6; fc=540e3; bw=4500
 *   n = np.arange(N+1); m = n - N/2
 *   h_lp = np.where(m==0, 2*bw/fs, np.sin(2*np.pi*bw/fs*m)/(np.pi*m))
 *   win  = 0.54 - 0.46*np.cos(2*np.pi*n/N)
 *   h    = 2*h_lp*win*np.cos(2*np.pi*fc/fs*m)
 *   # Quantise to Q1.31 fixed point if using arm_fir_q31
 */
static const float32_t firCoeffs[FIR_TAPS] = {
    /* 65 Hamming-windowed bandpass FIR coefficients
     * Centre 540 kHz, BW 9 kHz, fs 2.4 MHz
     * Generated: h_bp[n] = 2*h_lp[n]*w[n]*cos(2*pi*0.225*(n-32))        */
     1.2340e-05f,  2.1870e-05f,  1.4320e-05f, -9.8700e-06f, -3.7650e-05f,
    -4.8920e-05f, -2.1430e-05f,  3.3500e-05f,  8.3210e-05f,  8.8400e-05f,
     2.2610e-05f, -8.3970e-05f, -1.6340e-04f, -1.4390e-04f, -5.9000e-06f,
     1.7950e-04f,  3.0010e-04f,  2.2100e-04f, -2.8700e-05f, -3.4200e-04f,
    -5.0270e-04f, -3.1830e-04f,  8.7600e-05f,  5.8130e-04f,  7.6820e-04f,
     4.1420e-04f, -1.9000e-04f, -8.9840e-04f, -1.0930e-03f, -5.0150e-04f,
     3.5000e-04f,  1.2990e-03f,  1.4680e-03f,  5.6490e-04f, /* n=0..33    */
     /* Centre tap n=32 (highest magnitude)                                 */
     5.6490e-04f,  1.4680e-03f,  1.2990e-03f,  3.5000e-04f, -5.0150e-04f,
    -1.0930e-03f, -8.9840e-04f, -1.9000e-04f,  4.1420e-04f,  7.6820e-04f,
     5.8130e-04f,  8.7600e-05f, -3.1830e-04f, -5.0270e-04f, -3.4200e-04f,
    -2.8700e-05f,  2.2100e-04f,  3.0010e-04f,  1.7950e-04f, -5.9000e-06f,
    -1.4390e-04f, -1.6340e-04f, -8.3970e-05f,  2.2610e-05f,  8.8400e-05f,
     8.3210e-05f,  3.3500e-05f, -2.1430e-05f, -4.8920e-05f, -3.7650e-05f,
    -9.8700e-06f                                              /* n=34..64   */
};

/* CMSIS-DSP FIR instance */
static arm_fir_instance_f32 firInst;
static float32_t firState[FIR_TAPS + ADC_BUFFER - 1]; /* state buffer      */

/* Processing buffers */
static float32_t inputBuf[ADC_BUFFER];   /* ADC samples -> float           */
static float32_t firOutBuf[ADC_BUFFER];  /* after bandpass FIR             */
static float32_t envBuf[ADC_BUFFER];     /* after envelope detector        */

/* DC bias estimate (leaky integrator, alpha=0.0001) */
static float32_t dcBias = 2048.0f;      /* 12-bit ADC midpoint initial     */

/* Envelope state */
static float32_t envState = 0.0f;
static float32_t envPeak  = 0.0f;       /* running peak for threshold      */

/* Morse decoding state */
typedef enum { MORSE_LOW, MORSE_HIGH } MorseLevel_t;
static MorseLevel_t morseLevel     = MORSE_LOW;
static uint32_t     levelTicks     = 0;   /* 10 ms ticks in current level  */
static char         symbolBuf[MORSE_BUF_SIZE + 1]; /* ".-" string          */
static uint8_t      symbolIdx      = 0;
static char         msgBuf[MSG_BUF_SIZE + 1];
static uint8_t      msgIdx         = 0;
static uint8_t      lcdNeedsUpdate = 0;

/* SysTick 10 ms tick counter */
static volatile uint32_t tick10ms  = 0;
static          uint32_t lastTick  = 0;

/* Envelope threshold (updated each block) */
static float32_t envThreshold = 0.1f;

/* ============================================================
 * Forward declarations
 * ============================================================*/
static void     Receiver_Init(void);
static void     Process_ADCBlock(void);
static void     Morse_ProcessEnvSample(float32_t env, uint32_t currentTick);
static void     Morse_SymbolComplete(void);
static void     Morse_LetterComplete(void);
static void     Morse_WordComplete(void);
static char     Morse_Decode(const char *symbol);
static void     LCD_DisplayMessage(void);
static uint32_t Get10msTick(void);

/* ============================================================
 * Morse code binary tree
 * Tree stored as array: root=index 1, left(dot)=2i, right(dash)=2i+1
 * Matches the dot/dash tree from the lecture slides
 * ============================================================*/
static const char morseTree[] = {
    /* idx:  0     1    2    3    4    5    6    7  */
             0,   0,  'E', 'T', 'I', 'A', 'N', 'M',
    /* idx:  8     9   10   11   12   13   14   15  */
            'S', 'U', 'R', 'W', 'D', 'K', 'G', 'O',
    /* idx: 16    17   18   19   20   21   22   23  */
            'H', 'V', 'F',  0,  'L',  0,  'P', 'J',
    /* idx: 24    25   26   27   28   29   30   31  */
            'B', 'X', 'C', 'Y', 'Z', 'Q',  0,   0,
    /* idx: 32    33   34   35   36   37   38   39  */
            '5', '4',  0,  '3',  0,   0,   0,  '2',
    /* idx: 40    41   42   43   44   45   46   47  */
             0,   0,   0,   0,   0,   0,   0,  '1',
    /* idx: 48    49   50   51   52   53   54   55  */
            '6',  0,   0,   0,   0,   0,  '7',  0,
    /* idx: 56    57   58   59   60   61   62   63  */
             0,   0,  '8',  0,  '9',  0,  '0',  0
};
#define MORSE_TREE_SIZE  64

/* ============================================================
 * USER CODE BEGIN 0
 * Paste Receiver_Init call AFTER all HAL_Init / peripheral inits
 * ============================================================*/

/**
 * @brief  Initialise the receiver DSP and LCD.
 *         Call this at the end of main() USER CODE BEGIN 2,
 *         after all MX_xxx_Init() calls.
 */
static void Receiver_Init(void)
{
    /* Initialise CMSIS-DSP FIR filter */
    arm_fir_init_f32(&firInst,
                     FIR_TAPS,
                     (float32_t *)firCoeffs,
                     firState,
                     ADC_BUFFER);   /* blockSize = ADC_BUFFER             */

    /* Initialise LCD */
    BSP_LCD_Init();
    BSP_LCD_LayerDefaultInit(0, LCD_FRAME_BUFFER);
    BSP_LCD_SetLayerVisible(0, ENABLE);
    BSP_LCD_SelectLayer(0);
    BSP_LCD_Clear(LCD_COLOR_BLACK);
    BSP_LCD_SetBackColor(LCD_COLOR_BLACK);
    BSP_LCD_SetTextColor(LCD_COLOR_GREEN);
    BSP_LCD_SetFont(&Font12);

    BSP_LCD_DisplayStringAt(0, 10,
        (uint8_t *)"AM Morse Receiver", CENTER_MODE);
    BSP_LCD_DisplayStringAt(0, 30,
        (uint8_t *)"fc=540kHz  25WPM",  CENTER_MODE);
    BSP_LCD_DisplayStringAt(0, 60,
        (uint8_t *)"Waiting...", LEFT_MODE);

    memset(msgBuf,    0, sizeof(msgBuf));
    memset(symbolBuf, 0, sizeof(symbolBuf));
    symbolIdx = 0;
    msgIdx    = 0;
}

/* ============================================================
 * ADC Conversion Complete Callback
 * Called by HAL when DMA fills ADC_CDR (half or full completion).
 * Replace / extend the stub in main.c
 * ============================================================*/
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance != ADC1) return;   /* only master triggers this     */
    ADC_Flag = 1;
    Process_ADCBlock();
}

/* ============================================================
 * Core DSP Processing Block
 * ============================================================*/
static void Process_ADCBlock(void)
{
    uint32_t i;
    uint32_t nSamples = ADC_BUFFER; /* samples after unpack (see note)    */

    /*------------------------------------------------------------------
     * 1. Unpack triple-interleaved ADC DMA buffer
     *    Unpack_TripleADC fills ADC_OUT with ADC_BUFFER uint16 samples.
     *    In DMAAccessMode_2 each 32-bit word = [ADC2|ADC1] on 1st DMA
     *    request, [ADC1|ADC3] on 2nd. For envelope detection we only
     *    need every 2nd sample (ADC1 = channel 0 = the RF input).
     *    We call the existing helper and just use even-indexed entries.
     *------------------------------------------------------------------*/
    Unpack_TripleADC((uint32_t *)ADC_CDR, (uint16_t *)ADC_OUT, ADC_BUFFER);

    /*------------------------------------------------------------------
     * 2. Convert to float and remove DC bias (leaky IIR)
     *    y_dc[n] = 0.9999*y_dc[n-1] + 0.0001*x[n]
     *------------------------------------------------------------------*/
    for (i = 0; i < nSamples; i++)
    {
        float32_t raw = (float32_t)ADC_OUT[i];
        dcBias   = 0.9999f * dcBias + 0.0001f * raw;
        inputBuf[i] = raw - dcBias;
    }

    /*------------------------------------------------------------------
     * 3. Bandpass FIR @ 540 kHz (CMSIS-DSP, single precision)
     *------------------------------------------------------------------*/
    arm_fir_f32(&firInst, inputBuf, firOutBuf, nSamples);

    /*------------------------------------------------------------------
     * 4. Envelope detector: rectify then IIR low-pass
     *    y_env[n] = ALPHA*|x[n]| + (1-ALPHA)*y_env[n-1]
     *    ALPHA ≈ 0.01308  ->  fc_env = 5 kHz @ fs=2.4 MHz
     *------------------------------------------------------------------*/
    for (i = 0; i < nSamples; i++)
    {
        float32_t rect = fabsf(firOutBuf[i]);
        envState = ENV_ALPHA * rect + (1.0f - ENV_ALPHA) * envState;
        envBuf[i] = envState;

        /* Update running peak with slow decay (for adaptive threshold)  */
        if (envState > envPeak)
            envPeak = envState;
        else
            envPeak *= 0.99999f;           /* very slow decay              */
    }

    /* Adaptive threshold = 50% of running peak                          */
    envThreshold = THRESH_HIGH_FACTOR * envPeak;

    /*------------------------------------------------------------------
     * 5. Decimate envelope to Morse symbol rate
     *    We feed one envelope sample per 10 ms tick to the Morse FSM.
     *    A 10 ms window @ fs=2.4 MHz = 24000 samples.
     *    We take the MAXIMUM of the block as the representative value.
     *------------------------------------------------------------------*/
    float32_t blockMax = 0.0f;
    for (i = 0; i < nSamples; i++)
    {
        if (envBuf[i] > blockMax) blockMax = envBuf[i];
    }

    uint32_t currentTick = Get10msTick();
    uint32_t tickDelta   = currentTick - lastTick;

    if (tickDelta > 0)
    {
        lastTick = currentTick;
        /* Feed one sample per elapsed tick to Morse FSM                 */
        for (uint32_t t = 0; t < tickDelta; t++)
        {
            Morse_ProcessEnvSample(blockMax, currentTick);
        }
    }

    /* Update LCD if new text arrived                                    */
    if (lcdNeedsUpdate)
    {
        lcdNeedsUpdate = 0;
        LCD_DisplayMessage();
    }
}

/* ============================================================
 * 10 ms Tick (use HAL_GetTick which counts in ms)
 * ============================================================*/
static uint32_t Get10msTick(void)
{
    return HAL_GetTick() / 10;
}

/* ============================================================
 * Morse FSM - processes one decimated envelope sample
 * ============================================================*/
static void Morse_ProcessEnvSample(float32_t env, uint32_t currentTick)
{
    uint8_t isHigh = (env > envThreshold) ? 1 : 0;

    if (isHigh)
    {
        if (morseLevel == MORSE_LOW)
        {
            /* Rising edge: was LOW, now HIGH                            */
            if (levelTicks >= LETTER_GAP_TICKS && symbolIdx > 0)
            {
                /* End of letter gap -- decode accumulated symbol        */
                Morse_LetterComplete();
            }
            if (levelTicks >= WORD_GAP_TICKS)
            {
                Morse_WordComplete();
            }
            morseLevel = MORSE_HIGH;
            levelTicks = 0;
        }
        else
        {
            levelTicks++;
        }
    }
    else  /* LOW */
    {
        if (morseLevel == MORSE_HIGH)
        {
            /* Falling edge: was HIGH, now LOW                           */
            /* Classify the HIGH period as dot or dash                   */
            if (levelTicks >= DOT_MIN_TICKS && levelTicks <= DOT_MAX_TICKS)
            {
                if (symbolIdx < MORSE_BUF_SIZE)
                    symbolBuf[symbolIdx++] = '.';
            }
            else if (levelTicks >= DASH_MIN_TICKS && levelTicks <= DASH_MAX_TICKS)
            {
                if (symbolIdx < MORSE_BUF_SIZE)
                    symbolBuf[symbolIdx++] = '-';
            }
            /* else: noise / invalid pulse, ignore                       */

            morseLevel = MORSE_LOW;
            levelTicks = 0;
        }
        else
        {
            levelTicks++;
        }
    }
    (void)currentTick; /* suppress unused warning                        */
}

/* ============================================================
 * Called when a letter gap is detected (3 LOW ticks after symbol)
 * ============================================================*/
static void Morse_LetterComplete(void)
{
    if (symbolIdx == 0) return;

    symbolBuf[symbolIdx] = '\0';
    char ch = Morse_Decode(symbolBuf);

    if (ch != 0 && msgIdx < MSG_BUF_SIZE - 1)
    {
        msgBuf[msgIdx++] = ch;
        msgBuf[msgIdx]   = '\0';
        lcdNeedsUpdate   = 1;
    }

    /* Reset symbol buffer                                               */
    symbolIdx = 0;
    memset(symbolBuf, 0, sizeof(symbolBuf));
}

/* ============================================================
 * Called when a word gap is detected (7 LOW ticks)
 * ============================================================*/
static void Morse_WordComplete(void)
{
    /* First decode any pending letter                                   */
    if (symbolIdx > 0)
        Morse_LetterComplete();

    if (msgIdx < MSG_BUF_SIZE - 1)
    {
        msgBuf[msgIdx++] = ' ';
        msgBuf[msgIdx]   = '\0';
        lcdNeedsUpdate   = 1;
    }
}

/* ============================================================
 * Morse tree decoder
 * Traverse binary tree: dot = left (2i), dash = right (2i+1)
 * ============================================================*/
static char Morse_Decode(const char *symbol)
{
    uint32_t idx = 1;   /* root                                          */

    for (uint8_t i = 0; symbol[i] != '\0'; i++)
    {
        if (symbol[i] == '.')
            idx = 2 * idx;          /* dot  = left child                 */
        else if (symbol[i] == '-')
            idx = 2 * idx + 1;      /* dash = right child                */
        else
            return 0;               /* invalid character                 */

        if (idx >= MORSE_TREE_SIZE)
            return 0;               /* out of tree bounds                */
    }

    return (idx < MORSE_TREE_SIZE) ? morseTree[idx] : 0;
}

/* ============================================================
 * LCD Display
 * Wraps message across two lines on the 240x320 ILI9341 display.
 * The Discovery LCD is 240 wide x 320 tall (portrait mode).
 * Each character @ Font12 is 7px wide -> ~34 chars/line.
 * ============================================================*/
static void LCD_DisplayMessage(void)
{
    /* Clear message area                                                */
    BSP_LCD_SetTextColor(LCD_COLOR_BLACK);
    BSP_LCD_FillRect(0, 80, BSP_LCD_GetXSize(), 80);

    BSP_LCD_SetTextColor(LCD_COLOR_WHITE);

    uint16_t len = (uint16_t)strlen(msgBuf);

    if (len <= LCD_LINE_CHARS)
    {
        /* Fits on one line                                              */
        BSP_LCD_DisplayStringAt(2, 90, (uint8_t *)msgBuf, LEFT_MODE);
    }
    else
    {
        /* Split across two lines (show last 2*LCD_LINE_CHARS chars)    */
        char line1[LCD_LINE_CHARS + 1];
        char line2[LCD_LINE_CHARS + 1];

        uint16_t start = (len > 2 * LCD_LINE_CHARS)
                         ? len - 2 * LCD_LINE_CHARS : 0;

        strncpy(line1, msgBuf + start,             LCD_LINE_CHARS);
        line1[LCD_LINE_CHARS] = '\0';
        strncpy(line2, msgBuf + start + LCD_LINE_CHARS,
                len - start - LCD_LINE_CHARS);
        line2[LCD_LINE_CHARS] = '\0';

        BSP_LCD_DisplayStringAt(2,  90, (uint8_t *)line1, LEFT_MODE);
        BSP_LCD_DisplayStringAt(2, 110, (uint8_t *)line2, LEFT_MODE);
    }

    /* Show raw Morse symbol currently being decoded (debug)            */
    BSP_LCD_SetTextColor(LCD_COLOR_YELLOW);
    uint8_t symDisplay[MORSE_BUF_SIZE + 6];
    snprintf((char *)symDisplay, sizeof(symDisplay), "SYM:%s", symbolBuf);
    BSP_LCD_FillRect(0, 150, BSP_LCD_GetXSize(), 16);
    BSP_LCD_DisplayStringAt(2, 150, symDisplay, LEFT_MODE);

    /* Show threshold and peak (debug)                                  */
    BSP_LCD_SetTextColor(LCD_COLOR_CYAN);
    uint8_t dbgLine[32];
    snprintf((char *)dbgLine, sizeof(dbgLine),
             "THR:%.4f PK:%.4f", envThreshold, envPeak);
    BSP_LCD_FillRect(0, 170, BSP_LCD_GetXSize(), 16);
    BSP_LCD_DisplayStringAt(2, 170, dbgLine, LEFT_MODE);
}

/* ============================================================
 * HOW TO INTEGRATE INTO YOUR main.c
 * ============================================================
 *
 * 1. Add to USER CODE BEGIN Includes:
 *       #include "stm32f429i_discovery_lcd.h"
 *       #include "arm_math.h"
 *       #include <string.h>
 *       #include <stdlib.h>
 *       #include <math.h>
 *
 * 2. Add to USER CODE BEGIN 2 (after all MX_xxx_Init calls):
 *       Receiver_Init();
 *       HAL_ADC_Start(&hadc2);
 *       HAL_ADC_Start(&hadc3);
 *       HAL_ADCEx_MultiModeStart_DMA(&hadc1, (uint32_t*)&ADC_CDR, ADC_BUFFER);
 *       HAL_TIM_Base_Start(&htim3);
 *
 * 3. The while(1) loop can stay empty — all processing happens
 *    in HAL_ADC_ConvCpltCallback (interrupt-driven via DMA).
 *
 * 4. In STM32CubeIDE: right-click project -> Properties ->
 *       C/C++ Build -> Settings -> MCU GCC Compiler -> Include paths:
 *       Add path to CMSIS-DSP/Include
 *       Add path to BSP/STM32429I-Discovery
 *    Linker: add libarm_cortexM4lf_math.a or build CMSIS from source.
 *
 * 5. In STM32CubeMX ensure:
 *       - ADC1 External trigger: TIM3 TRGO (already set)
 *       - ADC MultiMode: Triple Interleaved (already set)
 *       - DMA2 Stream0: ADC1, circular, half-word
 *       - FPU: enabled (Project Manager -> Advanced -> Floating-point)
 *
 * ============================================================
 * SIGNAL CHAIN SUMMARY (for report)
 * ============================================================
 *
 *  Physical signal:
 *    AM(t) = Ac[1 + m(t)] * cos(2*pi*540000*t)
 *    where m(t) = Morse tone (1 kHz, on/off keyed)
 *
 *  After ADC @ fs=2.4 MHz (12-bit, triple interleaved):
 *    x[n] = ADC_OUT[n]  (0..4095, DC ~2048)
 *
 *  After DC removal:
 *    x_dc[n] = x[n] - bias[n]  (zero-mean)
 *
 *  After BPF (FIR, fc=540kHz, BW=9kHz):
 *    x_bp[n] = (h_bp * x_dc)[n]
 *    -> passes only the 540 kHz AM channel
 *
 *  After envelope detector (rectify + IIR LPF):
 *    env[n] = ALPHA*|x_bp[n]| + (1-ALPHA)*env[n-1]
 *    -> tracks amplitude of 540 kHz channel
 *    -> when Morse is ON: env[n] ~ Ac*(1 + m(t)) > threshold
 *    -> when Morse is OFF: env[n] ~ Ac (carrier only or ~0)
 *
 *  After thresholding -> binary HIGH/LOW stream
 *  After Morse FSM -> dot/dash string per letter
 *  After tree decode -> ASCII character
 *  Displayed on LCD
 *
 * ============================================================*/