#include "main.h"
#include "string.h"

#define TIM1_CLK_HZ      84000000UL
#define TARGET_PRF_HZ    1000000UL
#define PHASE_COUNT      4
#define PHASE_COUNT_NRZ  2
#define PHASE_COUNT_RTZ5 6
#define PHASE_COUNT_NRZ5 4
#define PSC_VAL          0
#define ARR_VAL  ((TIM1_CLK_HZ / (PSC_VAL+1) / TARGET_PRF_HZ / PHASE_COUNT) - 1)
#define CCR_HIGH (ARR_VAL + 1)
#define CCR_LOW  0
#define BURST_MAX 10


// HANDLE of UART
extern UART_HandleTypeDef huart2;
/* ── current_words: words per single pulse, saved by RTZ_Update,
 *    used by RTZ_Start so TIM3 ISR always fires correct DMA length ── */
volatile uint32_t current_words = PHASE_COUNT * 2;

volatile uint32_t burst_buf[PHASE_COUNT_RTZ5 * 3 * BURST_MAX]; /* 180 words max */

extern volatile uint32_t pulse_burst;
extern volatile uint32_t pulse_prf;

char *ACK = "Received\r\n";

typedef enum {
    MODE_RTZ_POS = 0,
    MODE_RTZ_NEG = 1,
    MODE_NRZ_POS = 2,
    MODE_NRZ_NEG = 3
} pulse_mode_t;

extern pulse_mode_t current_mode;
extern uint8_t      mode_updated;

extern void Mode_Shutdown(void);
extern void Mode_Octal_3_level(void);
extern void Mode_Octal_5_level(void);
extern void Mode_Transmit_Disable(void);

/* ── Pattern buffers ─────────────────────────────────────────
 * Layout per step: { CCR1(DINPx), CCR2(DINNx), CCR3(DINNy) }
 * CCR1=DINPx CH1, CCR2=DINNx CH2, CCR3=DINNy CH3
 * ─────────────────────────────────────────────────────────── */

/* 3-level RTZ: 4 steps x 2ch = 8 words */
static uint32_t rtz_buf[PHASE_COUNT * 2] = {
    CCR_HIGH, CCR_LOW,   /* Step 0: +HV  DINPx=1 DINNx=0 */
    CCR_LOW,  CCR_LOW,   /* Step 1:  0   DINPx=0 DINNx=0 */
    CCR_LOW,  CCR_HIGH,  /* Step 2: -HV  DINPx=0 DINNx=1 */
    CCR_LOW,  CCR_LOW,   /* Step 3:  0   DINPx=0 DINNx=0 */
};

/* 3-level NRZ: 2 steps x 2ch = 4 words */
static uint32_t nrz_buf[PHASE_COUNT_NRZ * 2] = {
    CCR_HIGH, CCR_LOW,   /* Step 0: +HV  DINPx=1 DINNx=0 */
    CCR_LOW,  CCR_HIGH,  /* Step 1: -HV  DINPx=0 DINNx=1 */
};

/* 5-level RTZ: 6 steps x 3ch = 18 words
 * { CCR1(DINPx), CCR2(DINNx), CCR3(DINNy) }
 *
 * Step | DINPx | DINNx | DINNy | Output
 * -----|-------|-------|-------|-------
 *   0  |   1   |   0   |   1   | VPPA
 *   1  |   1   |   0   |   0   | VPPB
 *   2  |   1   |   1   |   1   | Clamp
 *   3  |   0   |   1   |   0   | VNNB
 *   4  |   0   |   1   |   1   | VNNA
 *   5  |   1   |   1   |   1   | Clamp
 */
static uint32_t rtz_buf_5level[PHASE_COUNT_RTZ5 * 3] = {
    CCR_HIGH, CCR_LOW,  CCR_HIGH,  /* Step 0: VPPA  DINPx=1 DINNx=0 DINNy=1 */
    CCR_HIGH, CCR_LOW,  CCR_LOW,   /* Step 1: VPPB  DINPx=1 DINNx=0 DINNy=0 */
    CCR_HIGH, CCR_HIGH, CCR_HIGH,  /* Step 2: Clamp DINPx=1 DINNx=1 DINNy=1 */
    CCR_LOW,  CCR_HIGH, CCR_LOW,   /* Step 3: VNNB  DINPx=0 DINNx=1 DINNy=0 */
    CCR_LOW,  CCR_HIGH, CCR_HIGH,  /* Step 4: VNNA  DINPx=0 DINNx=1 DINNy=1 */
    CCR_HIGH, CCR_HIGH, CCR_HIGH,  /* Step 5: Clamp DINPx=1 DINNx=1 DINNy=1 */
};

static uint32_t nrz_buf_5level[PHASE_COUNT_NRZ5 * 3] = {
    CCR_HIGH, CCR_LOW,  CCR_HIGH,  /* Step 0: VPPA  DINPx=1 DINNx=0 DINNy=1 */
    CCR_HIGH, CCR_LOW,  CCR_LOW,   /* Step 1: VPPB  DINPx=1 DINNx=0 DINNy=0 */
    CCR_LOW,  CCR_HIGH, CCR_LOW,   /* Step 2: VNNB  DINPx=0 DINNx=1 DINNy=0 */
    CCR_LOW,  CCR_HIGH, CCR_HIGH,  /* Step 3: VNNA  DINPx=0 DINNx=1 DINNy=1 */
};

/* 5-level NRZ: 4 steps x 3ch = 12 words
 * Step | DINPx | DINNx | DINNy | Output
 * -----|-------|-------|-------|-------
 *   0  |   1   |   0   |   1   | VPPA
 *   1  |   1   |   0   |   0   | VPPB
 *   2  |   0   |   1   |   0   | VNNB
 *   3  |   0   |   1   |   1   | VNNA
 */

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim3;
extern DMA_HandleTypeDef hdma_tim1_up;

static void RTZ_ConfigTimer(void);
static void RTZ_ConfigDMA(void);
static void _RebuildBuffers_RTZ(uint32_t g_burst_count);
static void _RebuildBuffers_RTZ_5level(uint32_t g_burst_count);
static void _RebuildBuffers_NRZ(uint32_t g_burst_count);
static void _RebuildBuffers_NRZ_5level(uint32_t g_burst_count);

/* ===========================================================
 * RTZ_Init
 * =========================================================== */
void RTZ_Init(void)
{
    RTZ_ConfigTimer();
    RTZ_ConfigDMA();

    /* Fill burst_buf with 3 RTZ pulses for startup */
    uint32_t words_per_pulse = PHASE_COUNT * 2;   /* 8 */
    for (uint32_t i = 0; i < 3; i++)
        for (uint32_t j = 0; j < words_per_pulse; j++)
            burst_buf[i * words_per_pulse + j] = rtz_buf[j];

    current_words = words_per_pulse;               /* save for RTZ_Start */

    RTZ_Start();
}

/* ===========================================================
 * RTZ_ConfigTimer
 * =========================================================== */
static void RTZ_ConfigTimer(void)
{
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3);

    __HAL_TIM_SET_PRESCALER(&htim1, PSC_VAL);
    __HAL_TIM_SET_AUTORELOAD(&htim1, ARR_VAL);

    TIM1->CR1   |= TIM_CR1_ARPE;
    TIM1->CCMR1 |= (TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE);
    TIM1->CCMR2 |= TIM_CCMR2_OC3PE;

    TIM1->CCR1 = CCR_LOW;
    TIM1->CCR2 = CCR_LOW;
    TIM1->CCR3 = CCR_LOW;

    TIM1->DIER |= TIM_DIER_UDE;
    TIM1->DCR   = (0x0D << TIM_DCR_DBA_Pos) | (0x01 << TIM_DCR_DBL_Pos);

    /* Disconnect TIM3 slave before EGR_UG — prevents phantom ticks */
    TIM3->SMCR &= ~TIM_SMCR_SMS_Msk;
    TIM1->EGR   = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
    TIM3->SMCR |= TIM_SLAVEMODE_EXTERNAL1;
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);

    TIM1->BDTR |= TIM_BDTR_MOE;
    TIM1->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E);
}

/* ===========================================================
 * RTZ_ConfigDMA
 * =========================================================== */
static void RTZ_ConfigDMA(void)
{
    __HAL_LINKDMA(&htim1, hdma[TIM_DMA_ID_UPDATE], hdma_tim1_up);

    hdma_tim1_up.Init.Channel             = DMA_CHANNEL_6;
    hdma_tim1_up.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    hdma_tim1_up.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_tim1_up.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_tim1_up.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    hdma_tim1_up.Init.MemDataAlignment    = DMA_MDATAALIGN_WORD;
    hdma_tim1_up.Init.Mode                = DMA_NORMAL;
    hdma_tim1_up.Init.Priority            = DMA_PRIORITY_HIGH;
    hdma_tim1_up.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;

    HAL_DMA_Init(&hdma_tim1_up);
}

/* ===========================================================
 * RTZ_Start — called from TIM3 ISR
 * Uses current_words saved by RTZ_Update
 * =========================================================== */
void RTZ_Start(void)
{
/*
     Force 0V before arming — clean start every burst
    TIM1->CCR1 = 0;
    TIM1->CCR2 = 0;
    TIM1->CCR3 = 0;
*/
    __HAL_TIM_SET_COUNTER(&htim1, 0);

    /* Disconnect TIM3 slave during EGR_UG */
    TIM3->SMCR &= ~TIM_SMCR_SMS_Msk;
    TIM1->EGR   = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
    TIM3->SMCR |= TIM_SLAVEMODE_EXTERNAL1;

    HAL_StatusTypeDef status = HAL_DMA_Start_IT(
        &hdma_tim1_up,
        (uint32_t)burst_buf,
        (uint32_t)&TIM1->DMAR,
        current_words * pulse_burst  /* total words in burst_buf */
    );

    if (status != HAL_OK)
    {
        HAL_DMA_Abort(&hdma_tim1_up);
        while (DMA2_Stream5->CR & DMA_SxCR_EN);
        HAL_DMA_Start_IT(
            &hdma_tim1_up,
            (uint32_t)burst_buf,
            (uint32_t)&TIM1->DMAR,
            current_words * pulse_burst
        );
    }

    __HAL_TIM_ENABLE_DMA(&htim1, TIM_DMA_UPDATE);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    __HAL_TIM_ENABLE(&htim1);
}

/* ===========================================================
 * RTZ_Update — called after _RebuildBuffers
 * words_per_pulse: words for ONE pulse (not total)
 * Saves to current_words so RTZ_Start uses correct value
 * =========================================================== */
void RTZ_Update(uint32_t words_per_pulse)
{
    current_words = words_per_pulse;   /* save for RTZ_Start */

    HAL_UART_Transmit(&huart2,
                      (uint8_t *)ACK,
                      strlen(ACK),
                      100);
    HAL_DMA_Start_IT(
        &hdma_tim1_up,
        (uint32_t)burst_buf,
        (uint32_t)&TIM1->DMAR,
        current_words * pulse_burst  /* total words in burst_buf */
    );

    __HAL_TIM_ENABLE_DMA(&htim1, TIM_DMA_UPDATE);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    __HAL_TIM_ENABLE(&htim1);

    /* Clean TIM3 restart with new PRF */
    HAL_TIM_Base_Stop_IT(&htim3);
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);
    NVIC_ClearPendingIRQ(TIM3_IRQn);

    //the Pulse Rate Frequency
    TIM3->ARR = pulse_prf;
    TIM1->CCR1 = 0;
    TIM1->CCR2 = 0;
    TIM1->CCR3 = 0;
    /* set ARR after stopping */
    HAL_TIM_Base_Start_IT(&htim3);
}

/* ===========================================================
 * _RebuildBuffers_RTZ — 3-level RTZ
 * words_per_pulse = PHASE_COUNT * 2 = 8
 * stride in burst_buf = 8
 * =========================================================== */
static void _RebuildBuffers_RTZ(uint32_t g_burst_count)
{
    if (g_burst_count == 0 || g_burst_count > BURST_MAX) return;

    TIM1->CR1  &= ~TIM_CR1_CEN;
    TIM1->DIER &= ~TIM_DIER_UDE;

    DMA2_Stream5->CR &= ~DMA_SxCR_EN;
    while (DMA2_Stream5->CR & DMA_SxCR_EN);

    DMA2->HIFCR = 0x3F << 6;
    hdma_tim1_up.State = HAL_DMA_STATE_READY;
    hdma_tim1_up.Lock  = HAL_UNLOCKED;

    TIM1->CCR1 = 0; TIM1->CCR2 = 0; TIM1->CCR3 = 0;

    /* DCR: 2-register burst CCR1+CCR2, stop CH3 */
    TIM1->DCR = (0x0D << TIM_DCR_DBA_Pos) | (0x01 << TIM_DCR_DBL_Pos);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3);

    memset((void*)burst_buf, 0, sizeof(burst_buf));

    uint32_t wpp = PHASE_COUNT * 2;
    for (uint32_t i = 0; i < g_burst_count; i++)
        for (uint32_t j = 0; j < wpp; j++)
            burst_buf[i * wpp + j] = rtz_buf[j];

    TIM1->DIER |= TIM_DIER_UDE;
}

/* ===========================================================
 * _RebuildBuffers_RTZ_5level — 5-level RTZ
 * words_per_pulse = PHASE_COUNT_RTZ5 * 3 = 18
 * stride in burst_buf = 18
 * =========================================================== */
static void _RebuildBuffers_RTZ_5level(uint32_t g_burst_count)
{
    if (g_burst_count == 0 || g_burst_count > BURST_MAX) return;

    TIM1->CR1  &= ~TIM_CR1_CEN;
    TIM1->DIER &= ~TIM_DIER_UDE;

    DMA2_Stream5->CR &= ~DMA_SxCR_EN;
    while (DMA2_Stream5->CR & DMA_SxCR_EN);

    DMA2->HIFCR = 0x3F << 6;
    hdma_tim1_up.State = HAL_DMA_STATE_READY;
    hdma_tim1_up.Lock  = HAL_UNLOCKED;

    TIM1->CCR1 = 0; TIM1->CCR2 = 0; TIM1->CCR3 = 0;

    /* DCR: 3-register burst CCR1+CCR2+CCR3 */
    TIM1->DCR = (0x0D << TIM_DCR_DBA_Pos) | (0x02 << TIM_DCR_DBL_Pos);

    memset((void*)burst_buf, 0, sizeof(burst_buf));

    uint32_t wpp = PHASE_COUNT_RTZ5 * 3;     /* 18 words per pulse */
    for (uint32_t i = 0; i < g_burst_count; i++)
        for (uint32_t j = 0; j < wpp; j++)
            burst_buf[i * wpp + j] = rtz_buf_5level[j];  /* stride=18 ✓ */

    TIM1->DIER |= TIM_DIER_UDE;
}

/* ===========================================================
 * _RebuildBuffers_NRZ — 3-level NRZ
 * words_per_pulse = PHASE_COUNT_NRZ * 2 = 4
 * stride in burst_buf = 4
 * =========================================================== */
static void _RebuildBuffers_NRZ(uint32_t g_burst_count)
{
    if (g_burst_count == 0 || g_burst_count > BURST_MAX) return;

    TIM1->CR1  &= ~TIM_CR1_CEN;
    TIM1->DIER &= ~TIM_DIER_UDE;

    DMA2_Stream5->CR &= ~DMA_SxCR_EN;
    while (DMA2_Stream5->CR & DMA_SxCR_EN);

    DMA2->HIFCR = 0x3F << 6;
    hdma_tim1_up.State = HAL_DMA_STATE_READY;
    hdma_tim1_up.Lock  = HAL_UNLOCKED;

    TIM1->CCR1 = 0; TIM1->CCR2 = 0; TIM1->CCR3 = 0;

    /* DCR: 2-register burst CCR1+CCR2, stop CH3 */
    TIM1->DCR = (0x0D << TIM_DCR_DBA_Pos) | (0x01 << TIM_DCR_DBL_Pos);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3);

    memset((void*)burst_buf, 0, sizeof(burst_buf));

    volatile uint32_t wpp = PHASE_COUNT_NRZ * 2;      /* 4 words per pulse */
    for (uint32_t i = 0; i < g_burst_count; i++)
        for (uint32_t j = 0; j < wpp; j++)
            burst_buf[(i * wpp) + j] = nrz_buf[j];

    TIM1->DIER |= TIM_DIER_UDE;
}

/* ===========================================================
 * _RebuildBuffers_NRZ_5level — 5-level NRZ
 * words_per_pulse = PHASE_COUNT_NRZ5 * 3 = 12
 * stride in burst_buf = 12
 * =========================================================== */
static void _RebuildBuffers_NRZ_5level(uint32_t g_burst_count)
{
    if (g_burst_count == 0 || g_burst_count > BURST_MAX) return;

    TIM1->CR1  &= ~TIM_CR1_CEN;
    TIM1->DIER &= ~TIM_DIER_UDE;

    DMA2_Stream5->CR &= ~DMA_SxCR_EN;
    while (DMA2_Stream5->CR & DMA_SxCR_EN);

    DMA2->HIFCR = 0x3F << 6;
    hdma_tim1_up.State = HAL_DMA_STATE_READY;
    hdma_tim1_up.Lock  = HAL_UNLOCKED;

    TIM1->CCR1 = 0; TIM1->CCR2 = 0; TIM1->CCR3 = 0;

    /* DCR: 3-register burst CCR1+CCR2+CCR3 */
    TIM1->DCR = (0x0D << TIM_DCR_DBA_Pos) | (0x02 << TIM_DCR_DBL_Pos);

    memset((void*)burst_buf, 0, sizeof(burst_buf));

    volatile uint32_t wpp = PHASE_COUNT_NRZ5 * 3;     /* 12 words per pulse */
    for (uint32_t i = 0; i < g_burst_count; i++)
        for (uint32_t j = 0; j < wpp; j++)
            burst_buf[i * wpp + j] = nrz_buf_5level[j]; /* stride=12 ✓ */

    TIM1->DIER |= TIM_DIER_UDE;
}

/* ===========================================================
 * RTZ_SetFrequency
 * =========================================================== */
void RTZ_SetFrequency(uint32_t prf_hz, uint32_t g_burst_length,
                      uint32_t mode,   uint32_t prf,
                      uint32_t OpMode)
{
    if (OpMode == 1) { Mode_Shutdown();         return; }
    if (OpMode == 4) { Mode_Transmit_Disable(); return; }
    if (prf_hz == 0) return;

    volatile uint32_t arr;
    volatile uint32_t ccr_high;
    volatile uint32_t words = 0;

    /* ── OpMode 2: 3-level ────────────────────────────────── */
    if (OpMode == 2)
    {
        Mode_Octal_3_level();

        if (mode == 1)   /* RTZ bipolar */
        {
            arr      = (TIM1_CLK_HZ / (PSC_VAL+1) / prf_hz / PHASE_COUNT) - 1;
            ccr_high = arr + 1;
            rtz_buf[0]=ccr_high; rtz_buf[1]=0;
            rtz_buf[2]=0;        rtz_buf[3]=0;
            rtz_buf[4]=0;        rtz_buf[5]=ccr_high;
            rtz_buf[6]=0;        rtz_buf[7]=0;

            __HAL_TIM_SET_AUTORELOAD(&htim1, arr);
            _RebuildBuffers_RTZ(g_burst_length);
            words = PHASE_COUNT * 2;             /* 8 words per pulse */
        }
        else if (mode == 2)   /* RTZ negative first */
        {
            arr      = (TIM1_CLK_HZ / (PSC_VAL+1) / prf_hz / PHASE_COUNT) - 1;
            ccr_high = arr + 1;
            rtz_buf[0]=0;        rtz_buf[1]=ccr_high;
            rtz_buf[2]=0;        rtz_buf[3]=0;
            rtz_buf[4]=ccr_high; rtz_buf[5]=0;
            rtz_buf[6]=0;        rtz_buf[7]=0;
            __HAL_TIM_SET_AUTORELOAD(&htim1, arr);
            _RebuildBuffers_RTZ(g_burst_length);
            words = PHASE_COUNT * 2;             /* 8 words per pulse */
        }
        else if (mode == 3)   /* NRZ positive first */
        {
            arr      = (TIM1_CLK_HZ / (PSC_VAL+1) / prf_hz / PHASE_COUNT_NRZ) - 1;
            ccr_high = arr + 1;
            nrz_buf[0]=ccr_high;
            nrz_buf[1]=0;
            nrz_buf[2]=0;
            nrz_buf[3]=ccr_high
            		;
            __HAL_TIM_SET_AUTORELOAD(&htim1, arr);
            _RebuildBuffers_NRZ(g_burst_length);
            words = PHASE_COUNT_NRZ * 2;         /* 4 words per pulse */
        }
        else if (mode == 4)   /* NRZ negative first */
        {
            arr      = (TIM1_CLK_HZ / (PSC_VAL+1) / prf_hz / PHASE_COUNT_NRZ) - 1;
            ccr_high = arr + 1;
            nrz_buf[0]=0;
            nrz_buf[1]=ccr_high;
            nrz_buf[2]=ccr_high;
            nrz_buf[3]=0;
            __HAL_TIM_SET_AUTORELOAD(&htim1, arr);
            _RebuildBuffers_NRZ(g_burst_length);
            words = PHASE_COUNT_NRZ * 2;         /* 4 words per pulse */
        }
    }

    /* ── OpMode 3: 5-level ────────────────────────────────── */
    else if (OpMode == 3)
    {
        Mode_Octal_5_level();

        if (mode == 1)   /* RTZ 5-level positive first */
        {
            arr      = (TIM1_CLK_HZ / (PSC_VAL+1) / prf_hz / PHASE_COUNT_RTZ5) - 1;
            ccr_high = arr + 1;
            /* { CCR1(DINPx), CCR2(DINNx), CCR3(DINNy) } */
            rtz_buf_5level[0] =ccr_high; rtz_buf_5level[1] =0;        rtz_buf_5level[2] =ccr_high; /* VPPA  */
            rtz_buf_5level[3] =ccr_high; rtz_buf_5level[4] =0;        rtz_buf_5level[5] =0;        /* VPPB  */
            rtz_buf_5level[6] =ccr_high; rtz_buf_5level[7] =ccr_high; rtz_buf_5level[8] =ccr_high; /* Clamp */
            rtz_buf_5level[9] =0;        rtz_buf_5level[10]=ccr_high; rtz_buf_5level[11]=0;        /* VNNB  */
            rtz_buf_5level[12]=0;        rtz_buf_5level[13]=ccr_high; rtz_buf_5level[14]=ccr_high; /* VNNA  */
            rtz_buf_5level[15]=ccr_high; rtz_buf_5level[16]=ccr_high; rtz_buf_5level[17]=ccr_high; /* Clamp */
            __HAL_TIM_SET_AUTORELOAD(&htim1, arr);
            _RebuildBuffers_RTZ_5level(g_burst_length);
            words = PHASE_COUNT_RTZ5 * 3;        /* 18 words per pulse */
        }
        else if (mode == 2)   /* RTZ 5-level negative first */
        {
            arr      = (TIM1_CLK_HZ / (PSC_VAL+1) / prf_hz / PHASE_COUNT_RTZ5) - 1;
            ccr_high = arr + 1;
            rtz_buf_5level[0] =0;        rtz_buf_5level[1] =ccr_high; rtz_buf_5level[2] =ccr_high; /* VNNA  */
            rtz_buf_5level[3] =0;        rtz_buf_5level[4] =ccr_high; rtz_buf_5level[5] =0;        /* VNNB  */
            rtz_buf_5level[6] =ccr_high; rtz_buf_5level[7] =ccr_high; rtz_buf_5level[8] =ccr_high; /* Clamp */
            rtz_buf_5level[9] =ccr_high; rtz_buf_5level[10]=0;        rtz_buf_5level[11]=0;        /* VPPB  */
            rtz_buf_5level[12]=ccr_high; rtz_buf_5level[13]=0;        rtz_buf_5level[14]=ccr_high; /* VPPA  */
            rtz_buf_5level[15]=ccr_high; rtz_buf_5level[16]=ccr_high; rtz_buf_5level[17]=ccr_high; /* Clamp */
            __HAL_TIM_SET_AUTORELOAD(&htim1, arr);
            _RebuildBuffers_RTZ_5level(g_burst_length);
            words = PHASE_COUNT_RTZ5 * 3;        /* 18 words per pulse */
        }
        else if (mode == 3)   /* NRZ 5-level positive first */
        {
            arr      = (TIM1_CLK_HZ / (PSC_VAL+1) / prf_hz / PHASE_COUNT_NRZ5) - 1;
            ccr_high = arr + 1;
            nrz_buf_5level[0] =ccr_high; nrz_buf_5level[1] =0;        nrz_buf_5level[2] =ccr_high; /* VPPA  */
            nrz_buf_5level[3] =ccr_high; nrz_buf_5level[4] =0;        nrz_buf_5level[5] =0;        /* VPPB  */
            nrz_buf_5level[6] =0;        nrz_buf_5level[7] =ccr_high; nrz_buf_5level[8] =0;        /* VNNB  */
            nrz_buf_5level[9] =0;        nrz_buf_5level[10]=ccr_high; nrz_buf_5level[11]=ccr_high; /* VNNA  */
            __HAL_TIM_SET_AUTORELOAD(&htim1, arr);
            _RebuildBuffers_NRZ_5level(g_burst_length);
            words = PHASE_COUNT_NRZ5 * 3;        /* 12 words per pulse */
        }
        else if (mode == 4)   /* NRZ 5-level negative first */
        {
            arr      = (TIM1_CLK_HZ / (PSC_VAL+1) / prf_hz / PHASE_COUNT_NRZ5) - 1;
            ccr_high = arr + 1;
            nrz_buf_5level[0] =0;        nrz_buf_5level[1] =ccr_high; nrz_buf_5level[2] =ccr_high; /* VNNA  */
            nrz_buf_5level[3] =0;        nrz_buf_5level[4] =ccr_high; nrz_buf_5level[5] =0;        /* VNNB  */
            nrz_buf_5level[6] =ccr_high; nrz_buf_5level[7] =0;        nrz_buf_5level[8] =0;        /* VPPB  */
            nrz_buf_5level[9] =ccr_high; nrz_buf_5level[10]=0;        nrz_buf_5level[11]=ccr_high; /* VPPA  */
            __HAL_TIM_SET_AUTORELOAD(&htim1, arr);
            _RebuildBuffers_NRZ_5level(g_burst_length);
            words = PHASE_COUNT_NRZ5 * 3;        /* 12 words per pulse */
        }
    }

    /* words=0 means OpMode was invalid or unhandled */
    if (words == 0) return;

    /* RTZ_Update receives words_per_pulse (not total)
     * It saves to current_words and multiplies by pulse_burst internally */

    RTZ_Update(words);
}
