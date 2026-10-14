#include "adc_dma.h"

#include <stddef.h>

ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;
TIM_HandleTypeDef htim2;
DMA_HandleTypeDef hdma_adc1;

static uint32_t g_adcDmaBuffer[ADC_DMA_TOTAL_WORDS];
static volatile uint8_t g_readyMask;
static volatile uint32_t g_droppedBlocks;
static uint8_t g_nextBlock;
static uint8_t g_gainMask;
static uint32_t g_samplingRateHz = 10000U;
static bool g_initialized;
static bool g_paused;
static bool g_dmaRunning;

static HAL_StatusTypeDef ConfigureAdcChannels(uint8_t gainMask) {
  ADC_ChannelConfTypeDef channel = {0};

  channel.Rank = ADC_REGULAR_RANK_1;
  channel.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  channel.Channel = (gainMask & ADC_GAIN_CH1_LOW) != 0U
                        ? ADC_CHANNEL_1
                        : ADC_CHANNEL_0;
  if (HAL_ADC_ConfigChannel(&hadc1, &channel) != HAL_OK) {
    return HAL_ERROR;
  }

  channel.Channel = (gainMask & ADC_GAIN_CH2_LOW) != 0U
                        ? ADC_CHANNEL_3
                        : ADC_CHANNEL_2;
  return HAL_ADC_ConfigChannel(&hadc2, &channel);
}

static HAL_StatusTypeDef ConfigureDualMode(void) {
  ADC_MultiModeTypeDef multimode = {0};
  multimode.Mode = ADC_DUALMODE_REGSIMULT;
  return HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode);
}

static uint32_t TimerClockHz(void) {
  uint32_t timerClockHz = HAL_RCC_GetPCLK1Freq();
  if ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1) {
    timerClockHz *= 2U;
  }
  return timerClockHz;
}

static HAL_StatusTypeDef ConfigureTimerRate(uint32_t frequencyHz) {
  const uint32_t timerClockHz = TimerClockHz();
  if (frequencyHz == 0U || frequencyHz > timerClockHz) {
    return HAL_ERROR;
  }

  const uint32_t ticks =
      (timerClockHz + frequencyHz - 1U) / frequencyHz;
  if (ticks == 0U || ticks > 65536U) {
    return HAL_ERROR;
  }

  __HAL_TIM_SET_PRESCALER(&htim2, 0U);
  __HAL_TIM_SET_AUTORELOAD(&htim2, ticks - 1U);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, ticks / 2U);
  __HAL_TIM_SET_COUNTER(&htim2, 0U);
  htim2.Instance->EGR = TIM_EGR_UG;
  g_samplingRateHz = frequencyHz;
  return HAL_OK;
}

static HAL_StatusTypeDef StartAcquisition(void) {
  g_readyMask = 0U;
  g_nextBlock = 0U;
  if (HAL_ADCEx_MultiModeStart_DMA(&hadc1, g_adcDmaBuffer,
                                  ADC_DMA_TOTAL_WORDS) != HAL_OK) {
    return HAL_ERROR;
  }
  g_dmaRunning = true;
  if (!g_paused && HAL_TIM_Base_Start(&htim2) != HAL_OK) {
    (void)HAL_ADCEx_MultiModeStop_DMA(&hadc1);
    g_dmaRunning = false;
    return HAL_ERROR;
  }
  return HAL_OK;
}

static HAL_StatusTypeDef StopAcquisition(void) {
  HAL_StatusTypeDef status = HAL_OK;
  if (HAL_TIM_Base_Stop(&htim2) != HAL_OK) {
    status = HAL_ERROR;
  }
  if (g_dmaRunning) {
    if (HAL_ADCEx_MultiModeStop_DMA(&hadc1) != HAL_OK) {
      status = HAL_ERROR;
    }
    g_dmaRunning = false;
  }
  if (status == HAL_OK) {
    g_readyMask = 0U;
    g_nextBlock = 0U;
  }
  return status;
}

HAL_StatusTypeDef ADC_DMA_Init(void) {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_ADC1_CLK_ENABLE();
  __HAL_RCC_ADC2_CLK_ENABLE();
  __HAL_RCC_ADC_CONFIG(RCC_ADCPCLK2_DIV6);

  GPIO_InitTypeDef gpio = {0};
  gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3;
  gpio.Mode = GPIO_MODE_ANALOG;
  HAL_GPIO_Init(GPIOA, &gpio);

  hdma_adc1.Instance = DMA1_Channel1;
  hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_adc1.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_adc1.Init.MemInc = DMA_MINC_ENABLE;
  hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
  hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
  hdma_adc1.Init.Mode = DMA_CIRCULAR;
  hdma_adc1.Init.Priority = DMA_PRIORITY_VERY_HIGH;
  if (HAL_DMA_Init(&hdma_adc1) != HAL_OK) {
    return HAL_ERROR;
  }

  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T2_CC2;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1U;
  if (HAL_ADC_Init(&hadc1) != HAL_OK) {
    return HAL_ERROR;
  }
  __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);

  hadc2.Instance = ADC2;
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.NbrOfConversion = 1U;
  if (HAL_ADC_Init(&hadc2) != HAL_OK) {
    return HAL_ERROR;
  }

  if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK ||
      HAL_ADCEx_Calibration_Start(&hadc2) != HAL_OK) {
    return HAL_ERROR;
  }

  g_gainMask = 0U;
  if (ConfigureAdcChannels(g_gainMask) != HAL_OK) {
    return HAL_ERROR;
  }

  if (ConfigureDualMode() != HAL_OK) {
    return HAL_ERROR;
  }

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0U;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = (TimerClockHz() / g_samplingRateHz) - 1U;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK) {
    return HAL_ERROR;
  }

  TIM_OC_InitTypeDef outputCompare = {0};
  outputCompare.OCMode = TIM_OCMODE_TIMING;
  outputCompare.Pulse = (htim2.Init.Period + 1U) / 2U;
  outputCompare.OCPolarity = TIM_OCPOLARITY_HIGH;
  outputCompare.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_OC_ConfigChannel(&htim2, &outputCompare, TIM_CHANNEL_2) !=
      HAL_OK) {
    return HAL_ERROR;
  }
  if (ConfigureTimerRate(g_samplingRateHz) != HAL_OK) {
    return HAL_ERROR;
  }
  htim2.Instance->CCER |= TIM_CCER_CC2E;

  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 1U, 0U);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  g_initialized = true;
  return StartAcquisition();
}

HAL_StatusTypeDef Set_Sampling_Rate(uint32_t freq_hz) {
  if (!g_initialized || freq_hz < 10000U || freq_hz > 850000U) {
    return HAL_ERROR;
  }

  const bool wasRunning = g_dmaRunning;
  if (StopAcquisition() != HAL_OK ||
      ConfigureTimerRate(freq_hz) != HAL_OK ||
      ConfigureDualMode() != HAL_OK) {
    return HAL_ERROR;
  }
  if (wasRunning) {
    return StartAcquisition();
  }
  return HAL_OK;
}

HAL_StatusTypeDef ADC_DMA_SetGainMask(uint8_t gainMask) {
  if (!g_initialized || (gainMask & ~ADC_GAIN_MASK) != 0U) {
    return HAL_ERROR;
  }
  if (gainMask == g_gainMask) {
    return HAL_OK;
  }

  const bool wasRunning = g_dmaRunning;
  if (StopAcquisition() != HAL_OK) {
    return HAL_ERROR;
  }
  hadc1.Instance->CR1 &= ~ADC_CR1_DUALMOD;
  if (ConfigureAdcChannels(gainMask) != HAL_OK ||
      ConfigureDualMode() != HAL_OK) {
    return HAL_ERROR;
  }
  g_gainMask = gainMask;
  return wasRunning ? StartAcquisition() : HAL_OK;
}

HAL_StatusTypeDef ADC_DMA_SetPaused(bool paused) {
  if (!g_initialized) {
    return HAL_ERROR;
  }
  if (paused == g_paused) {
    return HAL_OK;
  }

  if (paused) {
    const HAL_StatusTypeDef status = StopAcquisition();
    if (status == HAL_OK) {
      g_paused = true;
    }
    return status;
  }

  g_paused = false;
  if (ConfigureDualMode() != HAL_OK) {
    g_paused = true;
    return HAL_ERROR;
  }
  const HAL_StatusTypeDef status = StartAcquisition();
  if (status != HAL_OK) {
    g_paused = true;
  }
  return status;
}

bool ADC_DMA_IsPaused(void) { return g_paused; }

bool ADC_DMA_TakeReadyBlock(uint8_t *blockIndex, const uint32_t **samples) {
  if (blockIndex == NULL || samples == NULL) {
    return false;
  }

  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  uint8_t available = g_readyMask;
  if (available == 0U) {
    if (primask == 0U) {
      __enable_irq();
    }
    return false;
  }

  uint8_t selected = g_nextBlock;
  if ((available & (uint8_t)(1U << selected)) == 0U) {
    selected ^= 1U;
  }
  g_readyMask = (uint8_t)(available & (uint8_t)~(1U << selected));
  g_nextBlock = (uint8_t)(selected ^ 1U);
  if (primask == 0U) {
    __enable_irq();
  }

  *blockIndex = selected;
  *samples = &g_adcDmaBuffer[selected * ADC_DMA_WORDS_PER_BLOCK];
  return true;
}

uint8_t ADC_DMA_GetGainMask(void) { return g_gainMask; }

uint32_t ADC_DMA_GetDroppedBlockCount(void) {
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const uint32_t count = g_droppedBlocks;
  if (primask == 0U) {
    __enable_irq();
  }
  return count;
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc) {
  if (hadc != &hadc1) {
    return;
  }
  if ((g_readyMask & 0x01U) != 0U) {
    ++g_droppedBlocks;
  }
  g_readyMask |= 0x01U;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
  if (hadc != &hadc1) {
    return;
  }
  if ((g_readyMask & 0x02U) != 0U) {
    ++g_droppedBlocks;
  }
  g_readyMask |= 0x02U;
}

void DMA1_Channel1_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_adc1); }
