#ifndef MINIOSCILASCOPE_ADC_DMA_H
#define MINIOSCILASCOPE_ADC_DMA_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f1xx_hal.h"

#define ADC_DMA_SAMPLES_PER_CHANNEL 512U
#define ADC_DMA_WORDS_PER_BLOCK ADC_DMA_SAMPLES_PER_CHANNEL
#define ADC_DMA_BLOCK_COUNT 2U
#define ADC_DMA_TOTAL_WORDS (ADC_DMA_WORDS_PER_BLOCK * ADC_DMA_BLOCK_COUNT)

#define ADC_GAIN_CH1_LOW 0x01U
#define ADC_GAIN_CH2_LOW 0x02U
#define ADC_GAIN_MASK (ADC_GAIN_CH1_LOW | ADC_GAIN_CH2_LOW)

HAL_StatusTypeDef ADC_DMA_Init(void);
HAL_StatusTypeDef Set_Sampling_Rate(uint32_t freq_hz);
HAL_StatusTypeDef ADC_DMA_SetGainMask(uint8_t gainMask);
HAL_StatusTypeDef ADC_DMA_SetPaused(bool paused);
bool ADC_DMA_IsPaused(void);
bool ADC_DMA_TakeReadyBlock(uint8_t *blockIndex, const uint32_t **samples);
uint8_t ADC_DMA_GetGainMask(void);
uint32_t ADC_DMA_GetDroppedBlockCount(void);

extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern TIM_HandleTypeDef htim2;
extern DMA_HandleTypeDef hdma_adc1;

#endif
