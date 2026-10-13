#include "main.h"

#include "adc_dma.h"
#include "uart_protocol.h"

volatile uint32_t g_firmwareCommandErrors;
volatile uint32_t g_firmwareTransmitErrors;
static uint8_t g_pendingPingReplies;

static void ProcessCommand(const ESP32_Command_t *command) {
  switch (command->opcode) {
    case ESP32_CMD_SET_RATE:
      if (command->length != 4U) {
        ++g_firmwareCommandErrors;
        return;
      }
      if (Set_Sampling_Rate((uint32_t)command->payload[0] |
                            ((uint32_t)command->payload[1] << 8U) |
                            ((uint32_t)command->payload[2] << 16U) |
                            ((uint32_t)command->payload[3] << 24U)) != HAL_OK) {
        ++g_firmwareCommandErrors;
      }
      break;
    case ESP32_CMD_SET_GAIN:
      if (command->length != 1U ||
          ADC_DMA_SetGainMask(command->payload[0]) != HAL_OK) {
        ++g_firmwareCommandErrors;
      }
      break;
    case ESP32_CMD_SET_PAUSE:
      if (command->length != 1U || command->payload[0] > 1U ||
          ADC_DMA_SetPaused(command->payload[0] != 0U) != HAL_OK) {
        ++g_firmwareCommandErrors;
      }
      break;
    case ESP32_CMD_PING:
      if (command->length != 4U || command->payload[0] != 'P' ||
          command->payload[1] != 'I' || command->payload[2] != 'N' ||
          command->payload[3] != 'G') {
        ++g_firmwareCommandErrors;
      } else if (g_pendingPingReplies < UINT8_MAX) {
        ++g_pendingPingReplies;
      } else {
        ++g_firmwareCommandErrors;
      }
      break;
    default:
      ++g_firmwareCommandErrors;
      break;
  }
}

int main(void) {
  HAL_Init();
  SystemClock_Config();

  if (ADC_DMA_Init() != HAL_OK || UART_Protocol_Init() != HAL_OK) {
    Error_Handler();
  }

  while (1) {
    ESP32_Command_t command;
    while (UART_Protocol_TakeCommand(&command)) {
      ProcessCommand(&command);
    }

    if (g_pendingPingReplies > 0U && !UART_Protocol_IsTxBusy()) {
      const HAL_StatusTypeDef status = UART_Send_Ping_Reply_DMA();
      if (status == HAL_OK) {
        --g_pendingPingReplies;
      } else if (status != HAL_BUSY) {
        --g_pendingPingReplies;
        ++g_firmwareTransmitErrors;
      }
    }

    if (!UART_Protocol_IsTxBusy()) {
      uint8_t blockIndex;
      const uint32_t *samples;
      if (ADC_DMA_TakeReadyBlock(&blockIndex, &samples)) {
        (void)blockIndex;
        if (UART_Send_Waveform_Frame_DMA(samples, ADC_DMA_GetGainMask()) !=
            HAL_OK) {
          ++g_firmwareTransmitErrors;
        }
      }
    }
  }
}

void SystemClock_Config(void) {
  RCC_OscInitTypeDef oscillator = {0};
  RCC_ClkInitTypeDef clock = {0};

  oscillator.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  oscillator.HSEState = RCC_HSE_ON;
  oscillator.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  oscillator.HSIState = RCC_HSI_ON;
  oscillator.PLL.PLLState = RCC_PLL_ON;
  oscillator.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  oscillator.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&oscillator) != HAL_OK) {
    Error_Handler();
  }

  clock.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                    RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clock.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  clock.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clock.APB1CLKDivider = RCC_HCLK_DIV2;
  clock.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&clock, FLASH_LATENCY_2) != HAL_OK) {
    Error_Handler();
  }
}

void Error_Handler(void) {
  __disable_irq();
  while (1) {
  }
}

void SysTick_Handler(void) { HAL_IncTick(); }
