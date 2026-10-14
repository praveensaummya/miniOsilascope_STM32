#include "main.h"

#include "adc_dma.h"
#include "debug_console.h"
#include "uart_protocol.h"

#include <stdio.h>
#include <string.h>

volatile uint32_t g_firmwareCommandErrors;
volatile uint32_t g_firmwareTransmitErrors;
static uint8_t g_pendingPingReplies;
static bool g_pendingTestModeReply;
static uint8_t g_testModeReplyMode;
static uint8_t g_testModeReplyStatus;
static bool g_pendingEspPing;
static bool g_espPingAwaitingReply;
static uint32_t g_espPingSentAt;

static void ProcessDebugConsole(void) {
  char command[32];
  if (!DebugConsole_ReadCommand(command, sizeof(command))) {
    return;
  }

  if (strcmp(command, "help") == 0) {
    DebugConsole_WriteLine("Commands: help, status, esp_ping, test on, test off");
  } else if (strcmp(command, "status") == 0) {
    char status[160];
    (void)snprintf(status, sizeof(status),
                   "capture=%s uart3_tx=%s esp_ping=%s dropped_blocks=%lu "
                   "uart_errors=%lu cmd_errors=%lu tx_errors=%lu",
                   ADC_DMA_IsPaused() ? "paused" : "running",
                   UART_Protocol_IsTxBusy() ? "busy" : "idle",
                   g_espPingAwaitingReply ? "waiting" :
                       (g_pendingEspPing ? "queued" : "idle"),
                   (unsigned long)ADC_DMA_GetDroppedBlockCount(),
                   (unsigned long)UART_Protocol_GetErrorCount(),
                   (unsigned long)g_firmwareCommandErrors,
                   (unsigned long)g_firmwareTransmitErrors);
    DebugConsole_WriteLine(status);
  } else if (strcmp(command, "esp_ping") == 0) {
    if (g_pendingEspPing || g_espPingAwaitingReply) {
      DebugConsole_WriteLine("ESP32 ping already pending.");
    } else {
      g_pendingEspPing = true;
      DebugConsole_WriteLine("ESP32 ping queued; waiting for UART3 to become idle.");
    }
  } else if (strcmp(command, "test on") == 0 ||
             strcmp(command, "test off") == 0) {
    const bool pause = strcmp(command, "test on") == 0;
    if (ADC_DMA_SetPaused(pause) != HAL_OK) {
      DebugConsole_WriteLine("Failed to change ADC capture state.");
    } else {
      DebugConsole_WriteLine(pause
                                 ? "Local test mode ON: STM32 capture paused."
                                 : "Local test mode OFF: STM32 capture resumed.");
    }
  } else if (command[0] != '\0') {
    DebugConsole_WriteLine("Unknown command. Type help.");
  }
}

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
    case 0x84U:
      if (command->length != 4U || command->payload[0] != 'P' ||
          command->payload[1] != 'O' || command->payload[2] != 'N' ||
          command->payload[3] != 'G') {
        ++g_firmwareCommandErrors;
      } else if (g_espPingAwaitingReply) {
        g_espPingAwaitingReply = false;
        char result[64];
        (void)snprintf(result, sizeof(result), "ESP32 replied PONG in %lu ms.",
                       (unsigned long)(HAL_GetTick() - g_espPingSentAt));
        DebugConsole_WriteLine(result);
      } else {
        DebugConsole_WriteLine("Received an unsolicited ESP32 PONG.");
      }
      break;
    case ESP32_CMD_TEST_MODE:
      if (command->length != 1U || command->payload[0] > 1U) {
        ++g_firmwareCommandErrors;
        break;
      }
      g_testModeReplyMode = command->payload[0];
      g_testModeReplyStatus =
          ADC_DMA_SetPaused(command->payload[0] != 0U) == HAL_OK ? 0U : 1U;
      g_pendingTestModeReply = true;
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
  if (DebugConsole_Init() != HAL_OK) {
    Error_Handler();
  }
  DebugConsole_WriteLine("STM32 debug console ready on USART1/CH340, 115200 8N1.");
  DebugConsole_WriteLine("Type help for commands; esp_ping tests the ESP32 UART link.");

  while (1) {
    ProcessDebugConsole();

    ESP32_Command_t command;
    while (UART_Protocol_TakeCommand(&command)) {
      ProcessCommand(&command);
    }

    if (g_pendingTestModeReply && !UART_Protocol_IsTxBusy()) {
      const HAL_StatusTypeDef status = UART_Send_TestMode_Reply_DMA(
          g_testModeReplyMode, g_testModeReplyStatus);
      if (status == HAL_OK) {
        g_pendingTestModeReply = false;
      } else if (status != HAL_BUSY) {
        g_pendingTestModeReply = false;
        ++g_firmwareTransmitErrors;
      }
    }

    if (g_pendingEspPing && !UART_Protocol_IsTxBusy()) {
      const HAL_StatusTypeDef status = UART_Send_Ping_Request_DMA();
      if (status == HAL_OK) {
        g_pendingEspPing = false;
        g_espPingAwaitingReply = true;
        g_espPingSentAt = HAL_GetTick();
        DebugConsole_WriteLine("ESP32 PING sent; waiting for PONG.");
      } else if (status != HAL_BUSY) {
        g_pendingEspPing = false;
        ++g_firmwareTransmitErrors;
        DebugConsole_WriteLine("Failed to send ESP32 PING.");
      }
    }

    if (g_espPingAwaitingReply &&
        HAL_GetTick() - g_espPingSentAt >= 3000U) {
      g_espPingAwaitingReply = false;
      DebugConsole_WriteLine("ESP32 PING timed out; check UART wiring and ESP32 firmware.");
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

    if (!ADC_DMA_IsPaused() && !g_pendingTestModeReply &&
        !UART_Protocol_IsTxBusy()) {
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
