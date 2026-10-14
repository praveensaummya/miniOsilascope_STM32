#include "debug_console.h"

#include <string.h>

UART_HandleTypeDef huart1;

static char g_commandLine[32];
static size_t g_commandLength;
static bool g_commandOverflow;

HAL_StatusTypeDef DebugConsole_Init(void) {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_USART1_CLK_ENABLE();

  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200U;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  return HAL_UART_Init(&huart1);
}

bool DebugConsole_ReadCommand(char *command, size_t capacity) {
  if (command == NULL || capacity == 0U) {
    return false;
  }

  uint8_t byte;
  while (HAL_UART_Receive(&huart1, &byte, 1U, 0U) == HAL_OK) {
    if (byte == '\r') {
      continue;
    }
    if (byte != '\n') {
      if (g_commandLength < sizeof(g_commandLine) - 1U) {
        g_commandLine[g_commandLength++] = (char)byte;
      } else {
        g_commandOverflow = true;
      }
      continue;
    }

    if (g_commandOverflow) {
      g_commandOverflow = false;
      g_commandLength = 0U;
      DebugConsole_WriteLine("Command too long; maximum is 31 characters.");
      return false;
    }
    g_commandLine[g_commandLength] = '\0';
    if (g_commandLength + 1U > capacity) {
      g_commandLength = 0U;
      DebugConsole_WriteLine("Command buffer is too small; command ignored.");
      return false;
    }
    memcpy(command, g_commandLine, g_commandLength + 1U);
    g_commandLength = 0U;
    return true;
  }
  return false;
}

void DebugConsole_WriteLine(const char *line) {
  if (line == NULL) {
    return;
  }
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)line, (uint16_t)strlen(line),
                          100U);
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)"\r\n", 2U, 100U);
}
