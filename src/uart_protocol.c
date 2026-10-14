#include "uart_protocol.h"

#include <stddef.h>

#include "adc_dma.h"

#define UART_COMMAND_QUEUE_SIZE 4U
#define UART_COMMAND_SOF0 0xA5U
#define UART_COMMAND_SOF1 0x5AU

UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart3_tx;

static uint8_t g_rxByte;
static uint8_t g_txFrame[UART_WAVEFORM_FRAME_SIZE];
static volatile bool g_txBusy;
static volatile uint32_t g_droppedCommands;
static volatile uint32_t g_uartErrors;
static ESP32_Command_t g_commandQueue[UART_COMMAND_QUEUE_SIZE];
static volatile uint8_t g_commandHead;
static volatile uint8_t g_commandTail;

static uint8_t g_parserState;
static uint8_t g_parserChecksum;
static ESP32_Command_t g_parserCommand;
static uint8_t g_parserPayloadIndex;

bool UART_Parse_ESP32_Command(uint8_t byte, ESP32_Command_t *command) {
  if (command == NULL) {
    return false;
  }

  switch (g_parserState) {
    case 0U:
      if (byte == UART_COMMAND_SOF0) {
        g_parserState = 1U;
      }
      break;
    case 1U:
      if (byte == UART_COMMAND_SOF1) {
        g_parserState = 2U;
      } else {
        g_parserState = byte == UART_COMMAND_SOF0 ? 1U : 0U;
      }
      break;
    case 2U:
      g_parserCommand.opcode = byte;
      g_parserChecksum = byte;
      g_parserState = 3U;
      break;
    case 3U:
      if (byte > ESP32_COMMAND_MAX_PAYLOAD) {
        g_parserState = byte == UART_COMMAND_SOF0 ? 1U : 0U;
        break;
      }
      g_parserCommand.length = byte;
      g_parserPayloadIndex = 0U;
      g_parserChecksum ^= byte;
      g_parserState = byte == 0U ? 5U : 4U;
      break;
    case 4U:
      g_parserCommand.payload[g_parserPayloadIndex++] = byte;
      g_parserChecksum ^= byte;
      if (g_parserPayloadIndex == g_parserCommand.length) {
        g_parserState = 5U;
      }
      break;
    case 5U:
      g_parserState = byte == UART_COMMAND_SOF0 ? 1U : 0U;
      if (byte == g_parserChecksum) {
        *command = g_parserCommand;
        g_parserState = 0U;
        return true;
      }
      break;
    default:
      g_parserState = 0U;
      break;
  }
  return false;
}

static void QueueCommand(const ESP32_Command_t *command) {
  const uint8_t next =
      (uint8_t)((g_commandHead + 1U) % UART_COMMAND_QUEUE_SIZE);
  if (next == g_commandTail) {
    ++g_droppedCommands;
    return;
  }
  g_commandQueue[g_commandHead] = *command;
  g_commandHead = next;
}

bool UART_Protocol_TakeCommand(ESP32_Command_t *command) {
  if (command == NULL) {
    return false;
  }
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  if (g_commandTail == g_commandHead) {
    if (primask == 0U) {
      __enable_irq();
    }
    return false;
  }
  *command = g_commandQueue[g_commandTail];
  g_commandTail =
      (uint8_t)((g_commandTail + 1U) % UART_COMMAND_QUEUE_SIZE);
  if (primask == 0U) {
    __enable_irq();
  }
  return true;
}

HAL_StatusTypeDef UART_Protocol_Init(void) {
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_USART3_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  huart3.Instance = USART3;
  huart3.Init.BaudRate = 921600U;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK) {
    return HAL_ERROR;
  }

  hdma_usart3_tx.Instance = DMA1_Channel2;
  hdma_usart3_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
  hdma_usart3_tx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_usart3_tx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_usart3_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_usart3_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_usart3_tx.Init.Mode = DMA_NORMAL;
  hdma_usart3_tx.Init.Priority = DMA_PRIORITY_HIGH;
  if (HAL_DMA_Init(&hdma_usart3_tx) != HAL_OK) {
    return HAL_ERROR;
  }
  __HAL_LINKDMA(&huart3, hdmatx, hdma_usart3_tx);

  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 2U, 0U);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);
  HAL_NVIC_SetPriority(USART3_IRQn, 2U, 0U);
  HAL_NVIC_EnableIRQ(USART3_IRQn);

  return HAL_UART_Receive_IT(&huart3, &g_rxByte, 1U);
}

HAL_StatusTypeDef UART_Send_Waveform_Frame_DMA(const uint32_t *packedSamples,
                                               uint8_t gainMask) {
  if (packedSamples == NULL || (gainMask & ~ADC_GAIN_MASK) != 0U) {
    return HAL_ERROR;
  }
  if (g_txBusy) {
    return HAL_BUSY;
  }

  g_txFrame[0] = 0xAAU;
  g_txFrame[1] = 0x55U;
  g_txFrame[2] = 0x01U;
  g_txFrame[3] = gainMask;
  g_txFrame[4] = (uint8_t)(UART_WAVEFORM_PAYLOAD_SIZE & 0xFFU);
  g_txFrame[5] = (uint8_t)(UART_WAVEFORM_PAYLOAD_SIZE >> 8U);

  uint8_t checksum = 0U;
  for (uint32_t index = 0U; index < 6U; ++index) {
    checksum ^= g_txFrame[index];
  }

  for (uint32_t sample = 0U; sample < ADC_DMA_SAMPLES_PER_CHANNEL; ++sample) {
    const uint32_t packed = packedSamples[sample];
    const uint16_t ch1 = (uint16_t)(packed & 0xFFFFU);
    const uint16_t ch2 = (uint16_t)(packed >> 16U);
    const uint32_t ch1Offset = 6U + (sample * 2U);
    const uint32_t ch2Offset =
        6U + (ADC_DMA_SAMPLES_PER_CHANNEL * 2U) + (sample * 2U);
    g_txFrame[ch1Offset] = (uint8_t)(ch1 & 0xFFU);
    g_txFrame[ch1Offset + 1U] = (uint8_t)(ch1 >> 8U);
    g_txFrame[ch2Offset] = (uint8_t)(ch2 & 0xFFU);
    g_txFrame[ch2Offset + 1U] = (uint8_t)(ch2 >> 8U);
    checksum ^= g_txFrame[ch1Offset];
    checksum ^= g_txFrame[ch1Offset + 1U];
    checksum ^= g_txFrame[ch2Offset];
    checksum ^= g_txFrame[ch2Offset + 1U];
  }

  const uint32_t checksumOffset = 6U + UART_WAVEFORM_PAYLOAD_SIZE;
  g_txFrame[checksumOffset] = checksum;
  g_txFrame[checksumOffset + 1U] = 0x0DU;
  g_txFrame[checksumOffset + 2U] = 0x0AU;

  g_txBusy = true;
  const HAL_StatusTypeDef status =
      HAL_UART_Transmit_DMA(&huart3, g_txFrame, UART_WAVEFORM_FRAME_SIZE);
  if (status != HAL_OK) {
    g_txBusy = false;
  }
  return status;
}

HAL_StatusTypeDef UART_Send_Ping_Reply_DMA(void) {
  if (g_txBusy) {
    return HAL_BUSY;
  }

  g_txFrame[0] = UART_COMMAND_SOF0;
  g_txFrame[1] = UART_COMMAND_SOF1;
  g_txFrame[2] = 0x84U;
  g_txFrame[3] = 4U;
  g_txFrame[4] = 'P';
  g_txFrame[5] = 'O';
  g_txFrame[6] = 'N';
  g_txFrame[7] = 'G';
  g_txFrame[8] = (uint8_t)(g_txFrame[2] ^ g_txFrame[3] ^ g_txFrame[4] ^
                           g_txFrame[5] ^ g_txFrame[6] ^ g_txFrame[7]);

  g_txBusy = true;
  const HAL_StatusTypeDef status =
      HAL_UART_Transmit_DMA(&huart3, g_txFrame, 9U);
  if (status != HAL_OK) {
    g_txBusy = false;
  }
  return status;
}

HAL_StatusTypeDef UART_Send_Ping_Request_DMA(void) {
  if (g_txBusy) {
    return HAL_BUSY;
  }

  g_txFrame[0] = UART_COMMAND_SOF0;
  g_txFrame[1] = UART_COMMAND_SOF1;
  g_txFrame[2] = ESP32_CMD_PING;
  g_txFrame[3] = 4U;
  g_txFrame[4] = 'P';
  g_txFrame[5] = 'I';
  g_txFrame[6] = 'N';
  g_txFrame[7] = 'G';
  g_txFrame[8] = (uint8_t)(g_txFrame[2] ^ g_txFrame[3] ^ g_txFrame[4] ^
                           g_txFrame[5] ^ g_txFrame[6] ^ g_txFrame[7]);

  g_txBusy = true;
  const HAL_StatusTypeDef status =
      HAL_UART_Transmit_DMA(&huart3, g_txFrame, 9U);
  if (status != HAL_OK) {
    g_txBusy = false;
  }
  return status;
}

HAL_StatusTypeDef UART_Send_TestMode_Reply_DMA(uint8_t mode, uint8_t result) {
  if (mode > 1U || result > 1U) {
    return HAL_ERROR;
  }
  if (g_txBusy) {
    return HAL_BUSY;
  }

  g_txFrame[0] = UART_COMMAND_SOF0;
  g_txFrame[1] = UART_COMMAND_SOF1;
  g_txFrame[2] = 0x85U;
  g_txFrame[3] = 2U;
  g_txFrame[4] = mode;
  g_txFrame[5] = result;
  g_txFrame[6] =
      (uint8_t)(g_txFrame[2] ^ g_txFrame[3] ^ g_txFrame[4] ^ g_txFrame[5]);

  g_txBusy = true;
  const HAL_StatusTypeDef status =
      HAL_UART_Transmit_DMA(&huart3, g_txFrame, 7U);
  if (status != HAL_OK) {
    g_txBusy = false;
  }
  return status;
}

bool UART_Protocol_IsTxBusy(void) { return g_txBusy; }

uint32_t UART_Protocol_GetDroppedCommandCount(void) {
  return g_droppedCommands;
}

uint32_t UART_Protocol_GetErrorCount(void) { return g_uartErrors; }

void HAL_UART_MspInit(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART1) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Pin = GPIO_PIN_10;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio);
    return;
  }
  if (huart->Instance != USART3) {
    return;
  }

  GPIO_InitTypeDef gpio = {0};
  gpio.Pin = GPIO_PIN_10;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &gpio);

  gpio.Pin = GPIO_PIN_11;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &gpio);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart != &huart3) {
    return;
  }
  ESP32_Command_t command;
  if (UART_Parse_ESP32_Command(g_rxByte, &command)) {
    QueueCommand(&command);
  }
  if (HAL_UART_Receive_IT(&huart3, &g_rxByte, 1U) != HAL_OK) {
    ++g_uartErrors;
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart == &huart3) {
    g_txBusy = false;
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if (huart == &huart3) {
    ++g_uartErrors;
    (void)HAL_UART_Receive_IT(&huart3, &g_rxByte, 1U);
    g_txBusy = false;
  }
}

void DMA1_Channel2_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_usart3_tx); }

void USART3_IRQHandler(void) { HAL_UART_IRQHandler(&huart3); }
