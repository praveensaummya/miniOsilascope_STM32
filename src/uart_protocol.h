#ifndef MINIOSCILASCOPE_UART_PROTOCOL_H
#define MINIOSCILASCOPE_UART_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f1xx_hal.h"

#define UART_WAVEFORM_PAYLOAD_SIZE 2048U
#define UART_WAVEFORM_FRAME_SIZE (6U + UART_WAVEFORM_PAYLOAD_SIZE + 3U)

#define ESP32_CMD_SET_RATE 0x01U
#define ESP32_CMD_SET_GAIN 0x02U
#define ESP32_CMD_SET_PAUSE 0x03U
#define ESP32_CMD_PING 0x04U
#define ESP32_CMD_TEST_MODE 0x05U
#define ESP32_COMMAND_MAX_PAYLOAD 4U

typedef struct {
  uint8_t opcode;
  uint8_t length;
  uint8_t payload[ESP32_COMMAND_MAX_PAYLOAD];
} ESP32_Command_t;

HAL_StatusTypeDef UART_Protocol_Init(void);
HAL_StatusTypeDef UART_Send_Waveform_Frame_DMA(const uint32_t *packedSamples,
                                               uint8_t gainMask);
HAL_StatusTypeDef UART_Send_Ping_Reply_DMA(void);
HAL_StatusTypeDef UART_Send_Ping_Request_DMA(void);
HAL_StatusTypeDef UART_Send_TestMode_Reply_DMA(uint8_t mode, uint8_t status);
bool UART_Protocol_IsTxBusy(void);
bool UART_Parse_ESP32_Command(uint8_t byte, ESP32_Command_t *command);
bool UART_Protocol_TakeCommand(ESP32_Command_t *command);
uint32_t UART_Protocol_GetDroppedCommandCount(void);
uint32_t UART_Protocol_GetErrorCount(void);

#endif
