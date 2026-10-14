#ifndef MINIOSCILASCOPE_DEBUG_CONSOLE_H
#define MINIOSCILASCOPE_DEBUG_CONSOLE_H

#include <stdbool.h>
#include <stddef.h>

#include "stm32f1xx_hal.h"

HAL_StatusTypeDef DebugConsole_Init(void);
bool DebugConsole_ReadCommand(char *command, size_t capacity);
void DebugConsole_WriteLine(const char *line);

extern UART_HandleTypeDef huart1;

#endif
