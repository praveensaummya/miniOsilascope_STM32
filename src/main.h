#ifndef MINIOSCILASCOPE_MAIN_H
#define MINIOSCILASCOPE_MAIN_H

#include <stdint.h>

#include "stm32f1xx_hal.h"

extern volatile uint32_t g_firmwareCommandErrors;
extern volatile uint32_t g_firmwareTransmitErrors;

void SystemClock_Config(void);
void Error_Handler(void);

#endif
