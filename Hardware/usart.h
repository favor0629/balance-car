#ifndef __USART_H
#define __USART_H

#include <stdint.h>
#include "stm32f10x.h"

void USART1_Init(uint32_t baudrate);
int usart_printf(const char *format, ...);

#endif /* __USART_H */
