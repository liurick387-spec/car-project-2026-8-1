#ifndef _UART_CALLBACK_H_
#define _UART_CALLBACK_H_
#include "board.h"

void BT_UART_Init(void);
void BT_DAMConfig(void);
void BTBufferHandler(void);
void bt_control(uint8_t recv);

extern int Flag_Left, Flag_Right, Flag_Direction, Turn_Flag;

#endif
