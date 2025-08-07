#ifndef _VOFA_H
#define _VOFA_H

#define Rxbuff_Size  256  

extern char RxBuff[Rxbuff_Size];
extern uint8_t RxBuffer;			   
extern uint8_t Rx_Cnt;	

extern float JustFloat_Send[9];
extern uint8_t JustFloat_Send_Data[40];

extern void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);
extern void VOFA_Message_Send(void);

#endif
