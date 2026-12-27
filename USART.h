#ifndef __USART_H
#define __USART_H

void Set_Clock_32M();
void Init_Uart0();
void UR0_SendByte(unsigned char dat);
void UR0_SendArray(unsigned char *arr, unsigned int len);
void UR0_SendString(unsigned char *str);

#endif
