#ifndef __OLED_H
#define __OLED_H

/*兼容CC2530（IAR）的类型定义，已定义时跳过，避免重复*/
#ifndef uint8_t
#define uint8_t  unsigned char
#endif
#ifndef uint32_t
#define uint32_t unsigned long
#endif
#ifndef int32_t
#define int32_t  signed long
#endif

void OLED_Init(void);
void OLED_Clear(void);
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char);
void OLED_ShowString(uint8_t Line, uint8_t Column, char *String);
void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);
void OLED_ShowSignedNum(uint8_t Line, uint8_t Column, int32_t Number, uint8_t Length);
void OLED_ShowHexNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);
void OLED_ShowBinNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);

#endif
