#include <ioCC2530.h>

void Set_Clock_32M()
{
    CLKCONCMD &= ~0x40;       // OSC 位置 0，选择 32MHz 晶振
    while(CLKCONSTA & 0x40);  // 等待 32MHz 外部晶振稳定
    CLKCONCMD &= ~0x07;       // 设置当前系统时钟为 32MHz
}

void Init_Uart0()
{
    PERCFG &= ~0x01;
    P0SEL |= 0x0C;
    
    U0BAUD = 59;
    U0GCR = 8;
    
    U0UCR |= 0x80;
    U0CSR |= 0xC0;
}
/*
void Init_Uart0()
{
    PERCFG &= ~0x01;    // 串口0的引脚映射到位置1，即P0_2和P0_3
    P0SEL |= 0x0C;     // 将P0_2和P0_3端口设置成外设功能

    // 波特率配置
    U0BAUD = 59;       // 32MHz的系统时钟产生9600BPS的波特率
    U0GCR = 8;

    // 串口控制属性配置
    U0UCR |= 0x80;     // 禁止流控，8位数据，清除缓冲器
    U0CSR |= 0xC0;     // 选择UART模式，使能接收器
    URX0IE = 1;        // 使能URAT0的接收中断
    EA = 1;            // 使能总中断
}
*/
void UR0_SendByte(unsigned char dat)
{
    U0DBUF = dat;
    while(UTX0IF == 0);
    UTX0IF = 0;
}

void UR0_SendArray(unsigned char *arr, unsigned int len)
{
    unsigned char i;
    for(i = 0;i < len;i++)
    {
        UR0_SendByte(arr[i]);
    }
}

void UR0_SendString(unsigned char *str)
{
    while(*str != '\0')
    {
        UR0_SendByte(*str++);
    }
}