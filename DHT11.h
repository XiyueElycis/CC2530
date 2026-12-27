#ifndef __DHT11_H
#define __DHT11_H

extern unsigned char HumiH, HumiL, TempH, TempL, Check;   // 湿度整数/小数、温度整数/小数、校验字节

void Delay_ms(unsigned int ms);       // 毫秒延时函数
unsigned char Read_Data(void);        // 从DHT11读取一个字节
void Read_DHT11(void);                // 启动DHT11并读取5个字节

#endif
