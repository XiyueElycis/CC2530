#include <ioCC2530.h>
#include "DHT11.h"

#define DATA P0_7                 // DHT11数据线接在P0_7，单总线通信

/* 用nop空指令精确凑出微秒级延时（DHT11时序要求微秒级精度） */
#define DHT_NOP2()  do { asm("nop"); asm("nop"); } while (0)
#define DHT_NOP4()  do { DHT_NOP2();  DHT_NOP2();  } while (0)
#define DHT_NOP8()  do { DHT_NOP4();  DHT_NOP4();  } while (0)
#define DHT_NOP16() do { DHT_NOP8();  DHT_NOP8();  } while (0)
#define DHT_NOP32() do { DHT_NOP16(); DHT_NOP16(); } while (0)

unsigned char charTime;           // 位读取超时计数变量
unsigned char HumiH_Temp, HumiL_Temp, TempH_Temp, TempL_Temp, Check_Temp;  // 本次读取的原始数据
unsigned char HumiH, HumiL, TempH, TempL, Check;                           // 滤波后对外使用的数据

/* 微秒延时：约1us */
static __near_func void Delay_us(void)
{
    DHT_NOP32();
}

/* 10微秒延时 */
static __near_func void Delay_10us(void)
{
    Delay_us(); Delay_us(); Delay_us(); Delay_us(); Delay_us();
    Delay_us(); Delay_us(); Delay_us(); Delay_us(); Delay_us();
}

/* 毫秒延时 */
void Delay_ms(unsigned int ms)
{
    unsigned char i;

    while (ms != 0)
    {
        for (i = 0; i < 100; ++i)     // 100次10us = 1ms
        {
            Delay_10us();
        }
        ms--;
    }
}

/* P0_7设置为输出模式（主机发送起始信号时用） */
void DATA_Output(void)
{
    P0SEL &= ~0x80;                // 设为普通GPIO功能
    P0DIR |= 0x80;                 // 方向为输出
}

/* P0_7设置为输入模式（高阻态，释放总线让传感器说话） */
void DATA_Input(void)
{
    P0SEL &= ~0x80;                // 设为普通GPIO功能
    P0DIR &= ~0x80;                // 方向为输入
    P0INP |= 0x80;                 // 上电平输入模式（高阻态）
}

/* 从DHT11读取一个字节（8位），高位在前 */
unsigned char Read_Data(void)
{
    unsigned char i = 0;
    unsigned char charData = 0, charTemp = 0;

    for (i = 0; i < 8; i++)
    {
        charTime = 2;
        while ((!DATA) && (charTime++));   // 第1步：等待当前位前的低电平结束
        if (charTime == 1) return 0;       // 超时保护：总线卡死则返回0

        Delay_10us();
        Delay_10us();
        Delay_10us();                      // 第2步：延时约30us后采样
                                           // DHT11规定："0"高电平26~28us，"1"高电平70us

        charTemp = 0;
        if (DATA) charTemp = 1;            // 第3步：30us时仍是高电平 → 这一位是"1"

        charTime = 2;
        while (DATA && (charTime++));      // 第4步：等待高电平结束，准备接收下一位
        if (charTime == 1) return 0;       // 超时保护

        charData <<= 1;                    // 第5步：左移腾出最低位，逐位拼装字节
        charData |= charTemp;
    }
    return charData;                       // 返回拼装完成的8位数据
}

/* 读取DHT11完整流程：起始信号 → 响应 → 5字节 → 校验 */
void Read_DHT11(void)
{
    DATA_Output();
    DATA = 0;
    Delay_ms(19);                          // 起始信号：主机拉低至少18ms

    DATA_Input();                          // 切换为输入，释放总线
    Delay_10us();
    Delay_10us();
    Delay_10us();
    Delay_10us();                          // 等待约40us后检测传感器响应

    if (!DATA)                             // 传感器把总线拉低 = 有响应
    {
        charTime = 2;
        while ((!DATA) && (charTime++));   // 等待80us低电平响应结束
        if (charTime == 1) return;

        charTime = 2;
        while (DATA && (charTime++));      // 等待80us高电平响应结束
        if (charTime == 1) return;

        HumiH_Temp = Read_Data();          // 第1字节：湿度整数
        HumiL_Temp = Read_Data();          // 第2字节：湿度小数
        TempH_Temp = Read_Data();          // 第3字节：温度整数
        TempL_Temp = Read_Data();          // 第4字节：温度小数
        Check_Temp = Read_Data();          // 第5字节：校验和

        Check = HumiH_Temp + HumiL_Temp + TempH_Temp + TempL_Temp;  // 前4字节求和
        if (Check == Check_Temp)           // 校验通过，数据有效
        {
            HumiH = (HumiH_Temp + HumiH) / 2;   // 新旧值取平均滤波，数据更平滑
            HumiL = (HumiL_Temp + HumiL) / 2;
            TempH = (TempH_Temp + TempH) / 2;
            TempL = (TempL_Temp + TempL) / 2;
            Check = Check_Temp;
        }
        else                               // 校验失败，本次数据全部丢弃
        {
            HumiH = 0; HumiL = 0; TempH = 0; TempL = 0; Check = 0;
        }
    }
    else                                   // 传感器无响应，通信异常
    {
        HumiH = 0; HumiL = 0; TempH = 0; TempL = 0; Check = 0;
    }
}
