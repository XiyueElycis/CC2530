#include <ioCC2530.h>
#include "USART.h"

//定义LED灯的端口
#define LED1   P1_0	  //定义LED1为P10口控制
#define LED2   P1_1	  //定义LED2为P11口控制
#define LED3   P1_4	  //定义LED3为P14口控制

//定义按键的端口
#define KEY1 P0_1	  //定义KEY1为P01口控制 

//==================== 串口代码的全局变量 ====================
unsigned char RxFlag = 0;
unsigned char RxData[4];

//==================== 跑马灯全局变量 ====================
unsigned int  ms_count  = 0;     // 1ms 计数
unsigned char run_flag  = 1;     // 上电默认 1 运行，0 暂停
unsigned char led_index = 0;     // 当前亮灯序号：0-D1, 1-D2, 2-D3
unsigned char key_state = 0;     // 按键状态机：0空闲 1消抖 2已按下
unsigned char key_cnt   = 0;     // 消抖计数(ms)

//==================== 提示字符串 ====================
unsigned char msg_start[] = "跑马灯已启动\r\n";
unsigned char msg_stop[]  = "跑马灯已暂停\r\n";


/****************************
//初始化程序,将P10、P11、P14定义为输出口，并将LED灯初始化为灭
*****************************/
void LED_Init(void)       
{
    P1SEL &= ~0x13;
    P1DIR |= 0x13;
    
    LED1 = 1;
    LED2 = 1;
    LED3 = 1;
}

/****************************
//初始化按键
*****************************/
void Key_Init(void)
{
    P0SEL &= ~0x02;
    P0DIR &= ~0x02;
    P0INP &= ~0X02;
    P2INP &= ~0X20;
}

/****************************
//初始化定时器3 (保留你能跑的配置)
*****************************/
void Init_T3(void)
{
    T3CTL  = 0x00;       // 先清零
    T3CTL |= 0xE0;       // 128分频
    T3CTL |= 0x04;       
    T3CTL |= 0x10;       // 启动定时器

    T3CCTL0 = 0x44;      // 通道0比较模式 + 比较中断使能
    T3CC0   = 250;       // 1ms定时

    T3IF = 0x00;         // 清除中断标志
    T3IE = 1;            // 定时器3中断使能
}

/***************************
//延迟函数
***************************/
void Delay(unsigned int t)
{
	while(t--);
}

/***************************
//按键扫描函数
***************************/
void Scan_Keys()
{
    switch(key_state)
    {
        case 0:                       // 状态0：空闲，等待按下
            if(KEY1 == 0)
            {
                key_state = 1;
                key_cnt   = 0;
            }
            break;

        case 1:                       // 状态1：消抖中
            if(KEY1 == 0)
            {
                key_cnt++;
                if(key_cnt >= 20)     // 连续20ms低电平，确认有效按下
                {
                    key_state = 2;
                    run_flag = !run_flag;         // 切换运行/暂停状态
                    if(run_flag)
                        UR0_SendString(msg_start);
                    else
                        UR0_SendString(msg_stop);
                }
            }
            else
            {
                key_state = 0;        // 抖动，返回空闲
            }
            break;

        case 2:                       // 状态2：已按下，等待释放
            if(KEY1 == 1)
            {
                Delay(100);           // 释放消抖
                if(KEY1 == 1)
                    key_state = 0;    // 释放后才允许识别下一次按下
            }
            break;
    }
}

/***************************
//主函数
***************************/
void main(void)
{
    Set_Clock_32M();
    Init_Uart0(); 
    
	LED_Init();
	Key_Init();	
	Init_T3();

    URX0IE = 1;
    EA = 1;

    // 初始化完成，发送提示
    UR0_SendString(msg_start);

	while(1)
	{
		Scan_Keys();
        
        // ==================== 串口接收处理逻辑 ====================
        if(RxFlag == 1)
        {
            RxFlag = 0;
            UR0_SendByte(0xFF);
            UR0_SendArray(RxData, 4);
            UR0_SendByte(0xFE);
        }
	}
}

/***************************
//定时器3中断处理函数
***************************/
#pragma vector = T3_VECTOR
__interrupt void Device_T3(void)
{
    if(run_flag)                  // 暂停时冻结计数
    {
        ms_count++;
        if(ms_count >= 500)       // 500ms 切灯 (即 0.5s)
        {
            ms_count = 0;

            LED1 = 1;             // 先全灭
            LED2 = 1;
            LED3 = 1;

            switch(led_index)     // 点亮当前对应的灯
            {
                case 0: LED1 = 0; break;
                case 1: LED2 = 0; break;
                case 2: LED3 = 0; break;
            }

            led_index++;          // 索引递增
            if(led_index >= 3)
                led_index = 0;    // 到 D3 后返回 D1
        }
    }
}

/***************************
//串口0接收中断处理函数
***************************/
#pragma vector = URX0_VECTOR
__interrupt void Service_Uart0()
{
    static unsigned char pRxData = 0;
    static unsigned char RxState = 0;
    
    unsigned char Data = U0DBUF;
    if(RxState == 0)
    {
        if(Data == 0xFF)
        {
            RxState = 1;
            pRxData = 0;
        }
    }
    else if(RxState == 1)
    {
        RxData[pRxData] = Data;
        pRxData++;
        if(pRxData >= 4)
        {
            RxState = 2;
        }
    }
    else if(RxState == 2)
    {
        if(Data == 0xFE)
        {
            RxState = 0;
            RxFlag = 1;
        }    
    }
}