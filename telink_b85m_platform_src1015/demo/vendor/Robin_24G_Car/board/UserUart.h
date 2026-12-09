//*******************************************************************
/*
 * UserUart.h
 *
 *  Created on: 2026年7月26日
 *      Author: HuangGuangjian
 */
//*******************************************************************
#ifndef VENDOR_ROBIN_24G_DEMO_USERUART_H_
#define VENDOR_ROBIN_24G_DEMO_USERUART_H_
//*******************************************************************
#include "types.h"		// s16 / u8（六轴波形帧接口用）

// 串口发送状态：1 = 空闲（可以立即启动新帧），0 = 上一帧还在发
extern volatile unsigned char uart_send_end;
//*******************************************************************
/******************set mode**********************/
#define UART_DMA  		 1     //uart use dma
#define UART_NDMA  		 2     //uart not use dma
#define UART_SOFTWARE_RX 3     //software simulates the UART receiving function,occupy an GPIO interrupt and a hardware timer
#define UART_MODE	 	UART_DMA

/***********set uart_dma interrupt type*************/
#define UART_RXDMA_IRQ   1
#define UART_RXDONE_IRQ  2
#define UART_DMA_INT_TYPE UART_RXDMA_IRQ

#define NONE            0
#define USE_CTS    		1
#define USE_RTS    		2

#define FLOW_CTR  		NONE

#define UART_1WIRE_MODE       0  //tx and rx is a same line
#define UART_2WIRE_MODE       1  //tx and rx are two lines
#define UART_WIRE_MODE        UART_2WIRE_MODE
#if( FLOW_CTR==USE_CTS)
	#define STOP_VOLT   	1			//0 :Low level stops TX.  1 :High level stops TX.
#elif (FLOW_CTR==USE_RTS)
	#define RTS_MODE		UART_RTS_MODE_AUTO 		    //It can be UART_RTS_MODE_AUTO/UART_RTS_MODE_MANUAL.
	#define RTS_THRESH		5			//UART_RTS_MODE_AUTO need.It indicates RTS trigger threshold.
	#define RTS_INVERT		1			//UART_RTS_MODE_AUTO need.0 indicates RTS_pin will change from low to hign.
	#define RTS_POLARITY	0			//UART_RTS_MODE_MANUAL need. It indicates RTS_POLARITY .
#endif
//*******************************************************************************************************
//*******************************************************************
#define Used_Uart		1

//*******************************************************************
#define Uart_Txdat_len    12      //data max ?    (Uart_Txdat_len+4) must 16 byte aligned
#define Uart_Rxdat_len    28      //data max ?    (Uart_Rxdat_len+4) must 16 byte aligned

typedef struct{
 unsigned int len;        // dma len must be 4 byte
 unsigned char UartHeader[2];		//Header(2Bytes)=0x2612
 unsigned char Command;
 unsigned char Data_1;
 unsigned char Data_2;
 unsigned char Reserve[7];
}uart_txdata_t;

typedef struct{
 unsigned int len;        // dma len must be 4 byte
 unsigned short UartHeader;		//Header(2Bytes)=0x2510
 unsigned char data_len;
 unsigned char data_Ack_Cmd;
 unsigned char Parameter[6];
 unsigned char Reserve[2];
}uart_rxdata_t;

// 姿态 Kp 对比 ATTK 帧固定 91 字节，留 96 字节；饱和性能诊断帧约 156 字节，
// 留 164 字节；偏航零偏诊断帧约 120 字节，留 152 字节；标准机载飞控
// B6/K6/FTB/FTA 最大约 195 字节，留 200 字节；其他镜像保持 96 字节。
#if defined(C_ALLOC_PERF_BENCH) && C_ALLOC_PERF_BENCH
#define UART_DATA_LEN    164
#elif defined(C_YAW_BIAS_BENCH) && C_YAW_BIAS_BENCH
#define UART_DATA_LEN    152
#elif defined(C_ATT_KP_MOTOR_ON) && C_ATT_KP_MOTOR_ON
#define UART_DATA_LEN    104
#elif defined(C_ATT_KP_BENCH) && C_ATT_KP_BENCH
#define UART_DATA_LEN    96
#elif defined(C_FLIGHT_CONTROL_EN) && C_FLIGHT_CONTROL_EN 	&& defined(C_FLIGHT_BARO_EN) && C_FLIGHT_BARO_EN
#define UART_DATA_LEN    200
#else
#define UART_DATA_LEN    96
#endif
typedef struct{
 unsigned int len;        // dma len must be 4 byte
 unsigned char data[UART_DATA_LEN];
}uart_data_t;

uart_data_t T_txdata_user;


//---- 六轴波形帧（0x26 0x9A，固定 27 字节，协议见本文件下方帧说明）----
#define UART_SENSOR_FRAME_LEN		27
// acc/gyr：本拍控制环使用的 6 轴原值（已中值滤波、未扣零偏）
// bias   ：陀螺零偏（原始 LSB），由上位机自行扣除
// flags  ：六轴校准固定为 0
void UartSensorFrameSend(const s16 acc[3], const s16 gyr[3], const s16 bias[3], u8 flags);

//---- 通用"尝试发送"：TX 空闲才写缓冲并启动 DMA，忙则返回 0（不等待）----
// 供性能统计帧使用：统计发送必须是非阻塞的，且不能打断正在发送的帧。
u8 UartTrySend(unsigned char *dat, unsigned char len);

/* 主循环可在空闲时直接组帧，组完后立即调用 UartTrySend；中间不能调用其他发送接口。 */
unsigned char *UartIdleTxBuffer(void);

// 最近一次启动 UART 发送的 tick：性能统计帧据此错开六轴帧的发送窗口
extern volatile u32 g_uart_tx_start_tick;

//*******************************************************************
//*******************************************************************
//extern volatile unsigned char Uart_send_cmdBak;
//extern volatile unsigned char Uart_send_KeyBak;
extern unsigned char UartTestBuff[10];

extern volatile unsigned char Waiting_Uart_Cnt;
extern volatile unsigned char g_WaitUartBack;
extern unsigned char NoRcvTmCnt;
extern volatile unsigned char utx_Packet_no;

//*******************************************************************
//*******************************************************************
//void SetUrx_gpio_wakeup(void);

void user_uart_init(void);
void user_uart_send(unsigned char *data,unsigned int len);
//void Uart_Send_Ctrl_Data(void);	//10mS loop
//void Uart_Send_Off_Cmd(void);
//void Uart_Send_On_Cmd(void);
void clear_Uart_Rcvbuffer(void);
//void Check_Uack_tmOver(void);

void UartPrintData(u32 PrintDat);

void UartDbgSend(unsigned char *dat, unsigned char len);


void Uart_irq_handler(void);
//*******************************************************************
#endif /* VENDOR_ROBIN_24G_DEMO_USERUART_H_ */
//*******************************************************************

