#include "bsp_usart.h"
#include "stm32f4xx_hal.h"
#include "user_uart.h"    //串口舵机
#include "QR_code.h"    //扫码
#include "app_config.h"
#include "tuner.h"
#include "maixcam.h"    //摄像头
#include "radar_v6.h"   //雷达
#include "DFCom.h"      //USART6 / DCar


extern UART_HandleTypeDef huart1;
//extern UART_HandleTypeDef huart5;
//extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;
extern UART_HandleTypeDef huart4;

extern uint8_t rc1;//接收中断缓存  串口舵机  环缓

uint8_t RXbuf1, RXbuf2; // MaixCam 和 ADL625 的单字节接收缓存。

/**
  * @brief UART重定向
  * @param 
  * @retval 无
  */

//int fputc(int ch, FILE *fp)
//{
//  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 0xffff);
//  return ch;
//}
// 
//int fgetc(FILE *fp)
//{
//  uint8_t ch = 0;
//  HAL_UART_Receive(&huart1, &ch, 1, 0xffff);
//  return ch;
//}

/**
  * @brief UART 初始化 
  * @param huart: UART handle
  * @retval 无
  */

void uart_init_User()
{
	
	HAL_UART_Receive_IT(&huart1,&RXbuf1,1);           //摄像头 		--普通中端
	HAL_UART_Receive_IT(&huart2,&RXbuf2,1);           //扫码模块  --普通中端
	/* DCar 循环 DMA 接收由 DFCom_Init() 启动，USART6 不使用单字节接收中断。 */
}

/**
  * @brief UART的单个或多个字节发送函数
  * @param huart: UART handle  TXBuf   size
  * @retval 无
  */

void UART_SendbyteOne(UART_HandleTypeDef *huart,uint8_t *txbuf,uint16_t size)
{
	HAL_UART_Transmit(huart,txbuf,size,0xff);
}

/**
  * @brief UART的字符串发送函数
  * @param huart: UART handle  str
  * @retval 无
  */
void Usart_SendString(UART_HandleTypeDef *huart,uint8_t *str)
{
	unsigned int k=0;
  do 
  {
      HAL_UART_Transmit(huart,(uint8_t *)(str + k) ,1,1000);
      k++;
  } while(*(str + k)!='\0');
}

/************************   串口中断     ***************************/
int a=0,b=0,c=0,d=0,e=0;

//接收中断
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart6) DFCom_OnRxComplete();
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart6) DFCom_OnUartError();
    if (huart == &huart1) Maixcam_OnError();
    if (huart == &huart5) Tune_RadioError();
}
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart6) DFCom_OnTxComplete();
    if (huart == &huart5) Tune_RadioSent();
}
