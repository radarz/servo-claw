/**
  ******************************************************************************
  * @file    can_driver.h
  * $Author: wdluo $
  * $Revision: 17 $
  * $Date:: 2012-07-06 11:16:48 +0800 #$
  * @brief   CAN总线收发函数.
  ******************************************************************************
  * @attention
  *
  *<h3><center>&copy; Copyright 2009-2012, ViewTool</center>
  *<center><a href="http:\\www.viewtool.com">http://www.viewtool.com</a></center>
  *<center>All Rights Reserved</center></h3>
  * 
  ******************************************************************************
  */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __CAN_DRIVER_H
#define __CAN_DRIVER_H
/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx.h"

/* Functions -----------------------------------------------------------------*/
uint8_t CAN_WriteData(CanTxMsg *TxMessage);
uint16_t Read_CAN_Address(void);
void CAN_Address_GPIO_Config(void);

uint32_t CAN_GetBaudRateNum(uint32_t BaudRate);
void CAN_GPIO_Configuration(void);
void CAN_NVIC_Configuration(void);
void CAN_ConfigFilter(uint8_t FilterNumber,uint16_t can_addr);
void CAN1_RX0_IRQHandler(void);

extern volatile uint8_t CAN1_CanRxMsgFlag;
extern CanRxMsg CAN1_RxMessage;

#endif /*__CAN_H */

/***********************************文件结束***********************************/
