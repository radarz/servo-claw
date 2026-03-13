/*
 * FreeModbus Libary: BARE Port
 * Copyright (C) 2006 Christian Walter <wolti@sil.at>
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
 *
 * File: $Id: porttimer.c,v 1.1 2006/08/22 21:35:13 wolti Exp $
 */
//dyl    #include "stm32f10x_lib.h"
#include "stm32f10x_MClib.h"
#include "MC_Globals.h"

/* ----------------------- Platform includes --------------------------------*/
#include "port.h"

/* ----------------------- Modbus includes ----------------------------------*/
#include "mb.h"
#include "mbport.h"


/* ----------------------- static functions ---------------------------------*/
//static void prvvTIMERExpiredISR( void );//mbus

/* ----------------------- Start implementation -----------------------------*/
BOOL
xMBPortTimersInit( USHORT usTim1Timerout50us )//mbus
{
  TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
  NVIC_InitTypeDef NVIC_InitStructure;
  
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
  
  NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
  NVIC_InitStructure.NVIC_IRQChannel = TIM4_IRQn;
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3;
  NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;	
  NVIC_Init(&NVIC_InitStructure);
  
  TIM_DeInit(TIM4);
  
//#define MB_TIM_PERIOD ((84000000/MB_Uart_Bot)*11*3.5)/6
  TIM_TimeBaseStructure.TIM_Period = MB_TIM_PERIOD;
  TIM_TimeBaseStructure.TIM_Prescaler = 5;      //·ÖÆµÏµÊý	
  TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
  TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
  TIM_TimeBaseInit(TIM4, &TIM_TimeBaseStructure);

  TIM_Cmd(TIM4, ENABLE);
  return TRUE;  
}


void
vMBPortTimersEnable(  )
{//mbus
    /* Enable the timer with the timeout passed to xMBPortTimersInit( ) */
//  TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
//  TIM_SetCounter(TIM3, 0);
//  //TIM_Cmd(TIM2, ENABLE);
//  TIM_ITConfig(TIM3, TIM_IT_Update, ENABLE);
 
//dyl
  TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
  TIM_SetCounter(TIM4, 0);
  //TIM_Cmd(TIM2, ENABLE);
  TIM_ITConfig(TIM4, TIM_IT_Update, ENABLE);
}

void
vMBPortTimersDisable(  )
{//mbus
    /* Disable any pending timers. */
//  TIM_SetCounter(TIM3, 0);
//  //TIM_Cmd(TIM2, DISABLE);
//  TIM_ITConfig(TIM3, TIM_IT_Update, DISABLE);
  
//dyl
  TIM_SetCounter(TIM4, 0);
  //TIM_Cmd(TIM2, DISABLE);
  TIM_ITConfig(TIM4, TIM_IT_Update, DISABLE);
}

/* Create an ISR which is called whenever the timer has expired. This function
 * must then call pxMBPortCBTimerExpired( ) to notify the protocol stack that
 * the timer has expired.
 */
//static void prvvTIMERExpiredISR( void )//mbus
void
TIMERExpiredISR( void )
{
    ( void )pxMBPortCBTimerExpired(  );
}

