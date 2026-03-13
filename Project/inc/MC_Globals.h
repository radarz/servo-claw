/******************** (C) COPYRIGHT 2008 STMicroelectronics ********************
* File Name          : MC_Globals.h
* Author             : IMS Systems Lab  
* Date First Issued  : 21/11/07
* Description        : This file contains the declarations of the exported 
*                      variables of module "MC_globals.c".
********************************************************************************
* History:
* 21/11/07 v1.0
* 29/05/08 v2.0
********************************************************************************
* THE PRESENT SOFTWARE WHICH IS FOR GUIDANCE ONLY AIMS AT PROVIDING CUSTOMERS
* WITH CODING INFORMATION REGARDING THEIR PRODUCTS IN ORDER FOR THEM TO SAVE TIME.
* AS A RESULT, STMICROELECTRONICS SHALL NOT BE HELD LIABLE FOR ANY DIRECT,
* INDIRECT OR CONSEQUENTIAL DAMAGES WITH RESPECT TO ANY CLAIMS ARISING FROM THE
* CONTENT OF SUCH SOFTWARE AND/OR THE USE MADE BY CUSTOMERS OF THE CODING
* INFORMATION CONTAINED HEREIN IN CONNECTION WITH THEIR PRODUCTS.
*
* THIS SOURCE CODE IS PROTECTED BY A LICENSE.
* FOR MORE INFORMATION PLEASE CAREFULLY READ THE LICENSE AGREEMENT FILE LOCATED
* IN THE ROOT DIRECTORY OF THIS FIRMWARE PACKAGE.
*******************************************************************************/
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MC_GLOBALS_H
#define __MC_GLOBALS_H
/* Includes ------------------------------------------------------------------*/

//#include "stm32f10x_lib.h"
#include "MC_type.h"
#include "MC_Externs.h"

/* Exported types ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Exported variables --------------------------------------------------------*/

#define MB_Uart_Bot 115200      //dyl
#define MB_TIM_PERIOD ((84000000/MB_Uart_Bot)*11*3.5)/6         //dyl

#define UART3_READ() GPIOB->BSRRH = GPIO_Pin_0   //dyl
#define UART3_SEND() GPIOB->BSRRL = GPIO_Pin_0

/* Exported macro ------------------------------------------------------------*/
/* Exported functions ------------------------------------------------------- */
#endif /* __MC_GLOBALS_H */

/******************* (C) COPYRIGHT 2008 STMicroelectronics *****END OF FILE****/

/* Private typedef -----------------------------------------------------------*/

typedef signed long long s64;
/* Private define ------------------------------------------------------------*/
/////////////////////////////端口定义//////////////////////////////
/*#define HALL_PORT (GPIOC->IDR >> 13)
#define DEBUG_PORT (GPIOC->IDR & BIT14)
#define BRAKE_PORT (GPIOA->IDR & BIT1)*/

#define SPI1_RX_DMA_STREAM DMA2_Stream0
#define SPI1_TX_DMA_STREAM DMA2_Stream3
#define SPI1_BUFFERSIZE 2
#define SPI1_TX_DMA_CHANNEL DMA_Channel_3
#define SPI1_RX_DMA_CHANNEL DMA_Channel_3

#define SPI3_RX_DMA_STREAM DMA1_Stream2
#define SPI3_TX_DMA_STREAM DMA1_Stream5
#define SPI3_BUFFERSIZE 2
#define SPI3_TX_DMA_CHANNEL DMA_Channel_0
#define SPI3_RX_DMA_CHANNEL DMA_Channel_0

#define TEST_REDUCER_PORT (GPIOC->IDR & BIT4)

#define TEST_REDUCER_LAMP_ON() GPIOB->BSRRL = GPIO_Pin_6
#define TEST_REDUCER_LAMP_OFF() GPIOB->BSRRH = GPIO_Pin_6

#define DO_ON() GPIOB->BSRRL = GPIO_Pin_7
#define DO_OFF() GPIOB->BSRRH = GPIO_Pin_7

#define BRAKE_R()       {GPIOA->BSRRH = GPIO_Pin_11;GPIOC->BSRRL = GPIO_Pin_9;}
#define BRAKE_F()       {GPIOA->BSRRL = GPIO_Pin_11;GPIOC->BSRRH = GPIO_Pin_9;}
#define BRAKE_DIS()     {GPIOA->BSRRH = GPIO_Pin_11;GPIOC->BSRRH = GPIO_Pin_9;}

#define JOINT_BRAKE_OFF_L1()   TIM3->CCR1 = 900//  900//3V     2500//9V
#define JOINT_BRAKE_OFF_L2()   TIM3->CCR1 = 700//  700//2.3V   1500//7V
#define JOINT_BRAKE_ON()       TIM3->CCR1 = 0

#define MCODER_READ_START()  GPIOA->BSRRH = GPIO_Pin_15
#define MCODER_READ_END()  GPIOA->BSRRL = GPIO_Pin_15

#define JCODER_READ_START()  GPIOA->BSRRH = GPIO_Pin_4
#define JCODER_READ_END()  GPIOA->BSRRL = GPIO_Pin_4

#define CURRENT_RATIO 1000//190//228//190 //1A = 250
#define MOTOR_STOP_CURRENT_A 4
#define CURRENT_ADJ_INI_A 75//70//85
#define CURRENT_MAX_FLUX_A 25//60//70
#define CURRENT_MAX_FLUX_MAX_A CURRENT_ADJ_INI_A

#if(ICS2_SENSOR == 1200)
#define VOLTAGE_RATIO 451.6892
#else
#define VOLTAGE_RATIO 410.6266
#endif

#define STEP_CYCLE_TIME 4//ms
#define MOTOR_STOP_TIME 2000//ms
#define MOTOR_STOP_CD_TIME 1000//ms
#define MOTOR_STOP_CONST (u16)(MOTOR_STOP_TIME/STEP_CYCLE_TIME)
#define MOTOR_STOP_CD_CONST (u16)(MOTOR_STOP_CD_TIME/STEP_CYCLE_TIME)
#define MOTOR_STOP_CURRENT (u16)(CURRENT_RATIO*MOTOR_STOP_CURRENT_A)
#define CURRENT_ADJ_INI (u16)(CURRENT_RATIO*CURRENT_ADJ_INI_A)
#define CURRENT_V_ADD_STEP 200
#define VOLTAGE_LOW_ADD_COUNT 5
#define VOLTAGE_NORMAL_ADD_COUNT 32
#define CURRENT_V_SUB_STEP 600//20000
#define VOLTAGE_LOW_SUB_COUNT 5//200

//#define PWM_PERIOD  2250
/* Private macro -------------------------------------------------------------*/

/* Private function prototypes -----------------------------------------------*/

/////////////////////////////功能宏定义//////////////////////////////
#define ADC1_DR_Address    ((uint32_t)0x4001244C)
#define DELAY_COUNT    0x3FFFF
#ifdef STM32F10X_LD
#define FLASH_PAGE_SIZE    ((uint16_t)0x400)
#elif defined STM32F10X_MD
#define FLASH_PAGE_SIZE    ((uint16_t)0x400)
#elif defined STM32F10X_HD
#define FLASH_PAGE_SIZE    ((uint16_t)0x800)
#elif defined STM32F10X_CL
#define FLASH_PAGE_SIZE    ((uint16_t)0x800)  
#endif /* STM32F10X_LD */

#define Mem_StartAddr  ((u32)0x080E0000)
#define Mem_EndAddr    ((u32)0x080FFFFF)

#define Sn_StartAddr  ((u32)0x080C0000)
#define Sn_EndAddr    ((u32)0x080DFFFF)

#define Encoder_StartAddr  ((u32)0x080A0000)
#define Encoder_EndAddr    ((u32)0x080BFFFF)

#define Log_StartAddr  ((u32)0x080A0000)
#define Log_EndAddr    ((u32)0x080BFFFF)

#define USER_ID_ADDR0  ((uint32_t)(0x1FFFF7E8)    
#define USER_ID_ADDR1  ((uint32_t)(0x1FFFF7E8 + 2) 

#define USER_ID_ADDR2  ((uint32_t)(0x1FFFF7E8 + 4) 
#define USER_ID_ADDR3  ((uint32_t)(0x1FFFF7E8 + 8) 

#define BIT0			0x0001
#define BIT1			0x0002
#define BIT2			0x0004
#define BIT3			0x0008
#define BIT4			0x0010
#define BIT5			0x0020
#define BIT6			0x0040
#define BIT7			0x0080
#define BIT8			0x0100
#define BIT9			0x0200
#define BIT10			0x0400
#define BIT11			0x0800
#define BIT12			0x1000
#define BIT13			0x2000
#define BIT14			0x4000
#define BIT15			0x8000

#define TIM_OCMode_ForceLow                 (0x0040)// ((uint16_t)0x0040)
#define TIM_OCMode_ForecHigh                (0x0050)//((uint16_t)0x0050)

#define V_PWM() {TIM1->CCMR1 = (TIM1->CCMR1 | 0x6000) & 0xEFFF; TIM1->CCER &= 0xFFBF;}
#define U_PWM() {TIM1->CCMR2 = (TIM1->CCMR2 | 0x0060) & 0xFFEF; TIM1->CCER &= 0xFBFF;}
#define W_PWM() {TIM1->CCMR1 = (TIM1->CCMR1 | 0x0060) & 0xFFEF; TIM1->CCER &= 0xFFFB;}

#define V_DE() {TIM1->CCMR1 = (TIM1->CCMR1 | 0x4000) & 0xCFFF; TIM1->CCER &= 0xFFBF;}
#define U_DE() {TIM1->CCMR2 = (TIM1->CCMR2 | 0x0040) & 0xFFCF; TIM1->CCER &= 0xFBFF;}
#define W_DE() {TIM1->CCMR1 = (TIM1->CCMR1 | 0x0040) & 0xFFCF; TIM1->CCER &= 0xFFFB;}

#define V_AD() {TIM1->CCMR1 = (TIM1->CCMR1 | 0x4000) & 0xCFFF; TIM1->CCER |= 0x0040;}
#define U_AD() {TIM1->CCMR2 = (TIM1->CCMR2 | 0x0040) & 0xFFCF; TIM1->CCER |= 0x0400;}
#define W_AD() {TIM1->CCMR1 = (TIM1->CCMR1 | 0x0040) & 0xFFCF; TIM1->CCER |= 0x0004;}

#define W_C() {ADC1->SQR3 = ((ADC1->SQR3 | 0x0007) & 0x0007);}
#define V_C() {ADC1->SQR3 = ((ADC1->SQR3 | 0x0008) & 0x0008);}
#define U_C() {ADC1->SQR3 = ((ADC1->SQR3 | 0x0009) & 0x0009);}

#define PWM_FLASH() {TIM1->CCMR1 &= 0x8000; TIM1->CCMR2 &= 0x0080; TIM1->CCMR2 &= 0x0008; TIM1->EGR |= 0x0020;}

#define DI()  {__set_PRIMASK(1);}
#define EI()  {__set_PRIMASK(0);}

extern u8 uart3_read_flag;//dyl
extern u8 send_buf1[20];//dyl
