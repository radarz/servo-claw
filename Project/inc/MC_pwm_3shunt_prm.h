/******************** (C) COPYRIGHT 2008 STMicroelectronics ********************
* File Name          : MC_pwm_3shunt_prm.h
* Author             : FOCSDK development tool ver. 3.0.0
* Creation date      : Sat Jun 11 14:22:46 2011
* Description        : Contains the list of project specific parameters related
*                      to the three-shunt current reading.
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
#ifndef __MC_PWM_3SHUNT_PRM_H
#define __MC_PWM_3SHUNT_PRM_H

/////////////////////// PWM Peripheral Input clock ////////////////////////////
#define CKTIM	((u32)168000000uL) 	/* Silicon running at 72MHz Resolution: 1Hz */

////////////////////// PWM Frequency ///////////////////////////////////

/****	 Pattern type is center aligned  ****/

	#define PWM_PRSC ((u8)1)

        /* Resolution: 1Hz */                            
	#define PWM_PERIOD ((u16) (CKTIM / (u32)(2 * PWM_FREQ *(PWM_PRSC+1)))) 
        
////////////////////////////// Deadtime Value /////////////////////////////////
	#define DEADTIME  (u16)((unsigned long long)CKTIM/2 \
          *(unsigned long long)DEADTIME_NS/1000000000uL) 

///////////////////////////// Current reading parameters //////////////////////

#ifdef F18D_1D0
#define PHASE_A_ADC_CHANNEL     ADC_Channel_13  //YOF
#define PHASE_A_GPIO_PORT       GPIOC
#define PHASE_A_GPIO_PIN        GPIO_Pin_3

#define PHASE_B_ADC_CHANNEL     ADC_Channel_11
#define PHASE_B_GPIO_PORT       GPIOC
#define PHASE_B_GPIO_PIN        GPIO_Pin_1

#define PHASE_C_ADC_CHANNEL     ADC_Channel_12
#define PHASE_C_GPIO_PORT       GPIOC
#define PHASE_C_GPIO_PIN        GPIO_Pin_2
#endif

#ifdef FGJ_1D1
#define PHASE_A_ADC_CHANNEL     ADC_Channel_12  //YOF
#define PHASE_A_GPIO_PORT       GPIOC
#define PHASE_A_GPIO_PIN        GPIO_Pin_2

#define PHASE_B_ADC_CHANNEL     ADC_Channel_11
#define PHASE_B_GPIO_PORT       GPIOC
#define PHASE_B_GPIO_PIN        GPIO_Pin_1

#define PHASE_C_ADC_CHANNEL     ADC_Channel_13
#define PHASE_C_GPIO_PORT       GPIOC
#define PHASE_C_GPIO_PIN        GPIO_Pin_3
#endif

#ifdef FKD_1D3
#define PHASE_A_ADC_CHANNEL     ADC_Channel_12  //YOF
#define PHASE_A_GPIO_PORT       GPIOC
#define PHASE_A_GPIO_PIN        GPIO_Pin_2

#define PHASE_B_ADC_CHANNEL     ADC_Channel_9
#define PHASE_B_GPIO_PORT       GPIOB
#define PHASE_B_GPIO_PIN        GPIO_Pin_1

#define PHASE_C_ADC_CHANNEL     ADC_Channel_8
#define PHASE_C_GPIO_PORT       GPIOB
#define PHASE_C_GPIO_PIN        GPIO_Pin_0
#endif

//#define SAMPLING_TIME_NS   357  //357ns//tbm
//#define SAMPLING_TIME_NS   643  //643ns
//#define SAMPLING_TIME_NS  952  //952ns
#define SAMPLING_TIME_NS  1619  //1.619us

/*
PCLK2 = HCLK / 2
下面选择的是2分频
ADCCLK = PCLK2 /2 = HCLK / 4 = 168 / 4 = 42M
ADC采样频率： Sampling Time + Conversion Time = x + 12 cycles

*/
#if (SAMPLING_TIME_NS == 357)//tbm
#define SAMPLING_TIME_CK  ADC_SampleTime_3Cycles
#elif (SAMPLING_TIME_NS == 643)
#define SAMPLING_TIME_CK  ADC_SampleTime_15Cycles
#elif (SAMPLING_TIME_NS == 952)
#define SAMPLING_TIME_CK  ADC_SampleTime_28Cycles
#elif (SAMPLING_TIME_NS == 1619)
#define SAMPLING_TIME_CK  ADC_SampleTime_56Cycles
#else
#warning "Sampling time is not a possible value"
#endif

#define TNOISE_NS 2000
#define TRISE_NS 2000

#define SAMPLING_TIME (u16)(((u16)(SAMPLING_TIME_NS) * 84uL)/1000uL) 
#define TNOISE (u16)((((u16)(TNOISE_NS)) * 84uL)/1000uL)
#define TRISE (u16)((((u16)(TRISE_NS)) * 84uL)/1000uL)
#define TDEAD (u16)((DEADTIME_NS * 84uL)/1000uL)

#if (TNOISE_NS > TRISE_NS)
  #define MAX_TNTR_NS TNOISE_NS
#else
  #define MAX_TNTR_NS TRISE_NS
#endif

#define TW_AFTER ((u16)(((DEADTIME_NS+MAX_TNTR_NS)*84ul)/1000ul))
#define TW_BEFORE (((u16)(((((u16)(SAMPLING_TIME_NS)))*84ul)/1000ul))+1)

/////////////////  Power Stage management Conversions setting ////////////////////////

/*#define TEMP_FDBK_CHANNEL                 ADC_Channel_10
#define TEMP_FDBK_CHANNEL_GPIO_PORT       GPIOC
#define TEMP_FDBK_CHANNEL_GPIO_PIN        GPIO_Pin_0

#define BUS_VOLT_FDBK_CHANNEL             ADC_Channel_3
#define BUS_VOLT_FDBK_CHANNEL_GPIO_PORT   GPIOA
#define BUS_VOLT_FDBK_CHANNEL_GPIO_PIN    GPIO_Pin_3*/

#ifdef F18D_1D0
#define ADC1_2_CHANNEL_GPIO_CLK           RCC_AHB1Periph_GPIOC

#define TEMP_FDBK_CHANNEL                 ADC_Channel_0  //YOF  //tim2_remap
#define TEMP_FDBK_CHANNEL_GPIO_PORT       GPIOA
#define TEMP_FDBK_CHANNEL_GPIO_PIN        GPIO_Pin_0

#define BUS_VOLT_FDBK_CHANNEL             ADC_Channel_3
#define BUS_VOLT_FDBK_CHANNEL_GPIO_PORT   GPIOA
#define BUS_VOLT_FDBK_CHANNEL_GPIO_PIN    GPIO_Pin_3

#define HANDLE_CHANNEL                    ADC_Channel_14
#define HANDLE_CHANNEL_GPIO_PORT          GPIOC
#define HANDLE_CHANNEL_GPIO_PIN           GPIO_Pin_4

#define CURRENT_CHANNEL                  ADC_Channel_4
#define CURRENT_CHANNEL_GPIO_PORT        GPIOA
#define CURRENT_CHANNEL_GPIO_PIN         GPIO_Pin_4

#define C_TEMP_CHANNEL                    ADC_Channel_10  //YOF  //tim2_remap
#define C_TEMP_CHANNEL_GPIO_PORT          GPIOC
#define C_TEMP_CHANNEL_GPIO_PIN           GPIO_Pin_0

#define M_TEMP_CHANNEL                    ADC_Channel_4  //YOF  //tim2_remap
#define M_TEMP_CHANNEL_GPIO_PORT          GPIOA
#define M_TEMP_CHANNEL_GPIO_PIN           GPIO_Pin_4
#endif

#ifdef FGJ_1D1
#define ADC1_2_CHANNEL_GPIO_CLK           RCC_AHB1Periph_GPIOC

#define TEMP_FDBK_CHANNEL                 ADC_Channel_0  //YOF  //tim2_remap
#define TEMP_FDBK_CHANNEL_GPIO_PORT       GPIOA
#define TEMP_FDBK_CHANNEL_GPIO_PIN        GPIO_Pin_0

#define BUS_VOLT_FDBK_CHANNEL             ADC_Channel_3
#define BUS_VOLT_FDBK_CHANNEL_GPIO_PORT   GPIOA
#define BUS_VOLT_FDBK_CHANNEL_GPIO_PIN    GPIO_Pin_3

#define HANDLE_CHANNEL                    ADC_Channel_14
#define HANDLE_CHANNEL_GPIO_PORT          GPIOC
#define HANDLE_CHANNEL_GPIO_PIN           GPIO_Pin_4

#define CURRENT_CHANNEL                  ADC_Channel_4
#define CURRENT_CHANNEL_GPIO_PORT        GPIOA
#define CURRENT_CHANNEL_GPIO_PIN         GPIO_Pin_4

#define C_TEMP_CHANNEL                    ADC_Channel_0  //YOF  //tim2_remap
#define C_TEMP_CHANNEL_GPIO_PORT          GPIOA
#define C_TEMP_CHANNEL_GPIO_PIN           GPIO_Pin_0

#define M_TEMP_CHANNEL                    ADC_Channel_4  //YOF  //tim2_remap
#define M_TEMP_CHANNEL_GPIO_PORT          GPIOA
#define M_TEMP_CHANNEL_GPIO_PIN           GPIO_Pin_4
#endif

#ifdef FKD_1D3
#define ADC1_2_CHANNEL_GPIO_CLK           RCC_AHB1Periph_GPIOC

#define TEMP_FDBK_CHANNEL                 ADC_Channel_0  //YOF  //tim2_remap
#define TEMP_FDBK_CHANNEL_GPIO_PORT       GPIOA
#define TEMP_FDBK_CHANNEL_GPIO_PIN        GPIO_Pin_0

#define BUS_VOLT_FDBK_CHANNEL             ADC_Channel_3
#define BUS_VOLT_FDBK_CHANNEL_GPIO_PORT   GPIOA
#define BUS_VOLT_FDBK_CHANNEL_GPIO_PIN    GPIO_Pin_3

#define HANDLE_CHANNEL                    ADC_Channel_14
#define HANDLE_CHANNEL_GPIO_PORT          GPIOC
#define HANDLE_CHANNEL_GPIO_PIN           GPIO_Pin_4

#define CURRENT_CHANNEL                  ADC_Channel_15
#define CURRENT_CHANNEL_GPIO_PORT        GPIOC
#define CURRENT_CHANNEL_GPIO_PIN         GPIO_Pin_5

#define C_TEMP_CHANNEL                    ADC_Channel_0  //YOF  //tim2_remap
#define C_TEMP_CHANNEL_GPIO_PORT          GPIOA
#define C_TEMP_CHANNEL_GPIO_PIN           GPIO_Pin_0

#define M_TEMP_CHANNEL                    ADC_Channel_4  //YOF  //tim2_remap
#define M_TEMP_CHANNEL_GPIO_PORT          GPIOA
#define M_TEMP_CHANNEL_GPIO_PIN           GPIO_Pin_4
#endif


#endif  /*__MC_PWM_3SHUNT_PRM_H*/
/******************* (C) COPYRIGHT 2008 STMicroelectronics *****END OF FILE****/
