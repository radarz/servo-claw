/******************** (C) COPYRIGHT 2008 STMicroelectronics ********************
* File Name          : STM32x_svpwm_3shunt.c
* Author             : IMS Systems Lab
* Date First Issued  : 28/11/07
* Description        : 3 shunt resistors current reading module
********************************************************************************
* History:
* 28/11/07 v1.0
* 29/05/08 v2.0
* 03/07/08 v2.0.1
* 09/07/08 v2.0.2
* 11/07/08 v2.0.3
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

#include "STM32F10x_MCconf.h"

#ifdef THREE_SHUNT

/* Includes-------------------------------------------------------------------*/
//#include "stm32f10x_lib.h"
#include "stm32f10x_svpwm_3shunt.h"
#include "MC_Globals.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/

#define NB_CONVERSIONS 16

#define SQRT_3		1.732051
#define T		    (PWM_PERIOD * 4)
#define T_SQRT3     (u16)(T * SQRT_3)

#define SECTOR_1	(u32)1
#define SECTOR_2	(u32)2
#define SECTOR_3	(u32)3
#define SECTOR_4	(u32)4
#define SECTOR_5	(u32)5
#define SECTOR_6	(u32)6

/*
#define PHASE_A_ADC_CHANNEL     ADC_Channel_11
#define PHASE_B_ADC_CHANNEL     ADC_Channel_12
#define PHASE_C_ADC_CHANNEL     ADC_Channel_13
*/

#ifdef F18D_1D0
#define PHASE_A_ADC_CHANNEL     ADC_Channel_13 //YOF
#define PHASE_B_ADC_CHANNEL     ADC_Channel_11
#define PHASE_C_ADC_CHANNEL     ADC_Channel_12
#endif

#ifdef FGJ_1D1
#define PHASE_A_ADC_CHANNEL     ADC_Channel_12 //YOF
#define PHASE_B_ADC_CHANNEL     ADC_Channel_11
#define PHASE_C_ADC_CHANNEL     ADC_Channel_13
#endif

#ifdef FKD_1D3
#define PHASE_A_ADC_CHANNEL     ADC_Channel_12 //YOF
#define PHASE_B_ADC_CHANNEL     ADC_Channel_9
#define PHASE_C_ADC_CHANNEL     ADC_Channel_8
#endif


//YPF
// Setting for sampling of VBUS and Temp after currents sampling
/*#define PHASE_A_MSK       (u32)((u32)(PHASE_A_ADC_CHANNEL))
#define PHASE_B_MSK       (u32)((u32)(PHASE_B_ADC_CHANNEL))
#define PHASE_C_MSK       (u32)((u32)(PHASE_C_ADC_CHANNEL))*/

// Settings for current sampling only
#define PHASE_A_MSK       (u32)((u32)(PHASE_A_ADC_CHANNEL) << 15)
#define PHASE_B_MSK       (u32)((u32)(PHASE_B_ADC_CHANNEL) << 15)
#define PHASE_C_MSK       (u32)((u32)(PHASE_C_ADC_CHANNEL) << 15)

// Setting for sampling of VBUS and Temp after currents sampling
/*#define TEMP_FDBK_MSK     (u32)((u32)(TEMP_FDBK_CHANNEL) <<5)
#define BUS_VOLT_FDBK_MSK (u32)((u32)(BUS_VOLT_FDBK_CHANNEL) <<5)

#define HANDLE_MSK     (u32)((u32)(HANDLE_CHANNEL) <<10)
#define CURRENT_MSK (u32)((u32)(CURRENT_CHANNEL) <<10)

#define C_TEMP_MSK     (u32)((u32)(C_TEMP_CHANNEL) <<15)
#define M_TEMP_MSK     (u32)((u32)(M_TEMP_CHANNEL) <<15)*/
// Settings for current sampling only
//#define TEMP_FDBK_MSK     (u32)(0)
//#define BUS_VOLT_FDBK_MSK (u32)(0)

// Setting for sampling of VBUS and Temp after currents sampling
#define SEQUENCE_LENGHT    0x00000001 //YPF

// Settings for current sampling only
//#define SEQUENCE_LENGHT    0x00000000

#define ADC_PRE_EMPTION_PRIORITY 2
#define ADC_SUB_PRIORITY 0

#define BRK_PRE_EMPTION_PRIORITY 0
#define BRK_SUB_PRIORITY 0

#define TIM1_UP_PRE_EMPTION_PRIORITY 1
#define TIM1_UP_SUB_PRIORITY 0

#define LOW_SIDE_POLARITY  TIM_OCIdleState_Reset

#define PWM2_MODE 0
#define PWM1_MODE 1

/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
u8  bSector;  

u16 hPhaseAOffset;
u16 hPhaseBOffset;
u16 hPhaseCOffset;

u8 PWM4Direction=PWM2_MODE;
u8 yyz;

s32 delta_ac;
s32 delta_b;
u16 ia_max_e_angle;
u16 ia_max_e_angle_temp;

u16 ics_error_count;
//u32 yyz_count[2];

/* Private function prototypes -----------------------------------------------*/

void SVPWM_InjectedConvConfig(void);

/*******************************************************************************
* Function Name  : SVPWM_3ShuntInit
* Description    : It initializes PWM and ADC peripherals
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
void SVPWM_3ShuntInit(void)
{ 
  ADC_InitTypeDef ADC_InitStructure;
  ADC_CommonInitTypeDef ADC_CommonInitStructure;
  TIM_TimeBaseInitTypeDef TIM1_TimeBaseStructure;
  TIM_OCInitTypeDef TIM1_OCInitStructure;
  TIM_BDTRInitTypeDef TIM1_BDTRInitStructure;
  NVIC_InitTypeDef NVIC_InitStructure;
  GPIO_InitTypeDef GPIO_InitStructure;

  /* ADC1, ADC2, DMA, GPIO, TIM1 clocks enabling -----------------------------*/
  
//  /* ADCCLK = PCLK2/6 */
//  RCC_ADCCLKConfig(RCC_PCLK2_Div6);
//
//  /* Enable DMA clock */
//  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
//  
//  /* Enable GPIOA, GPIOC, GPIOE, AFIO clocks */
//  /*RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO | RCC_APB2Periph_GPIOA |
//                         RCC_APB2Periph_GPIOC | RCC_APB2Periph_GPIOE, ENABLE);*/  //YOF
//  
//  RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO | RCC_APB2Periph_GPIOA | 
//           RCC_APB2Periph_GPIOB | RCC_APB2Periph_GPIOC, ENABLE);
//  /* Enable ADC1 clock */
//  RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);
//
//  /* Enable ADC2 clock */
//  RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC2, ENABLE); 
//   
//  /* Enable TIM1 clock */
//  RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);
    /* Enable peripheral clocks */
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA|RCC_AHB1Periph_GPIOB|ADC1_2_CHANNEL_GPIO_CLK, ENABLE);//tbm
  //RCC_AHB1PeriphClockCmd( RCC_AHB1Periph_DMA2 , ENABLE);
    /* Enable ADC1 clock */
  RCC_APB2PeriphClockCmd( RCC_APB2Periph_ADC1 , ENABLE);
    /* Enable ADC2 clock */
  RCC_APB2PeriphClockCmd( RCC_APB2Periph_ADC2 , ENABLE);
    /* Enable TIM1 clock */
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);
     
  /* ADC1, ADC2, PWM pins configurations -------------------------------------*/
  
  /****** Configure PC.02,03,04 (ADC Channels [12..14]) as analog input ****/
  
#ifdef F18D_1D0
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0|GPIO_Pin_1|GPIO_Pin_2|GPIO_Pin_3;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AN;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;  
  GPIO_Init(GPIOC, &GPIO_InitStructure);
#endif
  
#ifdef FGJ_1D1
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2|GPIO_Pin_3|GPIO_Pin_4;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AN;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;  
  GPIO_Init(GPIOC, &GPIO_InitStructure);
#endif

#ifdef FKD_1D3
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AN;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;  
  GPIO_Init(GPIOC, &GPIO_InitStructure);
  
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0|GPIO_Pin_1;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AN;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;  
  GPIO_Init(GPIOB, &GPIO_InitStructure);
#endif  
  
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AN;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;  
  GPIO_Init(GPIOA, &GPIO_InitStructure);


  /* TIM1 Peripheral Configuration -------------------------------------------*/
  /* TIM1 Registers reset */
  TIM_DeInit(TIM1);
  TIM_TimeBaseStructInit(&TIM1_TimeBaseStructure);
  /* Time Base configuration */
  TIM1_TimeBaseStructure.TIM_Prescaler = PWM_PRSC;//0x0;//tbm
  TIM1_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_CenterAligned1;
  TIM1_TimeBaseStructure.TIM_Period = PWM_PERIOD;
  TIM1_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV2;
  
  // Initial condition is REP=0 to set the UPDATE only on the underflow
  TIM1_TimeBaseStructure.TIM_RepetitionCounter = 0;//REP_RATE;
  TIM_TimeBaseInit(TIM1, &TIM1_TimeBaseStructure);
  
  TIM_OCStructInit(&TIM1_OCInitStructure);
  /* Channel 1, 2,3 in PWM mode */
  TIM1_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1; 
  TIM1_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable; 
  TIM1_OCInitStructure.TIM_OutputNState = TIM_OutputNState_Enable;                  
  TIM1_OCInitStructure.TIM_Pulse = 0;//0x505; //dummy value
  TIM1_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High; 
  TIM1_OCInitStructure.TIM_OCNPolarity = TIM_OCNPolarity_High;
  TIM1_OCInitStructure.TIM_OCIdleState = TIM_OCIdleState_Reset;
  TIM1_OCInitStructure.TIM_OCNIdleState = TIM_OCNIdleState_Reset;//LOW_SIDE_POLARITY;          
  
  TIM_OC1Init(TIM1, &TIM1_OCInitStructure); 
  TIM_OC2Init(TIM1, &TIM1_OCInitStructure);
  TIM_OC3Init(TIM1, &TIM1_OCInitStructure);
  
  /*Timer1 alternate function full remapping*/  
  //GPIO_PinRemapConfig(GPIO_FullRemap_TIM1,ENABLE);  //YOF
  
  //GPIO_StructInit(&GPIO_InitStructure);
  /* GPIOE Configuration: Channel 1, 1N, 2, 2N, 3, 3N and 4 Output */

  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN ;
  GPIO_Init(GPIOA, &GPIO_InitStructure); 
  
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN ;
  GPIO_Init(GPIOB, &GPIO_InitStructure);   
  
    /* Connect TIM1 pins to AF2 */  
  GPIO_PinAFConfig(GPIOA, GPIO_PinSource8, GPIO_AF_TIM1);
  GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_TIM1); 
  GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_TIM1);
  GPIO_PinAFConfig(GPIOB, GPIO_PinSource13, GPIO_AF_TIM1); 
  GPIO_PinAFConfig(GPIOB, GPIO_PinSource14, GPIO_AF_TIM1); 
  GPIO_PinAFConfig(GPIOB, GPIO_PinSource15, GPIO_AF_TIM1); 
  
  /* Lock GPIOE Pin9 and Pin11 Pin 13 (High sides) */
  //GPIO_PinLockConfig(GPIOE, GPIO_Pin_9 | GPIO_Pin_11 | GPIO_Pin_13);  //YOF

  //GPIO_StructInit(&GPIO_InitStructure); //YOF
  /* GPIOE Configuration: BKIN pin */   
  /*
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
  GPIO_Init(GPIOE, &GPIO_InitStructure);  */
  
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;  
  GPIO_Init(GPIOB, &GPIO_InitStructure);
  
  TIM_OCStructInit(&TIM1_OCInitStructure);
  /* Channel 4 Configuration in OC */
  TIM1_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM2;  
  TIM1_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable; 
  TIM1_OCInitStructure.TIM_OutputNState = TIM_OutputNState_Disable;                  
  TIM1_OCInitStructure.TIM_Pulse = PWM_PERIOD - 1; 
  
  TIM1_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High; 
  TIM1_OCInitStructure.TIM_OCNPolarity = TIM_OCNPolarity_Low;         
  TIM1_OCInitStructure.TIM_OCIdleState = TIM_OCIdleState_Reset;
  TIM1_OCInitStructure.TIM_OCNIdleState = LOW_SIDE_POLARITY;            
  
  TIM_OC4Init(TIM1, &TIM1_OCInitStructure);
  
  /* Enables the TIM1 Preload on CC1 Register */
  TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
  /* Enables the TIM1 Preload on CC2 Register */
  TIM_OC2PreloadConfig(TIM1, TIM_OCPreload_Enable);
  /* Enables the TIM1 Preload on CC3 Register */
  TIM_OC3PreloadConfig(TIM1, TIM_OCPreload_Enable);
  /* Enables the TIM1 Preload on CC4 Register */
  TIM_OC4PreloadConfig(TIM1, TIM_OCPreload_Enable);

  /* Automatic Output enable, Break, dead time and lock configuration*/
  TIM1_BDTRInitStructure.TIM_OSSRState = TIM_OSSRState_Enable;
  TIM1_BDTRInitStructure.TIM_OSSIState = TIM_OSSIState_Enable;
  TIM1_BDTRInitStructure.TIM_LOCKLevel = TIM_LOCKLevel_1; 
  TIM1_BDTRInitStructure.TIM_DeadTime = DEADTIME;
  TIM1_BDTRInitStructure.TIM_Break = TIM_Break_Enable;//tbm
  TIM1_BDTRInitStructure.TIM_BreakPolarity = TIM_BreakPolarity_High;
  TIM1_BDTRInitStructure.TIM_AutomaticOutput = TIM_AutomaticOutput_Disable;

  TIM_BDTRConfig(TIM1, &TIM1_BDTRInitStructure);

  TIM_SelectOutputTrigger(TIM1, TIM_TRGOSource_Update);
  
  TIM_ClearITPendingBit(TIM1, TIM_IT_Break);
  TIM_ITConfig(TIM1, TIM_IT_Break,ENABLE);
  
  /* TIM1 counter enable */
  TIM_Cmd(TIM1, ENABLE);
  
  // Resynch to have the Update evend during Undeflow
  TIM_GenerateEvent(TIM1, TIM_EventSource_Update);
  
  // Clear Update Flag
  TIM_ClearFlag(TIM1, TIM_FLAG_Update);
  
  TIM_ITConfig(TIM1, TIM_IT_Update, DISABLE);
  
  TIM_ITConfig(TIM1, TIM_IT_CC4,DISABLE);
     
  /* ADC1 registers reset ----------------------------------------------------*/
  ADC_DeInit();
  /* ADC2 registers reset ----------------------------------------------------*/
  //ADC_DeInit();
  
  /* ADC Common configuration *************************************************/  
  ADC_CommonInitStructure.ADC_Mode = ADC_DualMode_InjecSimult;
  ADC_CommonInitStructure.ADC_Prescaler = ADC_Prescaler_Div2;
  ADC_CommonInit(&ADC_CommonInitStructure);  
  
  /* DMA mode 3 is used in interleaved mode in 6-bit or 8-bit resolutions */
  ADC_InitStructure.ADC_Resolution = ADC_Resolution_12b;  
  
  /* ADC1 Inject configuration ************************************/
  ADC_InitStructure.ADC_ScanConvMode = ENABLE;
  ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;
  ADC_InitStructure.ADC_ExternalTrigConvEdge = ADC_ExternalTrigConvEdge_None;
  ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Left;
  ADC_InitStructure.ADC_NbrOfConversion = 1;
  ADC_Init(ADC1, &ADC_InitStructure);
  
  /* ADC2 Inject configuration ************************************/
  ADC_InitStructure.ADC_ScanConvMode = ENABLE;
  ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;
  ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConvEdge_None;
  ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Left;
  ADC_InitStructure.ADC_NbrOfConversion = 1;
  ADC_Init(ADC2, &ADC_InitStructure);
  
  /* Enable ADC1 */
  ADC_Cmd(ADC1, ENABLE);
  /* Enable ADC2 */
  ADC_Cmd(ADC2, ENABLE);
  
  SVPWM_3ShuntCurrentReadingCalibration();
  
  /* ADC1 configuration ------------------------------------------------------*/
//  ADC_StructInit(&ADC_InitStructure);//tbm
//  ADC_InitStructure.ADC_Mode = ADC_Mode_RegInjecSimult;
//  ADC_InitStructure.ADC_ScanConvMode = ENABLE;
//  ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;
//  ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
//  ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Left;
//  ADC_InitStructure.ADC_NbrOfChannel = 1;
//  ADC_Init(ADC1, &ADC_InitStructure);
   
  /* ADC2 Configuration ------------------------------------------------------*/
//  ADC_StructInit(&ADC_InitStructure);  //tbm
//  ADC_InitStructure.ADC_ScanConvMode = ENABLE;
//  ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;
//  ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
//  ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Left;
//  ADC_InitStructure.ADC_NbrOfChannel = 1;
//  ADC_Init(ADC2, &ADC_InitStructure);
  
  // Start calibration of ADC1
//  ADC_StartCalibration(ADC1);
//  // Start calibration of ADC2
//  ADC_StartCalibration(ADC2);
//  
//  // Wait for the end of ADCs calibration 
//  while (ADC_GetCalibrationStatus(ADC1) & ADC_GetCalibrationStatus(ADC2))
//  {
//  }
  
//  SVPWM_3ShuntCurrentReadingCalibration();//tbm
//    
  /* ADC2 Injected conversions configuration */
  ADC_InjectedSequencerLengthConfig(ADC2,2);
  
  ADC_InjectedChannelConfig(ADC2, PHASE_C_ADC_CHANNEL, 1, 
                                                      SAMPLING_TIME_CK);
  ADC_InjectedChannelConfig(ADC2, C_TEMP_CHANNEL, 2,
                                                      SAMPLING_TIME_CK);
  /*ADC_InjectedChannelConfig(ADC2, CURRENT_CHANNEL, 3,
                                                      SAMPLING_TIME_CK);
  ADC_InjectedChannelConfig(ADC2, M_TEMP_CHANNEL, 4,
                                                      SAMPLING_TIME_CK);*/
  
//  ADC_RegularChannelConfig(ADC1,BUS_VOLT_FDBK_CHANNEL,1,
//                                                      SAMPLING_TIME_CK);
//  ADC_RegularChannelConfig(ADC2,HANDLE_CHANNEL,1,
//                                                      SAMPLING_TIME_CK);  
  
  ADC_InjectedChannelConfig(ADC1, BUS_VOLT_FDBK_CHANNEL, 
                                                   2, SAMPLING_TIME_CK);
  /*ADC_InjectedChannelConfig(ADC1, CURRENT_CHANNEL, 
                                                   3, SAMPLING_TIME_CK);
  ADC_InjectedChannelConfig(ADC1, C_TEMP_CHANNEL, 4,
                                                      SAMPLING_TIME_CK);*/
  
  ADC_ExternalTrigInjectedConvConfig(ADC1, ADC_ExternalTrigInjecConv_T1_CC4); 
  
//  /* Configure one bit for preemption priority */
  
  NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
  
  //NVIC_StructInit(&NVIC_InitStructure);//tbm
  /* Enable the ADC Interrupt */
  NVIC_InitStructure.NVIC_IRQChannel = ADC_IRQn;
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = ADC_PRE_EMPTION_PRIORITY;
  NVIC_InitStructure.NVIC_IRQChannelSubPriority = ADC_SUB_PRIORITY;
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
  NVIC_Init(&NVIC_InitStructure);
  
  /* Enable the Update Interrupt */
  NVIC_InitStructure.NVIC_IRQChannel = TIM1_UP_TIM10_IRQn;
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = TIM1_UP_PRE_EMPTION_PRIORITY;
  NVIC_InitStructure.NVIC_IRQChannelSubPriority = TIM1_UP_SUB_PRIORITY;
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
  NVIC_Init(&NVIC_InitStructure);
    
  /* Enable the TIM1 BRK Interrupt */
  NVIC_InitStructure.NVIC_IRQChannel = TIM1_BRK_TIM9_IRQn;
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = BRK_PRE_EMPTION_PRIORITY;
  NVIC_InitStructure.NVIC_IRQChannelSubPriority = BRK_SUB_PRIORITY;
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
  NVIC_Init(&NVIC_InitStructure); 
} 


/*******************************************************************************
* Function Name  : SVPWM_3ShuntCurrentReadingCalibration
* Description    : Store zero current converted values for current reading 
                   network offset compensation in case of 3 shunt resistors 
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/

void SVPWM_3ShuntCurrentReadingCalibration(void)//tbm
{
  static u16 bIndex;
  
  /* ADC1 Injected group of conversions end interrupt disabling */
  ADC_ITConfig(ADC1, ADC_IT_JEOC, DISABLE);
  
  hPhaseAOffset=0;
  hPhaseBOffset=0;
  hPhaseCOffset=0;
  
  /* ADC1 Injected conversions trigger is given by software and enabled */ 
  ADC_ExternalTrigInjectedConvConfig(ADC1, ADC_ExternalTrigConvEdge_None);  
  //ADC_ExternalTrigInjectedConvCmd(ADC1,ENABLE); //tbm
  
  /* ADC1 Injected conversions configuration */ 
  ADC_InjectedSequencerLengthConfig(ADC1,3);
  ADC_InjectedChannelConfig(ADC1, PHASE_A_ADC_CHANNEL,1,SAMPLING_TIME_CK);
  ADC_InjectedChannelConfig(ADC1, PHASE_B_ADC_CHANNEL,2,SAMPLING_TIME_CK);
  ADC_InjectedChannelConfig(ADC1, PHASE_C_ADC_CHANNEL,3,SAMPLING_TIME_CK);
  
  /* Clear the ADC1 JEOC pending flag */
  ADC_ClearFlag(ADC1, ADC_FLAG_JEOC);  
  ADC_SoftwareStartInjectedConv(ADC1);
   
  /* ADC Channel used for current reading are read 
     in order to get zero currents ADC values*/ 
  
  for(bIndex=0; bIndex <NB_CONVERSIONS; bIndex++)
  {
    /*TIM1->CCR1 = 0;  //YQF
    TIM1->CCR2 = 0;
    TIM1->CCR3 = 0;
    TIM1->EGR |= 0x0020;
    TIM_CtrlPWMOutputs(TIM1,ENABLE);*/
    while(!ADC_GetFlagStatus(ADC1,ADC_FLAG_JEOC)) { }
    
    hPhaseAOffset += (ADC_GetInjectedConversionValue(ADC1,ADC_InjectedChannel_1)>>3);
    hPhaseBOffset += (ADC_GetInjectedConversionValue(ADC1,ADC_InjectedChannel_2)>>3);
    hPhaseCOffset += (ADC_GetInjectedConversionValue(ADC1,ADC_InjectedChannel_3)>>3);    
        
    /* Clear the ADC1 JEOC pending flag */
    ADC_ClearFlag(ADC1, ADC_FLAG_JEOC);    
    ADC_SoftwareStartInjectedConv(ADC1);
  }
  
  SVPWM_InjectedConvConfig();  
}



/*******************************************************************************
* Function Name  : SVPWM_InjectedConvConfig
* Description    : This function configure ADC1 for 3 shunt current 
*                  reading and temperature and voltage feedbcak after a 
*                  calibration of the three utilized ADC Channels
* Input          : None
* Output         : None
* Return         : None
*******************************************************************************/
void SVPWM_InjectedConvConfig(void) //tbm
{
  /* ADC1 Injected conversions configuration */ 
  ADC_InjectedSequencerLengthConfig(ADC1,2); 
  ADC_InjectedSequencerLengthConfig(ADC2,2);
  
  ADC_InjectedChannelConfig(ADC1, PHASE_A_ADC_CHANNEL, 1, 
                                                      SAMPLING_TIME_CK);
  ADC_InjectedChannelConfig(ADC1, BUS_VOLT_FDBK_CHANNEL, 
                                                   2, SAMPLING_TIME_CK);
  /*ADC_InjectedChannelConfig(ADC1, HANDLE_CHANNEL, 
                                                   3, SAMPLING_TIME_CK);
  ADC_InjectedChannelConfig(ADC1, C_TEMP_CHANNEL, 4,
                                                      SAMPLING_TIME_CK);*/
    
  /* ADC1 Injected conversions trigger is TIM1 TRGO */ 
  ADC_ExternalTrigInjectedConvConfig(ADC1, ADC_ExternalTrigInjecConv_T1_TRGO); 
  
//  ADC_ExternalTrigInjectedConvCmd(ADC2,ENABLE);//tbm
//  
//  ADC_ExternalTrigConvCmd(ADC1,ENABLE);
//  ADC_ExternalTrigConvCmd(ADC2,ENABLE);
  
  ADC_ExternalTrigInjectedConvEdgeConfig(ADC1,ADC_ExternalTrigInjecConvEdge_RisingFalling);
  ADC_ExternalTrigInjectedConvEdgeConfig(ADC2,ADC_ExternalTrigInjecConvEdge_RisingFalling);
  
  /* Bus voltage protection initialization*/                            
  /*ADC_AnalogWatchdogCmd(ADC1,ADC_AnalogWatchdog_SingleInjecEnable);
  ADC_AnalogWatchdogSingleChannelConfig(ADC1,BUS_VOLT_FDBK_CHANNEL);
  ADC_AnalogWatchdogThresholdsConfig(ADC1, OVERVOLTAGE_THRESHOLD>>3,0x00);*/
  
  
  /* ADC1 Injected group of conversions end and Analog Watchdog interrupts
                                                                     enabling */
  //ADC_ITConfig(ADC1, ADC_IT_JEOC | ADC_IT_AWD, ENABLE);
  //ADC_ITConfig(ADC1, ADC_IT_AWD, ENABLE);
}

/*******************************************************************************
* Function Name  : SVPWM_3ShuntGetPhaseCurrentValues
* Description    : This function computes current values of Phase A and Phase B 
*                 in q1.15 format starting from values acquired from the A/D 
*                 Converter peripheral.
* Input          : None
* Output         : Stat_Curr_a_b
* Return         : None
*******************************************************************************/
Curr_Components SVPWM_3ShuntGetPhaseCurrentValues(void)
{
  Curr_Components Local_Stator_Currents;
  s32 wAux;

  switch (stVolLoop.iSector)
   {
   case 1:
   case 3: //Current on Phase C not accessible     
           // Ia = (hPhaseAOffset)-(ADC Channel 11 value)    
            wAux = (s32)(hPhaseAOffset)- ((ADC1->JDR1)<<1); 
            /*if(hPhaseAOffset > ia_max)
            {
              ia_max_e_angle_temp = e_angle_act;
              ia_max = hPhaseAOffset;
            }*/
           //Saturation of Ia 
            if (wAux < S16_MIN)
            {
              Local_Stator_Currents.qI_Component1= S16_MIN;
            }  
            else  if (wAux > S16_MAX)
                  { 
                    Local_Stator_Currents.qI_Component1= S16_MAX;
                  }
                  else
                  {
                    Local_Stator_Currents.qI_Component1= wAux;
                  }
                     
           // Ib = (hPhaseBOffset)-(ADC Channel 12 value)
            wAux = (s32)(hPhaseBOffset)-((ADC2->JDR1)<<1);
           // Saturation of Ib
            if (wAux < S16_MIN)
            {
              Local_Stator_Currents.qI_Component2= S16_MIN;
            }  
            else  if (wAux > S16_MAX)
                  { 
                    Local_Stator_Currents.qI_Component2= S16_MAX;
                  }
                  else
                  {
                    Local_Stator_Currents.qI_Component2= wAux;
                  }
           break;
           
   case 4:
   case 5:  //Current on Phase A not accessible     
            // Ib = (hPhaseBOffset)-(ADC Channel 12 value)
            /*if(bSector == 1)
            {
              if(ia_max != 0)
                ia_max_e_angle = ia_max_e_angle_temp;
              ia_max = 0;
              ia_max_e_angle_temp = 0;
            }*/
            wAux = (s32)(hPhaseBOffset)-((ADC1->JDR1)<<1);
            //Saturation of Ib 
            if (wAux < S16_MIN)
            {
              Local_Stator_Currents.qI_Component2= S16_MIN;
            }  
            else  if (wAux > S16_MAX)
                  { 
                    Local_Stator_Currents.qI_Component2= S16_MAX;
                  }
                  else
                  {
                    Local_Stator_Currents.qI_Component2= wAux;
                  }
            // Ia = -Ic -Ib 
            wAux = ((ADC2->JDR1)<<1)-hPhaseCOffset-
                                            Local_Stator_Currents.qI_Component2;
            //Saturation of Ia
            if (wAux> S16_MAX)
            {
               Local_Stator_Currents.qI_Component1 = S16_MAX;
            }
            else  if (wAux <S16_MIN)
                  {
                   Local_Stator_Currents.qI_Component1 = S16_MIN;
                  }
                  else
                  {  
                    Local_Stator_Currents.qI_Component1 = wAux;
                  }
           break;
           
   case 2:
   case 6:  // Current on Phase B not accessible
            // Ia = (hPhaseAOffset)-(ADC Channel 11 value)     
            wAux = (s32)(hPhaseAOffset)-((ADC1->JDR1)<<1);
            /*if(hPhaseAOffset > ia_max)
            {
              ia_max_e_angle_temp = e_angle_act;
              ia_max = hPhaseAOffset;
            }*/
            //Saturation of Ia 
            if (wAux < S16_MIN)
            {
              Local_Stator_Currents.qI_Component1= S16_MIN;
            }  
            else  if (wAux > S16_MAX)
                  { 
                    Local_Stator_Currents.qI_Component1= S16_MAX;
                  }
                  else
                  {
                    Local_Stator_Currents.qI_Component1= wAux;
                  }
     
            // Ib = -Ic-Ia;
            wAux = ((ADC2->JDR1)<<1) - hPhaseCOffset - 
                                            Local_Stator_Currents.qI_Component1;
            // Saturation of Ib
            if (wAux> S16_MAX)
            {
              Local_Stator_Currents.qI_Component2=S16_MAX;
            }
            else  if (wAux <S16_MIN)
                  {  
                    Local_Stator_Currents.qI_Component2 = S16_MIN;
                  }
                  else  
                  {
                    Local_Stator_Currents.qI_Component2 = wAux;
                  }                     
           break;

   default:
           break;
   } 
   Local_Stator_Currents.qI_Component1 = -Local_Stator_Currents.qI_Component1;
   Local_Stator_Currents.qI_Component2 = -Local_Stator_Currents.qI_Component2;
  return(Local_Stator_Currents); 
}

/*******************************************************************************
* Function Name  : SVPWM_3ShuntCalcDutyCycles
* Description    : Computes duty cycle values corresponding to the input value
		   and configures the AD converter and TIM0 for next period 
		   current reading conversion synchronization
* Input          : Stat_Volt_alfa_beta
* Output         : None
* Return         : None
*******************************************************************************/

void SVPWM_3ShuntCalcDutyCycles (Volt_Components Stat_Volt_Input) //YPF
{
   s32 wX, wY, wZ, wUAlpha, wUBeta;
   u16  hTimePhA=0, hTimePhB=0, hTimePhC=0, hTimePhD=0;
   u16  hDeltaDuty;
    
   wUAlpha = Stat_Volt_Input.qV_Component1 * T_SQRT3 ;
   wUBeta = -(Stat_Volt_Input.qV_Component2 * T);

   wX = wUBeta;
   wY = (wUBeta + wUAlpha)/2;
   wZ = (wUBeta - wUAlpha)/2;
   
  // Sector calculation from wX, wY, wZ
   if (wY<0)
   {
      if (wZ<0)
      {
        bSector = SECTOR_5;
      }
      else // wZ >= 0
        if (wX<=0)
        {
          bSector = SECTOR_4;
        }
        else // wX > 0
        {
          bSector = SECTOR_3;
        }
   }
   else // wY > 0
   {
     if (wZ>=0)
     {
       bSector = SECTOR_2;
     }
     else // wZ < 0
       if (wX<=0)
       {  
         bSector = SECTOR_6;
       }
       else // wX > 0
       {
         bSector = SECTOR_1;
       }
    }
   
   /* Duty cycles computation */
  PWM4Direction=PWM2_MODE;
    
  switch(bSector)
  {  
    case SECTOR_1:
                //hTimePhA = (T/8) + ((((T + wX) - wZ)/2)/131072);
				//hTimePhB = hTimePhA + wZ/131072;
				//hTimePhC = hTimePhB - wX/131072;
                delta_ac = ((((T + wX) - wZ)/2)/131072);
                delta_b = (s32)((((T + wX) + wZ)/2)/131072);

                if(delta_ac > (T/8))
                {
                  delta_b = ((s32)(delta_b*(T/8))/(s32)delta_ac);
                  delta_ac = T/8;
                }
#if(PWM_CP_MODE == 9)
                hTimePhA = (T/8) + delta_ac;
                hTimePhB = (T/8) + delta_b;
                hTimePhC = (T/8) - delta_ac;
#elif(PWM_CP_MODE == 0)
                hTimePhA = delta_ac * 2;
                hTimePhB = delta_ac + delta_b;
                hTimePhC = 0;
#elif(PWM_CP_MODE == 1)
                hTimePhA = delta_ac * 2;
                if(hTimePhA < PWM_MV_CD)
                {
                  hTimePhA += PWM_MV;
                  hTimePhB = delta_ac + delta_b + PWM_MV; 
                  hTimePhC = PWM_MV;
                }
                else
                {
                  hTimePhB = delta_ac + delta_b; 
                  hTimePhC = 0;                  
                }
#elif(PWM_CP_MODE == 2)
                hTimePhA = delta_ac * 2;
                hTimePhB = delta_ac + delta_b;
                hTimePhC = 0;
                
                if(hTimePhB > DT_CP)
                {
                  hTimePhB -= DT_CP;
                  hTimePhA -= DT_CP;
                }
                else
                {
                  hTimePhB = 0;
                  if(hTimePhA > DT_CP)
                    hTimePhA -= DT_CP;
                  else
                    hTimePhA = 0;
                }
#elif(PWM_CP_MODE == 3)
                hTimePhA = delta_ac * 2;
                hTimePhB = delta_ac + delta_b;
                hTimePhC = 0;
                if(hTimePhA > 0)
                  hTimePhA += DT_CP;
                if(hTimePhB > 0)
                  hTimePhB += DT_CP;
                if(hTimePhA > 2250)
                  hTimePhA = 2250;
                if(hTimePhB > 2250)
                  hTimePhB = 2250;
#endif
                /*if(hTimePhA > 2250)
                  hTimePhA = 2250;
                if(hTimePhB > 2250)
                  hTimePhB = 2250;*/
                
                // ADC Syncronization setting value             
                if ((u16)(PWM_PERIOD-hTimePhA) > TW_AFTER)
                {
                  hTimePhD = PWM_PERIOD - 1;
                }
                else
                {
                  hDeltaDuty = (u16)(hTimePhA - hTimePhB);
                  
				  // Definition of crossing point
                  if (hDeltaDuty > (u16)(PWM_PERIOD-hTimePhA)*2) 
                  {
                      hTimePhD = hTimePhA - TW_BEFORE; // Ts before Phase A 
                  }
                  else
                  {
                      hTimePhD = hTimePhA + TW_AFTER; // DT + Tn after Phase A
                     
                    if (hTimePhD >= PWM_PERIOD)
                    {
                      // Trigger of ADC at Falling Edge PWM4
                      // OCR update
                      
                      //Set Polarity of CC4 Low
                      PWM4Direction=PWM1_MODE;
                      
                      hTimePhD = (2 * PWM_PERIOD) - hTimePhD-1;
                    }
                  }
                }
                
//                // ADC_InjectedChannelConfig(ADC1, PHASE_B_CHANNEL,1,
//                //                                    SAMPLING_TIME_CK);               
//                ADC1->JSQR = PHASE_B_MSK + SEQUENCE_LENGHT;
//                //ADC_InjectedChannelConfig(ADC2, PHASE_C_CHANNEL,1,
//                //                                    SAMPLING_TIME_CK);                     
//                ADC2->JSQR = PHASE_C_MSK + SEQUENCE_LENGHT;                                         
                break;
    case SECTOR_2:
                //hTimePhA = (T/8) + ((((T + wY) - wZ)/2)/131072);
				//hTimePhB = hTimePhA + wZ/131072;
				//hTimePhC = hTimePhA - wY/131072;
      
                delta_ac = ((((T + wY) + wZ)/2)/131072);
                delta_b = (s32)((((T + wY) - wZ)/2)/131072);
                if(delta_ac > (T/8))
                {
                  delta_b = ((s32)(delta_b*(T/8))/(s32)delta_ac);
                  delta_ac = T/8;
                }
#if(PWM_CP_MODE == 9)
                hTimePhA = (T/8) + delta_b;
                hTimePhB = (T/8) + delta_ac;
                hTimePhC = (T/8) - delta_ac;
#elif(PWM_CP_MODE == 0)
                hTimePhB = delta_ac * 2;
                hTimePhA = delta_ac + delta_b; 
                hTimePhC = 0;
#elif(PWM_CP_MODE == 1)                
                hTimePhB = delta_ac * 2;
                if(hTimePhB < PWM_MV_CD)
                {
                  hTimePhB += PWM_MV;
                  hTimePhA = delta_ac + delta_b + PWM_MV; 
                  hTimePhC = PWM_MV;
                }
                else
                {
                  hTimePhA = delta_ac + delta_b; 
                  hTimePhC = 0;                  
                }
#elif(PWM_CP_MODE == 2)                
                hTimePhB = delta_ac * 2;
                hTimePhA = delta_ac + delta_b; 
                hTimePhC = 0;
                
                if(hTimePhA > DT_CP)
                {
                  hTimePhB -= DT_CP;
                  hTimePhA -= DT_CP;
                }
                else
                {
                  hTimePhA = 0;
                  if(hTimePhB > DT_CP)
                    hTimePhB -= DT_CP;
                  else
                    hTimePhB = 0;
                }
#elif(PWM_CP_MODE == 3)                
                hTimePhB = delta_ac * 2;
                hTimePhA = delta_ac + delta_b; 
                hTimePhC = 0;
                if(hTimePhB > 0)
                  hTimePhB += DT_CP;
                if(hTimePhA > 0)
                  hTimePhA += DT_CP;
                if(hTimePhB > 2250)
                  hTimePhB = 2250;
                if(hTimePhA > 2250)
                  hTimePhA = 2250;
#endif
                /*if(hTimePhA > 2250)
                  hTimePhA = 2250;
                if(hTimePhB > 2250)
                  hTimePhB = 2250;*/
                // ADC Syncronization setting value
                if ((u16)(PWM_PERIOD-hTimePhB) > TW_AFTER)
                {
                  hTimePhD = PWM_PERIOD - 1;
                }
                else
                {
                  hDeltaDuty = (u16)(hTimePhB - hTimePhA);
                  
                  // Definition of crossing point
                  if (hDeltaDuty > (u16)(PWM_PERIOD-hTimePhB)*2) 
                  {
                    hTimePhD = hTimePhB - TW_BEFORE; // Ts before Phase B 
                  }
                  else
                  {
                    hTimePhD = hTimePhB + TW_AFTER; // DT + Tn after Phase B
                    
                    if (hTimePhD >= PWM_PERIOD)
                    {
                      // Trigger of ADC at Falling Edge PWM4
                      // OCR update
                      
                      //Set Polarity of CC4 Low
                      PWM4Direction=PWM1_MODE;
                      
                      hTimePhD = (2 * PWM_PERIOD) - hTimePhD-1;
                    }
                  }
                }
                
//                //ADC_InjectedChannelConfig(ADC1, PHASE_A_CHANNEL,1,
//                //                                     SAMPLING_TIME_CK);               
//                ADC1->JSQR = PHASE_A_MSK + SEQUENCE_LENGHT;                
//                //ADC_InjectedChannelConfig(ADC2, 
//                //                   PHASE_C_CHANNEL,1,SAMPLING_TIME_CK);                              
//				ADC2->JSQR = PHASE_C_MSK + SEQUENCE_LENGHT;
                break;

    case SECTOR_3:
                //hTimePhA = (T/8) + ((((T - wX) + wY)/2)/131072);
				//hTimePhC = hTimePhA - wY/131072;
				//hTimePhB = hTimePhC + wX/131072;
      
                delta_ac = ((((T + wX) - wY)/2)/131072);
                delta_b = (s32)((((T - wX) - wY)/2)/131072);
                if(delta_ac > (T/8))
                {
                  delta_b = ((s32)(delta_b*(T/8))/(s32)delta_ac);
                  delta_ac = T/8;
                }
#if(PWM_CP_MODE == 9)
                hTimePhA = (T/8) - delta_ac;
                hTimePhC = (T/8) + delta_b;
                hTimePhB = (T/8) + delta_ac;
#elif(PWM_CP_MODE == 0)
                hTimePhB = delta_ac * 2;
                hTimePhC = delta_ac + delta_b; 
                hTimePhA = 0;
#elif(PWM_CP_MODE == 1)
                hTimePhB = delta_ac * 2;
                if(hTimePhB < PWM_MV_CD)
                {
                  hTimePhB += PWM_MV;
                  hTimePhC = delta_ac + delta_b + PWM_MV; 
                  hTimePhA = PWM_MV;
                }
                else
                {
                  hTimePhC = delta_ac + delta_b; 
                  hTimePhA = 0;                  
                }
#elif(PWM_CP_MODE == 2)                
                hTimePhB = delta_ac * 2;
                hTimePhC = delta_ac + delta_b; 
                hTimePhA = 0;
                
                if(hTimePhC > DT_CP)
                {
                  hTimePhC -= DT_CP;
                  hTimePhB -= DT_CP;
                }
                else
                {
                  hTimePhC = 0;
                  if(hTimePhB > DT_CP)
                    hTimePhB -= DT_CP;
                  else
                    hTimePhB = 0;
                }
#elif(PWM_CP_MODE == 3)                
                hTimePhB = delta_ac * 2;
                hTimePhC = delta_ac + delta_b; 
                hTimePhA = 0;
                if(hTimePhB > 0)
                  hTimePhB += DT_CP;
                if(hTimePhC > 0)
                  hTimePhC += DT_CP;
                if(hTimePhB > 2250)
                  hTimePhB = 2250;
                if(hTimePhC > 2250)
                  hTimePhC = 2250;                
#endif               
                /*if(hTimePhC > 2250)
                  hTimePhC = 2250;
                if(hTimePhB > 2250)
                  hTimePhB = 2250;*/             
		
                // ADC Syncronization setting value
                if ((u16)(PWM_PERIOD-hTimePhB) > TW_AFTER)
                {
                  hTimePhD = PWM_PERIOD - 1;
                }
                else
                {
                  hDeltaDuty = (u16)(hTimePhB - hTimePhC);
                  
                  // Definition of crossing point
                  if (hDeltaDuty > (u16)(PWM_PERIOD-hTimePhB)*2) 
                  {
                    hTimePhD = hTimePhB - TW_BEFORE; // Ts before Phase B 
                  }
                  else
                  {
                    hTimePhD = hTimePhB + TW_AFTER; // DT + Tn after Phase B
                    
                    if (hTimePhD >= PWM_PERIOD)
                    {
                      // Trigger of ADC at Falling Edge PWM4
                      // OCR update
                      
                      //Set Polarity of CC4 Low
                      PWM4Direction=PWM1_MODE;
                      
                      hTimePhD = (2 * PWM_PERIOD) - hTimePhD-1;
                    }
                  }
                }
                
//                //ADC_InjectedChannelConfig(ADC1, PHASE_A_CHANNEL,1,
//                //                                    SAMPLING_TIME_CK);               
//                ADC1->JSQR = PHASE_A_MSK + SEQUENCE_LENGHT;                
//                //ADC_InjectedChannelConfig(ADC2, PHASE_C_CHANNEL,1,
//                //                                    SAMPLING_TIME_CK);                                        
//				ADC2->JSQR = PHASE_C_MSK + SEQUENCE_LENGHT;
                break;
    
    case SECTOR_4:
                //hTimePhA = (T/8) + ((((T + wX) - wZ)/2)/131072);
                //hTimePhB = hTimePhA + wZ/131072;
                //hTimePhC = hTimePhB - wX/131072;
      
                delta_ac = ((((T + wZ) - wX)/2)/131072);
                delta_b = (s32)((((T + wZ) + wX)/2)/131072);
                if(delta_ac > (T/8))
                {
                  delta_b = ((s32)(delta_b*(T/8))/(s32)delta_ac);
                  delta_ac = T/8;
                }
#if(PWM_CP_MODE == 9)
                hTimePhA = (T/8) - delta_ac;
                hTimePhB = (T/8) + delta_b;
                hTimePhC = (T/8) + delta_ac;
#elif(PWM_CP_MODE == 0)
                hTimePhC = delta_ac * 2;
                hTimePhB = delta_ac + delta_b; 
                hTimePhA = 0;   
#elif(PWM_CP_MODE == 1)                
                hTimePhC = delta_ac * 2;
                if(hTimePhC < PWM_MV_CD)
                {
                  hTimePhC += PWM_MV;
                  hTimePhB = delta_ac + delta_b + PWM_MV; 
                  hTimePhA = PWM_MV;
                }
                else
                {
                  hTimePhB = delta_ac + delta_b; 
                  hTimePhA = 0;                  
                }         
#elif(PWM_CP_MODE == 2)                
                hTimePhC = delta_ac * 2;
                hTimePhB = delta_ac + delta_b; 
                hTimePhA = 0;   
                
                if(hTimePhB > DT_CP)
                {
                  hTimePhB -= DT_CP;
                  hTimePhC -= DT_CP;
                }
                else
                {
                  hTimePhB = 0;
                  if(hTimePhC > DT_CP)
                    hTimePhC -= DT_CP;
                  else
                    hTimePhC = 0;
                }
#elif(PWM_CP_MODE == 3)                
                hTimePhC = delta_ac * 2;
                hTimePhB = delta_ac + delta_b; 
                hTimePhA = 0;
                if(hTimePhC > 0)
                  hTimePhC += DT_CP;
                if(hTimePhB > 0)
                  hTimePhB += DT_CP;
                if(hTimePhC > 2250)
                  hTimePhC = 2250;
                if(hTimePhB > 2250)
                  hTimePhB = 2250;                
#endif                
                /*if(hTimePhC > 2250)
                  hTimePhC = 2250;
                if(hTimePhB > 2250)
                  hTimePhB = 2250;*/
                
                // ADC Syncronization setting value
                if ((u16)(PWM_PERIOD-hTimePhC) > TW_AFTER)
                {
                  hTimePhD = PWM_PERIOD - 1;
                }
                else
                {
                  hDeltaDuty = (u16)(hTimePhC - hTimePhB);
                  
                  // Definition of crossing point
                  if (hDeltaDuty > (u16)(PWM_PERIOD-hTimePhC)*2)
                  {
                    hTimePhD = hTimePhC - TW_BEFORE; // Ts before Phase C 
                  }
                  else
                  {
                    hTimePhD = hTimePhC + TW_AFTER; // DT + Tn after Phase C
                    
                    if (hTimePhD >= PWM_PERIOD)
                    {
                      // Trigger of ADC at Falling Edge PWM4
                      // OCR update
                      
                      //Set Polarity of CC4 Low
                      PWM4Direction=PWM1_MODE;
                      
                      hTimePhD = (2 * PWM_PERIOD) - hTimePhD-1;
                    }
                  }
                }
                
//                //ADC_InjectedChannelConfig(ADC1, PHASE_A_CHANNEL,1,
//                //                                    SAMPLING_TIME_CK);             
//                ADC1->JSQR = PHASE_A_MSK + SEQUENCE_LENGHT;                
//                //ADC_InjectedChannelConfig(ADC2, PHASE_B_CHANNEL,1,
//                //                                     SAMPLING_TIME_CK);                                    
//				ADC2->JSQR = PHASE_B_MSK + SEQUENCE_LENGHT;
                break;  
    
    case SECTOR_5:
                //hTimePhA = (T/8) + ((((T + wY) - wZ)/2)/131072);
				//hTimePhB = hTimePhA + wZ/131072;
				//hTimePhC = hTimePhA - wY/131072;
      
                delta_ac = ((((T - wY) - wZ)/2)/131072);
                delta_b = (s32)((((T + wY) - wZ)/2)/131072);
                if(delta_ac > (T/8))
                {
                  delta_b = ((s32)(delta_b*(T/8))/(s32)delta_ac);
                  delta_ac = T/8;
                }
#if(PWM_CP_MODE == 9)
                hTimePhA = (T/8) + delta_b;
                hTimePhB = (T/8) - delta_ac;
                hTimePhC = (T/8) + delta_ac;
#elif(PWM_CP_MODE == 0)
                hTimePhC = delta_ac * 2;
                hTimePhA = delta_ac + delta_b; 
                hTimePhB = 0;
#elif(PWM_CP_MODE == 1)                  
                hTimePhC = delta_ac * 2;
                if(hTimePhC < PWM_MV_CD)
                {
                  hTimePhC += PWM_MV;
                  hTimePhA = delta_ac + delta_b + PWM_MV; 
                  hTimePhB = PWM_MV;
                }
                else
                {
                  hTimePhA = delta_ac + delta_b; 
                  hTimePhB = 0;                  
                }
#elif(PWM_CP_MODE == 2)
                hTimePhC = delta_ac * 2;
                hTimePhA = delta_ac + delta_b; 
                hTimePhB = 0;
                
                if(hTimePhA > DT_CP)
                {
                  hTimePhA -= DT_CP;
                  hTimePhC -= DT_CP;
                }
                else
                {
                  hTimePhA = 0;
                  if(hTimePhC > DT_CP)
                    hTimePhC -= DT_CP;
                  else
                    hTimePhC = 0;
                }
#elif(PWM_CP_MODE == 3)
                hTimePhC = delta_ac * 2;
                hTimePhA = delta_ac + delta_b; 
                hTimePhB = 0;
                if(hTimePhC > 0)
                  hTimePhC += DT_CP;
                if(hTimePhA > 0)
                  hTimePhA += DT_CP;
                if(hTimePhC > 2250)
                  hTimePhC = 2250;
                if(hTimePhA > 2250)
                  hTimePhA = 2250;
#endif
                /*if(hTimePhA > 2250)
                  hTimePhA = 2250;
                if(hTimePhC > 2250)
                  hTimePhC = 2250;*/                
                // ADC Syncronization setting value
                if ((u16)(PWM_PERIOD-hTimePhC) > TW_AFTER)
                {
                  hTimePhD = PWM_PERIOD - 1;
                }
                else
                {
                  hDeltaDuty = (u16)(hTimePhC - hTimePhA);
                  
                  // Definition of crossing point
                  if (hDeltaDuty > (u16)(PWM_PERIOD-hTimePhC)*2) 
                  {
                    hTimePhD = hTimePhC - TW_BEFORE; // Ts before Phase C 
                  }
                  else
                  {
                    hTimePhD = hTimePhC + TW_AFTER; // DT + Tn after Phase C
                    
                    if (hTimePhD >= PWM_PERIOD)
                    {
                      // Trigger of ADC at Falling Edge PWM4
                      // OCR update
                      
                      //Set Polarity of CC4 Low
                      PWM4Direction=PWM1_MODE;
                      
                      hTimePhD = (2 * PWM_PERIOD) - hTimePhD-1;
                    }
                  }
                }
                
//                //ADC_InjectedChannelConfig(ADC1, PHASE_A_CHANNEL,1,
//                //                                   SAMPLING_TIME_CK);              
//                ADC1->JSQR = PHASE_A_MSK + SEQUENCE_LENGHT;                
//                //ADC_InjectedChannelConfig(ADC2, PHASE_B_CHANNEL,1,
//                //                                     SAMPLING_TIME_CK);                                      
//				ADC2->JSQR = PHASE_B_MSK + SEQUENCE_LENGHT;
		break;
                
    case SECTOR_6:
                //hTimePhA = (T/8) + ((((T - wX) + wY)/2)/131072);
				//hTimePhC = hTimePhA - wY/131072;
				//hTimePhB = hTimePhC + wX/131072;
      
                delta_ac = ((((T - wX) + wY)/2)/131072);
                delta_b = (s32)((((T - wX) - wY)/2)/131072);
                if(delta_ac > (T/8))
                {
                  delta_b = ((s32)(delta_b*(T/8))/(s32)delta_ac);
                  delta_ac = T/8;
                }
#if(PWM_CP_MODE == 9)
                hTimePhA = (T/8) + delta_ac;
                hTimePhC = (T/8) + delta_b;
                hTimePhB = (T/8) - delta_ac;
#elif(PWM_CP_MODE == 0)
                hTimePhA = delta_ac * 2;
                hTimePhC = delta_ac + delta_b; 
                hTimePhB = 0;      
#elif(PWM_CP_MODE == 1)                
                hTimePhA = delta_ac * 2;
                if(hTimePhA < PWM_MV_CD)
                {
                  hTimePhA += PWM_MV;
                  hTimePhC = delta_ac + delta_b + PWM_MV; 
                  hTimePhB = PWM_MV;
                }
                else
                {
                  hTimePhC = delta_ac + delta_b; 
                  hTimePhB = 0;                  
                }          
#elif(PWM_CP_MODE == 2)
                hTimePhA = delta_ac * 2;
                hTimePhC = delta_ac + delta_b; 
                hTimePhB = 0;                
                
                if(hTimePhC > DT_CP)
                {
                  hTimePhC -= DT_CP;
                  hTimePhA -= DT_CP;
                }
                else
                {
                  hTimePhC = 0;
                  if(hTimePhA > DT_CP)
                    hTimePhA -= DT_CP;
                  else
                    hTimePhA = 0;
                }
#elif(PWM_CP_MODE == 3)
                hTimePhA = delta_ac * 2;
                hTimePhC = delta_ac + delta_b; 
                hTimePhB = 0;
                if(hTimePhA > 0)
                  hTimePhA += DT_CP;
                if(hTimePhC > 0)
                  hTimePhC += DT_CP;
                if(hTimePhA > 2250)
                  hTimePhA = 2250;
                if(hTimePhC > 2250)
                  hTimePhC = 2250;                
#endif
                /*if(hTimePhA > 2250)
                  hTimePhA = 2250;
                if(hTimePhC > 2250)
                  hTimePhC = 2250;*/              
                // ADC Syncronization setting value
                if ((u16)(PWM_PERIOD-hTimePhA) > TW_AFTER)
                {
                  hTimePhD = PWM_PERIOD - 1;
                }
                else
                {
                  hDeltaDuty = (u16)(hTimePhA - hTimePhC);
                  
                  // Definition of crossing point
                  if (hDeltaDuty > (u16)(PWM_PERIOD-hTimePhA)*2) 
                  {
                    hTimePhD = hTimePhA - TW_BEFORE; // Ts before Phase A 
                  }
                  else
                  {
                    hTimePhD = hTimePhA + TW_AFTER; // DT + Tn after Phase A
                    
                    if (hTimePhD >= PWM_PERIOD)
                    {
                      // Trigger of ADC at Falling Edge PWM4
                      // OCR update
                      
                      //Set Polarity of CC4 Low
                      PWM4Direction=PWM1_MODE;
                      
                      hTimePhD = (2 * PWM_PERIOD) - hTimePhD-1;
                    }
                  }
                }
                
//                //ADC_InjectedChannelConfig(ADC1, PHASE_B_CHANNEL,1,
//                //                                    SAMPLING_TIME_CK);     
//                ADC1->JSQR = PHASE_B_MSK + SEQUENCE_LENGHT;                
//                //ADC_InjectedChannelConfig(ADC2, PHASE_C_CHANNEL,1,
//                //                                    SAMPLING_TIME_CK);                               
//				ADC2->JSQR = PHASE_C_MSK + SEQUENCE_LENGHT;
                break;
    default:
		break;
   }
  
//#ifdef FKD_1D3        
//  ADC1->JSQR = PHASE_B_MSK + SEQUENCE_LENGHT;                   
//  ADC2->JSQR = PHASE_C_MSK + SEQUENCE_LENGHT;
//#else
//  ADC1->JSQR = PHASE_A_MSK + SEQUENCE_LENGHT;                   
//  ADC2->JSQR = PHASE_C_MSK + SEQUENCE_LENGHT;  
//#endif
  
  PWM4Direction=PWM2_MODE; 
  hTimePhD = PWM_PERIOD - 1;
    
  if (PWM4Direction == PWM2_MODE)
  {
    //Set Polarity of CC4 High
    TIM1->CCER &= 0xDFFF;    
  }
  else
  {
    //Set Polarity of CC4 Low
    TIM1->CCER |= 0x2000;
  }
  
  /* Load compare registers values */ 
  
  /*yyz_ob_t[0] = hTimePhA;
  yyz_ob_t[1] = hTimePhB;
  yyz_ob_t[2] = hTimePhC;*/
#ifdef TEST_MODE
  TIM1->CCR1 = 1125;
  TIM1->CCR2 = 1125;
  TIM1->CCR3 = 1125;
  TIM1->CCR4 = PWM_PERIOD - 1;; // To Syncronyze the ADC
#else
  TIM1->CCR1 = hTimePhA;
  TIM1->CCR2 = hTimePhB;
  TIM1->CCR3 = hTimePhC;
  TIM1->CCR4 = hTimePhD; // To Syncronyze the ADC
#endif
  
  if((TIM1->CR1 & 0x0010) == 0)
  {
    time_flow_flag = 1;
    //yyz_count[0]++;
  }
  else
  {
    time_flow_flag = 0;
    //yyz_count[1]++;
  }
}

/*******************************************************************************
* Function Name  : SVPWM_3ShuntAdvCurrentReading
* Description    :  It is used to enable or disable the advanced current reading.
			if disabled the current readign will be performed after update event
* Input          : cmd (ENABLE or DISABLE)
* Output         : None
* Return         : None
*******************************************************************************/
void SVPWM_3ShuntAdvCurrentReading(FunctionalState cmd)
{
  ADC_ExternalTrigInjectedConvConfig(ADC1, ADC_ExternalTrigInjecConv_T1_CC4); 
//  if (cmd == ENABLE)
//  {
//    // Enable ADC trigger sync with CC4
//    ADC_ExternalTrigInjectedConvConfig(ADC1, ADC_ExternalTrigInjecConv_T1_CC4);  
//    //ADC1->CR2 |= 0x00001000;
//    
//    // Enable UPDATE ISR
//    // Clear Update Flag
//    TIM_ClearFlag(TIM1, TIM_FLAG_Update);
//    TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);
//  }
//  else
//  {
//    // Disable UPDATE ISR
//    TIM_ITConfig(TIM1, TIM_IT_Update, DISABLE);
//
//    // Sync ADC trigger with Update
//    ADC_ExternalTrigInjectedConvConfig(ADC1, ADC_ExternalTrigInjecConv_T1_TRGO);
//    //ADC1->CR2 &=0xFFFFEFFF;
//    
//    // ReEnable EXT. ADC Triggering
//    //ADC1->CR2 |=0x00008000;    //tbm
//  }
}

/*******************************************************************************
* Function Name  : SVPWMUpdateEvent
* Description    :  Routine to be performed inside the update event ISR  it reenable the ext adc. triggering
		        It must be assigned to pSVPWM_UpdateEvent pointer.	
* Input           : None
* Output         : None
* Return         : None
*******************************************************************************/
void SVPWMUpdateEvent(void)
{
  // ReEnable EXT. ADC Triggering
  ADC1->CR2 |= 0x00008000;
  
  // Clear unwanted current sampling
  ADC_ClearFlag(ADC1, ADC_FLAG_JEOC);
}

/*******************************************************************************
* Function Name  : SVPWMEOCEvent
* Description    :  Routine to be performed inside the end of conversion ISR
		         It computes the bus voltage and temperature sensor sampling 
		        and disable the ext. adc triggering.	
* Input           : None
* Output         : None
* Return         : None
*******************************************************************************/
u8 SVPWMEOCEvent(void)
{
  // Store the Bus Voltage and temperature sampled values
  //h_ADCTemp = ADC_GetInjectedConversionValue(ADC2,ADC_InjectedChannel_2);
  /*h_ADCBmf = ADC_GetInjectedConversionValue(ADC2,ADC_InjectedChannel_2);
  h_ADCBusvolt = ADC_GetInjectedConversionValue(ADC1,ADC_InjectedChannel_2);
  h_ADCHandle =  ADC_GetInjectedConversionValue(ADC1,ADC_InjectedChannel_3);
  h_ADCCurrent = ADC_GetInjectedConversionValue(ADC2,ADC_InjectedChannel_3);*/
    
  if ((State == START) || (State == RUN))
  {          
    // Disable EXT. ADC Triggering
    ADC1->CR2 = ADC1->CR2 & 0xFFFF7FFF;
  }
  return ((u8)(1));
}

#endif

/******************* (C) COPYRIGHT 2008 STMicroelectronics *****END OF FILE****/  
