/**
******************************************************************************
* @file    Project/STM32F4xx_StdPeriph_Templates/stm32f4xx_it.c 
* @author  MCD Application Team
* @version V1.8.0
* @date    04-November-2016
* @brief   Main Interrupt Service Routines.
*          This file provides template for all exceptions handler and 
*          peripherals interrupt service routine.
******************************************************************************
* @attention
*
* <h2><center>&copy; COPYRIGHT 2016 STMicroelectronics</center></h2>
*
* Licensed under MCD-ST Liberty SW License Agreement V2, (the "License");
* You may not use this file except in compliance with the License.
* You may obtain a copy of the License at:
*
*        http://www.st.com/software_license_agreement_liberty_v2
*
* Unless required by applicable law or agreed to in writing, software 
* distributed under the License is distributed on an "AS IS" BASIS, 
* WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
* See the License for the specific language governing permissions and
* limitations under the License.
*
******************************************************************************
*/

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_it.h"
#include "main.h"
#include "MC_Globals.h"
#include "stm32f10x_MClib.h"
#include "CAN.h"
#include "can_app.h"

/** @addtogroup Template_Project
* @{
*/

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
#define BRAKE_RELEASE() GPIOA->BSRRL = GPIO_Pin_12
#define BRAKE_LOCK()    GPIOA->BSRRH = GPIO_Pin_12
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
static u16 hStart_Up_TimeLeft_500us =0;
static volatile u16 hTimebase_500us = 0;
static volatile u16 hTimebase_500us_Can_Bootloader = 0;
static volatile u16 hTimebase_display_500us = 0;
static volatile u16 hKey_debounce_500us = 0;
volatile u8 bPID_Speed_Sampling_Time_500us = PID_SPEED_SAMPLING_TIME;
//static u16 hSpeedMeas_Timebase_500us = SPEED_SAMPLING_TIME;

u32 encoder_data;
u16 encoder_data_save;
s16 yyz_ob_t[1000];
s16 yyz_ob_t2[1000];
s16 yyz_ob_t3[1000];
u8 spi_count;
u32 spi_rxdata[4];
u32 encoder32;
s16 icmu_data;
s16 icmu_data_log[2];
s16 icmu_data_cal;
s16 icmu_data_cal_pre;
s16 icmu_offset;
s16 encoder16_save;
s16 encoder16_delta[200];
u8 encoder16_i;

u8 spi_count;
s16 motor_encoder_data;
s16 motor_encoder_data_pre;
s16 motor_encoder_data_save;
s16 motor_encoder_data_spi;
u8 encoder_ams_count;
s16 motor_encoder_offset;

u8 ichaus_error_count;
u8 ams_read_flag;

u16 can_error_count;

u8 ps_loop_flag;

s32 spd_sigma;
s16 spd_log[16];
u16 spd_log_i;

u16 spd_dif_count;
#ifdef CLAW
float spd_dif;
#else
s16 spd_dif;
#endif
s16 reducer_ratio_ob;
s16 spd_dif_motor;
s16 encoder16_log[1600];
u16 encoder16_log_i;
u16 joint_encoder_error_count;

s32 motor_encoder32;
s32 claw_motor_encoder32;
s32 joint_encoder32;
s16 encoder32_error;
s32 encoder_data_offset_positive;
s32 encoder_data_offset_negative;
s16 encoder_data_offset;

s32 llPosFbk_save;

s16 TIM_OVER_N;
s32 encoder_pulse_count;

u8 tim1_flag;

s16 llPosFbk_log[10];
u8 llPosFbk_log_i;

s32 jPosFbk_fliter_100;

u16 yyz_ob_i;

s32 log_memory[LOG_MEMORY_LENGTH];
u16 memory_log_i;
u16 log_test_count;

s16 joint_encoder_cal_log[2500];
u16 joint_encoder_cal_log_i;

u16 yyz_test_ob;

u8 icmu_fb_status;

s32 backlash_study_data_positive[512];
s32 backlash_study_data_negative[512];
s16 backlash_study_count;
s16 encoder_data_offset_zero;

u8 uart3_read_flag;//dyl
u16 uart3_error_count;//dyl

extern unsigned char ucRxData[100];     //dyl
extern unsigned char ucRxFinish;        //dyl   
static unsigned char ucCnt=0;           //dyl

#ifdef FLUX_TORQUE_PIDs_TUNING  
static u16 hTorqueSwapping = SQUARE_WAVE_PERIOD; 
#endif

/* Private function prototypes -----------------------------------------------*/
/* Private functions ---------------------------------------------------------*/
void ADC_IRQHandler(void);
void TIM1_UP_TIM10_IRQHandler(void);
void TIM1_BRK_TIM9_IRQHandler(void);
void tim1_foc_deal(void);

/******************************************************************************/
/*            Cortex-M4 Processor Exceptions Handlers                         */
/******************************************************************************/

/**
* @brief  This function handles NMI exception.
* @param  None
* @retval None
*/
void NMI_Handler(void)
{
}

/**
* @brief  This function handles Hard Fault exception.
* @param  None
* @retval None
*/
void HardFault_Handler(void)
{
  /* Go to infinite loop when Hard Fault exception occurs */
  while (1)
  {
  }
}

/**
* @brief  This function handles Memory Manage exception.
* @param  None
* @retval None
*/
void MemManage_Handler(void)
{
  /* Go to infinite loop when Memory Manage exception occurs */
  while (1)
  {
  }
}

/**
* @brief  This function handles Bus Fault exception.
* @param  None
* @retval None
*/
void BusFault_Handler(void)
{
  /* Go to infinite loop when Bus Fault exception occurs */
  while (1)
  {
  }
}

/**
* @brief  This function handles Usage Fault exception.
* @param  None
* @retval None
*/
void UsageFault_Handler(void)
{
  /* Go to infinite loop when Usage Fault exception occurs */
  while (1)
  {
  }
}

/**
* @brief  This function handles SVCall exception.
* @param  None
* @retval None
*/
void SVC_Handler(void)
{
}

/**
* @brief  This function handles Debug Monitor exception.
* @param  None
* @retval None
*/
void DebugMon_Handler(void)
{
}

/**
* @brief  This function handles PendSVC exception.
* @param  None
* @retval None
*/
void PendSV_Handler(void)
{
}

/**
* @brief  This function handles SysTick Handler.
* @param  None
* @retval None
*/
void SysTick_Handler(void)
{
  TimingDelay_Decrement();
  
  if (hTimebase_500us != 0)  
  {
    hTimebase_500us --;
  }
  
  if (hTimebase_display_500us != 0)  
  {
    hTimebase_display_500us --;
  }
  
  if (hKey_debounce_500us != 0)  
  {
    hKey_debounce_500us --;
  }
  
  if (hStart_Up_TimeLeft_500us != 0)
  {
    hStart_Up_TimeLeft_500us--;
  }
  
  if (hTimebase_500us_Can_Bootloader != 0)
  {
    hTimebase_500us_Can_Bootloader--;
  }
  
  if (hStart_Up_TimeLeft_500us != 0)
  {
    hStart_Up_TimeLeft_500us--;
  }
}

/******************************************************************************/
/*                 STM32F4xx Peripherals Interrupt Handlers                   */
/*  Add here the Interrupt Handler for the used peripheral(s) (PPP), for the  */
/*  available peripheral interrupt handler's name please refer to the startup */
/*  file (startup_stm32f4xx.s).                                               */
/******************************************************************************/

/**
* @brief  This function handles PPP interrupt request.
* @param  None
* @retval None
*/
/*void PPP_IRQHandler(void)
{
}*/

/**
* @}
*/ 

void ADC_IRQHandler(void)
{

}

void TIM1_UP_TIM10_IRQHandler(void)
{
//  u16 temp;
  // Clear Update Flag
  TIM_ClearFlag(TIM1, TIM_FLAG_Update); 
  //tim1_flag = tim1_dir();
  
  if(tim1_dir() == 0)
  {  
//  #ifndef ICS_SENSORS  
//    SVPWMUpdateEvent();
//  #endif
    if(sys_state.bit.write_memory_flag == 0)
    { 
#ifndef ICMU_CAL
      if(ps_loop_flag == 0)
      {
        JCODER_READ_START();//IC-MU read start  
        
        DMA_SetCurrDataCounter(SPI1_RX_DMA_STREAM,SPI1_BUFFERSIZE); 
        DMA_ClearFlag(SPI1_RX_DMA_STREAM,DMA_FLAG_TCIF0);
        DMA_Cmd(SPI1_RX_DMA_STREAM,ENABLE);
        
        DMA_SetCurrDataCounter(SPI1_TX_DMA_STREAM,SPI1_BUFFERSIZE); 
        DMA_ClearFlag(SPI1_TX_DMA_STREAM,DMA_FLAG_TCIF3);
        DMA_Cmd(SPI1_TX_DMA_STREAM,ENABLE);
      }
#endif
      
#if(SENSOR == ABS_MPS_CODER)
      MCODER_READ_START();
      SPI_I2S_SendData(SPI3,0x0000);
#elif(SENSOR == ABS_5012_CODER)  
      MCODER_READ_START();
      DMA_SetCurrDataCounter(SPI3_RX_DMA_STREAM,SPI3_BUFFERSIZE); 
      DMA_ClearFlag(SPI3_RX_DMA_STREAM,DMA_FLAG_TCIF2);
      DMA_Cmd(SPI3_RX_DMA_STREAM,ENABLE);
      
      DMA_SetCurrDataCounter(SPI3_TX_DMA_STREAM,SPI3_BUFFERSIZE); 
      DMA_ClearFlag(SPI3_TX_DMA_STREAM,DMA_FLAG_TCIF5);
      DMA_Cmd(SPI3_TX_DMA_STREAM,ENABLE);
#endif
      
      ad_handle_2();
      stInputPara.ffUdc = (float)(h_BusV_Average*VOLTAGE_INDEX);//VOLTAGE_INDEX/32767);   
      
#ifndef CLAW
      //inertia_load_deal();
#ifndef MANUAL_PID
      if(sys_state.bit.encoder_learn_flag == 5)
        servo_para_update();//根据速度自动更新
#endif
#endif
      tim1_flag = 1;
    }
    else
    {
      if(sys_state.bit.write_memory_flag == 1)
      {
#ifdef MEMORY_WRITE
        flash_write_enable(Mem_Wpr_Sector);
        write_memory();
        flash_write_disable(Mem_Wpr_Sector);
#endif
      }
      else if(sys_state.bit.write_memory_flag == 2)
      {
        flash_write_enable(Sn_Wpr_Sector);
#ifdef SN_WRITE
        write_sn();
        flash_write_disable(Sn_Wpr_Sector);
        read_sn();
#endif
        version_sn_init();
      }
      else if(sys_state.bit.write_memory_flag == 3)
      {
        read_memory();
//        ffft_structure.number = joint_encoder_cal_log_i;
//        ffft_structure.data = joint_encoder_cal_log;
//        ffft(&ffft_structure);
        ffft_structure.encoder_data_offset_positive = encoder_data_offset_positive/512;
        ffft_structure.encoder_data_offset_negative = encoder_data_offset_negative/512;
        ffft_structure.encoder_data_offset = encoder_data_offset_zero + (encoder_data_offset_positive + encoder_data_offset_negative)/1024 - 32704*reducer_ratio;//encoder_data_offset_negative + (s16)(encoder_data_offset_positive - encoder_data_offset_negative)/2;
#ifdef MEMORY_WRITE
        flash_write_enable(Mem_Wpr_Sector);
        write_memory();
        flash_write_disable(Mem_Wpr_Sector);
#endif
        
        ffft_structure.amplitude = *(__IO uint32_t*)(Mem_StartAddr+216);
        ffft_structure.phase = (s16)*(__IO uint32_t*)(Mem_StartAddr+220)/1000.0f;
        ffft_structure.offset = *(__IO uint32_t*)(Mem_StartAddr+224);
        
        
        if((ffft_structure.amplitude > 200) || (ffft_structure.amplitude == 0) || (ffft_structure.phase > 3.2f) || (ffft_structure.phase < -3.2f) || (ffft_structure.offset > 400) || (ffft_structure.offset < -400))
        {
          ffft_structure.amplitude = 0;
          ffft_structure.phase = 0;
          ffft_structure.offset = 0;
          sys_state.bit.joint_encoder_nocal = 1;
        }
        else
          sys_state.bit.joint_encoder_nocal = 0;
        
//              log_memory[0] = ffft_structure.amplitude;
//              log_memory[1] = (s16)(ffft_structure.phase*1000);
//              log_memory[2] = ffft_structure.offset;
//              log_memory[3] = joint_encoder_cal_log_i;
//              write_log_memory();
      }
      else if(sys_state.bit.write_memory_flag == 4)
      {
#ifdef ENCODER_WRITE
        flash_write_enable(Encoder_Wpr_Sector);
        if(icmu_offset != 0)
          write_encoder();
        flash_write_disable(Encoder_Wpr_Sector);
#endif
      }
      sys_state.bit.write_memory_flag = 0;
    }
  }
  else if(tim1_flag == 1)
  {
    tim1_foc_deal();
    tim1_flag = 0;
  }
}

void TIM1_BRK_TIM9_IRQHandler(void)
{
  MCL_SetFault(OVER_CURRENT);
  TIM_ClearITPendingBit(TIM1, TIM_IT_Break);
}

void TB_Set_Delay_500us(u16 hDelay)
{
  hTimebase_500us = hDelay;
}  

void TB_Set_StartUp_Timeout(u16 hTimeout)
{
  hStart_Up_TimeLeft_500us = 2*hTimeout;  
}  

void TB_Set_Delay_500us_Can_Bootloader(u16 hDelay)
{
  hTimebase_500us_Can_Bootloader = hDelay;
}  

bool TB_Delay_IsElapsed(void)
{
  if (hTimebase_500us == 0)
  {
    return (TRUE);
  }
  else 
  {
    return (FALSE);
  }
}  

bool TB_StartUp_Timeout_IsElapsed(void)
{
  if (hStart_Up_TimeLeft_500us == 0)
  {
    return (TRUE);
  }
  else 
  {
    return (FALSE);
  }
} 

bool TB_Delay_IsElapsed_Can_Bootloader(void)
{
  if (hTimebase_500us == 0)
  {
    return (TRUE);
  }
  else 
  {
    return (FALSE);
  }
}  

void TIM5_IRQHandler(void)
{
  if(TIM_GetITStatus(TIM5,TIM_IT_Update) != RESET)
  {
    TIM_ClearITPendingBit(TIM5 , TIM_FLAG_Update);
    if((TIM5->CR1&0x10) == 0x10)//向下计数
    { 
      TIM_OVER_N--;
      if(TIM_OVER_N < -1)
        TIM_OVER_N = 0;
    }
    else if((TIM5->CR1&0x10) == 0x00)//向上计数
    {
      TIM_OVER_N++;
      if(TIM_OVER_N > 1)
        TIM_OVER_N = 0;
    }
    //EncCnt= TIM_OVER_N * 36000 + TIM3->CNT;
  }
}

void tim1_foc_deal(void)
{
//  s16 temp = 0;
  //if(ADC_GetITStatus(ADC1, ADC_IT_JEOC) == SET))
  while((ADC1->SR & ADC_FLAG_JEOC) != ADC_FLAG_JEOC)
  {}
  //if((ADC1->SR & ADC_FLAG_JEOC) == ADC_FLAG_JEOC)
  { 
    //mbus
    if(uart3_read_flag > 1)
      uart3_read_flag --;
    else if(uart3_read_flag == 1)
    {
      UART3_READ();
      uart3_read_flag = 0;
    }
    
    
    h_ADCBusvolt = ADC1->JDR2;
    h_ADCCtemp = ADC2->JDR2;//h_ADCHandle = ADC2->DR >> 1;

//    yyz_ob_t[yyz_ob_i] = h_ADCBusvolt;
//    if(yyz_ob_i < 99)
//      yyz_ob_i ++;
//    else
//      yyz_ob_i = 0;
    
    MCODER_READ_END();//mps read end
    
    //It clear JEOC flag
    ADC1->SR = ~(u32)ADC_FLAG_JEOC;
    
    if(ps_loop_flag == 1)
    {
#ifndef ICMU_CAL
      JCODER_READ_END();//IC-MU read end
#endif      
      
#ifndef TEST_REDUCER
      icmu_data = ICHAUS_DIR*((spi1_rx_buffer[0] << 8) + (spi1_rx_buffer[1] >> 8));//关节磁编数据
      icmu_fb_status = spi1_rx_buffer[1];
      icmu_data_cal = (s16)(icmu_data - (ffft_structure.amplitude*arm_cos_f32(icmu_data*PI/32768 - ffft_structure.phase) + ffft_structure.offset));//关节磁编校正后数据
      stPosLoop.joint_encoder = icmu_data_cal - icmu_offset;//关节位置
#else
      stPosLoop.joint_encoder = 20207;//111度
#endif
    }
    
#if(SENSOR == INC_CODER)
    encoder_pulse_count = -TIM5->CNT - TIM_OVER_N*ENCODER_PULSE;
    motor_encoder_data = (encoder_pulse_count * 65536/ENCODER_PULSE);
#elif(SENSOR == ABS_MPS_CODER)
    while(SPI_I2S_GetFlagStatus(SPI3, SPI_I2S_FLAG_RXNE) == RESET)
    {
      if(tim1_dir() == 0)
      {
        error_flag.bit.motor_encoder_error = 1;
        break;
      }
    }//tim1 2287
    motor_encoder_data = ABS_MPS_DIR*SPI3->DR;//(SPI3->DR & 0xFFFF);
#elif(SENSOR == ABS_5012_CODER)
    motor_encoder_data = ABS_5012_DIR*(spi3_rx_buffer[1] << 1);
#endif
      
    stPosLoop.motor_encoder = (s16)(motor_encoder_data - motor_encoder_offset);//电机位置
    
    if(ps_loop_flag == 1)
    {
      stPosLoop.motor_encoder_enc = (s16)(motor_encoder_data - motor_encoder_data_pre);
      motor_encoder_data_pre = motor_encoder_data;
      
      stPosLoop.joint_encoder_enc = (s16)(icmu_data_cal - icmu_data_cal_pre)*reducer_ratio;
      icmu_data_cal_pre = icmu_data_cal;
      
      
      joint_encoder32 += stPosLoop.joint_encoder_enc;
      motor_encoder32 += stPosLoop.motor_encoder_enc;

      encoder32_error = joint_encoder32 - motor_encoder32;
      
      backlash_structure.position = motor_encoder_data - (s16)(icmu_data_cal*reducer_ratio + ffft_structure.encoder_data_offset);
      
      if(sys_state.bit.joint_encoder_cal_flag == 1)
      {
        if(joint_encoder_cal_count < 8000)
        {
          joint_encoder_cal_count ++;
        }
        else if(joint_encoder_cal_count == 8000)
        {
           if(icmu_data == 0)
           {
              motor_encoder32 = 0;
              joint_encoder32 = 0;
              encoder32_error = 0;
              joint_encoder_cal_count = 8001;
              log_test_count = 63;
              joint_encoder_cal_log_i = 0;
              
              ffft_structure.amplitude = 0;
              ffft_structure.phase = 0.0f;
              ffft_structure.offset = 0;
              icmu_data_cal_pre = 0;
              encoder_data_offset_positive = 0;
              encoder_data_offset_negative = 0;
              encoder_data_offset_zero = motor_encoder_data;
              //encoder_data_offset_positive = motor_encoder_data;
           }
        }
        
        if(joint_encoder_cal_count == 8001)
        {
          if(joint_encoder32 >= (65536*reducer_ratio))
            ffft_structure.cal_flag = 1;
            //
          if(ffft_structure.cal_flag == 0)
          {
            if(log_test_count < 63)
              log_test_count ++;
            else
            {
              log_test_count = 0;
              joint_encoder_cal_log[joint_encoder_cal_log_i] = encoder32_error/reducer_ratio;
              joint_encoder_cal_log_i ++;
            }
            if(joint_encoder_cal_log_i == 2500)
            {
              State = STOP;
              sys_state.bit.joint_brake_flag = 1;
              pwm_all_off();
              sys_state.bit.joint_encoder_cal_flag = 0;
            }
          }
          else if(joint_encoder32 >= (65536*2*reducer_ratio))
          {
            joint_encoder_cal_count = 8002;
            encoder32_error = 0;
            joint_encoder32 = 0;
            //joint_encoder_cal_log_i = 0;
            backlash_study_count = 0;
            motor_encoder32 = 0;
          }
        }
        if(joint_encoder_cal_count == 8002)
        {
          if(joint_encoder32 < (65536*reducer_ratio))
          {
            if(joint_encoder32 >= (backlash_study_count*128*reducer_ratio))
            {
              //log_memory[joint_encoder_cal_log_i] = motor_encoder32;
                //joint_encoder_cal_log_i ++;
              if(backlash_study_count <= 511)
              {
                backlash_study_data_positive[backlash_study_count] = motor_encoder32;
                encoder_data_offset_positive += motor_encoder32;
                backlash_study_count ++;
              }
            }
          }
          else if(joint_encoder32 > (81920*reducer_ratio))
          {
            joint_encoder_cal_count = 8003;
          }
//          if(joint_encoder32 == 0)
//          {
//            encoder_data_offset_negative = motor_encoder_data;
//            State = STOP;
//            sys_state.bit.joint_brake_flag = 1;
//            pwm_all_off();
//            sys_state.bit.joint_encoder_cal_flag = 0;
//            sys_state.bit.write_memory_flag = 3;
//          }            
        }
        if(joint_encoder_cal_count == 8003)
        {
          if(joint_encoder32 <= (65536*reducer_ratio))
          {
            joint_encoder_cal_count = 8004;
            backlash_study_count = 511;
          }
        }
        if(joint_encoder_cal_count == 8004)
        {
          if(joint_encoder32 >= 0)
          {
            if(joint_encoder32 <= (backlash_study_count*128*reducer_ratio))
            {
//              log_memory[joint_encoder_cal_log_i] = motor_encoder32;
//              joint_encoder_cal_log_i ++;
              if(backlash_study_count >= 0)
              {
                backlash_study_data_negative[backlash_study_count] = motor_encoder32;
                encoder_data_offset_negative += motor_encoder32;
                backlash_study_count --;
              }
            }
          }
          else
          {
            //encoder_data_offset_negative = motor_encoder_data;
            State = STOP;
            sys_state.bit.joint_brake_flag = 1;
            pwm_all_off();
            sys_state.bit.joint_encoder_cal_flag = 0;
            sys_state.bit.write_memory_flag = 3;
            //write_log_memory();
          }
        }
      }
      else
      {
      }
         
#ifdef CLAW
      claw_motor_encoder32  += stPosLoop.motor_encoder_enc;
#endif
    }
    
#ifdef CLAW
    if(spd_dif_count < 159)
      spd_dif_count ++;
    else
    {
      spd_dif_count = 0;
      spd_dif = (int16_t)(stPosLoop.motor_encoder - llPosFbk_save)*fSpdFb_index/80;
      llPosFbk_save = stPosLoop.motor_encoder;
    }
#endif
    
    //    if(SVPWMEOCEvent())
    //    {      
    if(sys_state.bit.servo_init_flag > 0)
    {       
      MCL_Calc_BusVolt();
      if(h_ADCBusvolt >= voltage_adj_h)
        error_flag.bit.voltage_over_flag = 1;
      
#ifdef FCT_TEST
      if(sys_state.bit.fct_flag > 0)
      {
        if(sys_state.bit.fct_flag == 1)
        {
          if(sys_state.bit.encoder_learn_flag == 0)
            sys_state.bit.encoder_learn_flag = 1;
//          if(sys_state.bit.encoder_learn_flag == 5)
           sys_state.bit.fct_flag = 2;
        }
        else if(sys_state.bit.fct_flag == 2)
        {
          if((sys_state.bit.encoder_learn_flag == 5) || (error_flag.bit.learn_flag > 0))
            sys_state.bit.fct_flag = 3;
        }
        else if(sys_state.bit.fct_flag == 3)
        {
          sys_state.bit.fct_flag = 0;
          usRegHoldingBuf[99] = ((u8)error_flag.bit.voltage_low_flag) | ((u8)error_flag.bit.voltage_over_flag) |(((u8)error_flag.bit.short_circuit)<<1)\
          |(((u8)error_flag.bit.temperature_flag)<<2)|(((u8)error_flag.bit.learn_flag)<<3);//error_flag.abyte;
          error_flag.bit.temperature_flag = 1;

//          can_fb_data[PARA_FCT_JOINT] = ((u8)error_flag.bit.voltage_low_flag) | ((u8)error_flag.bit.voltage_over_flag) |(((u8)error_flag.bit.short_circuit)<<1)\
//          |(((u8)error_flag.bit.temperature_flag)<<2)|(((u8)error_flag.bit.learn_flag)<<3);//error_flag.abyte;
//          can_fct_feecback();
//          can_fb_data[PARA_FCT_JOINT] = 0;
        }
      }
#endif
      if(error_flag.abyte > 0)
      {
        error_ob1 = error_flag.abyte;
        MCL_SetFault(OVERHEAT);
        sys_state.bit.joint_brake_flag = 1;
        JOINT_BRAKE_ON();
        if(sys_state.bit.encoder_learn_flag < 5)
          sys_state.bit.encoder_learn_flag = 0;
      }
      else
      {   
        if(sys_state.bit.encoder_learn_flag < 5)//1-松刹车 2-定位 3-微调 4-等待通讯 5-完成
        {
          position_cmd_discrete_flag = 1;
          MA300_learn_deal_float();
          if(sys_state.bit.encoder_learn_flag == 2)
            FOC_Model_MA300_Learn_Float();
          else if(sys_state.bit.encoder_learn_flag == 3)
          {
            CrtlMode_switch();
            FOC_Model_Float();
          }
        }
        else
        {
          switch (State)
          {
          case RUN:
            
            pre_FOC_deal();
            FOC_Model_Float();
            
            break;       
            
          default:
            break;
          }
        }
      }
      
      if(tim1_dir() == 0)
      {
        //yyz_ob_t[1] = TIM1->CNT;
      }
      
      if((step & 0x01) == 0)
      {
        //ps_loop_flag = 0;
      }
      else
      {
        //ps_loop_flag = 1;
        
        if(step == 1)
        {}
        else if(step == 33)
        {}
        else if(step == 3)
        {
          voltage_low_con();
        }
        else if(step == 35)
        {
          //temperature_sample();
        }
        else if(step == 5)
        {
          joint_brake();
        }
        else if(step == 37)
        {}
        else if(step == 7)
        {}
        else if(step == 39)
        {}
        else if(step == 9)
        {
#if(SENSOR != INC_CODER)
//#ifndef FCT_TEST
          if((can_error_count > 0) && (sys_state.bit.fct_flag == 0))
          {
            if(can_error_count < 120)
              can_error_count ++;
            else
            {
              State = STOP;
              sys_state.bit.joint_brake_flag = 1;
              joint_brake_count = 500;
            }
          }
//#endif
#endif
        }
        else if(step == 41)
        {}
        else if(step == 11)
        {}
#ifndef TEST_MODE
        else if(step == 43)
        {
#ifndef CLAW
          motor_block();
#endif
        }
#endif
        else if(step == 13)
        {}
        else if(step == 45)
        {}
        else if(step == 15)
        {}
        else if(step == 47)
        {}
      }
      
      if((test_joint_tpye & 0x80) != 0)
      {
        test_joint_tpye &= 0x7F;
        if(test_joint_tpye == 0)
        {
          RIGID_SET = 10;//5;//10;
          INERTIA_LOAD = 5.0f;//6.0f;//8.0f;        //负载的惯量比
          I_MS_ILOOP = 0.6;           //电流环积分时间常数  单位：ms
          TRQ_MAX = 2.4f;
          L__H_MOTOR = L__H_MOTOR_6620;//电机电感值 单位:L
          R_MOTOR = R_MOTOR_6620;//电机电阻值 单位:欧姆
          VPK_PERKRPM_MOTOR = VPK_PERKRPM_MOTOR_6620;//1000r/min时线电压峰值
          INERTIA_MOTOR = INERTIA_MOTOR_6620;//电机的惯量  单位：kg*m^2     
          servo_para_structure.position_kp = 8.0;
          #if (ICS2_SENSOR == 71240)
            C1A_MV = 132.0;
          #elif (ICS2_SENSOR == 1200)
            C1A_MV = 120.0;
          #endif
          reducer_ratio =  REDUCER_RATIO_B;
          position_kp_ls_table[0] = 10.0f;
          speed_it_ls_table[0] = 140.0f;
        }
        else if(test_joint_tpye == 1)
        {
          RIGID_SET = 8;
          INERTIA_LOAD = 8.0f;        //负载的惯量比
          I_MS_ILOOP = 0.6;           //电流环积分时间常数  单位：ms
          TRQ_MAX = 1.2f;
          L__H_MOTOR = L__H_MOTOR_5020;//电机电感值 单位:L
          R_MOTOR = R_MOTOR_5020;//电机电阻值 单位:欧姆
          VPK_PERKRPM_MOTOR = VPK_PERKRPM_MOTOR_5020;//1000r/min时线电压峰值
          INERTIA_MOTOR = INERTIA_MOTOR_5020;//电机的惯量  单位：kg*m^2      
          servo_para_structure.position_kp = 10.0f;
          #if (ICS2_SENSOR == 71240)
            C1A_MV = 132.0;
          #elif (ICS2_SENSOR == 1200)
            C1A_MV = 240.0;
          #endif
          reducer_ratio =  REDUCER_RATIO_S;
          speed_kp_ls_table[0] = 14.0f;
          speed_it_ls_table[0] = 100.0f;
        }
        else if(test_joint_tpye == 2)
        {
          RIGID_SET = 10;
          INERTIA_LOAD = 5.0f;//6.0f;//8.0f;        //负载的惯量比
          I_MS_ILOOP = 0.6;           //电流环积分时间常数  单位：ms
          TRQ_MAX = 2.4f;
          L__H_MOTOR = L__H_MOTOR_6640;//电机电感值 单位:L
          R_MOTOR = R_MOTOR_6640;//电机电阻值 单位:欧姆
          VPK_PERKRPM_MOTOR = VPK_PERKRPM_MOTOR_6640;//1000r/min时线电压峰值
          INERTIA_MOTOR = INERTIA_MOTOR_6640;//电机的惯量  单位：kg*m^2      
          servo_para_structure.position_kp = 8.0f;//10.0f;
          #if (ICS2_SENSOR == 71240)
            C1A_MV = 132.0;
          #elif (ICS2_SENSOR == 1200)
            C1A_MV = 120.0;
          #endif
          reducer_ratio =  REDUCER_RATIO_B;
          position_kp_ls_table[0] = 10.0f;
          speed_it_ls_table[0] = 140.0f;
        }

        sys_state.bit.joint_encoder_nocal = 1;
        backlash_structure.init = 0;
        
        SysInit();
      }
      
#ifdef TEST_REDUCER
      test_reducer_port_chk();
#endif
      
      if(spd_dif_count < 159)
        spd_dif_count ++;
      else
      {
        spd_dif_count = 0;
        spd_dif = stPosLoop.joint_encoder - encoder16_save;
        spd_dif_motor = motor_encoder_data - motor_encoder_data_save;
        if(spd_dif != 0)
          reducer_ratio_ob = spd_dif_motor/spd_dif;
        else
          reducer_ratio_ob = reducer_ratio;
#ifndef ICMU_CAL        
        if(((spd_dif_motor > 400) || (spd_dif_motor < -400)) && ((reducer_ratio_ob > (reducer_ratio + 10)) ||  (reducer_ratio_ob < (reducer_ratio - 10))) && (sys_state.bit.encoder_learn_flag == 5) && (sys_state.bit.brake_release_flag == 0))
        {
          if(joint_encoder_error_count < 100)
            joint_encoder_error_count ++;
          else if(error_flag.bit.joint_encoder_error == 0)
          {
            if(sys_state.bit.joint_encoder_cal_flag == 0)
            {
              error_flag.bit.joint_encoder_error = 1;
              //error_ob2 = spd_dif;
              //error_ob3 = spd_dif_motor;
            }
          }
        }
        else
          joint_encoder_error_count = 0;
#endif
        
        motor_encoder_data_save = motor_encoder_data;
        encoder16_save = stPosLoop.joint_encoder;
      }  
      
#ifndef ICMU_CAL
      if(((stPosLoop.joint_encoder_enc > 3600) || (stPosLoop.joint_encoder_enc < -3600)) && (sys_state.bit.encoder_learn_flag == 5))
      {
        if(sys_state.bit.joint_encoder_cal_flag == 0)
        {
          error_flag.bit.joint_encoder_error = 1;
//          if(error_ob1 == 0)
//          {
//            error_ob1 = icmu_data;//_log[0];
//            error_ob2 = icmu_data_log[1];
//          }
        }
      }
#endif

      
#ifdef CLAW
      if(claw_motor_encoder32 > 0)
      {
        claw_position = claw_motor_encoder32*100/claw_distance;
        usRegHoldingBuf[5] = claw_position;
      }
      else
        claw_position = 0;
#endif
      
      if(step < 63)
        step ++;
      else
        step = 0;  
    }
    else
    {
      ini_process();
    }
    ps_loop_flag = 1 - ps_loop_flag;
    //Line_Fit();
    spd_line_fit();
    ad_handle_1();
    //GPIOB->BSRRH = GPIO_Pin_6;
  }
  //TEST_OFF()
  IWDG_ReloadCounter();
}

//dyl
void TIM4_IRQHandler(void)
{//mbus
  TIMERExpiredISR();
  TIM_ClearITPendingBit(TIM4, TIM_IT_Update);  
  uart3_error_count = 0;
//dyl  error_flag.bit.uart2_error_flag  = 0;
}

void USART3_IRQHandler(void)//mbus
{//mbus
  if(USART_GetITStatus(USART3, USART_IT_RXNE) == SET)
  {		
          prvvUARTRxISR();
          USART_ClearITPendingBit(USART3, USART_IT_RXNE);
  }
  
  if(USART_GetITStatus(USART3, USART_IT_TXE) == SET)//mbus TX改TC，且可能需要清标志（参考莫妮卡）
  {
          prvvUARTTxReadyISR();
          USART_ClearITPendingBit(USART3, USART_IT_TXE);
  }
  //USART3->SR = 0;
}

void UART4_IRQHandler(void)//dyl
{
//  if(USART_GetITStatus(UART4, USART_IT_RXNE) == SET)
//  {		
//
//          USART_ClearITPendingBit(UART4, USART_IT_RXNE);
//  }
//  
//  if(USART_GetITStatus(UART4, USART_IT_TXE) == SET)
//  {
//
//          USART_ClearITPendingBit(UART4, USART_IT_TXE);
//  }
  
    unsigned char temp=0;

    if(USART_GetITStatus(UART4, USART_IT_RXNE) != RESET)  
    {
        temp=USART_ReceiveData(UART4);
        ucRxData[ucCnt++]=temp;
	if(temp=='m') 
	{ 
            ucRxFinish=1;
	    ucCnt=0;
	}				
    }
    USART_ClearITPendingBit(UART4, USART_IT_RXNE);
}

void UART5_IRQHandler(void)//dyl
{
  if(USART_GetITStatus(UART5, USART_IT_RXNE) == SET)
  {		

          USART_ClearITPendingBit(UART5, USART_IT_RXNE);
  }
  
  if(USART_GetITStatus(UART5, USART_IT_TXE) == SET)
  {

          USART_ClearITPendingBit(UART5, USART_IT_TXE);
  }
}





/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
