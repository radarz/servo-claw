/******************** (C) COPYRIGHT 2008 STMicroelectronics ********************
* File Name          : stm32f10x_it.c
* Author             : IMS Systems Lab
* Date First Issued  : 21/11/07
* Description        : Main Interrupt Service Routines.
*                      This file provides template for all exceptions handler
*                      and peripherals interrupt service routine.
********************************************************************************
* History:
* 21/11/07 v1.0
* 05/29/08 v2.0
* 07/02/08 v2.0.1
********************************************************************************
* THE PRESENT SOFTWARE WHICH IS FOR GUIDANCE ONLY AIMS AT PROVIDING CUSTOMERS
* WITH CODING INFORMATION REGARDING THEIR PRODUCTS IN ORDER FOR THEM TO SAVE TIME.
* AS A RESULT, STMICROELECTRONICS SHALL NOT BE HELD LIABLE FOR ANY DIRECT,
* INDIRECT OR CONSEQUENTIAL DAMAGES WITH RESPECT TO ANY CLAIMS ARISING FROM THE
* CONTENT OF SUCH SOFTWARE AND/OR THE USE MADE BY CUSTOMERS OF THE CODING
* INFORMATION CONTAINED HEREIN IN CONNECTION WITH THEIR PRODUCTS.
* FOR MORE INFORMATION PLEASE CAREFULLY READ THE LICENSE AGREEMENT FILE LOCATED 
* IN THE ROOT DIRECTORY OF THIS FIRMWARE PACKAGE.
*
* THIS SOURCE CODE IS PROTECTED BY A LICENSE.
* FOR MORE INFORMATION PLEASE CAREFULLY READ THE LICENSE AGREEMENT FILE LOCATED
* IN THE ROOT DIRECTORY OF THIS FIRMWARE PACKAGE.
*******************************************************************************/

/* Includes ------------------------------------------------------------------*/
//#include "stm32f10x_it.h"
#include "stm32f10x_MClib.h"
#include "MC_Globals.h"
#include "stm32f4xx.h"
#include "can_app.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
#define BRAKE_RELEASE_POSITION_DELTA 150
/* Private variables ---------------------------------------------------------*/
flag1 error_flag;
flag2 sys_state; 
Work_mode_t work_mode;
Work_mode_t can_work_mode;

s32 yyz_ob;// = 1000;
s32 yyz_log[21];
u8 log_i;
float yyz_obf[10];
u32 yyz_count[2];
u16 yyz_count1[200][3];
float yyz_countf[200][2];
float yyz_countf1[200][2];
float yyz_countf2[200][2];
u8 yyz_log_i;

u8 icmu_bypass_flag;

u8 step;
s32 voltage_adj;
s32 voltage_adj_h;
s32 voltage_adj_cut;
u8 voltage_cut_count;
u8 voltage_low_count;
u16 voltage_normal_count;

u8 motor_stop_cd;
u16 motor_stop_count;

u16 spd_count;
u16 position_count;
//s16 spd;
s32 spd_filter;
s16 spd_average;

s16 torque_average;

u16 temperature_c;

u16 backlash_delay_count;
u8 backlash_flag;
s16 backlash_comp;
u16 backlash_check_count;
s16 backlash_fb;
s16 backlash_joint_pos;
s16 backlash_motor_pos;

s16 brake_encoder16;

u32 servo_upload_count;
u32 servo_buffer_count;
s16 servo_torque[16000];
s16 servo_speed[16000];
s16 servo_position[16000];

u16 MA300_learn_count;
s32 encoder_offset;
u8 MA300_Learn_angle_count;
s32 MA300_Learn_error_sum;
u16 encoder_cal_count;
s16 spd_fwd;
s16 spd_bwd;

u8 ph_current_zero_count = 0;
u32 hPhaseAOffset_sample;
u32 hPhaseCOffset_sample;

s16 brake_release_position_delta;

u8 test_reducer_port_high_count;
u8 test_reducer_port_low_count;
u8 test_reducer_port_high_flag;
u32 test_reducer_count;
float test_motor_v;
float test_motor_toqrue;
u8 test_reducer_fail_flag;

s32 fitPosFbk;
u16 spd_fit_count;
s16 spd_fit;

s16 last_jPosFbk;
float X[10] = {0,1,2,3,4,5,6,7,8,9};
float Y[10] = {0,1,2,3,4,5,6,7,8,9};
float K=0;               //拟合直线的斜率
float R=0;               //拟合直线的截距
float x_sum=0;   //数组 X[N] 个元素求和 并求平均值
float y_sum=0;   //数组 Y[N] 个元素求和 并求平均值
float x_square_sum=0;    //数组 X[N] 个个元素的平均值
float x_multiply_y=0;    //数组 X[N]和Y[N]对应元素的乘机

u32 joint_encoder_cal_count;
u16 position_loop_init_count_down;
u16 position_cmd_error_threshold;

//u16 wr_addr[20]={0xD25A,0xD217,0xD205,0xD20F,0xD201,0xD207,0xD202,0xD208,0xD203,0xD209,0xD204,0xD20A,0xD252,0xD253,0xD254,0xD255,0xD256,0xD257,0xD258,0xD259,};
//u16 wr_data[20]={0x0200,0x0000,0x8000,0x0500,0x0000,0x0100,0x4100,0x0400,0x0000,0x0000,0x0100,0x0000,0x0800,0x1000,0xDF00,0xD000,0xDF00,0x0E00,0x1200,0x4100,};

//u16 wr_addr[19]={0xD205,0xD20F,0xD201,0xD207,0xD202,0xD208,0xD203,0xD209,0xD204,0xD20A,0xD252,0xD253,0xD254,0xD255,0xD256,0xD257,0xD258,0xD259,0xD275};
//u16 wr_data[19]={0x8800,0x0500,0x0000,0x0100,0x4100,0x0400,0x0000,0x0000,0x0100,0x0000,0x0800,0x1000,0xDF00,0xD000,0xDF00,0x0E00,0x1200,0x4100,0x0300};

#define CENAC    0xD205  //
#define CMPC     0xD20F  //
#define CGX_M    0xD201  //2
#define CGX_N    0xD207  //4
//0x00=0,0x40=0
#define CVOSS_M  0xD202  //-4
#define CVOSS_N  0xD208  //0
#define CVOSC_M  0xD203  //-2
#define CVOSC_N  0xD209  //2
#define CPH_M    0xD204  //1
#define CPH_N    0xD20A  //0
//0x0=0,0x7=7,0x8=-8,0xF=-1
#define CSPO_0_B 0xD252  //1,-6
#define CSPO_2_1 0xD253  //1,1
#define CSPO_4_3 0xD254  //-4,0
#define CSPO_6_5 0xD255  //-3,-2
#define CSPO_8_7 0xD256  //-4,-2
#define CSPO_10_9 0xD257 //0,-4
#define CSPO_12_11 0xD258//2,0
#define CSPO_14_13 0xD259//7,-1

u16 wr_addr[19]={CENAC,CMPC,CGX_M,CGX_N,CVOSS_M,CVOSS_N,CVOSC_M,CVOSC_N,CPH_M,CPH_N,CSPO_0_B,CSPO_2_1,CSPO_4_3,CSPO_6_5,CSPO_8_7,CSPO_10_9,CSPO_12_11,CSPO_14_13,0xD275};
u16 wr_data[19]={0x8800,0x0500,0x0200,0x0400,0x4400,0x0000,0x4200,0x0200,0x0100,0x0000, 0x1A00, 0x1100, 0xC000, 0xDE00, 0xCE00, 0x0C00,  0x2000,   0x7F00,   0x0300};

#if(ICS2_SENSOR == 1200)
const u16 temperature_table[121]={
//34841	,
//34786	,
//34729	,
//34670	,
//34609	,
//34546	,
//34480	,
//34413	,
//34343	,
//34271	,
//34196	,
//34119	,
//34040	,
//33958	,
//33874	,
//33787	,
//33697	,
//33605	,
//33510	,
//33412	,
//33312	,
//33209	,
//33103	,
//32994	,
//32882	,
//32768	,
//32650	,
//32530	,
//32406	,
//32280	,
//32150	,
//32018	,
//31882	,
//31744	,
//31603	,
//31458	,
//31311	,
//31160	,
//31007	,
//30850	,
//30691	,
//30528	,
//30363	,
//30194	,
//30023	,
//29849	,
//29672	,
//29492	,
//29310	,
//29125	,
//28937	,
//28746	,
//28553	,
//28357	,
//28159	,
//27959	,
//27756	,
//27551	,
//27343	,
//27134	,
//26922	,
//26709	,
//26493	,
//26276	,
//26056	,
//25836	,
//25613	,
//25389	,
//25164	,
//24937	,
//24709	,
//24480	,
//24250	,
//24019	,
//23787	,
//23554	,
//23320	,
//23086	,
//22852	,
//22617	,
//22381	,
//22145	,
//21909	,
//21674	,
//21438	,
//21202	,
//20966	,
//20731	,
//20496	,
//20261	,
//20027	,
//19794	,
//19561	,
//19329	,
//19098	,
//18868	,
//18639	,
//18410	,
//18183	,
//17957	,
//17733	,
//17509	,
//17287	,
//17067	,
//16847	,
//16630	,
//16413	,
//16199	,
//15986	,
//15775	,
//15565	,
//15358	,
//15152	,
//14947	,
//14745	,
//14545	,
//14346	,
//14150	,
//13955	,
//13763	,
//13572	,
  
26791	,
26470	,
26143	,
25813	,
25478	,
25139	,
24797	,
24452	,
24103	,
23752	,
23398	,
23043	,
22685	,
22327	,
21967	,
21606	,
21245	,
20884	,
20522	,
20161	,
19801	,
19442	,
19085	,
18728	,
18374	,
18022	,
17672	,
17325	,
16980	,
16639	,
16301	,
15966	,
15635	,
15308	,
14984	,
14665	,
14350	,
14039	,
13733	,
13431	,
13134	,
12841	,
12553	,
12270	,
11993	,
11719	,
11451	,
11188	,
10930	,
10677	,
10428	,
10185	,
9947	,
9713	,
9485	,
9261	,
9042	,
8828	,
8618	,
8414	,
8213	,
8018	,
7827	,
7640	,
7457	,
7279	,
7106	,
6936	,
6770	,
6609	,
6451	,
6297	,
6147	,
6000	,
5858	,
5718	,
5583	,
5450	,
5321	,
5195	,
5073	,
4953	,
4837	,
4723	,
4613	,
4505	,
4400	,
4297	,
4198	,
4100	,
4006	,
3913	,
3823	,
3736	,
3650	,
3567	,
3486	,
3407	,
3330	,
3255	,
3182	,
3111	,
3041	,
2974	,
2908	,
2843	,
2781	,
2720	,
2660	,
2602	,
2546	,
2491	,
2437	,
2384	,
2333	,
2284	,
2235	,
2188	,
2141	,
2096	,
2052	,
};
#else
const u16 temperature_table[121]={
31674	,
31624	,
31572	,
31518	,
31463	,
31405	,
31346	,
31284	,
31221	,
31155	,
31087	,
31017	,
30945	,
30871	,
30794	,
30715	,
30634	,
30550	,
30463	,
30375	,
30283	,
30190	,
30093	,
29994	,
29893	,
29789	,
29682	,
29572	,
29460	,
29345	,
29227	,
29107	,
28984	,
28858	,
28730	,
28598	,
28464	,
28327	,
28188	,
28046	,
27900	,
27753	,
27602	,
27449	,
27294	,
27135	,
26975	,
26811	,
26645	,
26477	,
26306	,
26133	,
25957	,
25779	,
25599	,
25417	,
25232	,
25046	,
24857	,
24667	,
24475	,
24280	,
24084	,
23887	,
23688	,
23487	,
23285	,
23081	,
22876	,
22670	,
22463	,
22255	,
22045	,
21835	,
21624	,
21413	,
21200	,
20988	,
20774	,
20560	,
20346	,
20132	,
19918	,
19703	,
19489	,
19274	,
19060	,
18846	,
18633	,
18419	,
18207	,
17994	,
17783	,
17572	,
17362	,
17153	,
16944	,
16737	,
16530	,
16325	,
16121	,
15918	,
15716	,
15515	,
15316	,
15118	,
14921	,
14726	,
14533	,
14341	,
14150	,
13961	,
13774	,
13589	,
13405	,
13223	,
13042	,
12863	,
12687	,
12511	,
12338	,
};
#endif
/* Private function prototypes -----------------------------------------------*/
/* Private functions ---------------------------------------------------------*/

void pwm_all_off(void)
{
  TIM1->CCER &= 0xFAAA;
  TIM1->EGR |= 0x0020;
  Stat_Volt_q_d.qV_Component1 = 0;
  Stat_Volt_q_d.qV_Component2 = 0;
}

void pwm_enable(void)
{
  TIM1->CCER |= 0x0555;
  TIM1->EGR |= 0x0020;
}


void dto_lock_drive(void)
{
  TIM1->CCR1 = 0;
  TIM1->CCR2 = 0;
  TIM1->CCR3 = 0;
  pwm_enable();
}

void motor_block(void)
{
  float iq_abs;
  s16 spd_abs;
  
  if(stTrqLoop.fIq < 0)
    iq_abs = -stTrqLoop.fIq;
  else
    iq_abs = stTrqLoop.fIq;
  
  if(spd_dif_motor < 0)
    spd_abs = -spd_dif_motor;
  else
    spd_abs = spd_dif_motor;
  
  if((spd_abs <= 300) && (State == RUN) && (iq_abs >= stTrqLoop.fIqMax*8/10))
  {	
    motor_stop_cd = 0;
    if(motor_stop_count < MOTOR_STOP_CONST)			//500*62.5us*64 = 2s
      motor_stop_count ++;
    else
    {
      error_flag.bit.motor_stop_flag = 1;
      motor_stop_count = 0;
    }
  }
}


void temperature_sample(void)
{
  if(h_ADCCtemp > temperature_table[temperature_c])
  {
    if(temperature_c > 0)
      temperature_c --;
  }
  else if(h_ADCCtemp < temperature_table[temperature_c])
  {
    if(temperature_c < 120)
      temperature_c ++;
  }
  
  if(sys_state.bit.fct_flag == 0)
  {
    if(temperature_c >= 80)
      error_flag.bit.temperature_flag = 1;
  }
  else
  {
    if(temperature_c != 0) 
      error_flag.bit.temperature_flag = 1;
  }
}

void voltage_low_con(void)
{
  if(h_ADCBusvolt < voltage_adj_cut)				// <42V?
  {
//    if(voltage_cut_count < 3)			//
//      voltage_cut_count++;
//    else
    {
#ifndef TEST_MODE
      error_flag.bit.voltage_low_flag = 1;
#endif
      voltage_normal_count = 0;
    }
  }
  else if ((h_ADCBusvolt > voltage_adj) && (h_ADCBusvolt < voltage_adj_h))
  {
    if(voltage_normal_count < VOLTAGE_NORMAL_ADD_COUNT)			//
      voltage_normal_count++;
    else
    {
      error_flag.bit.voltage_low_flag = 0;
      error_flag.bit.voltage_over_flag = 0;
      voltage_cut_count = 0;
    }
  }
}



void ad_handle_1(void)
{
//  ADC1->SQR3 = BUS_VOLT_FDBK_CHANNEL;
//  ADC2->SQR3 = C_TEMP_CHANNEL;//HANDLE_CHANNEL;
//  
//  //ADC1->SR &= 0xFFFD;
//  //ADC1->CR2 |= 0x00400000;
//  ADC_SoftwareStartConv(ADC1);
//  ADC_SoftwareStartConv(ADC2);
}

void ad_handle_2(void)
{
//  while((ADC1->SR & 0x00000002) == 0);  //wait for ADC convertion complete
//  {}
//  while((ADC2->SR & 0x00000002) == 0);  //wait for ADC convertion complete
//  {}
//  h_ADCBusvolt = ADC1->DR >> 1;
//  h_ADCCtemp = ADC2->DR >> 1;//h_ADCHandle = ADC2->DR >> 1;
//  
//  ADC1->SQR3 = CURRENT_CHANNEL;
//  ADC2->SQR3 = TEMP_FDBK_CHANNEL;
//  ADC1->SR &= 0xFFFD;
//  ADC2->SR &= 0xFFFD;
//  //ADC1->CR2 |= 0x00400000;
//  //ADC_SoftwareStartConv(ADC1);
}

void ad_handle_3(void)
{
//  while((ADC1->SR & 0x00000002) == 0);  //wait for ADC convertion complete
//  {}
//  h_ADCCurrent = ADC1->DR >> 1;
//  h_ADCBmf = ADC2->DR >> 1;
//
//  ADC1->SQR3 = C_TEMP_CHANNEL;
//  ADC2->SQR3 = M_TEMP_CHANNEL;
//  ADC1->SR &= 0xFFFD;
//  ADC1->CR2 |= 0x00400000;
}

void ad_handle_4(void)
{
//  while((ADC1->SR & 0x00000002) == 0);  //wait for ADC convertion complete
//  {}
//  h_ADCCtemp = ADC1->DR >> 1;
//  h_ADCMtemp = ADC2->DR >> 1;
}

void pid_set(void)
{
//  s16 temp;
  
  PID_Torque_InitStructure.hKp_Gain = PID_Torque_InitStructure.hKp_Gain_set;
  PID_Torque_InitStructure.hKi_Gain = PID_Torque_InitStructure.hKi_Gain_set;
  PID_Torque_InitStructure.hKd_Gain = PID_Torque_InitStructure.hKd_Gain_set;
  
  PID_Flux_InitStructure.hKp_Gain = PID_Torque_InitStructure.hKp_Gain_set;
  PID_Flux_InitStructure.hKi_Gain = PID_Torque_InitStructure.hKi_Gain_set;
  PID_Flux_InitStructure.hKd_Gain = PID_Torque_InitStructure.hKd_Gain_set;
 
  PID_Speed_InitStructure.hKp_Gain = PID_Speed_InitStructure.hKp_Gain_set;
  PID_Speed_InitStructure.hKi_Gain = PID_Speed_InitStructure.hKi_Gain_set;
  PID_Speed_InitStructure.hKd_Gain = PID_Speed_InitStructure.hKd_Gain_set;    

  PID_Position_InitStructure.hKp_Gain = PID_Position_InitStructure.hKp_Gain_set;
  PID_Position_InitStructure.hKi_Gain = PID_Position_InitStructure.hKi_Gain_set;
  PID_Position_InitStructure.hKd_Gain = PID_Position_InitStructure.hKd_Gain_set;
 
}

void joint_brake(void)
{
#if(BRAKE_MODE == 0)
  if(sys_state.bit.joint_brake_flag == 1)
  {
    if(joint_brake_count > 0)
    {
      BRAKE_F()
      joint_brake_count --;
    }
    else
    {
      BRAKE_DIS()
    }
  }
  else
  {
    if(joint_brake_count > 0)
    {
      BRAKE_R()
      joint_brake_count --;
    }
    else
    {
      BRAKE_DIS()
    }
  }
#elif (BRAKE_MODE == 1)
#ifdef FCT_TEST
  if(sys_state.bit.fct_flag == 0)
  {
#endif
    if(sys_state.bit.joint_brake_flag == 1)
    {
      JOINT_BRAKE_ON();
    }
    else
    {
      if(joint_brake_l2_count < 600)
      {
        joint_brake_l2_count ++;
        JOINT_BRAKE_OFF_L1();
      }
      else
        JOINT_BRAKE_OFF_L2();
    }
#ifdef FCT_TEST
  }
  else
      JOINT_BRAKE_OFF_L2();
#endif
#endif
}

void IC_HAUS_ini(void)
{
//  u16 temp;
  //u8 ic_haus_ini_count;
//  for(u16 i=0;i<19;i++)
//  {
//    GPIOA->BSRRH = GPIO_Pin_4;
//    
//    SPI_I2S_SendData(SPI1,wr_addr[i]);
//    while(SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET)
//    {}
//    encoder_data = SPI1->DR;
//
//    SPI_I2S_SendData(SPI1,wr_data[i]); 
//    while(SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET)
//    {}
//    encoder_data = SPI1->DR;
//    
//    if((i >= 2) && (i <= 17))
//    {
//      //GPIOA->BSRRH = GPIO_Pin_4;
//      temp = 0x9700|(wr_addr[i]&0x00FF);
//      SPI_I2S_SendData(SPI1,temp);
//      while(SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET)
//      {}
//      GPIOA->BSRRL = GPIO_Pin_4;
//      encoder_data = SPI1->DR;
//      for(u16 j=0;j< 100;j++)
//      {
//      }
//      GPIOA->BSRRH = GPIO_Pin_4;
//      SPI_I2S_SendData(SPI1,0xAD00); 
//      while(SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET)
//      {}
//      encoder_data = SPI1->DR;
//      SPI_I2S_SendData(SPI1,0x0000); 
//      while(SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET)
//      {}
//      encoder_data = SPI1->DR;
//      //GPIOA->BSRRL = GPIO_Pin_4;
//      
//      if(encoder_data != wr_data[i])
//        i --;
//    }
//    GPIOA->BSRRL = GPIO_Pin_4;
//    for(u16 j=0;j< 100;j++)
//    {
//    }
//  }
  
  JCODER_READ_START();//reset IC_HAUS to read EEPROM
  SPI_I2S_SendData(SPI1,0xD275);
  while(SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET)
  {}
  encoder_data = SPI1->DR;

  SPI_I2S_SendData(SPI1,0x0700); 
  while(SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET)
  {}
  encoder_data = SPI1->DR;
  JCODER_READ_END();
}

void IC_HAUS_read(void)
{
  u16 temp;
  //u8 ic_haus_ini_count;
  for(u16 i=0;i<19;i++)
  {
    JCODER_READ_START();
    
//    SPI_I2S_SendData(SPI1,wr_addr[i]);
//    while(SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET)
//    {}
//    encoder_data = SPI1->DR;
//
//    SPI_I2S_SendData(SPI1,wr_data[i]); 
//    while(SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET)
//    {}
//    encoder_data = SPI1->DR;
    
    if((i >= 2) && (i <= 17))
    {
      //GPIOA->BSRRH = GPIO_Pin_4;
      temp = 0x9700|(wr_addr[i]&0x00FF);
      SPI_I2S_SendData(SPI1,temp);
      while(SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET)
      {}
      JCODER_READ_END();
      encoder_data = SPI1->DR;
      for(u16 j=0;j< 100;j++)
      {
      }
      JCODER_READ_START();
      SPI_I2S_SendData(SPI1,0xAD00); 
      while(SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET)
      {}
      encoder_data = SPI1->DR;
      SPI_I2S_SendData(SPI1,0x0000); 
      while(SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET)
      {}
      encoder_data = SPI1->DR;
      //GPIOA->BSRRL = GPIO_Pin_4;
      
      wr_data[i] = encoder_data;
//      if(encoder_data != wr_data[i])
//        i --;
    }
    JCODER_READ_END();
    for(u16 j=0;j< 100;j++)
    {
    }
  } 

  if(GX_M >= 0)
    wr_data[2] = GX_M << 8;
  else
    wr_data[2] = (0x40 - GX_M) << 8;
  if(GX_N >= 0)
    wr_data[3] = GX_N << 8;
  else
    wr_data[3] = (0x40 - GX_N) << 8;
  if(VOSS_M >= 0)
    wr_data[4] = VOSS_M << 8;
  else
    wr_data[4] = (0x40 - VOSS_M) << 8;
  if(VOSS_N >= 0)
    wr_data[5] = VOSS_N << 8;
  else
    wr_data[5] = (0x40 - VOSS_N) << 8;
  if(VOSC_M >= 0)
    wr_data[6] = VOSC_M << 8;
  else
    wr_data[6] = (0x40 - VOSC_M) << 8;
  if(VOSC_N >= 0)
    wr_data[7] = VOSC_N << 8;
  else
    wr_data[7] = (0x40 - VOSC_N) << 8;
  if(PH_M >= 0)
    wr_data[8] = PH_M << 8;
  else
    wr_data[8] = (0x40 - PH_M) << 8;
  if(PH_N >= 0)
    wr_data[9] = PH_N << 8;
  else
    wr_data[9] = (0x40 - PH_N) << 8;
  //0x0=0,0x7=7,0x8=-8,0xF=-1
  if(SPO_B >= 0)
    wr_data[10] = SPO_B << 8;
  else
    wr_data[10] = (0x10 + SPO_B) << 8;
  if(SPO_0 >= 0)
    wr_data[10] |= (SPO_0 << 12);
  else
    wr_data[10] |= ((0x10 + SPO_0) << 12);
  if(SPO_1 >= 0)
    wr_data[11] = SPO_1 << 8;
  else
    wr_data[11] = (0x10 + SPO_1) << 8;
  if(SPO_2 >= 0)
    wr_data[11] |= (SPO_2 << 12);
  else
    wr_data[11] |= ((0x10 + SPO_2) << 12);
  if(SPO_3 >= 0)
    wr_data[12] = SPO_3 << 8;
  else
    wr_data[12] = (0x10 + SPO_3) << 8;
  if(SPO_4 >= 0)
    wr_data[12] |= (SPO_4 << 12);
  else
    wr_data[12] |= ((0x10 + SPO_4) << 12);
  if(SPO_5 >= 0)
    wr_data[13] = SPO_5 << 8;
  else
    wr_data[13] = (0x10 + SPO_5) << 8;
  if(SPO_6 >= 0)
    wr_data[13] |= (SPO_6 << 12);
  else
    wr_data[13] |= ((0x10 + SPO_6) << 12);
  if(SPO_7 >= 0)
    wr_data[14] = SPO_7 << 8;
  else
    wr_data[14] = (0x10 + SPO_7) << 8;
  if(SPO_8 >= 0)
    wr_data[14] |= (SPO_8 << 12);
  else
    wr_data[14] |= ((0x10 + SPO_8) << 12);
  if(SPO_9 >= 0)
    wr_data[15] = SPO_9 << 8;
  else
    wr_data[15] = (0x10 + SPO_9) << 8;
  if(SPO_10 >= 0)
    wr_data[15] |= (SPO_10 << 12);
  else
    wr_data[15] |= ((0x10 + SPO_10) << 12);  
  if(SPO_11 >= 0)
    wr_data[16] = SPO_11 << 8;
  else
    wr_data[16] = (0x10 + SPO_11) << 8;
  if(SPO_12 >= 0)
    wr_data[16] |= (SPO_12 << 12);
  else
    wr_data[16] |= ((0x10 + SPO_12) << 12);
  if(SPO_13 >= 0)
    wr_data[17] = SPO_13 << 8;
  else
    wr_data[17] = (0x10 + SPO_13) << 8;
  if(SPO_14 >= 0)
    wr_data[17] |= (SPO_14 << 12);
  else
    wr_data[17] |= ((0x10 + SPO_14) << 12);
  
  
  temp = wr_data[2] >> 8;
  if(temp < 0x40)
    GX_M = temp;
  else
    GX_M = 0x40 - temp;

  temp = wr_data[3] >> 8;
  if(temp < 0x40)
    GX_N = temp;
  else
    GX_N = 0x40 - temp;
  
  temp = wr_data[4] >> 8;
  if(temp < 0x40)
    VOSS_M = temp;
  else
    VOSS_M = 0x40 - temp;
  
  temp = wr_data[5] >> 8;
  if(temp < 0x40)
    VOSS_N = temp;
  else
    VOSS_N = 0x40 - temp;
  
  temp = wr_data[6] >> 8;
  if(temp < 0x40)
    VOSC_M = temp;
  else
    VOSC_M = 0x40 - temp;
  
  temp = wr_data[7] >> 8;
  if(temp < 0x40)
    VOSC_N = temp;
  else
    VOSC_N = 0x40 - temp;
  
  temp = wr_data[8] >> 8;
  if(temp < 0x40)
    PH_M = temp;
  else
    PH_M = 0x40 - temp;
  
  temp = wr_data[9] >> 8;
  if(temp < 0x40)
    PH_N = temp;
  else
    PH_N = 0x40 - temp;
  
  temp = wr_data[10] >> 8;
  if(temp < 0x08)
    SPO_B = temp;
  else
    SPO_B = temp - 0x10;

  temp = wr_data[10] >> 12;
  if(temp < 0x08)
    SPO_0 = temp;
  else
    SPO_0 = temp - 0x10;
  
  temp = wr_data[11] >> 8;
  if(temp < 0x08)
    SPO_1 = temp;
  else
    SPO_1 = temp - 0x10;

  temp = wr_data[11] >> 12;
  if(temp < 0x08)
    SPO_2 = temp;
  else
    SPO_2 = temp - 0x10;
  
  temp = wr_data[12] >> 8;
  if(temp < 0x08)
    SPO_3 = temp;
  else
    SPO_3 = temp - 0x10;

  temp = wr_data[12] >> 12;
  if(temp < 0x08)
    SPO_4 = temp;
  else
    SPO_4 = temp - 0x10;
  
  temp = wr_data[13] >> 8;
  if(temp < 0x08)
    SPO_5 = temp;
  else
    SPO_5 = temp - 0x10;

  temp = wr_data[13] >> 12;
  if(temp < 0x08)
    SPO_6 = temp;
  else
    SPO_6 = temp - 0x10; 
  
  temp = wr_data[14] >> 8;
  if(temp < 0x08)
    SPO_7 = temp;
  else
    SPO_7 = temp - 0x10;

  temp = wr_data[14] >> 12;
  if(temp < 0x08)
    SPO_8 = temp;
  else
    SPO_8 = temp - 0x10; 
  
  temp = wr_data[15] >> 8;
  if(temp < 0x08)
    SPO_9 = temp;
  else
    SPO_9 = temp - 0x10;

  temp = wr_data[15] >> 12;
  if(temp < 0x08)
    SPO_10 = temp;
  else
    SPO_10 = temp - 0x10; 
  
  temp = wr_data[16] >> 8;
  if(temp < 0x08)
    SPO_11 = temp;
  else
    SPO_11 = temp - 0x10;

  temp = wr_data[16] >> 12;
  if(temp < 0x08)
    SPO_12 = temp;
  else
    SPO_12 = temp - 0x10; 
  
  temp = wr_data[17] >> 8;
  if(temp < 0x08)
    SPO_13 = temp;
  else
    SPO_13 = temp - 0x10;

  temp = wr_data[17] >> 12;
  if(temp < 0x08)
    SPO_14 = temp;
  else
    SPO_14 = temp - 0x10; 
}

void brake_release(void)
{
  s16 position_delta;
  if(brake_release_count == 0)
  {
    brake_release_count ++;
    spd_reg.fRefMax = 50.0;//松刹车电机限速
    spd_reg.fRefMin = -50.0;
    if(can_torque_ref >= 0)//根据当前扭矩方向确定电机先动方向
      brake_release_position_delta = BRAKE_RELEASE_POSITION_DELTA;//松刹车位置变化量
    else
      brake_release_position_delta = -BRAKE_RELEASE_POSITION_DELTA;
    brake_encoder16 = stPosLoop.joint_encoder;
    foc_position_cmd = brake_encoder16 + brake_release_position_delta;
    if(backlash_structure.init == 2)
      backlash_structure.init = 1;
  }
  else if(brake_release_count < 16000)
  {
    brake_release_count ++;
    foc_position_cmd = brake_encoder16 + brake_release_position_delta;
  }
  else if(brake_release_count < 32000)
  {  

    foc_position_cmd = brake_encoder16 - brake_release_position_delta;
    position_delta  = foc_position_cmd - stPosLoop.joint_encoder;
    if(position_delta < 0)
      position_delta = - position_delta;
#ifndef ICMU_CAL
    if(position_delta < BRAKE_RELEASE_POSITION_DELTA)// && (sys_state_flag.bit. == 1))
#endif
      brake_release_count ++;
  }
  else if(brake_release_count < 48000)
  {
    brake_release_count ++;
    foc_position_cmd = brake_encoder16;
  }
  else if(brake_release_count == 48000)
  {
    sys_state.bit.brake_release_flag = 0;
    if((backlash_structure.init == 1) && (sys_state.bit.joint_encoder_nocal == 0))
      backlash_structure.init = 2;
    spd_reg.fRefMax = 1800.0;//电机速度上下限恢复
    spd_reg.fRefMin = -1800.0;
  }
  
  work_mode = POSITION_LOOP;
  can_work_mode = POSITION_LOOP;
  can_position_cmd = foc_position_cmd;

  //can_torque_ref = 0;
}

void backlash_check_float(void)
{
  s16 backlash_motor;
  s16 backlash_joint;
  if(backlash_check_count == 0)
  {
    work_mode = SPEED_LOOP;//stInputPara.ffCrtlMode = RUNLOOP_SPEED;
    foc_speed_cmd = -200;//stInputPara.ffSpdSet = -200;
    spd_reg.fOutMax = TRQ_MAX/4;	           //最大转矩限制
    spd_reg.fOutMin = -TRQ_MAX/4;
  }
  else if(backlash_check_count == 32000)
  {
    backlash_joint_pos = stPosLoop.joint_encoder;
    backlash_motor_pos = motor_encoder_data;
    foc_speed_cmd = 200;//stInputPara.ffSpdSet = 200;
  }
  else if(backlash_check_count == 48000)
  {
    backlash_motor = (s16)(backlash_motor_pos - motor_encoder_data)/reducer_ratio;
    if(backlash_motor < 0)
      backlash_motor = -backlash_motor;
    backlash_joint = backlash_joint_pos - stPosLoop.joint_encoder;
    if(backlash_joint < 0)
      backlash_joint = -backlash_joint;
    backlash_fb = (backlash_motor - backlash_joint)*16875/512;//360*60*100/65536
   
    sys_state.bit.backlash_check_flag = 0;
    spd_reg.fOutMax = TRQ_MAX;	           //最大转矩限制
    spd_reg.fOutMin = -TRQ_MAX;
    stInputPara.ffSpdSet = 0;
  }
  backlash_check_count ++;
}

void ini_process(void)
{
//  ad_handle_2();
//  ad_handle_3();
//  ad_handle_4();

  ph_current_zero();//724chk
  motor_encoder_data_save = motor_encoder_data;
  encoder16_save = stPosLoop.joint_encoder; 
  icmu_data_cal_pre = icmu_data_cal;
  
  //motor_encoder32 = icmu_data_cal*reducer_ratio + encoder_data_offset;
}


void position_loop_init(void)
{
  foc_position_cmd_pre = stPosLoop.joint_encoder;
  position_loop_init_count_down = 5;
  position_cmd_error_threshold = 9000;
  //icmu_data_cal_pre = icmu_data_cal;
  
  stPosLoop.joint_encoder_enc = 0;
  stPosLoop.motor_encoder_enc = 0;
  
  stPosLoop.lPosErr = 0;
  stPosLoop.jPosErr = 0;
  stPosLoop.llPosSet = (int64)(stInputPara.ffPosSet);
  stPosLoop.llPosSetOld = stPosLoop.llPosSet;
  
  stPosLoop.lCmdInc = 0;               //位置指令增量
  stPosLoop.iPosCmdCycle = 0;
  stPosLoop.lPosCmdFltOut = 0;
  stPosLoop.lPosCmdACCIn = 0;
  stPosLoop.lPosCmdDivResidue = 0;
  stPosLoop.lPosCmdInSigma = 0;
  stPosLoop.lPosCmdFltCntr = 0;
  stPosLoop.iPosCmdFltBufferPtr = 0;
  stPosLoop.iPosCmdFltCycleStar = 0;  
  for(int16 i=0;i< POSBUFNUM;i++)
  {
    stPosLoop.lPosCmdFltBuffer[i] = 0;
  }
  //servo_interpolation_init();
}

void speed_loop_init(void)
{ 
//  stTrqLoop.fIdRefNew = stTrqLoop.fId;
//  stTrqLoop.fIqRefNew = stTrqLoop.fIq;
//  spd_reg.fUi = 0.0f;
//  spd_reg.fOut = 0.0f;
  //stSpdLoop.fSpdRefReal = stInputPara.ffSpdSet;
  spd_reg.fUi64 = stTrqLoop.fIq * KT_MOTOR;
  stTrqLoop.fIqCmdFltOut = stTrqLoop.fIq;
  stSpdLoop.fIqRef = stTrqLoop.fIqCmdFltOut;
  stSpdLoop.fSpdRefRealOld = stSpdLoop.fSpdRefReal;
  stSpdLoop.fSpdFbd = stPosLoop.motor_encoder_enc * fSpdFb_index;
}

void torque_loop_init(void)
{
  stTrqLoop.fIq = 0;
  stTrqLoop.fId = 0;
  anxid_reg.fUi = 0.0f;
  anxid_reg.fOut = 0.0f;
  anxid_reg.fUi64 = 0.0f;
  anxiq_reg.fUi = 0.0f;
  anxiq_reg.fOut = 0.0f;
  anxiq_reg.fUi64 = 0.0f;  
}

u8 tim1_dir(void)
{
  return (TIM1->CR1 & 0x10);
}

void MA300_learn_deal_float(void)
{
  s16 temp;
  if(sys_state.bit.encoder_learn_flag == 1)
  {
    sys_state.bit.joint_brake_flag = 0;
    if(MA300_learn_count < 8000)
    {
      MA300_learn_count ++;
    }
    else
    {
      sys_state.bit.encoder_learn_flag = 2;
      stSpdLoop.fKp = 14.0f;//servo_para_structure.speed_kp_hs;
      stSpdLoop.fKi = 500.0f;//servo_para_structure.speed_it_hs; 
      INERTIA_LOAD = 2.0f;
      spd_reg.fKp = stSpdLoop.fKp * C2PI * INERTIA_MOTOR * (1.0f + INERTIA_LOAD) * SPD_RPM_TO_RAD;//速度环增益)//stSpdLoop.fKp 速度环增益每个电机都不同
      spd_reg.fKi = PERIOD_PWM_M1K / (stSpdLoop.fKi);
    }
  }
  else if(sys_state.bit.encoder_learn_flag == 2)
  {
    motor_start();
    if(MA300_learn_count < 40000)
    { 
      MA300_learn_count ++;
    }
    else
    {
      motor_encoder_offset = motor_encoder_data;
      sys_state.bit.encoder_learn_flag = 3;
      encoder_cal_count = 0;
      MA300_learn_count = 0;
      MA300_Learn_angle_count ++; 
    }
  }
  else if(sys_state.bit.encoder_learn_flag == 3)
  {
#ifdef ROLL_LEARN
    if(sys_state.bit.fct_flag == 0)
    {
//跳过转动
      sys_state.bit.encoder_learn_flag = 4;
      pwm_all_off();
      read_memory();
      motor_encoder_offset_mem = motor_encoder_offset;// + 16384/Pole_MOTOR;
      State = STOP;
      encoder_cal_count = 0;
      foc_speed_cmd = 0;
      if(sys_state.bit.fct_flag == 0)
        sys_state.bit.write_memory_flag = 1;
    }
    else
    {
      work_mode = SPEED_LOOP;
      encoder_cal_count ++;
      if(encoder_cal_count < 32000)
      {
        foc_speed_cmd = 1000;
        if(encoder_cal_count > 28800)
          spd_fwd = (stPosLoop.motor_encoder_enc + spd_fwd*9)/10;
        else
          spd_fwd = stPosLoop.motor_encoder_enc;
      }
      else
      {
        if(foc_speed_cmd > -1000)
          foc_speed_cmd --;
        //foc_speed_cmd = -1000;
        if(encoder_cal_count > 60800)
          spd_bwd = (stPosLoop.motor_encoder_enc + spd_bwd*9)/10;
        else
          spd_bwd = stPosLoop.motor_encoder_enc;
        if(encoder_cal_count == 64000)
        {
          //encoder_cal_count = 0;
          temp = spd_fwd + spd_bwd;
          if((temp > 10) || (temp < -10)|| (spd_fwd > 150) || (spd_fwd < 120) || (spd_bwd < -150) || (spd_bwd > -120) )
          {
            //motor_encoder_offset += temp/6;
            error_flag.bit.learn_flag = 1;
          }
          else
          {
            sys_state.bit.encoder_learn_flag = 4;
            pwm_all_off();
            read_memory();
            motor_encoder_offset_mem = motor_encoder_offset;// + 16384/Pole_MOTOR;
            State = STOP;
            encoder_cal_count = 0;
            foc_speed_cmd = 0;
  #if(SENSOR != INC_CODER)
            if(sys_state.bit.fct_flag == 0)
              sys_state.bit.write_memory_flag = 1;
  #endif
          }
        }
      }
    }
#else
//跳过转动
    sys_state.bit.encoder_learn_flag = 4;
    pwm_all_off();
    read_memory();
    motor_encoder_offset_mem = motor_encoder_offset;// + 16384/Pole_MOTOR;
    State = STOP;
    encoder_cal_count = 0;
    foc_speed_cmd = 0;
    if(sys_state.bit.fct_flag == 0)
      sys_state.bit.write_memory_flag = 1;
#endif
  }
  else if(sys_state.bit.encoder_learn_flag == 4)
  {
    if(encoder_cal_count < 100)
      encoder_cal_count ++;
    else
    {
      can_fb_data[PARA_STUDY_MOTOR] = 0x0F;
      torque_loop_init();
      speed_loop_init();
      sys_state.bit.encoder_learn_flag = 5;
      sys_state.bit.joint_brake_flag = 1;
      motor_stop();
    }
  }
}

void ph_current_zero(void)
{
  if(ph_current_zero_count == 0)
  {
    State = RUN;
    Stat_Volt_alfa_beta.qV_Component1 = 0;
    Stat_Volt_alfa_beta.qV_Component2 = 0; 
      
    TIM1->CCER &= 0xDFFF;    
    TIM1->CCR1 = 0;
    TIM1->CCR2 = 0;
    TIM1->CCR3 = 0;
    TIM1->CCR4 =  PWM_PERIOD - 1; // To Syncronyze the ADC
    SVPWM_3ShuntAdvCurrentReading(ENABLE);
    pwm_enable();
  }
  else if(ph_current_zero_count <= 50)
  {
    hPhaseAOffset_sample = 0;
    hPhaseCOffset_sample = 0;
  }
  
  if(ph_current_zero_count < 178)
  {
    hPhaseAOffset_sample += (ADC_GetInjectedConversionValue(ADC1,ADC_InjectedChannel_1)<<1);
    hPhaseCOffset_sample += (ADC_GetInjectedConversionValue(ADC2,ADC_InjectedChannel_1)<<1);
    ph_current_zero_count ++;
  }
  else
  {
    hPhaseAOffset = hPhaseAOffset_sample>>7;
    hPhaseCOffset = hPhaseCOffset_sample>>7;
    State = STOP;
    
    if(sys_state.bit.servo_init_flag == 0) 
    {
      sys_state.bit.servo_init_flag = 1;
      position_loop_init();
    }
  }
}



void Line_Fit(void)
{
  x_sum= Sum(X);
  y_sum= Sum(Y);
  x_square_sum = Squre_sum(X);
  x_multiply_y = X_Y_By(X,Y);
  K = (x_multiply_y - x_sum * y_sum/N)/(x_square_sum - x_sum*x_sum/N );
  R = (y_sum - K * x_sum)/N;
}

float Sum(float d[N])
{
  unsigned int i=0;
  float z=0;
  
  for(i=0;i<N;i++)
  {
    z = z + d[i];
  }
  return z;
}

float X_Y_By(float m[N],float n[N])
{
  unsigned int i=0;
  float z=0;
  
  for(i=0;i<N;i++)
  {
    z = z + m[i]*n[i];
  }
  return z;
}

float Squre_sum(float c[N])
{
  unsigned int i=0;
  float z=0;
  
  for(i=0;i<N;i++)
  {
    z = z + c[i]*c[i];
  }
  return z;
}

void spd_line_fit(void)
{
  s16 temp;
  //stPosLoop.joint_encoder = spd_fit_count+32700;
  if(spd_fit_count < 159)
  {
    temp = (s16)(stPosLoop.joint_encoder - last_jPosFbk);
    fitPosFbk += temp;
    y_sum += fitPosFbk;
    x_sum += spd_fit_count;
    x_square_sum += spd_fit_count*spd_fit_count;
    x_multiply_y += fitPosFbk*spd_fit_count;
    spd_fit_count ++;
  }
 else
    spd_line_fit_update();
  last_jPosFbk = stPosLoop.joint_encoder;
}

void spd_line_fit_update(void)
{
  spd_fit = (s16)((x_multiply_y - x_sum * y_sum/spd_fit_count)/(x_square_sum - x_sum*x_sum/spd_fit_count)*160);//16K频率换算成每0.01秒关节角变换
  fitPosFbk = 0;
  x_sum = 0;
  y_sum = 0;
  x_square_sum = 0;
  x_multiply_y = 0;
  spd_fit_count = 0;
  
//  yyz_ob_t[yyz_ob_i] = spd_fit;
//  yyz_ob_t2[yyz_ob_i] = spd_dif_motor/29;
//  yyz_ob_t3[yyz_ob_i] = torque_average;
//    if(yyz_ob_i < 999)
//      yyz_ob_i ++;
//    else
//      yyz_ob_i = 0;
}

void inertia_load_deal(void)
{
  if((sys_state.bit.joint_test_flag == 0) && (sys_state.bit.encoder_learn_flag == 0))
  {
    if(can_inertia != 0)
      INERTIA_LOAD = (float)(can_inertia/(INERTIA_MOTOR*1000*reducer_ratio*reducer_ratio));
    else
      INERTIA_LOAD = 0.5f;
  }
  else
    INERTIA_LOAD = 2.0f;
  
  //INERTIA_LOAD = 15.0f;//
  
//  if(can_IDR_mem == 1)
//    INERTIA_LOAD = 0.1f;//2.0f;//INERTIA_LOAD/4;
  if(INERTIA_LOAD > INERTIA_LOAD_MAX)
    INERTIA_LOAD = INERTIA_LOAD_MAX;
  //spd_reg.fKp = stSpdLoop.fKp * C2PI * INERTIA_MOTOR * (1.0f + INERTIA_LOAD) * SPD_RPM_TO_RAD;//速度环增益)//stSpdLoop.fKp 速度环增益每个电机都不同
}

#ifdef TEST_REDUCER
void test_reducer_port_chk(void)
{
  u8 temp;
  if(can_IDR_mem == 1)
    temp = 70;
  else
    temp = 80;
  
  if(TEST_REDUCER_PORT == 0)
  {
    test_reducer_port_high_count = 0;
    if(test_reducer_port_low_count < 10)
      test_reducer_port_low_count ++;
    else
    {
      if(test_reducer_port_high_flag == 1)
      {
        if(sys_state.bit.reducer_test_flag == 0)
        {
          sys_state.bit.reducer_test_flag = 1;
          test_reducer_count = 140000;
          test_motor_v = 0;
          test_motor_toqrue = 0;
          test_reducer_fail_flag = 0;
          TEST_REDUCER_LAMP_OFF();
        }
      }
      test_reducer_port_high_flag = 0;
    }
  }
  else
  {
    test_reducer_port_low_count = 0;
    if(test_reducer_port_high_count < 10)
      test_reducer_port_high_count ++;
    else
      test_reducer_port_high_flag = 1;
  }
  
  if(test_reducer_count > 0)
  {
    test_reducer_count --;
    if(test_reducer_count < 70000)
    {
      if((test_motor_v > 610) || (test_motor_v < 590) || (can_fb_data[PARA_VOLTAGE] < 4700) ||  (can_fb_data[PARA_VOLTAGE] > 4900) || (torque_average > temp) ||  (torque_average < 0))
        test_reducer_fail_flag = 1;
    }
  }
  else
  {
   sys_state.bit.reducer_test_flag = 0;
   if(test_reducer_fail_flag == 1)
     TEST_REDUCER_LAMP_ON();
  }
  
  //can_fb_data[0][PARA_VOLTAGE];
  test_motor_v = test_motor_v*0.999 + stSpdLoop.fSpdFbd*0.001;
  test_motor_toqrue = torque_average;
  

  //test->result.reducer.v = test->result.reducer.v * 0.99 + controlHal->joints[0].actual_v*0.01;
  //test->result.reducer.torque = test->result.reducer.torque * 0.99 + controlHal->joints[0].actual_torque * 0.01;
  
}
#endif

void servo_para_update(void)
{
  if(sys_state.bit.brake_release_flag == 0)
  {
    if(servo_para_structure.rc_control == 0)
    {
      if(stPosLoop.lPosRefEncFlt >= 0)
        servo_para_structure.index = (float)(stPosLoop.lPosRefEncFlt*8000.0/reducer_ratio/16384.0);
      else
        servo_para_structure.index = -(float)(stPosLoop.lPosRefEncFlt*8000.0/reducer_ratio/16384.0);
      if(servo_para_structure.index > 1.0f)
        servo_para_structure.index = 1.0f;
    }
    servo_para_structure.position_kp = servo_para_structure.position_kp_ls - (servo_para_structure.position_kp_ls - servo_para_structure.position_kp_hs) * servo_para_structure.index;
    servo_para_structure.speed_kp = servo_para_structure.speed_kp_ls - (servo_para_structure.speed_kp_ls - servo_para_structure.speed_kp_hs) * servo_para_structure.index;
    servo_para_structure.speed_it = servo_para_structure.speed_it_ls + (servo_para_structure.speed_it_hs - servo_para_structure.speed_it_ls) * servo_para_structure.index;
    servo_para_structure.torque_cmd_filter = servo_para_structure.torque_cmd_filter_ls + (servo_para_structure.torque_cmd_filter_hs - servo_para_structure.torque_cmd_filter_ls) * servo_para_structure.index;
  }
  else
  {
    servo_para_structure.position_kp = servo_para_structure.position_kp_ls;
    servo_para_structure.speed_kp = servo_para_structure.speed_kp_ls;
    servo_para_structure.speed_it = servo_para_structure.speed_it_ls;
    servo_para_structure.torque_cmd_filter = servo_para_structure.torque_cmd_filter_ls;
  }
  
  stTrqLoop.fIqCmdFltCoef = LpfCoefCalFloat(PERIOD_PWM * 1000.0f, servo_para_structure.torque_cmd_filter);
  stSpdLoop.fKp = servo_para_structure.speed_kp;
  stSpdLoop.fKi = servo_para_structure.speed_it;
  spd_reg.fKp = stSpdLoop.fKp * C2PI * INERTIA_MOTOR * (1.0f + INERTIA_LOAD) * SPD_RPM_TO_RAD;
  spd_reg.fKi = PERIOD_PWM_M1K / (stSpdLoop.fKi);
  stPosLoop.fPosion_KP = (float)servo_para_structure.position_kp * 60 / ENCODER_PERCIRCLE;
}

void ffft(ffft_struct_t *ffft_struct)
{
  float Tx,Ty,temp;
  s32 offset_sigma = 0;
  for(u16 i = 0; i < ffft_struct->number; i++)
  {
    Ty += *(ffft_struct->data+i) * arm_sin_f32(i*C2PI/ffft_struct->number);
    Tx += *(ffft_struct->data+i) * arm_cos_f32(i*C2PI/ffft_struct->number);
    offset_sigma += *(ffft_struct->data+i);
    IWDG_ReloadCounter();
  }
  Ty = Ty*2/ffft_struct->number;
  Tx = Tx*2/ffft_struct->number;
  arm_sqrt_f32((Ty*Ty + Tx*Tx),&temp);
  ffft_struct->amplitude = (u16)temp;
  ffft_struct->phase = atan2(Ty,Tx);
  ffft_struct->offset = offset_sigma/ffft_struct->number;
}


/******************* (C) COPYRIGHT 2008 STMicroelectronics *****END OF FILE****/