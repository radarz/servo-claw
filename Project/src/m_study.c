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

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/

u8 b_port_flag;
u8 b_48v_port_high_count;
u8 b_48v_port_low_count;
u8 b_60v_port_high_count;
u8 b_60v_port_low_count;
u8 b_72v_port_high_count;
u8 b_72v_port_low_count;
u8 study_port_flag;
u8 study_step;
u8 study_hall_step;
u8 study_hall_log[6];
u16 study_hall_count;
u8 hall_trans_t[8];
u8 study_hall_sum;
u8 mem_dir;
u8 mem_vol = 2;
u32 study_flux_count;
u32 speed_count_6_max;
u32 speed_count_6_flux;
u32 speed_count_6_flux_max;
u32 speed_count_6_flux_min;
u16 study_flux_ok_count;
u8 brake_port_low_flag;
/* Private function prototypes -----------------------------------------------*/
/* Private functions ---------------------------------------------------------*/


void FOC_study(void)
{
    
  Stat_Curr_a_b = GET_PHASE_CURRENTS();
  
  Stat_Curr_alfa_beta = Clarke(Stat_Curr_a_b);
  
  if(delta_ac + delta_b < 1525)
  {
    Stat_Curr_q_d = Park(Stat_Curr_alfa_beta,e_angle_act); //adh
    iq_save = Stat_Curr_q_d.qI_Component1;
    id_save = Stat_Curr_q_d.qI_Component2;  
  }
  else
  {
    Stat_Curr_q_d = Park(Stat_Curr_alfa_beta,e_angle_act); //adh
    Stat_Curr_q_d.qI_Component1 = iq_save;
    Stat_Curr_q_d.qI_Component2 = id_save;  
    
  }
  
    
  Stat_Volt_q_d.qV_Component1 = 0;

  //Stat_Curr_q_d_ref_ref.qI_Component2 = 1000; //adh
  //Stat_Volt_q_d.qV_Component2 = PID_Regulator(Stat_Curr_q_d_ref_ref.qI_Component2, 
                          //Stat_Curr_q_d.qI_Component2, &PID_Flux_InitStructure); 


  if(mem_vol == 1)
    Stat_Volt_q_d.qV_Component2 = 1816;
  else if(mem_vol == 2)
    Stat_Volt_q_d.qV_Component2 = 3800;//3500//2432;
  else
    Stat_Volt_q_d.qV_Component2 = 2048;
 //Stat_Volt_q_d.qV_Component2 = 2048;
  
  RevPark_Circle_Limitation();

  Stat_Volt_alfa_beta = Rev_Park(Stat_Volt_q_d);

  /*Valpha and Vbeta finally drive the power stage*/ 
  CALC_SVPWM(Stat_Volt_alfa_beta);
}

/******************* (C) COPYRIGHT 2008 STM
icroelectronics *****END OF FILE****/