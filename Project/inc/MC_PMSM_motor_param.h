/******************** (C) COPYRIGHT 2008 STMicroelectronics ********************
* File Name          : MC_PMSM_motor_param.h
* Author             : FOCSDK development tool ver. 3.0.0
* Creation date      : Sat Jul 20 22:03:16 2013
* Description        : This file contains the PM motor parameters.
********************************************************************************
* History:
* 21/11/07 v1.0
* 29/05/08 v2.0
* 14/07/08 v2.0.1
* 28/08/08 v2.0.2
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
#ifndef __MOTOR_PARAM_H
#define __MOTOR_PARAM_H

// Number of motor pair of poles
  #define	POLE_PAIR_NUM 	(u8) Pole_MOTOR


//#define	POLE_PAIR_NUM 	(u8) 11        /* Number of motor pole pairs */        //捷昌外 14  易尔泰 6   富兴68 11  //捷昌内 7
#define RS               0.50            /* Stator resistance , ohm*/
#define LS               0.0003        /* Stator inductance , H */

// When using Id = 0, NOMINAL_CURRENT is utilized to saturate the output of the 
// PID for speed regulation (i.e. reference torque). 
// Whit MB459 board, the value must be calculated accordingly with formula:
// NOMINAL_CURRENT = (Nominal phase current (A, 0-to-peak)*32767* Rshunt) /0.64

#ifdef F18D_1D0
#define NOMINAL_CURRENT             (s16)18000//11400//3800//18000//motor nominal current (0-pk)  //240A  4000 = 62A
#endif
#ifdef FGJ_1D1  
#define NOMINAL_CURRENT             (s16)17476//8738//motor nominal current (0-pk)  //  873.813333 = 1A
#endif
#ifdef FKD_1D3
#define NOMINAL_CURRENT             (s16)17476//25740//28600//22000//19871//18065//15500  //motor nominal current (0-pk)  //240A  5000 = A
#endif

#define MOTOR_MAX_SPEED_RPM         (u32)7500   //maximum speed required
#define MOTOR_VOLTAGE_CONSTANT      3.16   //Volts RMS ph-ph /kRPM
//Demagnetization current
#define ID_DEMAG    -NOMINAL_CURRENT

#define SPMAX 1250//4587

#ifdef IPMSM_MTPA
//MTPA parameters, to be defined only for IPMSM and if MTPA control is chosen
#error "MTPA strategy is enabled but the edited Lq and Ld values are equal"
#define IQMAX (s16)(0) /* Dummy value */ 
#define SEGDIV (s16)(0) /* Dummy value */ 
#define ANGC {0,0,0,0,0,0,0,0} /* Dummy values */ 
#define OFST {0,0,0,0,0,0,0,0} /* Dummy values */ 
#else
#define IQMAX NOMINAL_CURRENT
#endif

#ifdef FLUX_WEAKENING
#define FW_VOLTAGE_REF (s16)(985)   //Vs reference, tenth of a percent
#define FW_KP_GAIN (s16)(3000)      //proportional gain of flux weakening ctrl
#define FW_KI_GAIN (s16)(5000)      //integral gain of flux weakening ctrl
#define FW_KPDIV ((u16)(32768))     //flux weak ctrl P gain scaling factor
#define FW_KIDIV ((u16)(32768))     //flux weak ctrl I gain scaling factor
#endif

#ifdef FEED_FORWARD_CURRENT_REGULATION
#endif

/*not to be modified*/
#define MAX_BEMF_VOLTAGE  (u16)((MOTOR_MAX_SPEED_RPM*\
                           MOTOR_VOLTAGE_CONSTANT*SQRT_2)/(1000*SQRT_3))

#define MOTOR_MAX_SPEED_HZ (s16)((MOTOR_MAX_SPEED_RPM*10)/60)

#define _0_1HZ_2_128DPP (u16)((POLE_PAIR_NUM*65536*128)/(SAMPLING_FREQ*10))

#endif /*__MC_PMSM_MOTOR_PARAM_H*/
/**************** (c) 2007  STMicroelectronics ********************************/
