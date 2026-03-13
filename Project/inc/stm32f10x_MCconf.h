/******************** (C) COPYRIGHT 2008 STMicroelectronics ********************
* File Name          : STM32F10x_MCconf.h
* Author             : FOCSDK development tool ver. 3.0.0
* Creation date      : Sat Jul 20 22:03:16 2013
* Description        : Motor Control Library configuration file.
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
#include "A_config.h"
#include "B_config.h"
#include "C_config.h"
#include "joint_claw.h"

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __STM32F10x_MCCONF_H
#define __STM32F10x_MCCONF_H


/********************   Current sampling technique definition   ***************/
/*   Define here the technique utilized for sampling the three-phase current  */
//#define BURN
//#define BURN_PW

#define REDUCER_RATIO_B 42
#define REDUCER_RATIO_S 32

#define G2
#define PWM_CP_MODE 9
#define PWM_MV 1//144 
#define PWM_MV_CD 2250//2107
  
#define F18D_1D0

#define INC_CODER 1
#define HALL 2
#define ABS_CODER 3
#define ABS_AMS_CODER 4
#define ABS_MPS_CODER 5

#define JCI     1
#define JCO     2
#define FX68    3
#define X3      4
#define CLAW1   5
#define CLAW2   6

#define ICS2_SENSOR 1200//1200//71240//724
#define SENSOR ABS_5012_CODER//ABS_5012_CODER//ABS_MPS_CODER//ABS_CODER//INC_CODER//HALL

//#define ICMU_CAL
//#if(MOTOR_TYPE != CLAW2)
#define ROLL_LEARN
//#endif

#define HORIZONTAL_BACKLASH 0
#define MANUAL_PID
//#define SINGLE_TEST
//#define TEST_REDUCER
//#define SERVO_TEST 
//#define TEST_MODE       0xFFFF
//#define TEST_NOPOWER    0xFFFF
#define BRAKE_MODE 1
#define LOG_MEMORY_LENGTH 100//1600

#ifdef SERVO_TEST
#define ICMU_CAL
#endif

#ifdef TEST_REDUCER
#define ICMU_CAL
#endif

#if(MOTOR_TYPE == JCI)
  #define ABS_AMS_DIR -1
  #define ABS_MPS_DIR -1
  #define ABS_5012_DIR 1
  #define ICHAUS_DIR 1
  #define VOLT_RATED 48.0f
  #define VOL_LEVEL 48
#elif(MOTOR_TYPE == JCO)
  #define ABS_AMS_DIR 1
  #define ABS_MPS_DIR x
  #define ICHAUS_DIR -1
  #define VOLT_RATED 48.0f
  #define VOL_LEVEL 48
#elif(MOTOR_TYPE == FX68)
  #define ABS_AMS_DIR -1
  #define ABS_MPS_DIR -1
  #define ICHAUS_DIR 1
  #define VOLT_RATED 48.0f
  #define VOL_LEVEL 48
#elif(MOTOR_TYPE == X3)
  #define ABS_AMS_DIR x
  #define ABS_MPS_DIR 1
  #define ICHAUS_DIR -1
  #define VOLT_RATED 48.0f
  #define VOL_LEVEL 48
#elif(MOTOR_TYPE == CLAW1)
  #define ABS_AMS_DIR -1
  #define ABS_MPS_DIR -1
  #define ICHAUS_DIR -1
  #define VOLT_RATED 24.0f
  #define VOL_LEVEL 24
  #define CLAW
  #define ICMU_CAL
#elif(MOTOR_TYPE == CLAW2)
  #define ABS_AMS_DIR -1
  #define ABS_MPS_DIR 1
  #define ABS_5012_DIR -1
  #define ICHAUS_DIR -1
  #define VOLT_RATED 24.0f
  #define VOL_LEVEL 24
  #define CLAW
  #define ICMU_CAL
#endif

#ifdef CLAW
#define MANUAL_PID
#endif
/*
#define ABS_AMS_DIR -1   //�׶�̩ 1       �ݲ� -1 (1)    ����68 1(-1) �ݲ���ת�� 1(-1)  ���� x //������Ϊ5047D����//5047
#define ABS_MPS_DIR -1   //�׶�̩ x       �ݲ� x         ����68 -1     �ݲ���ת�� x     ���� 1
#define ICHAUS_DIR 1     //�׶�̩-1       �ݲ� -1        ����68 1     �ݲ���ת�� 1      ���� -1
*/

//#define BACKLASH_FULL 3000
//#define BACKLASH_OVER 2500
//#define BACKLASH_ON 2000
//#define BACKLASH_LEAVE 1500


#if(VOL_LEVEL == 48)
#define VOLTAGE_ADJ_V 45//43
#define VOLTAGE_ADJ_CUT_V 42//40
#define VOLTAGE_ADJ_H_V 55//60
#elif(VOL_LEVEL == 24)
#define VOLTAGE_ADJ_V 22
#define VOLTAGE_ADJ_CUT_V 18
#define VOLTAGE_ADJ_H_V 28
#endif

#if(ICS2_SENSOR == 1200)
  #define VOLTAGE_FB_INDEX 7255
  #define VOLTAGE_INDEX 0.002214117862///72.55/32767
#else
  #define VOLTAGE_FB_INDEX 7980
  #define VOLTAGE_INDEX 0.002435377056//79.8/32767
#endif

#define INERTIA_LOAD_MAX 40

#define ENCODER_LINES 1000//9000
#define ENCODER_PULSE (ENCODER_LINES*4)
#define TIM_ENCODER_PERIOD (ENCODER_PULSE-1)


#if(SENSOR == ABS_MPS_CODER)
#define init_spi_motor  init_spi_mps
#elif(SENSOR == ABS_5012_CODER)
#define init_spi_motor  init_spi_5012
#endif

/* Current sensing by ICS (Isolated current sensors) */
//#define ICS_SENSORS

/* Current sensing by Three Shunt resistors */
#define THREE_SHUNT

/* Current sensing by Single Shunt resistor */
//#define SINGLE_SHUNT

/*******************  Position sensing technique definition  ******************/
/* Define here the type of rotor position sensing utilized for both Field     */
/*                    Oriented Control and speed regulation                   */

  /* Position sensing by quadrature encoder */
//#define ENCODER

  /* Position sensing by Hall sensors */
//#define HALL_SENSORS

/* Sensorless position sensing  */
#define NO_SPEED_SENSORS
/* When in sensorless operation define here if you also want to acquire any */
/* position sensor information                                              */
//#define VIEW_HALL_FEEDBACK
//#define VIEW_ENCODER_FEEDBACK
  
/* When in sensorless operation define here if you want to perform an       */
/* alignment before the ramp-up                                             */
//#define NO_SPEED_SENSORS_ALIGNMENT

/************************** FOC methods **************************************/
/* Internal Permanent Magnet Motors Maximum-Torque-per-Ampere strategy */
//#define IPMSM_MTPA

/* Flux weakening operations allowed */
//#define FLUX_WEAKENING

/* Feed forward current regulation based on known motor parameters */
//#define FEED_FORWARD_CURRENT_REGULATION

/**************************   Brake technique   *******************************/
/*      Define here the if you want to enable brake resistor management       */
/*          MANDATORY in case of operation in flux weakening region           */
  
/* Uncomment to enable brake resistor management feature */
//#define BRAKE_RESISTOR

/********************    PIDs differential terms enabling  ********************/
/*        Define here if you want to enable PIDs differential terms           */

/* Uncomment to enable differential terms of PIDs */           
//#define DIFFERENTIAL_TERM_ENABLED
  
/********************  PIDs gains tuning operations enabling  *****************/
/*  Define here if you want to tune currents (Id, Iq) PIDs, Luenberger State  */
/*                             Observer and PLL gains                         */                              

/* Uncomment to enable the generation of a square-wave shaped reference Iq */
//#define FLUX_TORQUE_PIDs_TUNING
  
/* Uncomment to enable the tuning of Luenberger State Observer and PLL gains*/ 
//#define OBSERVER_GAIN_TUNING

/***********************   DAC functionality enabling  ************************/

/*Uncomment to enable DAC functionality feature through TIM3 output channels*/
//#define DAC_FUNCTIONALITY

/******************************************************************************/
/* Check-up of the configuration validity*/
#if ( (defined(ICS_SENSORS)) && (defined(THREE_SHUNT)) )
#error "Invalid configuration: Two current sampling techniques selected"
#endif

#if ( (defined(ICS_SENSORS)) && (defined(SINGLE_SHUNT)) )
#error "Invalid configuration: Two current sampling techniques selected"
#endif

#if ( (defined(SINGLE_SHUNT)) && (defined(THREE_SHUNT)) )
#error "Invalid configuration: Two current sampling techniques selected"
#endif

#if ( (!defined(ICS_SENSORS)) && (!defined(THREE_SHUNT)) && (!defined(SINGLE_SHUNT)) )
#error "Invalid setup: No sampling technique selected"
#endif

#if ( (defined(ENCODER)) && (defined (HALL_SENSORS)) || (defined(ENCODER)) &&\
    (defined (NO_SPEED_SENSORS)) || (defined(NO_SPEED_SENSORS)) && (defined\
    (HALL_SENSORS)))
#error "Invalid configuration: Two position sensing techniques selected"
#endif

#if ( (!defined(ENCODER)) && (!defined (HALL_SENSORS)) && (!defined\
                                                            (NO_SPEED_SENSORS)))
#error "Invalid configuration: No position sensing technique selected"
#endif

#if ((defined VIEW_HALL_FEEDBACK) && (!defined NO_SPEED_SENSORS))
#error "Invalid configuration: VIEW_HALL_FEEDBACK supported only in\
                                                           sensorless operation"
#endif

#if ((defined VIEW_ENCODER_FEEDBACK) && (!defined NO_SPEED_SENSORS))
#error "Invalid configuration: VIEW_ENCODER_FEEDBACK supported only in\
                                                           sensorless operation"
#endif

#if ((defined FLUX_TORQUE_PIDs_TUNING) && (defined NO_SPEED_SENSORS))
#error "Invalid configuration: FLUX_TORQUE_PIDs_TUNING not supported in\
                                                           sensorless operation"
#endif

#if ((defined VIEW_HALL_FEEDBACK) && (defined VIEW_ENCODER_FEEDBACK))
#error "Invalid configuration: Two position sensing techniques selected"
#endif

#if ((!defined NO_SPEED_SENSORS) && (defined NO_SPEED_SENSORS_ALIGNMENT))
#warning "No speed sensors alignment has been disabled"
#undef NO_SPEED_SENSORS_ALIGNMENT
#endif

#endif /* __STM32F10x_MCCONF_H */
/******************* (C) COPYRIGHT 2008 STMicroelectronics *****END OF FILE****/
