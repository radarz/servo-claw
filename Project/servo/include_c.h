//########################################################################################
//                  Copyright (c)  
// File Name:       include.h
//
// Version:         V1.0
//
// Date:            2019/01/30
//
// Author:          zangyunfeng.
//
// Input:
//
// Output:
//
// Description:     头文件
//
//########################################################################################
#ifndef _INCLUDE_C_H
#define _INCLUDE_C_H

#include <math.h>
#include "arm_math.h"

#include  "typedef.h"
#include  "servo_main.h"
#include  "curloop.h"
#include  "spdloop.h"
#include  "posloop.h"
#include  "stm32f10x_MCconf.h"
#include  "stm32f4xx_dac.h"
#include "cubic_spline_float.h"


//////////////////////刚性设定/////////////////////////////////// 
extern Uint8 RIGID_SET;

///////////////////////////位置环参数//////////////////////////////////////////////////
//Uint8 CMD_MODE_POSLOOP_v;//      1                   //位置环指令方式 0：绝对值  1：增量式
//float SPD_FFWD_POSLOOP_v;//      0.0f                //位置环速度前馈系数

///////////////////////////速度环参数/////////////////////////////////////////////////
//float TRQ_FFWD_SPDLOOP_v;//     0.0f                 //速度环转矩前馈系数
//float MAXSPDLIMIT_v;//          1500                //最大速度限制
extern float INERTIA_LOAD;                            //负载的惯量比

///////////////////////////电流环参数//////////////////////////////////////////////
//float U_FFWD_TRQLOOP_v;//       1.0f                 //转矩环电压前馈系数
//float W_Hz_ILOOP_v;//           500                  //电流环带宽单位：Hz
extern float I_MS_ILOOP;                                //电流环积分时间常数  单位：ms

//float DEAD_TIME_v;//            0.0f//0.00000003f            //死区时间 单位：s

/////////////////////////电机参数/////////////////////////// 
//Uint8 ENCODER_BITS_v;//         16                  //编码器分辨率
//Uint32 ENCODER_PERCIRCLE_v;//    65536//pow(2, ENCODER_BITS)
extern float TRQ_MAX;
//float VOLT_RATED_v;//           48.0f
//float VOLT_DQMAX_v;//           VOLT_RATED / 1.732f
extern float L__H_MOTOR;       //0.00225f   //电机电感值 单位:L
extern float R_MOTOR;          //电机电阻值 单位:欧姆
extern float VPK_PERKRPM_MOTOR;//27.5f                 //1000r/min时线电压峰值  0.35
//Uint8 Pole_MOTOR_v;//           7                     //电机的极对数
extern float INERTIA_MOTOR;            //电机的惯量  单位：kg*m^2
extern float KT_MOTOR;//             ((1.5f * VPK_PERKRPM_MOTOR / 1.732f ) / (1000.0f * 2.0f * 3.14f / 60.0f ))//0.42  Te = fIq * Kt  0.496
extern float STATOR_FLUX;//          ((VPK_PERKRPM_MOTOR / 1.732f ) / (1000.0f * 2.0f * 3.14f / 60.0f ) / (Pole_MOTOR))//0.28 /2
#endif  // end of #ifndef _INCLUDE_C_H

//中间计算变量
extern float fSpdFb_index;
extern float PERIOD_PWM_M1K;
extern float fThetaFbk_index;
extern float PHASE_CURRENT_RATIO;
extern float C1A_MV;
extern Uint8 reducer_ratio;

extern float spd_position;
extern u8 servo_test_flag;
extern float current_loop_test_iq;

extern u32 can_IDR_mem;

//extern float speed_kp;
//extern float speed_it;
//extern float torque_cmd_filter;

extern u16 can_recieved_data[256];

extern float position_kp_ls_table[6];
extern float speed_kp_ls_table[6];
extern float speed_it_ls_table[6];

extern float can_torque_ref;



//===========================================================================
// No more.
//===========================================================================



