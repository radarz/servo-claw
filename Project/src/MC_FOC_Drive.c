/******************** (C) COPYRIGHT 2008 STMicroelectronics ********************
* File Name          : MC_FOC_Drive.c
* Author             : IMS Systems Lab 
* Date First Issued  : 21/11/07
* Description        : This file provides all the PMSM FOC drive functions.
* 
********************************************************************************
* History:
* 21/11/07 v1.0
* 29/05/08 v2.0
* 14/07/08 v2.0.1
* 28/08/08 v2.0.2
* 04/09/08 v2.0.3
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

/* Includes ------------------------------------------------------------------*/
//#include "stm32f10x_lib.h"
#include "stm32f10x_MClib.h"
#include "MC_Globals.h"
#include "MC_const.h"
#include "MC_FOC_Drive.h"
#include "MC_PMSM_motor_param.h"
#include "can_app.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
#define FW_KDDIV        1
#define FW_KD_GAIN      0
#define FW_D_TERM_INIT  0
#define VOLTAGE_SAMPLING_BUFFER 128
/* Private macro -------------------------------------------------------------*/
#define SATURATION_TO_S16(a)    if (a > S16_MAX)              \
{                             \
  a = S16_MAX;                \
}                             \
                                else if (a < -S16_MAX)        \
                                  {                             \
                                    a = -S16_MAX;               \
                                  }                             \
                                    /* Private functions ---------------------------------------------------------*/
                                    /* Private variable ----------------------------------------------------------*/
                                    static volatile Curr_Components Stat_Curr_q_d_ref;
static Curr_Components Stat_Curr_q_d_ref_ref;

#ifdef FEED_FORWARD_CURRENT_REGULATION
static Volt_Components Stat_Volt_q_d_3;
static Volt_Components Stat_Volt_q_d_2;
#endif

#ifdef FLUX_WEAKENING
static Volt_Components Stat_Volt_q_d_1;
s16 hFW_V_Ref = FW_VOLTAGE_REF;
s16 hFW_P_Gain = FW_KP_GAIN;
s16 hFW_I_Gain = FW_KI_GAIN;
s16 hVMagn = 0;
#endif

s16 iq_save;
s16 id_save;
u8 time_flow_flag;

s16 e_angle_act;
Curr_Components Stat_Curr_q_d_sample;

s16 dc_current;
s16 dc_current_fb;
s64 dc_current_filter;
float dc_current_float;
float dc_current_float_filter;
u32 test_joint_count;

float current_loop_test_speed;

float iq_filter;

float can_position_filter;

u8 claw_init_flag;
u16 claw_init_block_count;
s32 claw_position_cmd;
s32 claw_distance;
s32 claw_distance_mem;
u16 claw_position;
u16 claw_torque;
float claw_torque_cmd;

s16 foc_position_cmd;
s16 foc_position_cmd_pre;
s32 foc_position_cmd_pre32;

u16 ics_init_count;
u8 position_cmd_discrete_flag;


u16 iq_log_i;
float iq_log[500];
float iq_cmd_log[500];
u16 backlash_dist_count;
u16 backlash_count;
u16 backlash_cd_count;
float speed_it_act;
float speed_kp_act;
s16 can_speed_cmd_dif;
//u8 servo_init_flag;
/*******************************************************************************
* Function Name : FOC_Init
* Description   : The purpose of this function is to initialize to proper values
*                 all the variables related to the field-oriented control
*                 algorithm. To be called once prior to every motor startup.
* Input         : None.
* Output        : None.
* Return        : None.
*******************************************************************************/
void FOC_Init (void)
{
  Stat_Curr_q_d_ref_ref.qI_Component1 = 0;
  Stat_Curr_q_d_ref_ref.qI_Component2 = 0;  
  
  Stat_Curr_q_d_ref.qI_Component1 = 0;
  Stat_Curr_q_d_ref.qI_Component2 = 0;
  
  iq_save = 0;
  id_save = 0;
}


void FOC_Model_MA300_Learn(void)
{
  //u16 temp;
  /**********STARTS THE VECTOR CONTROL ************************/  
  sys_state.bit.joint_brake_flag = 0;
  MA300_Learn_angle = 5461;
  if(sys_state.bit.encoder_learn_flag == 0)
  {
    sys_state.bit.encoder_learn_flag = 1;
  }
  
  Stat_Curr_a_b = GET_PHASE_CURRENTS();
  
  Stat_Curr_alfa_beta = Clarke(Stat_Curr_a_b);
  
  Stat_Curr_q_d = Park(Stat_Curr_alfa_beta,MA300_Learn_angle);
  
  Stat_Volt_q_d.qV_Component1 = PID_Regulator(0, 
                                              Stat_Curr_q_d.qI_Component1, &PID_Torque_InitStructure);
  
  Stat_Volt_q_d.qV_Component2 = PID_Regulator(10000, 
                                              Stat_Curr_q_d.qI_Component2, &PID_Flux_InitStructure);  
  
  RevPark_Circle_Limitation();
  
  /*Performs the Reverse Park transformation,
  i.e transforms stator voltages Vqs and Vds into Valpha and Vbeta on a 
  stationary reference frame*/
  
  Stat_Volt_alfa_beta = Rev_Park(Stat_Volt_q_d);
  
  /*Valpha and Vbeta finally drive the power stage*/ 
  CALC_SVPWM(Stat_Volt_alfa_beta);
  
}

void dc_current_cal(void)
{
  //Vqd/32768/1.732*Vdc_real = Vqd_real //Vqd_real*Iqd_real/2*3 = Vdc_real*Idc_real
  //Vqd/32768/1.732*Iqd_real/2*3 = Idc_real //Iqd_real = Iqd/65536*3.3*1.5/0.1
  //Idc_real = Vqd*Iqd/32768/1.732/2*3/65536*3.3*1.5/0.1 = Vqd*Iqd/32768/1528.7768
  
  dc_current = (s32)(Stat_Curr_q_d_sample.qI_Component1*Stat_Volt_q_d.qV_Component1\
    + Stat_Curr_q_d_sample.qI_Component2*Stat_Volt_q_d.qV_Component2)/32768;
  
  dc_current_filter = (s64)(dc_current_filter*9999/10000 + dc_current);
  dc_current_fb = dc_current_filter/152878;
  //dc_current_fb = dc_current*10000/152878;
}

void pre_FOC_deal(void)
{
#ifdef TEST_REDUCER
  stInputPara.ffCrtlMode = RUNLOOP_SPEED;
  motor_start();
  yyz_test_ob();
  if(sys_state.bit.reducer_test_flag == 0x01)  
    stInputPara.ffSpdSet = 600;
  else
  {
    State = STOP;
    stInputPara.ffSpdSet = 0;
  }
#else
  if(test_joint_rotate_flag != 0)
  {
    position_cmd_discrete_flag = 1;
    if(sys_state.bit.joint_brake_flag == 1)
    {
      brake_release_init();
    }
    else if(sys_state.bit.brake_release_flag == 0)
    {
      work_mode = POSITION_LOOP;
      foc_position_cmd = test_joint_rotate_position;
    }
    if(sys_state.bit.brake_release_flag == 1)
      brake_release();
  }
  else if(sys_state.bit.joint_test_flag > 0)
  {
    position_cmd_discrete_flag = 1;
    if(sys_state.bit.joint_test_flag == 1)
    {
      if(sys_state.bit.encoder_learn_flag == 5)
      {
        if(sys_state.bit.joint_brake_flag == 1)
        {
          brake_release_init();
        }
        else if(sys_state.bit.brake_release_flag == 0)
          sys_state.bit.joint_test_flag = 4;//2;
        if(sys_state.bit.brake_release_flag == 1)
          brake_release();
      }
    }
//    else if(sys_state.bit.joint_test_flag == 2)
//    {
//      sys_state.bit.backlash_check_flag = 1;
//      can_fb_data[PARA_REFE_BACKLASH] = 0;
//      backlash_check_count = 0;
//      sys_state.bit.joint_test_flag = 3;
//    }
//    else if(sys_state.bit.joint_test_flag == 3)
//    {
//      if(sys_state.bit.backlash_check_flag == 0)
//      {
//        sys_state.bit.joint_test_flag = 4;
//        can_fb_data[PARA_REFE_BACKLASH] = backlash_fb;
//        test_joint_count = 0;
//      }
//      else
//        backlash_check_float();
//    }
    else if(sys_state.bit.joint_test_flag == 4)
    {
      work_mode = SPEED_LOOP;
      foc_speed_cmd = encoder16_cmd_dir*600;
      if(test_joint_count < 100000)
        test_joint_count ++;
      else
        sys_state.bit.joint_test_flag = 5;
      if(test_joint_count == 80000)
        can_fb_data[PARA_TEST_JOINT] = 0x0F;
    }
    else
    {
      foc_speed_cmd = 0;
      sys_state.bit.joint_test_flag = 0;
    }
  }
  else if(sys_state.bit.brake_release_flag == 1)
    brake_release();
  else if(joint_stop_delay > 0)
  {
    work_mode = TORQUE_LOOP;
    joint_stop_iq -= joint_stop_iq_save/32000;
    foc_iq_cmd = joint_stop_iq;//joint_stop_iq_save/32000;
    joint_stop_delay --;
    if(joint_stop_delay == 0)
    {
      State = STOP;
    }
  }
  else if(sys_state.bit.joint_encoder_cal_flag == 1)
  {
    work_mode = SPEED_LOOP;
    if(joint_encoder_cal_count > 4000)
    {
      if(can_IDR_mem < 4)
      {
        if(joint_encoder_cal_count < 8003)
          foc_speed_cmd = 150;
        else
          foc_speed_cmd = -150;
      }
      else
      {
        if(joint_encoder_cal_count < 8003)
          foc_speed_cmd = 114;
        else
          foc_speed_cmd = -114;
      }
    }
    else
      foc_speed_cmd = 0;
  }
  else
  {
    work_mode = can_work_mode;
    if(work_mode != TRAJ_LOOP)
      foc_position_cmd = can_position_cmd;
    foc_speed_cmd = can_speed_cmd;
    foc_iq_cmd = (float)(can_torque_cmd/KT_MOTOR/1000);
    
    //    if(backlash_dist_count < 16000)
    //      backlash_dist_count ++;
    //    else
    //      backlash_dist_count = 0;
    //    if(backlash_dist_count < 8000)
    //    {
    //      work_mode = SPEED_LOOP;
    //      foc_speed_cmd = 50;
    //    }
    //    else
    //    {
    //      work_mode = SPEED_LOOP;
    //      foc_speed_cmd = -50;
    //    }
  }
  
#ifndef SERVO_TEST
#ifdef CLAW
  if(claw_init_flag == 1)
  {
    usRegHoldingBuf[9] |= (1 << 0);
    spd_reg.fOutMax = TRQ_MAX*0.5;
    spd_reg.fOutMin = - spd_reg.fOutMax;
    if(claw_init_block_count < 16000)
    {
      work_mode = SPEED_LOOP;
      can_speed_cmd = 300;
      if(spd_dif < 10)
      {
        claw_init_block_count ++;
      }
      else
        claw_init_block_count = 0;
    }
    else
    {
      claw_distance = claw_motor_encoder32;
      claw_init_flag = 2;
      claw_init_block_count = 0;
    }  
  }
  else if(claw_init_flag == 2)
  {
    if(claw_init_block_count < 16000)
    {
      work_mode = SPEED_LOOP;
      can_speed_cmd = -300;
      if(spd_dif > -10)
      {
        claw_init_block_count ++;
      }
      else
        claw_init_block_count = 0;
    }
    else
    {
      claw_distance = claw_distance - claw_motor_encoder32 - 2000;
      if(claw_distance_mem == 0xFFFFFFFF)
      {
        claw_distance_mem = claw_distance;
        flash_write_enable(Mem_Wpr_Sector);
        write_memory();
        flash_write_disable(Mem_Wpr_Sector);
        claw_motor_encoder32 = 0;
        claw_init_flag = 3;
        claw_init_block_count = 0;
        PwrOnFlag = 1;
      }
      else
      {
        s32 delta;
        delta = claw_distance - claw_distance_mem;
        if((delta > -5000) && (delta < 5000))
        {
          claw_motor_encoder32 = 0;
          claw_init_flag = 3;
          claw_init_block_count = 0;
          PwrOnFlag = 1;
        }
        else
          claw_init_flag = 0;
      }
    }
  }
  else
  {
    work_mode = POSITION_LOOP;
    //claw_position_cmd = claw_distance/2;
    //claw_position_cmd = -160000;
  }
#endif
  CrtlMode_switch();
  
  
#else
  //  stInputPara.ffCrtlMode = RUNLOOP_CURRENT;
  //  stInputPara.ffThetaModeSet = THETA_MODE_THETAMAN; 
  //  stInputPara.ffIdSet = 2.0;
  //  stInputPara.ffIqSet = 0.0;
  
  stInputPara.ffCrtlMode = RUNLOOP_SPEED;
  if(ps_loop_flag == 1)
  {
    current_loop_test_speed = current_loop_test_speed + C2PI * 80.0 / (FREQUENCY_PWM);
    if(current_loop_test_speed >= C2PI)
      current_loop_test_speed = current_loop_test_speed - C2PI;    
  }
  stInputPara.ffSpdSet = 100.0*arm_sin_f32(current_loop_test_speed);
#endif
#endif
}

void FOC_Model_Float(void)//yffoc
{
  s16 temp;
  if(ps_loop_flag == 1)
  {
    if(sys_state.bit.servo_upload_flag > 0)
    {
      if(servo_buffer_count < 16000)
      {
        //servo_torque[servo_buffer_count] = (s16)torque_average;
        //servo_torque[servo_buffer_count] = (s16)(stTrqLoop.fIq*1000);
        //servo_torque[servo_buffer_count] = spd_fit;
        servo_torque[servo_buffer_count] = (s16)(stTrqLoop.fIqRef*1000);
        
        //can_position_filter = LPFilterFloat(stPosLoop.joint_encoder_enc, LpfCoefCalFloat(PERIOD_PWM * 1000.0f, 4.0f), can_position_filter);
        //servo_speed[servo_buffer_count] = (s16)can_position_filter;//(s16)can_position_filter;//spd;//(s16)stPosLoop.motor_encoder_enc;
        //servo_speed[servo_buffer_count] = (s16)(stTrqLoop.fIqRef*1000);
        servo_speed[servo_buffer_count] = spd_dif_motor/reducer_ratio;
        
        //servo_position[servo_buffer_count] = stPosLoop.joint_encoder;
        //servo_position[servo_buffer_count] = stPosLoop.motor_encoder_enc*2;
        //servo_position[servo_buffer_count] = (s16)(stTrqLoop.fIqRef*1000);
        servo_position[servo_buffer_count] = encoder32_error;
        
        servo_buffer_count ++;
      }
    }
    
    temp = foc_position_cmd - foc_position_cmd_pre;
    if((sys_state.bit.brake_release_flag == 1) || (position_cmd_discrete_flag == 1) || (work_mode != POSITION_LOOP))
    {
      stInputPara.ffPosSet = (s16)(foc_position_cmd - foc_position_cmd_pre)*reducer_ratio;//ybug
      foc_position_cmd_pre = foc_position_cmd;
    }
    else
    {
      if((temp < position_cmd_error_threshold) && (temp > -position_cmd_error_threshold))
      {
        stInputPara.ffPosSet = (s16)(foc_position_cmd - foc_position_cmd_pre)*reducer_ratio;//ybug
        foc_position_cmd_pre = foc_position_cmd;
      }
      else
      {
        stInputPara.ffPosSet = 0;
        if(position_cmd_discrete_flag == 0)
          error_flag.bit.can_position_cmd_error = 1;
        
//        error_ob1 = foc_position_cmd;
//        error_ob2 = foc_position_cmd_pre;
      }
    }
    
#ifndef CLAW    
    PosLoopCtrl();                    //λ�û�����
#else
    claw_position_loop();
#endif
    SpdLoopCtrl(); 
  }
  Stat_Curr_a_b = GET_PHASE_CURRENTS();
#if (ICS2_SENSOR == 1200)
  
  if(ics_init_count == 50)
  {
    stInputPara.ffIa = (float)(Stat_Curr_a_b.qI_Component1/PHASE_CURRENT_RATIO);//ftbm
    stInputPara.ffIb = (float)(Stat_Curr_a_b.qI_Component2/PHASE_CURRENT_RATIO);
  }
  else
  {
    ics_init_count ++;
    stInputPara.ffIa = 0;
    stInputPara.ffIb = 0;
  }
#else
  stInputPara.ffIa = (float)(-Stat_Curr_a_b.qI_Component1/PHASE_CURRENT_RATIO);//ftbm
  stInputPara.ffIb = (float)(-Stat_Curr_a_b.qI_Component2/PHASE_CURRENT_RATIO);
#endif  
  //stSpdLoop.fIqRef = 0.8;
#if (ICS2_SENSOR == 1200)
  if(ics_init_count == 50)
#endif
  {
    TrqLoopCtrl();
    VoltLoopCtrl(&stVolLoop);
    //backlash_dist();
#ifdef TEST_MODE
    TIM1->CCR1 = 1125;
    TIM1->CCR2 = 1125;
    TIM1->CCR3 = 1125;
    TIM1->CCR4 = PWM_PERIOD - 1;; // To Syncronyze the ADC
#else
    TIM1->CCR1 = (u16)stVolLoop.fPWMA_CMPH;
    TIM1->CCR2 = (u16)stVolLoop.fPWMB_CMPH;
    TIM1->CCR3 = (u16)stVolLoop.fPWMC_CMPH;
    //TIM1->CCR4 = PWM_PERIOD - 1;
#endif    
  }
#if (ICS2_SENSOR == 1200)  
  else
  {
    TIM1->CCER &= 0xDFFF; 
    TIM1->CCR1 = 0;
    TIM1->CCR2 = 0;
    TIM1->CCR3 = 0;  
    TIM1->CCR4 = PWM_PERIOD - 1;
  }
#endif
  //if((TIM1->CR1 & 0x10) == 0)
  //  if(TIM1->CNT < yyz_ob)
  //    yyz_ob = TIM1->CNT;
  iq_filter = stTrqLoop.fIq*0.01 + iq_filter*0.99;
  torque_average = (s16)(iq_filter*KT_MOTOR*1000);
  dc_current_cal_float();
}

void FOC_Model_MA300_Learn_Float(void)
{
  //u16 temp;
  /**********STARTS THE VECTOR CONTROL ************************/  
  sys_state.bit.joint_brake_flag = 0;
  stPosLoop.motor_encoder = 0;
  if(sys_state.bit.encoder_learn_flag == 0)
  {
    sys_state.bit.encoder_learn_flag = 1;
  }
  stInputPara.ffCrtlMode = RUNLOOP_CURRENT;
  
  Stat_Curr_a_b = GET_PHASE_CURRENTS();
#if (ICS2_SENSOR == 1200)
  stInputPara.ffIa = (float)(Stat_Curr_a_b.qI_Component1/PHASE_CURRENT_RATIO);//ftbm
  stInputPara.ffIb = (float)(Stat_Curr_a_b.qI_Component2/PHASE_CURRENT_RATIO);
#else
  stInputPara.ffIa = (float)(-Stat_Curr_a_b.qI_Component1/PHASE_CURRENT_RATIO);//ftbm
  stInputPara.ffIb = (float)(-Stat_Curr_a_b.qI_Component2/PHASE_CURRENT_RATIO);
#endif  
  stInputPara.ffIdSet = 2.0;
  stInputPara.ffIqSet = 0.0;
  TrqLoopCtrl();
  VoltLoopCtrl(&stVolLoop);
  //yyz_ob_t[1] = TIM1->CNT;
  TIM1->CCER &= 0xDFFF;
  TIM1->CCR1 = (u16)stVolLoop.fPWMA_CMPH;
  TIM1->CCR2 = (u16)stVolLoop.fPWMB_CMPH;
  TIM1->CCR3 = (u16)stVolLoop.fPWMC_CMPH;
  TIM1->CCR4 = PWM_PERIOD - 1;
}
float claw_torque_value;
void dc_current_cal_float(void)
{    
  //Iqd_real/Vqd_real-���ѹ/������ֵ          //svpwm�ߵ�ѹ��ֵ=DC��ѹ
  //Vqd_real*Iqd_real/2*3 = Vdc_real*Idc_real  //�������:(���������Ը���2*���ѹ��ֵ���Ը���2)*3 = ���빦��:��ѹ���Ե���
  //Idc_real = Vqd_real*Iqd_real/2*3/Vdc_real;
  
  dc_current_float = (stVolLoop.fUqRefReal*stTrqLoop.fIq + stVolLoop.fUdRefReal*stTrqLoop.fId)*3.0/2.0/stInputPara.ffUdc;
  dc_current_float_filter = dc_current_float_filter*0.9999 + dc_current_float*0.0001;
  dc_current_fb = (s16)(dc_current_float_filter*100);
  //dc_current_fb = (s16)(dc_current_float*100);
  
  float temp;
  static float claw_torque_f;
  claw_torque_value = stTrqLoop.fIq*KT_MOTOR;
  if(claw_torque_value < 0)
    claw_torque_value = - claw_torque_value;
  temp = ((claw_torque_value/TRQ_MAX - 0.3f)/0.007f);
  if(temp < 0)
    temp = 0;
  claw_torque_f = claw_torque_f*0.99 + temp*0.01;
  claw_torque = claw_torque_f;
  if(claw_torque > 100)
    claw_torque = 100;
  usRegHoldingBuf[6] = claw_torque;

  static u16 position_stable_count = 0;
  static u16 torque_stable_flag = 0;
  static s32 stable_motor_encoder32 = 0;
  static s32 claw_position_cmd_pre = 0;
  static u16 judge_delay = 0;
  if(claw_position_cmd_pre != claw_position_cmd)
  {
    position_stable_count = 0;
    usRegHoldingBuf[7] = 0;
    judge_delay = 0;
  }
  if(judge_delay < 8000)
    judge_delay ++;
  else if(usRegHoldingBuf[7] == 0)
  {
    s32 position_delta = claw_motor_encoder32 - stable_motor_encoder32;
    if((position_delta > -50) && (position_delta < 50))
    {
      if(position_stable_count < 1600)
        position_stable_count ++;
      else if(position_stable_count == 1600)
      {
        float torque_delta = claw_torque_cmd - claw_torque_value;
        if((claw_position < 2) || (claw_position > 98) || ((torque_delta > -0.003) && (torque_delta < 0.003)))
        {
          usRegHoldingBuf[7] = 1;
          position_stable_count = 0;
        }
      }
    }
    else
    {
      stable_motor_encoder32 = claw_motor_encoder32;
      position_stable_count = 0;
    }
  }
  claw_position_cmd_pre = claw_position_cmd;
}

void CrtlMode_switch(void)
{
  /*if(sys_state.bit.brake_release_flag > 0)
  brake_release();
  else if(sys_state.bit.backlash_check_flag > 0)
  backlash_check_float();
  else*/
  {
    //    if(joint_stop_delay > 0)
    //      work_mode = TORQUE_LOOP;
    if(ps_loop_flag == 1)
    {
      if(work_mode == TORQUE_LOOP)
      {
        stInputPara.ffCrtlMode = RUNLOOP_TORQUE;
        stInputPara.ffIqSet = foc_iq_cmd;//(float)(foc_torque_cmd/KT_MOTOR/1000);
        
        //        if(joint_stop_delay == 0)
        //          stInputPara.ffIqSet = (float)(can_torque_cmd/KT_MOTOR/1000);
        //        else
        //        {
        //          joint_stop_delay --;
        //          if(joint_stop_delay == 0)
        //            State = STOP;
        //          joint_stop_iq -= joint_stop_iq_save/16000;
        //          stInputPara.ffIqSet = joint_stop_iq;
        //        }
      }
      else if(work_mode == SPEED_LOOP)
      {
        stInputPara.ffCrtlMode = RUNLOOP_SPEED;
        stInputPara.ffSpdSet = (float)foc_speed_cmd;
        if(stInputPara.ffCrtlMode_pre == RUNLOOP_TORQUE)
          speed_loop_init();
      }
      else if(work_mode == POSITION_LOOP)
      {
        stInputPara.ffCrtlMode = RUNLOOP_POSITION;
        if(stInputPara.ffCrtlMode_pre == RUNLOOP_SPEED)
          position_loop_init();
        else if(stInputPara.ffCrtlMode_pre == RUNLOOP_TORQUE)
        {
          position_loop_init();
          speed_loop_init();
        }
      }
      else if(work_mode == TRAJ_LOOP)
      {
        stInputPara.ffCrtlMode = RUNLOOP_POSITION;
        if(stInputPara.ffCrtlMode_pre == RUNLOOP_SPEED)
          position_loop_init();
        else if(stInputPara.ffCrtlMode_pre == RUNLOOP_TORQUE)
        {
          position_loop_init();
          speed_loop_init();
        }
        if(position_count < 79)//10msһ�ι켣λ�û�
          position_count ++;
        else
        {    
          position_count = 0;
          foc_position_cmd = traj_data[traj_data_run_count];
          if(traj_data_run_count < (traj_data_length-1))//ֱ��λ�û�
            traj_data_run_count++;
          else
          {
            work_mode = POSITION_LOOP;
            can_position_cmd = traj_data[traj_data_run_count];
            foc_position_cmd = can_position_cmd;
          }
        }
      }
    }
  }
  stInputPara.ffCrtlMode_pre = stInputPara.ffCrtlMode;  
}

void claw_position_loop(void)
{
  stPosLoop.fPosLoopSpdCmd = stPosLoop.fPosion_KP * (claw_position_cmd - claw_motor_encoder32);
  if(stPosLoop.fPosLoopSpdCmd > 600.0f)
    stPosLoop.fPosLoopSpdCmd = 600.0f;
  else if(stPosLoop.fPosLoopSpdCmd < -600.0f)
    stPosLoop.fPosLoopSpdCmd = -600.0f;
  
  //claw_torque_cmd = 0.13f;
  
  if(claw_init_flag == 3)
  {
    float claw_stop_torque_cmd;
//    if((spd_dif < 20.0f) && (spd_dif > -20.0f))
//      claw_stop_torque_cmd = claw_torque_cmd*0.7;
//    else
      claw_stop_torque_cmd = claw_torque_cmd;
    
    spd_reg.fOutMax = claw_stop_torque_cmd;
    
    spd_reg.fOutMin = - spd_reg.fOutMax;
  }
}
                                              
void backlash_torque(void)
{
  if(backlash_structure.positive_cd > 0)
    backlash_structure.positive_cd --;
  
  if(backlash_structure.negative_cd > 0)
    backlash_structure.negative_cd --;
  
  if(stPosLoop.lPosRefEncFlt == 0)
    backlash_structure.doing = 0;
  
  else if((backlash_structure.doing < 10) && (backlash_structure.doing > -10))
  {
    //if((stTrqLoop.fIqRef > 0) && (encoder32_error > -BACKLASH_LEAVE) && (backlash_structure.positive_cd == 0))
    if((stTrqLoop.fIqRef > 0) && (backlash_structure.position < backlash_structure.backlash_leave) && (backlash_structure.positive_cd == 0))
    {
      backlash_structure.doing ++;
      if(backlash_structure.doing < 0)
        backlash_structure.doing = 0;
      else if(backlash_structure.doing == 10)
        backlash_structure.doing = 1000;
    }
    //else if((stTrqLoop.fIqRef < -0) && (encoder32_error < BACKLASH_LEAVE) && (backlash_structure.negative_cd == 0))
    else if((stTrqLoop.fIqRef < -0) && (backlash_structure.position > -backlash_structure.backlash_leave) && (backlash_structure.negative_cd == 0))  
    {
      backlash_structure.doing --;
      if(backlash_structure.doing > 0)
        backlash_structure.doing = 0;
      else if(backlash_structure.doing == -10)
        backlash_structure.doing = -1000;
    }
    else
      backlash_structure.doing = 0;
  }
  
  if(backlash_structure.doing > 10)
  {
    backlash_structure.doing --;
    if((backlash_structure.position < backlash_structure.backlash_on) && (backlash_structure.doing > 10))
    {
      if((can_IDR_mem == 1))// || (can_IDR_mem == 5))
        stTrqLoop.fIqRef = (backlash_structure.backlash_over - backlash_structure.position)/5000.0;
//      else
//        stTrqLoop.fIqRef = 0;
    }
    else
    {
      if(can_IDR_mem == 1)
        spd_reg.fUi64 = 0.0f;//stTrqLoop.fIqRef * KT_MOTOR;
      backlash_structure.doing = 0;
      backlash_structure.positive_cd = 8000;
      backlash_structure.negative_cd = 1600;
      backlash_structure.done_count_down = 1000;
    }
  }
  else if(backlash_structure.doing < -10)
  {
    backlash_structure.doing ++;
    if((backlash_structure.position > -backlash_structure.backlash_on) && (backlash_structure.doing < -10))
    {
      if((can_IDR_mem == 1))// || (can_IDR_mem == 5))
        stTrqLoop.fIqRef = (-backlash_structure.backlash_over - backlash_structure.position)/5000.0;
//      else
//        stTrqLoop.fIqRef = 0;
    }
    else
    {
      if(can_IDR_mem == 1)
        spd_reg.fUi64 = 0.0f;//stTrqLoop.fIqRef * KT_MOTOR;
      backlash_structure.doing = 0;
      backlash_structure.positive_cd = 1600;
      backlash_structure.negative_cd = 8000;
      backlash_structure.done_count_down = 1000;
    }
  }
}


/******************* (C) COPYRIGHT 2008 STMicroelectronics *****END OF FILE****/
