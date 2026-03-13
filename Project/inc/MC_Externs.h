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
#include "MC_type.h"
#include "stm32f10x_MCconf.h"
#include  "include_c.h"

/*Electrical, magnetic and mechanical variables*/

extern Curr_Components Stat_Curr_a_b;              /*Stator currents Ia,Ib*/ 

extern Curr_Components Stat_Curr_alfa_beta;        /*Ialpha & Ibeta, Clarke's  
                                                  transformations of Ia & Ib */

extern Curr_Components Stat_Curr_q_d;         /*Iq & Id, Parke's transformations
                                                of Ialpha & Ibeta, */

extern Curr_Components Stat_Curr_q_d_sample;
                                                  
extern Volt_Components Stat_Volt_a_b;              /*Stator voltages Va, Vb*/ 

extern Volt_Components Stat_Volt_q_d;         /*Vq & Vd, voltages on a reference
                                          frame synchronous with the rotor flux*/

extern Volt_Components Stat_Volt_alfa_beta;       /*Valpha & Vbeta, RevPark
                                                    transformations of Vq & Vd*/

/*Variable of convenience*/

extern volatile u32 wGlobal_Flags;

extern volatile SystStatus_t State;

extern PID_Struct_t       PID_Torque_InitStructure;
extern PID_Struct_t       PID_Flux_InitStructure;
extern PID_Struct_t       PID_Speed_InitStructure;
extern PID_Struct_t       PID_Position_InitStructure;

extern volatile s16 hFlux_Reference;
extern volatile s16 hTorque_Reference;
extern volatile s16 hSpeed_Reference;

/* Private variables ---------------------------------------------------------*/
extern u16 usRegHoldingBuf[200];

extern s16 error_ob1;
extern s16 error_ob2;
extern s16 error_ob3;
extern s32 yyz_ob;

extern float iq_filter;

extern s16 yyz_ob_t[1000];
extern s16 yyz_ob_t2[1000];
extern s16 yyz_ob_t3[1000];
extern u16 yyz_ob_i;

extern s16 can_speed_cmd_dif;

extern u16 ics_init_count;

extern u16 claw_init_block_count;
extern u8 claw_init_flag;
extern s32 motor_encoder32;
extern s32 claw_motor_encoder32;
extern s32 joint_encoder32;
extern s16 encoder_data_offset;
extern s32 claw_position_cmd;
extern s32 claw_distance;
extern s32 claw_distance_mem;
extern u16 claw_position;
extern u16 claw_torque;
extern float claw_torque_cmd;

extern uint8_t can_ctrl_cmd;
extern uint16_t can_para_cmd;
extern uint16_t can_fb_data[256];

extern s32 voltage_adj;
extern s32 voltage_adj_h;
extern s32 voltage_adj_cut;

extern u8 voltage_cut_count;
extern u8 voltage_low_count;
extern u16 voltage_normal_count;

extern u8 temperature_average_count;
extern u16 temperature_average_date;
extern const unsigned int temperature_date[133];

extern u8 step;

extern u16 motor_stop_count;

extern u16 spi1_rx_buffer[2];
extern u16 spi3_rx_buffer[2];

extern s16 servo_torque[16000];
extern s16 servo_speed[16000];
extern s16 servo_position[16000];

typedef union{
  struct 
  {
    //unsigned ph_lost_flag:1;
    unsigned can_error:1;
    unsigned voltage_low_flag:1;
    unsigned voltage_over_flag:1;
    unsigned motor_stop_flag:1;
    unsigned short_circuit:1;
    unsigned temperature_flag:1;
    unsigned motor_encoder_error:1;
    unsigned joint_encoder_error:1;
    unsigned ics_error:1;
    unsigned can_position_cmd_error:1;
    unsigned joint_encoder_cal_error:1;
    unsigned learn_flag:1;
  } bit;
  unsigned int abyte;
}flag1;
extern flag1 error_flag; 

typedef union{
  struct 
  {
    unsigned joint_encoder_nocal:1;
    unsigned joint_encoder_cal_flag:1;
    unsigned servo_upload_flag:1;
    unsigned write_memory_flag:3;
    unsigned fct_flag:3;
    unsigned study_motor:1;
    unsigned servo_init_flag:1;
    unsigned joint_test_flag:3;
    unsigned reducer_test_flag:1;
    unsigned backlash_check_flag:1;
    unsigned brake_release_flag:1;
    unsigned backlash_flag:1;
    unsigned joint_brake_flag:1;
    unsigned encoder_learn_flag:3;
    unsigned encoder_motor_r_flag:1;
    unsigned brake_flag:1;
    unsigned brake_charge_flag:1;
  } bit;
  u32 abyte;
}flag2;
extern flag2 sys_state; 


typedef struct 
{ 
  u8 cal_flag;
  s16 encoder_data_offset;
  s32 encoder_data_offset_positive;
  s32 encoder_data_offset_negative;
  u16 number;
  s16 *data;
  u16 amplitude;
  float phase;
  s16 offset;
} ffft_struct_t;

extern ffft_struct_t ffft_structure;

//FOC

extern u16 hPhaseAOffset;
extern u16 hPhaseBOffset;
extern u16 hPhaseCOffset;

extern u32 hPhaseAOffset_sample;
extern u32 hPhaseCOffset_sample;

extern s16 iq_save;
extern s16 id_save;

extern u8 time_flow_flag;
extern s32 spd_filter;
extern s16 spd_average;
extern u16 position_count;

extern u32 encoder_data;
extern s16 encoder16_save;
extern s16 icmu_offset;
extern s16 icmu_data_cal;
extern s16 icmu_data_cal_pre;
extern s16 motor_encoder_data;
extern s16 motor_encoder_data_save;
extern s16 motor_encoder_offset;

extern s16 can_speed_cmd;
extern s16 foc_speed_cmd;
extern s16 can_torque_cmd;
extern float foc_iq_cmd;
extern s16 can_position_cmd;
extern s16 foc_position_cmd;
extern s16 foc_position_cmd_pre;
extern u16 can_inertia;

extern s16 traj_data[5000];
extern u16 traj_data_length;
extern u16 traj_data_run_count;
extern u16 traj_data_run_act_count;
extern u16 traj_data_run_search_count;

extern s16 MA300_Learn_angle;
extern s32 MA300_Learn_error_sum;
extern u8 MA300_Learn_angle_count;

extern s16 torque_average;

//extern u32 can_IDR_mem;
extern u32 motor_abs_dir_mem;
extern u32 motor_encoder_offset_mem;
extern u32 joint_abs_dir_mem;
extern u32 joint_abs_offset_mem;
extern u32 torque_Kp_mem;
extern u32 torque_Ki_mem;
extern u32 torque_Kd_mem;
extern u32 torque_KpDiv_mem;
extern u32 torque_KiDiv_mem;
extern u32 torque_KdDiv_mem;
extern u32 speed_Kp_mem;
extern u32 speed_Ki_mem;
extern u32 speed_Kd_mem;
extern u32 speed_KpDiv_mem;
extern u32 speed_KiDiv_mem;
extern u32 speed_KdDiv_mem;
extern u32 position_Kp_mem;
extern u32 position_Ki_mem;
extern u32 position_Kd_mem;
extern u32 position_KpDiv_mem;
extern u32 position_KiDiv_mem;
extern u32 position_KdDiv_mem;
extern u32 flux_Kp_mem;
extern u32 flux_Ki_mem;
extern u32 flux_Kd_mem;

extern u16 joint_brake_count;
extern u32 brake_release_count;
extern u16 joint_brake_l2_count;

extern u8 ichaus_error_count;

extern u8 hall_pll_p;

extern s16 encoder16_cmd_dir;

extern u16 wr_data[19];

extern s8 GX_M;
extern s8 GX_N;
extern s8 VOSS_M;
extern s8 VOSS_N;
extern s8 VOSC_M;
extern s8 VOSC_N;
extern s8 PH_M;
extern s8 PH_N;
extern s8 SPO_B;
extern s8 SPO_0;
extern s8 SPO_1;
extern s8 SPO_2;
extern s8 SPO_3;
extern s8 SPO_4;
extern s8 SPO_5;
extern s8 SPO_6;
extern s8 SPO_7;
extern s8 SPO_8;
extern s8 SPO_9;
extern s8 SPO_10;
extern s8 SPO_11;
extern s8 SPO_12;
extern s8 SPO_13;
extern s8 SPO_14;

extern u8 MCU_ID[16];

typedef enum 
{
TORQUE_LOOP, SPEED_LOOP, POSITION_LOOP, TRAJ_LOOP
} Work_mode_t;

extern Work_mode_t work_mode;
extern Work_mode_t can_work_mode;

extern u16 temperature_c;

extern u8 can_rec;//can_dbg
extern u8 can_tec;
extern u8 can_rec_max;
extern u8 can_tec_max;
extern u8 can_error_flag;
extern u16 can_error_count;

extern s16 dc_current_fb;
extern s16 dc_current;

extern u16 backlash_check_count;
extern s16 backlash_fb;

extern s16 voltage_fb;
extern s16 temperature_fb;

extern s16 h_BusV_Average;

extern u8 ps_loop_flag;

extern u32 servo_upload_count;
extern u32 servo_buffer_count;

extern u8 ph_current_zero_count;

extern u16 joint_stop_delay;
extern float joint_stop_iq;
extern float joint_stop_iq_save;

extern u8 test_joint_tpye;
extern u8 test_joint_rotate_flag;
extern s16 test_joint_rotate_position;

extern u8 icmu_bypass_flag;

extern s16 spd_fit;
#ifdef CLAW
extern float spd_dif;
#else
extern s16 spd_dif;
#endif
extern s16 spd_dif_motor;
extern s16 spd_fwd;
extern s16 spd_bwd;

extern u8 board_sn[14];

extern u8 position_cmd_discrete_flag;

extern s32 log_memory[LOG_MEMORY_LENGTH];
extern u16 memory_log_i;

extern s16 joint_encoder_cal_log[2500];
extern u16 joint_encoder_cal_log_i;

extern u16 yyz_test_ob;

extern u32 joint_encoder_cal_count;

extern s16 encoder32_error;
extern s32 encoder_data_offset_positive;
extern s32 encoder_data_offset_negative;

extern u16 position_loop_init_count_down;
extern u16 position_cmd_error_threshold;

extern s32 backlash_study_data_positive[512];
extern s32 backlash_study_data_negative[512];

extern u8 PwrOnFlag;

void CAN_Configuration_bl(uint32_t BaudRate);
void PID_Init (PID_Struct_t *,PID_Struct_t *,PID_Struct_t *,PID_Struct_t *);
void PID_Init_mem (PID_Struct_t *,PID_Struct_t *,PID_Struct_t *,PID_Struct_t *);
void write_memory(void);
void write_sn(void);
void write_encoder(void);
void write_log_memory(void);
void read_memory(void);
void read_sn(void);
void read_encoder(void);
void read_log_memory(void);
void joint_brake(void);
void pid_set(void);
void pre_FOC_deal(void);
void CrtlMode_switch(void);
void claw_position_loop(void);
void ini_process(void);
void positon_loop_init(void);
void speed_loop_init(void);
void torque_loop_init(void);
void motor_start(void);
void motor_stop(void);
void position_loop_init(void);
u8 tim1_dir(void);

void voltage_low_con(void);
void write(u32 data1,u32 data2,u32 data3,u32 data4,u32 data5,u32 data6,u32 data7,u32 data8,u32 data9,u32 data10,u32 data11,u32 data12,u32 data13,u32 data14,u32 data15,u32 data16,u32 data17,u32 data18);
void init_ram(void);
void motor_block(void);
void temperature_sample(void);
void ad_handle_1(void);
void ad_handle_2(void);
void ad_handle_3(void);
void ad_handle_4(void);
void dto_lock_drive(void);

/*FOC Function*/
void FOC_Init (void);
void FOC_Model_MA300_Learn_Float(void);
Curr_Components Clarke(Curr_Components);
Curr_Components Park(Curr_Components,s16);
void RevPark_Circle_Limitation(void);
Volt_Components Rev_Park(Volt_Components Volt_Input); 
Trig_Components Trig_Functions(s16 hAngle);
Curr_Components SVPWM_IcsGetPhaseCurrentValues(void);
s16 PID_Regulator(s16, s16, PID_Struct_t *);
s16 PID_Regulator_Position(s16, s16, PID_Struct_t *);
void RevPark_Circle_Limitation(void);
void SVPWM_IcsCalcDutyCycles (Volt_Components Stat_Volt_Input);
void SVPWM_IcsCurrentReadingCalibration(void);
void MCL_Reset_PID_IntegralTerms(void);
void IC_HAUS_read(void);

void init_spi_joint(void);
void init_spi_mps(void);
void init_spi_5012(void);
void IC_HAUS_ini(void);
void MA300_learn_deal_float(void);
void brake_release_init(void);
void brake_release(void);
void dc_current_cal(void);
void dc_current_cal_float(void);
void backlash_check_float(void);
void FOC_Model_Float(void);//yffoc

void ph_current_zero(void);

void spd_line_fit(void);
void spd_line_fit_update(void);

void ffft(ffft_struct_t *ffft_struct);

//������Ͽ������Դ��룬��ʽ����δ����
#define N 10             //NΪҪ��ϵ����ݵĸ���
float Squre_sum(float c[N]) ;
float Sum(float d[N]);
float X_Y_By(float m[N],float n[N]);
float Squre_sum(float c[N]);
void Line_Fit(void);

void inertia_load_deal(void);
void pwm_all_off(void);

void test_reducer_port_chk(void);
void servo_para_update(void);


void flash_write_disable(u32 wpr_sector);
void flash_write_enable(u32 wpr_sector);


