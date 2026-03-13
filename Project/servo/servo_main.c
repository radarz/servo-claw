//########################################################################################
//                  Copyright (c)  
// File Name:       main.c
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
// Description:     主函数
//
//########################################################################################
#ifndef _SERVO_MAIN_C
#define _SERVO_MAIN_C
#include  "include_c.h"

PIDREG3	anxid_reg = ID_PIDREG_DEFAULTS;
PIDREG3	anxiq_reg = ID_PIDREG_DEFAULTS;
PIDREG3	spd_reg   = ID_PIDREG_DEFAULTS;//ID_PIDREG_IP;

//刚性设定表
float fRigidSetTable[NUM_RIGID_GRADE][NUM_RIGID_PARA] =
{
  /*     位置增益  速度增益速度积分时间-转矩滤波器
  /*0 */ {2.0f,    1.5f,   370.0f,   15.0f},  /* 刚度0 */
  /*1 */ {2.5f,    2.0f,   280.0f,   11.0f},  /* 刚度1 */
  /*2 */ {3.0f,    2.5f,   220.0f,   9.00f},  /* 刚度2 */
  /*3 */ {3.5f,    3.0f,   190.0f,   8.00f},  /* 刚度3 */
  /*4 */ {4.5f,    3.5f,   160.0f,   6.00f},  /* 刚度4 */
  /*5 */ {5.5f,    4.5f,   120.0f,   5.00f},  /* 刚度5 */
  /*6 */ {7.5f,    6.0f,   90.0f,    4.00f},  /* 刚度6 */
  /*7 */ {9.5f,    7.5f,   70.0f,    3.00f},  /* 刚度7 */
  /*8 */ {11.5f,   9.0f,   60.0f,    3.00f},  /* 刚度8 */
  /*9 */ {14.0f,   11.0f,  50.0f,    2.00f},  /* 刚度9 */
  ///*10*/ {17.5f,   14.0f,  40.0f,    2.00f},  /* 刚度10*/
  /*10*/ {17.5f,   14.0f,  100.0f,    2.00f},  /* 刚度10*/
  /*11*/ {32.0f,   18.0f,  31.0f,    1.26f},  /* 刚度11*/
  /*12*/ {39.0f,   22.0f,  25.0f,    1.03f},  /* 刚度12*/
  ///*13*/ {48.0f,   27.0f,  21.0f,    0.84f},  /* 刚度13*/
  /*13*/ {48.0f,   27.0f,  21.0f,    2.00f},  /* 刚度13*/
  /*14*/ {63.0f,   35.0f,  16.0f,    0.65f},  /* 刚度14*/
  /*15*/ {72.0f,   40.0f,  14.0f,    0.57f},  /* 刚度15*/   
  ///*16*/ {90.0f,   50.0f,  12.0f,    0.45f},  /* 刚度16*/
  /*16*/ {10.0f,   50.0f,  12.0f,    2.00f},  /* 刚度16*/
  /*17*/ {108.0f,  60.0f,  11.0f,    0.38f},  /* 刚度17*/
  ///*18*/ {135.0f,  75.0f,  9.0f,     0.30f},  /* 刚度18*/
  /*18*/ {135.0f,  75.0f,  9.0f,     2.00f},  /* 刚度18*/
  /*19*/ {162.0f,  90.0f,  8.0f,     0.25f},  /* 刚度19*/
  /*20*/ {206.0f,  115.0f, 7.0f,     0.20f},  /* 刚度20*/
  /*21*/ {251.0f,  140.0f, 6.0f,     0.16f},  /* 刚度21*/
  /*22*/ {305.0f,  170.0f, 5.0f,     0.13f},  /* 刚度22*/
  /*23*/ {377.0f,  210.0f, 4.0f,     0.11f},  /* 刚度23*/
  /*24*/ {449.0f,  250.0f, 4.0f,     0.09f},  /* 刚度24*/
  /*25*/ {500.0f,  280.0f, 3.5f,     0.08f},  /* 刚度25*/
  /*26*/ {560.0f,  310.0f, 3.0f,     0.07f},  /* 刚度26*/
  /*27*/ {610.0f,  340.0f, 3.0f,     0.07f},  /* 刚度27*/
  /*28*/ {660.0f,  370.0f, 2.5f,     0.06f},  /* 刚度28*/
  /*29*/ {720.0f,  400.0f, 2.5f,     0.06f},  /* 刚度29*/
  /*30*/ {810.0f,  450.0f, 2.0f,     0.05f},  /* 刚度30*/
  /*31*/ {900.0f,  500.0f, 2.0f,     0.00f},  /* 刚度31*/
};

//float position_kp_ls_table[6] = {10.0f,10.0f,10.0f,10.0f,10.0f,10.0f};
//float position_kp_hs_table[6] = {5.0f,5.0f,5.0f,5.0f,5.0f,5.0f};
//float speed_kp_ls_table[6] = {14.0f,14.0f,14.0f,35.0f,35.0f,35.0f}; 
//float speed_kp_hs_table[6] = {4.5f,4.5f,4.5f,14.0f,14.0f,14.0f};
//float speed_it_ls_table[6] = {200.0f,100.0f,100.0f,16.0f,16.0f,16.0f};
//float speed_it_hs_table[6] = {240.0f,120.0f,120.0f,40.0f,40.0f,40.0f};
//float touque_cmd_filter_ls_table[6] = {2.0f,2.0f,2.0f,2.0f,2.0f,2.0f};
//float touque_cmd_filter_hs_table[6] = {5.0f,5.0f,5.0f,5.0f,5.0f,5.0f};

float position_kp_ls_table[6] = {10.0f,10.0f,10.0f,10.0f,10.0f,10.0f};
float position_kp_hs_table[6] = {10.0f,10.0f,10.0f,10.0f,10.0f,10.0f};
float speed_kp_ls_table[6] = {18.0f,18.0f,18.0f,22.0f,22.0f,22.0f}; 
float speed_kp_hs_table[6] = {14.0f,14.0f,14.0f,14.0f,14.0f,14.0f};
float speed_it_ls_table[6] = {300.0f,100.0f,100.0f,100.0f,100.0f,100.0f};
//float speed_it_ls_table[6] = {100.0f,100.0f,100.0f,100.0f,100.0f,100.0f};
float speed_it_hs_table[6] = {500.0f,500.0f,500.0f,500.0f,500.0f,500.0f};
float touque_cmd_filter_ls_table[6] = {1.0f,1.0f,1.0f,1.0f,1.0f,1.0f};
float touque_cmd_filter_hs_table[6] = {2.0f,2.0f,2.0f,2.0f,2.0f,2.0f};

#define POSITION_KP_LS 10.0f
#define POSITION_KP_HS 5.0f
#define SPEED_KP_LS 14.0f
#define SPEED_KP_HS 4.5f
#define SPEED_IT_LS 100.0f
#define SPEED_IT_HS 120.0f
#define TORQUE_CMD_FILTER_LS 2.0f
#define TORQUE_CMD_FILTER_HS 5.0f


//float fRigidSetJointTable[NUM_RIGID_GRADE][NUM_RIGID_PARA] =
//{
//  /*     位置增益  速度增益速度积分时间-转矩滤波器        */
//  /*0 */ {2.0f,    1.5f,   370.0f,   15.0f},  /* 无用刚度 */
//  /*1 */ {5.0f,    2.0f,   300.0f,   2.00f},  /* 关节1刚度 */
//  /*2 */ {10.0f,   14.0f,  40.0f,    2.00f},  /* 关节2刚度 */
//  /*3 */ {30.0f,   35.0f,  16.0f,    2.00f},  /* 关节3刚度 */
//  /*4 */ {10.0f,   14.0f,  100.0f,   1.26f},  /* 关节4刚度 */
//  /*5 */ {30.0f,   35.0f,  16.0f,    0.65f},  /* 关节5刚度 */
//  /*6 */ {30.0f,   35.0f,  16.0f,    0.65f},  /* 关节6刚度 */
//};


//////////////////////刚性设定/////////////////////////////////// 
Uint8 RIGID_SET;

///////////////////////////位置环参数//////////////////////////////////////////////////
//Uint8 CMD_MODE_POSLOOP_v;//      1                   //位置环指令方式 0：绝对值  1：增量式
//float SPD_FFWD_POSLOOP_v;//      0.0f                //位置环速度前馈系数

///////////////////////////速度环参数/////////////////////////////////////////////////
//float TRQ_FFWD_SPDLOOP_v;//     0.0f                 //速度环转矩前馈系数
//float MAXSPDLIMIT_v;//          1500                //最大速度限制
float INERTIA_LOAD;                            //负载的惯量比

///////////////////////////电流环参数//////////////////////////////////////////////
//float U_FFWD_TRQLOOP_v;//       1.0f                 //转矩环电压前馈系数
//float W_Hz_ILOOP_v;//           500                  //电流环带宽单位：Hz
float I_MS_ILOOP;                                //电流环积分时间常数  单位：ms

//float DEAD_TIME_v;//            0.0f//0.00000003f            //死区时间 单位：s

/////////////////////////电机参数/////////////////////////// 
//Uint8 ENCODER_BITS_v;//         16                  //编码器分辨率
//Uint32 ENCODER_PERCIRCLE_v;//    65536//pow(2, ENCODER_BITS)
float TRQ_MAX;
//float VOLT_RATED_v;//           48.0f
//float VOLT_DQMAX_v;//           VOLT_RATED / 1.732f
float L__H_MOTOR;       //0.00225f   //电机电感值 单位:L
float R_MOTOR;          //电机电阻值 单位:欧姆
float VPK_PERKRPM_MOTOR;//27.5f                 //1000r/min时线电压峰值  0.35
//Uint8 Pole_MOTOR_v;//           7                     //电机的极对数
float INERTIA_MOTOR;            //电机的惯量  单位：kg*m^2
float KT_MOTOR;//             ((1.5f * VPK_PERKRPM_MOTOR / 1.732f ) / (1000.0f * 2.0f * 3.14f / 60.0f ))//0.42  Te = fIq * Kt  0.496
float STATOR_FLUX;//          ((VPK_PERKRPM_MOTOR / 1.732f ) / (1000.0f * 2.0f * 3.14f / 60.0f ) / (Pole_MOTOR))//0.28 /2

//中间计算变量
float fSpdFb_index;
float PERIOD_PWM_M1K;
float fThetaFbk_index;
float PHASE_CURRENT_RATIO;
float C1A_MV;
Uint8 reducer_ratio;

float spd_position;

float can_torque_ref;

//float speed_kp;
//float speed_it;
//float torque_cmd_filter;


//#####################################################################################
// Function Name:	MotorCtrl
// Input:
// Output:			 
// Description:		 
//#####################################################################################
int16 TestCnt;
//void main(void)
//{
//}

void MotorCtrl ()
{
  TestCnt = TestCnt^0x01;
  if (TestCnt) 
  {
    PosLoopCtrl();                    //位置环控制
    SpdLoopCtrl();                    //速度环控制
  }
  TrqLoopCtrl();                        //转矩环控制
  VoltLoopCtrl(&stVolLoop);             //电压环控制
}

//#####################################################################################
// Function Name:	SysInit
// Input:
// Output:			 
// Description:		 
//#####################################################################################
void SysInit(void)
{
  fSpdFb_index = (float)(FREQUENCY_PWM * 60.0f / ENCODER_PERCIRCLE);
  PERIOD_PWM_M1K = (float)PERIOD_PWM * 1000.0f;
  fThetaFbk_index = (float) 2 * pi/ ENCODER_PERCIRCLE;
#if (ICS2_SENSOR == 724)
  PHASE_CURRENT_RATIO = ((65535.0*C1A_MV)/4950.0);//  Ia_real =  Ia/65536*3.3*1.5*1000/C1a_MV = Ia/PHASE_CURRENT_RATIO 
#elif (ICS2_SENSOR == 71240)
  PHASE_CURRENT_RATIO = ((65535.0*C1A_MV)/3300.0);//  Ia_real =  Ia/65536*3.3*1.5*1000/C1a_MV = Ia/PHASE_CURRENT_RATIO 
#elif (ICS2_SENSOR == 1200)
  PHASE_CURRENT_RATIO = ((65535.0*C1A_MV)/3000.0);//  Ia_real =  Ia/65536*3.3*1.5*1000/C1a_MV = Ia/PHASE_CURRENT_RATIO 
#endif


  KT_MOTOR = ((1.5f * VPK_PERKRPM_MOTOR / 1.732f ) / (1000.0f * 2.0f * 3.14f / 60.0f ));//0.42  Te = fIq * Kt  0.496
  STATOR_FLUX = ((VPK_PERKRPM_MOTOR / 1.732f ) / (1000.0f * 2.0f * 3.14f / 60.0f ) / (Pole_MOTOR));//0.28 /2
  
  anxid_reg.fOutMax = VOLT_RATED / 1.732f;	  //电流环畜值   
  anxid_reg.fOutMin = -VOLT_RATED / 1.732f;
  anxid_reg.fKp = W_Hz_ILOOP * L__H_MOTOR * 2 * pi;             //电流环比
  anxid_reg.fKi = (float)1000.0f / (I_MS_ILOOP * FREQUENCY_CURLOOP);
  anxiq_reg.fOutMax = VOLT_RATED / 1.732f;	  //电流环畜值   
  anxiq_reg.fOutMin = -VOLT_RATED / 1.732f;
  anxiq_reg.fKp = W_Hz_ILOOP * L__H_MOTOR * 2 * pi;
  anxiq_reg.fKi = (float)1000.0f / (I_MS_ILOOP * FREQUENCY_CURLOOP);
  
  stTrqLoop.fIqMax = TRQ_MAX / KT_MOTOR;        //力矩环指令限幅
  spd_reg.fOutMax = TRQ_MAX;	                //速度环输出最大转矩限幅
  spd_reg.fOutMin = -TRQ_MAX;
  
  stTrqLoop.fIFltCoef = LpfCoefCalFloat(PERIOD_CURLOOP * 1000.0f, 0.1f);//0.1ms//ftbm
  stTrqLoop.fIqCmdFltOut = 0.0f;
  stVolLoop.iSectionModeSetf = SECTION_7MODE;   //7段式SVPWM        
  stVolLoop.fHalfTs = 2625.0f;                  //主频84M

  stPosLoop.fFltTime = 10.0f;//200.0;//10.0;//ms//位置环指令滤波  
  
  
  //伺服参数初始化
  u16 temp;
  if((can_IDR_mem > 0) && (can_IDR_mem < 7))
    temp = can_IDR_mem - 1;
  else
    temp = 1;
  
  servo_para_structure.rc_control = 0;
  servo_para_structure.index = 0.0;
  servo_para_structure.position_kp_ls = position_kp_ls_table[temp];
  servo_para_structure.position_kp_hs = position_kp_hs_table[temp];
  servo_para_structure.speed_kp_ls = speed_kp_ls_table[temp];
  servo_para_structure.speed_kp_hs = speed_kp_hs_table[temp];
  servo_para_structure.speed_it_ls = speed_it_ls_table[temp];
  servo_para_structure.speed_it_hs = speed_it_hs_table[temp];
  servo_para_structure.torque_cmd_filter_ls = touque_cmd_filter_ls_table[temp];
  servo_para_structure.torque_cmd_filter_hs = touque_cmd_filter_hs_table[temp];
  
  servo_para_structure.position_kp = servo_para_structure.position_kp_ls - (servo_para_structure.position_kp_ls - servo_para_structure.position_kp_hs) * servo_para_structure.index;
  servo_para_structure.speed_kp = servo_para_structure.speed_kp_ls - (servo_para_structure.speed_kp_ls - servo_para_structure.speed_kp_hs) * servo_para_structure.index;
  servo_para_structure.speed_it = servo_para_structure.speed_it_ls + (servo_para_structure.speed_it_hs - servo_para_structure.speed_it_ls) * servo_para_structure.index;
  servo_para_structure.torque_cmd_filter = servo_para_structure.torque_cmd_filter_ls + (servo_para_structure.torque_cmd_filter_hs - servo_para_structure.torque_cmd_filter_ls) * servo_para_structure.index;

  //stPosLoop.fPosion_KP = (float)fRigidSetTable[RIGID_SET][KP_POSITION] * 60 / ENCODER_PERCIRCLE;   //位置环KP    
  //stSpdLoop.fKp = fRigidSetTable[RIGID_SET][KP_SPEED];
  //stSpdLoop.fKi = fRigidSetTable[RIGID_SET][KI_SPEED];
  //stTrqLoop.fIqCmdFltCoef = LpfCoefCalFloat(PERIOD_PWM * 1000.0f, fRigidSetTable[RIGID_SET][KT_FILTER]);
  stPosLoop.fPosion_KP = (float)servo_para_structure.position_kp * 60 / ENCODER_PERCIRCLE;   //位置环KP 
  stSpdLoop.fKp = servo_para_structure.speed_kp;
  stSpdLoop.fKi = servo_para_structure.speed_it;
  stTrqLoop.fIqCmdFltCoef = LpfCoefCalFloat(PERIOD_PWM * 1000.0f, servo_para_structure.torque_cmd_filter);
  
  spd_reg.fKp = stSpdLoop.fKp * C2PI * INERTIA_MOTOR * (1.0f + INERTIA_LOAD) * SPD_RPM_TO_RAD;//速度环增益)//stSpdLoop.fKp 速度环增益每个电机都不同
  spd_reg.fKi = PERIOD_PWM_M1K / (stSpdLoop.fKi);
  //伺服参数初始化结束
  
  stPosLoop.lPosErr = 0;
  stPosLoop.jPosErr = 0;
  stPosLoop.llPosSet = (int64)floor(stInputPara.ffPosSet);
  stPosLoop.llPosSetOld = stPosLoop.llPosSet;
  stPosLoop.motor_encoder = (int64)floor(stInputPara.ffPosFbk / C2PI * ENCODER_PERCIRCLE);
  stPosLoop.motor_encoder_pre = stPosLoop.motor_encoder; 
  stPosLoop.motor_encoder_enc = 0;
  
  stSpdLoop.fSpdRefRealOld = stSpdLoop.fSpdRefReal;
  
  stTrqLoop.fIdRefNew = 0.0f;  
  stTrqLoop.fIqRefNew = 0.0f; 
  spd_reg.fUi = 0.0f;
  spd_reg.fOut = 0.0f;
  spd_reg.fUi64 = 0.0f;
  anxid_reg.fUi = 0.0f;
  anxid_reg.fOut = 0.0f;
  anxid_reg.fUi64 = 0.0f;
  anxiq_reg.fUi = 0.0f;
  anxiq_reg.fOut = 0.0f;
  anxiq_reg.fUi64 = 0.0f;
  
  stPosVibSup.fTs = 0.000125f;    //us 执行时间
  stPosVibSup.fFset = 3.8f;       //频率设置
  stPosVibSup.fZeta = 1.0f;       //补偿系数
  stPosVibSup.fKff1 = stPosVibSup.fZeta * stPosVibSup.fZeta; 
  stPosVibSup.fKff2 = pi * stPosVibSup.fFset * stPosVibSup.fZeta * stPosVibSup.fTs; 
  stPosVibSup.fKff3 = 4.0f * pi * stPosVibSup.fFset * stPosVibSup.fZeta * stPosVibSup.fTs;
  
  
  stVibSup.fSpeed[0] = 0.0f;
  stVibSup.fSpeed[1] = 0.0f; 
  stVibSup.fSpeed[2] = 0.0f;
  stVibSup.fSpeedL[0] = 0.0f;
  stVibSup.fSpeedL[1] = 0.0f;
  
  stVibSup.fFset = 5.3f; 
  stVibSup.fQa = 2.0f;
  stVibSup.fzeta = 0.0f;
  
  stVibSup.fwa = C2PI * stVibSup.fFset;
  stVibSup.fFs = FREQUENCY_PWM;
  stVibSup.fX1 = (1.0f - stVibSup.fzeta) * stVibSup.fwa * 2.0f * stVibSup.fFs / stVibSup.fQa;
  stVibSup.fX3 = -(1.0f - stVibSup.fzeta) * stVibSup.fwa * 2.0f * stVibSup.fFs / stVibSup.fQa;
  stVibSup.fY1 = stVibSup.fzeta * stVibSup.fwa * 2.0f * stVibSup.fFs / stVibSup.fQa + 4.0f * stVibSup.fFs * stVibSup.fFs + stVibSup.fwa * stVibSup.fwa;
  stVibSup.fY2 = 2.0f * stVibSup.fwa * stVibSup.fwa - 8.0f * stVibSup.fFs * stVibSup.fFs; 
  stVibSup.fY3 = stVibSup.fwa * stVibSup.fwa + 4.0f * stVibSup.fFs * stVibSup.fFs - stVibSup.fzeta * stVibSup.fwa * 2.0f * stVibSup.fFs / stVibSup.fQa;
}

//#####################################################################################
// Function Name:	pid_reg_calc
// Input:
// Output:			 
// Description:		 
//#####################################################################################
void pid_reg_calc(PIDREG3 *v)  //电流环   速度环
{
  float  output_tmp;
  float  ui_tmp64;
  
  v->fErr = v->fRef - v->fFbk;   //给定-反馈
  v->fUp = v->fKp * v->fErr;     //比例项								 
  ui_tmp64 = v->fKi * v->fUp;	   //积分项 
  
//  v->fUi64 += ui_tmp64;
//  if(v->fUi64 > v->fOutMax)
//    v->fUi64 
  
  
  output_tmp = v->fUp + v->fUi64;
  
  if (output_tmp >= v->fOutMax)
  {
    v->fOut = v->fOutMax;
  }
  else if (output_tmp <= v->fOutMin)
  {
    v->fOut = v->fOutMin;
  }
  else
  {
    ui_tmp64 = v->fUi64 + ui_tmp64;
    if (ui_tmp64 >= v->fOutMax)
    {
      v->fUi64 = v->fOutMax;
    }
    else if (ui_tmp64 <= v->fOutMin)
    {
      v->fUi64 = v->fOutMin;
    }
    else
    {
      v->fUi64 = ui_tmp64;
    }
    
    output_tmp = v->fUp + v->fUi64;
    
    if (output_tmp >= v->fOutMax)
    {
      v->fOut = v->fOutMax;
    }
    else if (output_tmp <= v->fOutMin)
    {
      v->fOut = v->fOutMin;
    }
    else
    {
      v->fOut = output_tmp;
    }
  }
}

void ip_reg_calc(PIDREG3 *v)  //电流环   速度环
{
  float  output_tmp;
  float  ui_tmp64;
  
  v->fErr = v->fRef - v->fFbk;   //给定-反馈
  v->fUp = v->fKp * (- v->fFbk);     //比例项								 
  ui_tmp64 = v->fKi * v->fKp * v->fErr ;//积分项 
  
//  v->fUi64 += ui_tmp64;
//  if(v->fUi64 > v->fOutMax)
//    v->fUi64 
  
  
  output_tmp = v->fUp + v->fUi64;
  
  if (output_tmp >= v->fOutMax)
  {
    v->fOut = v->fOutMax;
  }
  else if (output_tmp <= v->fOutMin)
  {
    v->fOut = v->fOutMin;
  }
  else
  {
    ui_tmp64 = v->fUi64 + ui_tmp64;
    if (ui_tmp64 >= v->fOutMax)
    {
      v->fUi64 = v->fOutMax;
    }
    else if (ui_tmp64 <= v->fOutMin)
    {
      v->fUi64 = v->fOutMin;
    }
    else
    {
      v->fUi64 = ui_tmp64;
    }
    
    output_tmp = v->fUp + v->fUi64;
    
    if (output_tmp >= v->fOutMax)
    {
      v->fOut = v->fOutMax;
    }
    else if (output_tmp <= v->fOutMin)
    {
      v->fOut = v->fOutMin;
    }
    else
    {
      v->fOut = output_tmp;
    }
  }
}

//#####################################################################################
// Function Name:	pid_reg_calc
// Input:
// Output:			 
// Description:		 
//#####################################################################################
float LpfCoefCalFloat(float Ts, float Tf)
{
  float coeff;
  
  if((Ts <= 0) || (Tf <= 0))
  {
    coeff = 1;
  }
  else
  {
    coeff = Ts / (Ts + Tf);
  }
  
  return coeff;
}

//#####################################################################################
// Function Name:	pid_reg_calc
// Input:
// Output:			 
// Description:		 
//#####################################################################################
float LPFilterFloat(float input, float coeff, float output_old)
{
  float output;
  
  output = output_old + coeff * (input - output_old);
  
  return(output);
}

#endif







