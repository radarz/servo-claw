//########################################################################################
//                  Copyright (c)  
// File Name:       main.h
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
// Description:     Ö÷º¯Êý
//
//########################################################################################
#ifndef _SERVO_MAIN_H
#define _SERVO_MAIN_H


//////////////////////¸ÕÐÔÉè¶¨/////////////////////////////////// 
//#define RIGID_SET             10

///////////////////////////Î»ÖÃ»·²ÎÊý//////////////////////////////////////////////////
#define CMD_MODE_POSLOOP      1                   //Î»ÖÃ»·Ö¸Áî·½Ê½ 0£º¾ø¶ÔÖµ  1£ºÔöÁ¿Ê½
#define SPD_FFWD_POSLOOP      0.5f                //Î»ÖÃ»·ËÙ¶ÈÇ°À¡ÏµÊý

///////////////////////////ËÙ¶È»·²ÎÊý/////////////////////////////////////////////////
#define TRQ_FFWD_SPDLOOP     0.01f                 //ËÙ¶È»·×ª¾ØÇ°À¡ÏµÊý
#define MAXSPDLIMIT          1800                //×î´óËÙ¶ÈÏÞÖÆ
//#define INERTIA_LOAD         6.0f                 //¸ºÔØµÄ¹ßÁ¿±È

///////////////////////////µçÁ÷»·²ÎÊý//////////////////////////////////////////////
#define U_FFWD_TRQLOOP       1.0f                 //×ª¾Ø»·µçÑ¹Ç°À¡ÏµÊý
#define W_Hz_ILOOP           500                  //µçÁ÷»·´ø¿íµ¥Î»£ºHz
//#define I_MS_ILOOP           0.6                    //µçÁ÷»·»ý·ÖÊ±¼ä³£Êý  µ¥Î»£ºms

#define DEAD_TIME            0.0f//0.00000003f            //ËÀÇøÊ±¼ä µ¥Î»£ºs

/////////////////////////µç»ú²ÎÊý/////////////////////////// 
#define ENCODER_BITS         16                  //±àÂëÆ÷·Ö±æÂÊ
#define ENCODER_PERCIRCLE    65536//pow(2, ENCODER_BITS)
//#define TRQ_MAX              2.4f
//#define VOLT_RATED           48.0f
#define VOLT_DQMAX           VOLT_RATED / 1.732f
//#define L__H_MOTOR           0.0033f//0.00225f                   //µç»úÏàµç¸ÐÖµ µ¥Î»:L
//#define R_MOTOR              0.8445f               //µç»úÏßµç×èÖµ µ¥Î»:Å·Ä·
//#define VPK_PERKRPM_MOTOR    28.169//26.675f//27.5f                 //1000r/minÊ±ÏßµçÑ¹·åÖµ  0.35
#if(MOTOR_TYPE == JCI)
  #define	Pole_MOTOR 	7
#elif(MOTOR_TYPE == JCO)
  #define	Pole_MOTOR 	14
#elif(MOTOR_TYPE == FX68)
  #define	Pole_MOTOR 	11
#elif(MOTOR_TYPE == X3)
  #define	Pole_MOTOR 	6
#elif(MOTOR_TYPE == CLAW1)
  #define	Pole_MOTOR 	7
#elif(MOTOR_TYPE == CLAW2)
  #define	Pole_MOTOR 	7
#endif
//#define INERTIA_MOTOR        0.000033f            //µç»úµÄ¹ßÁ¿  µ¥Î»£ºkg*m^2
//#define KT_MOTOR             ((1.5f * VPK_PERKRPM_MOTOR / 1.732f ) / (1000.0f * 2.0f * 3.14f / 60.0f ))//0.42  Te = fIq * Kt  0.496
//#define STATOR_FLUX          ((VPK_PERKRPM_MOTOR / 1.732f ) / (1000.0f * 2.0f * 3.14f / 60.0f ) / (Pole_MOTOR))//0.28 /2

#define L__H_MOTOR_6640 0.0012f
#define R_MOTOR_6640 0.4002f
#define VPK_PERKRPM_MOTOR_6640  26.7f//28.58f//23.18f
#define INERTIA_MOTOR_6640 0.000071f//0.000050f

#define L__H_MOTOR_6620 0.0033f//´ø×ª×Ó0.0028f
#define R_MOTOR_6620 0.8445f
#define VPK_PERKRPM_MOTOR_6620 28.58f//Ê¾²¨Æ÷Êµ²â28.74
#define INERTIA_MOTOR_6620 0.000038f//0.000033f

#define L__H_MOTOR_5020 0.00255f
#define R_MOTOR_5020 1.48f
#define VPK_PERKRPM_MOTOR_5020 20.63f//21.939f
#define INERTIA_MOTOR_5020 0.000014f//0.000031f

#define L__H_MOTOR_5020_043 0.00225f
#define R_MOTOR_5020_043 1.57f
#define VPK_PERKRPM_MOTOR_5020_043 20.7f//
#define INERTIA_MOTOR_5020_043 0.000014f//0.000031f

#define L__H_MOTOR_5020_040 0.00303f
#define R_MOTOR_5020_040 1.70f
#define VPK_PERKRPM_MOTOR_5020_040 20.4f//
#define INERTIA_MOTOR_5020_040 0.000014f//0.000031f

#define L__H_MOTOR_FX68 0.00097f
#define R_MOTOR_FX68 0.84f
#define VPK_PERKRPM_MOTOR_FX68 57.028f
#define INERTIA_MOTOR_FX68 0.000071f//0.000050f

#define L__H_MOTOR_66 0.0012f
#define R_MOTOR_66 0.645f
#define VPK_PERKRPM_MOTOR_66 21.51f
#define INERTIA_MOTOR_66 0.000071f//0.000050f


#define L__H_MOTOR_CLAW1 0.0012f
#define R_MOTOR_CLAW1 0.645f
#define VPK_PERKRPM_MOTOR_CLAW1 21.51f
#define INERTIA_MOTOR_CLAW1 0.000071f//0.000050f

#define L__H_MOTOR_CLAW2 0.00125f
#define R_MOTOR_CLAW2 0.56f
#define VPK_PERKRPM_MOTOR_CLAW2 5.69f  //Kt_motor 0.047
#define INERTIA_MOTOR_CLAW2 0.000071f//0.000050f
//6640×ª×Ô¹ßÁ¿£º7.0757796e-5
//6620×ª×Ó¹ßÁ¿£º3.8025836e-5
//5020×ª×Ó¹ßÁ¿£º1.3975095e-5



/////////////////////½Ç¶ÈÄ£Ê½/////////////////////////////////////////////////////////////
#define THETA_MODE_SET          2                //½Ç¶ÈÄ£Ê½ÉèÖÃ  0:½Ç¶È·´À¡  1£ºÈË¹¤½Ç¶È 2£ºÈË¹¤ÆµÂÊ
#define FREQ_SET_FREQMAN        500              //ÈË¹¤ÆµÂÊÉèÖÃ µ¥Î»£ºHz

#define SECTION_7MODE           0                //7¶ÎPWM
#define SECTION_5MODE           1                //5¶ÎPWM									  

#define THETA_MODE_THETAFBK     0                //½Ç¶È·´À¡Ä£Ê½
#define THETA_MODE_THETAMAN     1                //ÈË¹¤½Ç¶ÈÄ£Ê½
#define THETA_MODE_FREQMAN      2                //ÈË¹¤ÆµÂÊÄ£Ê½
#define RUNLOOP_VOLT            0                //µçÑ¹»·
#define RUNLOOP_CURRENT         1                //µçÁ÷»·
#define RUNLOOP_TORQUE          2                //×ª¾Ø»·
#define RUNLOOP_SPEED           3                //ËÙ¶È»·
#define RUNLOOP_POSITION        4                //Î»ÖÃ»·

#define FREQUENCY_PWM           8000.0f          //PWMÆµÂÊ
#define FREQUENCY_CURLOOP       16000.0f         //µçÁ÷»·ÆµÂÊ   128000 
#define PERIOD_PWM              0.000125f        //PWMÖÜÆÚ
#define PERIOD_CURLOOP          0.0000625f       //µçÁ÷»·ÖÜÆÚ   0.0000078125f

#define pi                      3.1415926f
#define C2PI                    6.2831853f
#define SPD_RPM_TO_RAD          C2PI / 60.0f
#define SPD_RAD_TO_RPM          60.0f / C2PI

#define NUM_RIGID_PARA          4                //¸ÕÐÔ±í²ÎÊýÊýÁ¿
#define NUM_RIGID_GRADE         32               //¸ÕÐÔ±í×éÊý
#define KP_POSITION             0                //Î»ÖÃ»·ÔöÒæ1/s
#define KP_SPEED                1                //ËÙ¶È»·ÔöÒæHz
#define KI_SPEED                2                //ËÙ¶È»·»ý·Ö ms
#define KT_FILTER               3                //×ª¾ØÂË²¨Ê±¼ä³£Êýms

#define SAT(A, Pos, Neg)        (((A) > (Pos)) ?(Pos) : (((A) < (Neg)) ? (Neg) : (A)))

//Ó²¼þ²ÎÊý
//#define MOTOR_NAME 1
//#if (MOTOR_NAME == 1)
//#define C1A_MV 100.0
//#elif (MOTOR_NAME == 2)
//#define C1A_MV 200.0
//#endif
//#define PHASE_CURRENT_RATIO ((65535.0*C1A_MV)/4950.0)//  Ia_real =  Ia/65536*3.3*1.5*1000/C1a_MV = Ia/PHASE_CURRENT_RATIO 

//////ÊäÈ?n////////////////
typedef struct
{
  double position_kp_ls;
  double position_kp_hs;
  double position_kp;
  double speed_kp_ls;
  double speed_kp_hs;
  double speed_kp;
  double speed_it_ls;
  double speed_it_hs;
  double speed_it;
  double torque_cmd_filter_ls;
  double torque_cmd_filter_hs;
  double torque_cmd_filter;
  double index;
  Uint8 rc_control;
} ServoParaStruct;

typedef struct
{
	double ffIa      ;    //AÏàµçÁ÷·´À¡       
	double ffIb      ;    //BÏàµçÁ÷·´À¡       
	double ffIc      ;    //CÏàµçÁ÷·´À¡       
	double ffUdc     ;    //Ö±Á÷Ä¸ÏßµçÑ¹·´À¡  
	double ffPosSet  ;    //¿ØÖÆÄ£Ê½     0:µçÑ¹»·  1£ºµçÁ÷»· 2£º×ª¾Ø»· 3£ºËÙ¶È»· 4£ºÎ»ÖÃ»·     
	double ffPosFbk  ;    //Î»ÖÃÉè¶¨         
	double ffSpdSet  ;    //Î»ÖÃ·´À¡         
	double ffSpdFbk  ;    //ËÙ¶ÈÉè¶¨         
	double ffIdSet   ;    //ËÙ¶È·´À¡         
	double ffIqSet   ;    //×ª¾ØÉè¶¨         
	double ffCrtlMode;    //Ä£Ê½Éè¶¨ 
        double ffCrtlMode_pre;//Ç°Ä£Ê½Éè¶¨ //ftbm'
	double ffTrqSet  ;    //QÖáµçÁ÷Éè¶¨       
	double ffUdSet   ;    //DÖáµçÑ¹Éè¶¨       
	double ffUqSet   ;    //QÖáµçÑ¹Éè¶¨  
	double ffThetaModeSet;//½Ç¶ÈÄ£Ê½Éè¶¨   
	double ffFrqSet;      //ÈË¹¤ÆµÂÊÉè¶¨  
	double ffTheta;      //ÈË¹¤ÆµÂÊÉè¶¨ 
} StructTypeInputVarsTag;                  


typedef struct
{
        float  fRefMax;//ftbm
        float  fRefMin;//ftbm 
	float  fRef;
	float  fFbk;
	float  fErr;
	float  fKp;
	float  fUp;
	float  fUi;
	float  fOut;
	float  fKi;
	float  fUi64;
	float  fOutMax;
	float  fOutMin;
	void(*calc)();	  	// Pointer to calculation function
} PIDREG3;

void pid_reg_calc(PIDREG3 *v);  //µçÁ÷»·   ËÙ¶È»·

void ip_reg_calc(PIDREG3 *v);

#define ID_PIDREG_DEFAULTS {1800.0, -1800.0, 0, 0, 0, 0, 0, 0, 0, 0, 0,0,\
                              0,  \
              			     (void (*)(int))pid_reg_calc }

#define ID_PIDREG_IP {1800.0, -1800.0, 0, 0, 0, 0, 0, 0, 0, 0, 0,0,\
                              0,  \
              			     (void (*)(int))ip_reg_calc }

#ifdef _SERVO_MAIN_C
    #define PROTO
#else
    #define PROTO   extern
#endif  // end of #ifdef _MAIN_H

PROTO float fRigidSetTable[NUM_RIGID_GRADE][NUM_RIGID_PARA];
PROTO float fRigidSetJointTable[NUM_RIGID_GRADE][NUM_RIGID_PARA];

PROTO StructTypeInputVarsTag       stInputPara;

PROTO   void SysInit(void);
PROTO   void MotorCtrl ();
PROTO   float LpfCoefCalFloat(float Ts, float Tf);
PROTO   float LPFilterFloat(float input, float coeff, float output_old);
PROTO   PIDREG3    anxid_reg;
PROTO   PIDREG3    anxiq_reg;
PROTO   PIDREG3    spd_reg;

PROTO ServoParaStruct servo_para_structure;



typedef struct
{
  Uint16 done_count_down;
  Uint16 backlash_on;
  Uint16 backlash_over;
  Uint16 backlash_leave;
  int16 position;
  Uint16 positive_cd;
  Uint16 negative_cd; 
  Uint8 init;
  int16 doing;
  int32 encoder_error;
  int32 backlash_comp;
  int32 side;
  Uint8 torque_judge_backlash;
  Uint8 pos_cmd_dir;
  Uint8 on_backlash;
  Uint16 backlash_time_count;
  Uint8 pos_cmd_dir_chg;
}BacklashStruct;

PROTO BacklashStruct backlash_structure;

#undef  PROTO

#endif



