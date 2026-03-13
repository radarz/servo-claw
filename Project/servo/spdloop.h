//########################################################################################
//                  Copyright (c)  
// File Name:       spdloop.h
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
// Description:     速度环
//
//########################################################################################
#ifndef _SPDLOOP_H
#define _SPDLOOP_H

#define SPDOBSERVER_EN   0    //速度观测器  免调整需打开 
#define DISTURBOBS_EN    0    //扰动观测器
#define ROBUSTCMP_EN     0    //转矩观测器    免调整时，stRobustCmp.fKrsj惯量使用电机惯量   转矩观测器时，stRobustCmp.fKrsj惯量使用负载惯量
#define FRICTIONCMP_EN   0    //摩擦力补偿
#define FIELDWEAKEN_EN   0    //弱磁补偿

#define INERTIARATIO_ADJUST  0.75f   // 1:全补偿 0:不补偿

///////////速度环/////////////////////
typedef struct
{
	float fKp;                //速度环增益
	float fKi;                //速度环积分
	float fSpdRefReal;
        float fSpdRefReal_pre;
	float fSpdRefFlt;
	float fSpdRefRealOld;
    float fSpdFbdReal;
	float fSpdFbd;
    float fSpdLoopIqCmd;
	float fTrqFfwd;
	float fIqTrqFfwd;
	float fIqRef;
	float fPITOut;
} StructTypeSpdLoopVarsTag;


///////////速度环/////////////////////
typedef struct
{
	float fSpdCmpLmt;                //补偿截止速度 rpm
	float fCmpTrq;                   //补偿力矩  % 
	int16 iSpdDir;                   //转速指令方向
	float fSpdTrqFrictionPos;        //正向补偿力矩
	float fSpdTrqFrictionNeg;        //反向补偿力矩
	float fSpdTrqFrictionPosDelt;    //正向补偿力矩差值
	float fSpdTrqFrictionNegDelt;    //反向补偿力矩差值
	float fSpdTrqFrictionPosOld;     //上次正向补偿力矩      
	float fSpdTrqFrictionNegOld;     //上次反向补偿力矩  
	float fSpdRefFric;               //补偿速度指令
	float fTrqCmpSum;                //补偿力矩
} StructTypeFrictionCmpVarsTag;

typedef struct
{
	float fSpdIn;         
	float fC1;            
	float fC2;        
	float fC3;         
	float fB1;     
	float fB2; 
	float fB3;    
	float fSpeed[3];     
	float fSpeedL[3];     
	float fFset;      
	float fDamping; 
	
	float fX1;         
	float fX3;         
	float fY1;     
	float fY2; 
	float fY3;
	float fFs; 
	float fwa; 
	float fQa;
	float fzeta;    
} StructTypeVibSupVarsTag;


#ifdef _SPDLOOP_C
    #define PROTO
#else
    #define PROTO   extern
#endif  // end of #ifdef _MAIN_H

PROTO  StructTypeSpdLoopVarsTag         stSpdLoop;
PROTO  StructTypeFrictionCmpVarsTag     stFrictionCmp;
PROTO  StructTypeVibSupVarsTag          stVibSup;

PROTO  void SpdLoopCtrl(void);
PROTO  void FrictionCmp(void);
void VibSuppress(void);





#undef  PROTO

#endif



