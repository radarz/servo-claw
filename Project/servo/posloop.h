//########################################################################################
//                  Copyright (c)  
// File Name:       posloop.h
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
// Description:     位置环
//
//########################################################################################
#ifndef _POSLOOP_H
#define _POSLOOP_H


#define COEF_FFWD_POSLOOP     (FREQUENCY_PWM * 60.0f / ENCODER_PERCIRCLE)     //位置环速度前馈转换系数
#define POSBUFNUM  500//2000//100

///////////位置环/////////////////////
typedef struct
{
  float  fKp;
  float  fPosLoopSpdCmd;
  float  fPosLoopSpdCmd_pre;
  float  fPosion_KP;
  int32   lPosErr;
  int32   jPosErr;
  float  fPosDeltFfwd;
  float  fSpdFfwd;
  int32   lPosRefEnc;
  int32   lPosRefEnc_pre;
  int32   lPosRefEncFlt;
  int32   lPosRefEncFlt_pre;
  int32   lPosRefEncOld;
  int64   llPosSetOld;
  int64   llPosSet;
  int16   motor_encoder;
  int16   motor_encoder_pre;
  int16   motor_encoder_enc;
  int16   joint_encoder;
  int16   joint_encoder_pre;
  int16   joint_encoder_enc;//ftbm
  
  float fFltTime;
  int32 lCmdInc;               //位置指令增量
  int16 iPosCmdCycle;
  int32 lPosCmdFltOut;
  int32 lPosCmdACCIn;
  int32 lPosCmdDivResidue;
  int32 lPosCmdInSigma;
  int32 lPosCmdFltCntr;
  int32 lPosCmdFltBuffer[POSBUFNUM];
  int32 iPosCmdFltBufferPtr;
  int32 iPosCmdFltCycleStar;
} StructTypePosLoopVarsTag;

typedef struct
{
	float fKff1;
	float fKff2;
	float fKff3;
	float fFset;   //频率设置
	float fTs;     //us 执行时间
	float fZeta;   //补偿系数
	float fPcmdIn;
	float fPcmdOut;
	float fPcmdOutRes;
	int32 lPcmdOut;
	float fWkbf1;
	float fWkbf2;
} StructTypePosVibSupVarsTag;

extern float yyz_obf[10];

#ifdef _POSLOOP_C
    #define PROTO
#else
    #define PROTO   extern
#endif  // end of #ifdef _MAIN_H


PROTO StructTypePosLoopVarsTag     stPosLoop;
PROTO StructTypePosVibSupVarsTag   stPosVibSup;

PROTO void PosLoopCtrl(void);
PROTO void PosCmdFilter(StructTypePosLoopVarsTag* p);
PROTO void PosCmdVivSup(StructTypePosVibSupVarsTag* p);

#undef  PROTO

#endif



