//########################################################################################
//                  Copyright (c)  
// File Name:       curloop.h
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
// Description:     电流环
//
//########################################################################################
#ifndef _CURLOOP_H
#define _CURLOOP_H

///////////转矩环///////////////////////
typedef struct
{
	int16 iCrtLoopMode;
    float fIdRef;
    float fIqRef;
	float fIdRefNew;
    float fIqRefNew;
    float fThetaFbk;
    float fId;
    float fIq;
	float fIFltCoef;
	float fIuFbk;
	float fIvFbk;
	float fIuFlt;
	float fIvFlt;
	float fIalpha;
	float fIBeta;
    float fUdRef;
    float fUqRef;
	float fVdCmdFfwd;
	float fVqCmdFfwd;
	float fIqCmdFltCoef;
	float fIqCmdFltOut;
	float fIqMax;
} StructTypeTrqLoopVarsTag;

///////////电压环/////////////////////
typedef struct
{
	float fUalpha;
	float fUbeta;
	float fTa;
	float fTb;
	float fTc;
    float fUdRefReal;
    float fUqRefReal;
    int16 iSector;
    float fangle;
    float fHalfTs;
	float fPWMA_CMPL;
	float fPWMA_CMPH;
	float fPWMB_CMPL;
	float fPWMB_CMPH;
	float fPWMC_CMPL;
	float fPWMC_CMPH;
	float fDead_Time;
	int16 iSectionModeSetf;
} StructTypeVolLoopVarsTag;


#ifdef _CURLOOP_C
    #define PROTO
#else
    #define PROTO   extern
#endif  // end of #ifdef _MAIN_H

PROTO StructTypeTrqLoopVarsTag     stTrqLoop;
PROTO StructTypeVolLoopVarsTag     stVolLoop;


PROTO void TrqLoopCtrl(void);
PROTO void VoltLoopCtrl(StructTypeVolLoopVarsTag* p);

void backlash_torque(void);

#undef  PROTO
#endif



