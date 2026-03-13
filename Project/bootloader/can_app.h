/**
  ******************************************************************************
  * @file    can_bootloader.h
  * $Author: wdluo $
  * $Revision: 17 $
  * $Date:: 2012-07-06 11:16:48 +0800 #$
  * @brief   基于CAN总线的Bootloader程序.
  ******************************************************************************
  * @attention
  *
  *<h3><center>&copy; Copyright 2009-2012, ViewTool</center>
  *<center><a href="http:\\www.viewtool.com">http://www.viewtool.com</a></center>
  *<center>All Rights Reserved</center></h3>
  * 
  ******************************************************************************
  */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __CAN_APP_H
#define __CAN_APP_H
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can_driver.h"
//#include "boot_flash.h"
#include "A_config.h"
#include "B_config.h"
#include "C_config.h"
/* Private typedef -----------------------------------------------------------*/
#define PARA_EN 0x01
#define PARA_BRAKE 0x02
#define PARA_SERVO_UPLOAD 0x0D
#define PARA_CHECK_BACKLASH 0x0E
#define PARA_SET_ZERO 0x0F
#define PARA_TORQUE_PID_SET 0x10
#define PARA_SPEED_PID_SET 0x11
#define PARA_POSITION_PID_SET 0x12
#define PARA_FLUX_PID_SET 0x13
#define PARA_TORQUE_DIV_SET 0x14
#define PARA_SPEED_DIV_SET 0x15
#define PARA_POSITION_DIV_SET 0x16
#define PARA_TROQUE_MAX_SET 0x17
#define PARA_TEST_REDUCER 0x18
#define PARA_PID_SAVE 0x1F

#define PARA_POSITION_KP 0x20
#define PARA_SPEED_KP 0x21
#define PARA_SPEED_IT 0x22
#define PARA_TORQUE_CMD_FILTER 0x23
#define PARA_SERVO_SEND 0x24
#define PARA_SERVO_INDEX 0x25

#define PARA_REFE_POSITION_KP 0x30
#define PARA_REFE_SPEED_KP 0x31
#define PARA_REFE_SPEED_IT 0x32
#define PARA_REFE_TORQUE_CMD_FILTER 0x33

#define PARA_ERROR 0x040
#define PARA_TEMPERATURE 0x041
#define PARA_VOLTAGE 0x042
#define PARA_DCCURRENT 0x043
#define PARA_REFE_EN 0x44
#define PARA_REFE_BRAKE 0x45

#define PARA_REFE_ICMU_OFFSET 0x4E
#define PARA_CHECK_SECTOR 0x4F
#define PARA_VERSION_0_1 0x50
#define PARA_VERSION_2_3 0x51
#define PARA_VERSION_4_5 0x52
#define PARA_VERSION_6_7 0x53
#define PARA_VERSION_8_9 0x54
#define PARA_VERSION_10_11 0x55
#define PARA_VERSION_12_13 0x56
#define PARA_VERSION_14_15 0x57
#define PARA_VERSION_16_17 0x58

#define PARA_SN_0_1 0x59
#define PARA_SN_2_3 0x5A
#define PARA_SN_4_5 0x5B
#define PARA_SN_6_7 0x5C
#define PARA_SN_8_9 0x5D
#define PARA_SN_10_11 0x5E
#define PARA_SN_12_13 0x5F

#define PARA_SEND_SN_0_1 0x60
#define PARA_SEND_SN_2_3 0x61
#define PARA_SEND_SN_4_5 0x62
#define PARA_SEND_SN_6_7 0x63
#define PARA_SEND_SN_8_9 0x64
#define PARA_SEND_SN_10_11 0x65
#define PARA_SEND_SN_12_13 0x66
#define PARA_FLASH_SN 0x67
#define PARA_SET_ICMU_OFFSET 0x68
#define PARA_EXCUTE_APP 0x6D
#define PARA_CHECK_SECTOR_2 0x6E


#define PARA_FCT_JOINT 0xD0

#define PARA_TEST_JOINT 0xE0
#define PARA_REFE_BACKLASH 0xE1
#define PARA_STUDY_MOTOR 0xE2
#define PARA_REFE_ENCODER 0xE3
#define PARA_TEST_JOINT_ROTATE 0xE4


typedef struct 
{
  uint8_t LSB[256];
  uint8_t MSB[256];
} two_byte_data;



#define CMD_WIDTH   4
#define CMD_MASK    0xF
#define ADDR_MASK   0x00000FFF//0x1FFFFFF

#define APPB_EXE_FLAG_START_ADDR    ((uint32_t)0x08020000)
#define APPB_START_ADDR             ((uint32_t)0x08040000)
#define APPB_EXE_FLAG_ADDR          ((uint32_t)0x08020000)

#define APPC_EXE_FLAG_START_ADDR  ((uint32_t)0x08060000)
#define APPC_START_ADDR           ((uint32_t)0x08080000)
#define APPC_EXE_FLAG_ADDR        ((uint32_t)0x08060000)

#define CAN_BL_BOOT     0x55555555
#define CAN_BL_APP      0xAAAAAAAA


#define Mem_Wpr_Sector OB_WRP_Sector_11
#define Sn_Wpr_Sector OB_WRP_Sector_10
#define Encoder_Wpr_Sector OB_WRP_Sector_9
#define APPB_FLAG_Wpr_Sector OB_WRP_Sector_5
#define APPC_FLAG_Wpr_Sector OB_WRP_Sector_7

#if(BOOTX == 0)
#define APP_EXE_FLAG_START_ADDR  APPB_EXE_FLAG_START_ADDR
#define APP_START_ADDR           APPB_START_ADDR
#define APP_EXE_FLAG_ADDR        APPB_EXE_FLAG_ADDR
#define FW_TYPE         CAN_BL_BOOT
#define FW_SECTOR       0xAA
#elif(BOOTX == 1)
#define APP_EXE_FLAG_START_ADDR  APPC_EXE_FLAG_START_ADDR//APPC_EXE_FLAG_START_ADDR
#define APP_START_ADDR           APPC_START_ADDR//APPC_START_ADDR
#define APP_EXE_FLAG_ADDR        APPC_EXE_FLAG_ADDR//APPC_EXE_FLAG_ADDR
#define FW_TYPE         CAN_BL_BOOT
#define FW_SECTOR       0xBB
#elif(BOOTX == 2)
#define APP_EXE_FLAG_START_ADDR  APPB_EXE_FLAG_START_ADDR
#define APP_START_ADDR           APPB_START_ADDR
#define APP_EXE_FLAG_ADDR        APPB_EXE_FLAG_ADDR
#define FW_TYPE         CAN_BL_BOOT
#define FW_SECTOR       0xCC
#elif(BOOTX == 3)
#define APP_EXE_FLAG_START_ADDR    ((uint32_t)0x08004000)
#define APP_START_ADDR             ((uint32_t)0x08008000)
#define APP_EXE_FLAG_ADDR          ((uint32_t)0x08007800)
#define FW_TYPE         CAN_BL_APP
#endif




typedef struct _CBL_CMD_LIST{
  //Bootloader相关命令
  unsigned char Erase;        //擦出APP储存扇区数据
  unsigned char WriteInfo;    //设置多字节写数据相关参数（写起始地址，数据量）
  unsigned char Write;        //以多字节形式写数据
  unsigned char Check;        //检测节点是否在线，同时返回固件信息
  unsigned char SetBaudRate;  //设置节点波特率
  unsigned char Excute;       //执行固件
  //节点返回状态
  unsigned char CmdSuccess;   //命令执行成功
  unsigned char CmdFaild;     //命令执行失败
  
  unsigned char Opra; 
  unsigned char Para;
  unsigned char Refe;
  unsigned char Traj_set;
  unsigned char Traj_data;  
  unsigned char Rt_cmd; 
  
} CBL_CMD_LIST,*PCBL_CMD_LIST; 

/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/
/* Private functions ---------------------------------------------------------*/
uint32_t GetSector(uint32_t Address);
FLASH_Status CAN_BOOT_ErasePage(uint32_t StartPageAddr,uint32_t EndPageAddr);
uint16_t CAN_BOOT_GetAddrData(void);
void CAN_BOOT_ExecutiveCommand(CanRxMsg *pRxMessage);
void CAN_BOOT_JumpToApplication(__IO uint32_t Addr);
FLASH_Status CAN_BOOT_ProgramDatatoFlash(uint32_t StartAddress,uint8_t *pData,uint32_t DataNum);
void can_opra(void);
void rt_cmd_deal(void);
void fb_data_deal(void);
void version_sn_init(void);
void can_fct_feecback(void);
#endif
/*********************************END OF FILE**********************************/

