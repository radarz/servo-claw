/**
  ******************************************************************************
  * @file    can_app.c
  * $Author: wdluo $
  * $Revision: 17 $
  * $Date:: 2012-07-06 11:16:48 +0800 #$
  * @brief   ����CAN���ߵ�Bootloader����APP���Գ���.
  ******************************************************************************
  * @attention
  *
  *<h3><center>&copy; Copyright 2009-2012, ViewTool</center>
  *<center><a href="http:\\www.viewtool.com">http://www.viewtool.com</a></center>
  *<center>All Rights Reserved</center></h3>
  * 
  ******************************************************************************
  */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can_app.h"
//#include "crc16.h"
#include "delay.h"
#include "MC_Externs.h"
#include "MC_Control_Param.h"
#include "version.h"
#include "stm32f10x_MCconf.h"

//#include "stm32f10x_Timebase.h"

#define STD_RT_FBK
//#define STD_FBK

#ifdef STD_RT_FBK
  #define RT_CAN_FBK_1    encoder16_cmd_dir*torque_average
  #define RT_CAN_FBK_2    encoder16_cmd_dir*spd_fit
  #define RT_CAN_FBK_3    encoder16_cmd_dir*stPosLoop.joint_encoder
  #define RT_CAN_FBK_4    can_fb_data[can_para_cmd]
#else
  #define RT_CAN_FBK_1    backlash_structure.doing/30//encoder16_cmd_dir*(s16)(stTrqLoop.fIqRef*1000)//(backlash_structure.position/100)
  #define RT_CAN_FBK_2    encoder16_cmd_dir*(spd_dif_motor/reducer_ratio)
  #define RT_CAN_FBK_3    encoder16_cmd_dir*stPosLoop.joint_encoder
  #define RT_CAN_FBK_4    can_fb_data[can_para_cmd]
#endif

#ifdef STD_FBK
#define CAN_FBK_1    temperature_c
#define CAN_FBK_2    encoder16_cmd_dir*torque_average
#define CAN_FBK_3    encoder16_cmd_dir*spd_fit
#define CAN_FBK_4    encoder16_cmd_dir*stPosLoop.joint_encoder
#define CAN_FBK_5    work_mode
#else
#define CAN_FBK_1    temperature_c
#define CAN_FBK_2    backlash_structure.position//error_flag.abyte//error_flag.abyte//backlash_structure.position
#define CAN_FBK_3    error_ob1//error_flag.abyte//joint_encoder_cal_log_i//error_flag.abyte///joint_encoder_cal_log_i//error_ob1
#define CAN_FBK_4    encoder16_cmd_dir*stPosLoop.joint_encoder
#define CAN_FBK_5    work_mode
#endif


/*
���ػ�ָ�� encoder16_cmd_dir*(s16)(stTrqLoop.fIqRef*1000)
����ز� backlash_structure.position
����ȼ۹ؽ��ٶ� encoder16_cmd_dir*(spd_dif_motor/reducer_ratio)

��׼����

*/




/* Private typedef -----------------------------------------------------------*/
typedef  void (*pFunction)(void);
inline unsigned short crc16_ccitt(const unsigned char *buf, unsigned int len);
/* Private define ------------------------------------------------------------*/
/* Base address of the Flash sectors */
#define ADDR_FLASH_SECTOR_0     ((uint32_t)0x08000000) /* Base @ of Sector 0, 16 Kbytes */
#define ADDR_FLASH_SECTOR_1     ((uint32_t)0x08004000) /* Base @ of Sector 1, 16 Kbytes */
#define ADDR_FLASH_SECTOR_2     ((uint32_t)0x08008000) /* Base @ of Sector 2, 16 Kbytes */
#define ADDR_FLASH_SECTOR_3     ((uint32_t)0x0800C000) /* Base @ of Sector 3, 16 Kbytes */
#define ADDR_FLASH_SECTOR_4     ((uint32_t)0x08010000) /* Base @ of Sector 4, 64 Kbytes */
#define ADDR_FLASH_SECTOR_5     ((uint32_t)0x08020000) /* Base @ of Sector 5, 128 Kbytes */
#define ADDR_FLASH_SECTOR_6     ((uint32_t)0x08040000) /* Base @ of Sector 6, 128 Kbytes */
#define ADDR_FLASH_SECTOR_7     ((uint32_t)0x08060000) /* Base @ of Sector 7, 128 Kbytes */
#define ADDR_FLASH_SECTOR_8     ((uint32_t)0x08080000) /* Base @ of Sector 8, 128 Kbytes */
#define ADDR_FLASH_SECTOR_9     ((uint32_t)0x080A0000) /* Base @ of Sector 9, 128 Kbytes */
#define ADDR_FLASH_SECTOR_10    ((uint32_t)0x080C0000) /* Base @ of Sector 10, 128 Kbytes */
#define ADDR_FLASH_SECTOR_11    ((uint32_t)0x080E0000) /* Base @ of Sector 11, 128 Kbytes */ 
/* Private macro -------------------------------------------------------------*/
static const unsigned short crc16tab[256]= {
	0x0000,0x1021,0x2042,0x3063,0x4084,0x50a5,0x60c6,0x70e7,
	0x8108,0x9129,0xa14a,0xb16b,0xc18c,0xd1ad,0xe1ce,0xf1ef,
	0x1231,0x0210,0x3273,0x2252,0x52b5,0x4294,0x72f7,0x62d6,
	0x9339,0x8318,0xb37b,0xa35a,0xd3bd,0xc39c,0xf3ff,0xe3de,
	0x2462,0x3443,0x0420,0x1401,0x64e6,0x74c7,0x44a4,0x5485,
	0xa56a,0xb54b,0x8528,0x9509,0xe5ee,0xf5cf,0xc5ac,0xd58d,
	0x3653,0x2672,0x1611,0x0630,0x76d7,0x66f6,0x5695,0x46b4,
	0xb75b,0xa77a,0x9719,0x8738,0xf7df,0xe7fe,0xd79d,0xc7bc,
	0x48c4,0x58e5,0x6886,0x78a7,0x0840,0x1861,0x2802,0x3823,
	0xc9cc,0xd9ed,0xe98e,0xf9af,0x8948,0x9969,0xa90a,0xb92b,
	0x5af5,0x4ad4,0x7ab7,0x6a96,0x1a71,0x0a50,0x3a33,0x2a12,
	0xdbfd,0xcbdc,0xfbbf,0xeb9e,0x9b79,0x8b58,0xbb3b,0xab1a,
	0x6ca6,0x7c87,0x4ce4,0x5cc5,0x2c22,0x3c03,0x0c60,0x1c41,
	0xedae,0xfd8f,0xcdec,0xddcd,0xad2a,0xbd0b,0x8d68,0x9d49,
	0x7e97,0x6eb6,0x5ed5,0x4ef4,0x3e13,0x2e32,0x1e51,0x0e70,
	0xff9f,0xefbe,0xdfdd,0xcffc,0xbf1b,0xaf3a,0x9f59,0x8f78,
	0x9188,0x81a9,0xb1ca,0xa1eb,0xd10c,0xc12d,0xf14e,0xe16f,
	0x1080,0x00a1,0x30c2,0x20e3,0x5004,0x4025,0x7046,0x6067,
	0x83b9,0x9398,0xa3fb,0xb3da,0xc33d,0xd31c,0xe37f,0xf35e,
	0x02b1,0x1290,0x22f3,0x32d2,0x4235,0x5214,0x6277,0x7256,
	0xb5ea,0xa5cb,0x95a8,0x8589,0xf56e,0xe54f,0xd52c,0xc50d,
	0x34e2,0x24c3,0x14a0,0x0481,0x7466,0x6447,0x5424,0x4405,
	0xa7db,0xb7fa,0x8799,0x97b8,0xe75f,0xf77e,0xc71d,0xd73c,
	0x26d3,0x36f2,0x0691,0x16b0,0x6657,0x7676,0x4615,0x5634,
	0xd94c,0xc96d,0xf90e,0xe92f,0x99c8,0x89e9,0xb98a,0xa9ab,
	0x5844,0x4865,0x7806,0x6827,0x18c0,0x08e1,0x3882,0x28a3,
	0xcb7d,0xdb5c,0xeb3f,0xfb1e,0x8bf9,0x9bd8,0xabbb,0xbb9a,
	0x4a75,0x5a54,0x6a37,0x7a16,0x0af1,0x1ad0,0x2ab3,0x3a92,
	0xfd2e,0xed0f,0xdd6c,0xcd4d,0xbdaa,0xad8b,0x9de8,0x8dc9,
	0x7c26,0x6c07,0x5c64,0x4c45,0x3ca2,0x2c83,0x1ce0,0x0cc1,
	0xef1f,0xff3e,0xcf5d,0xdf7c,0xaf9b,0xbfba,0x8fd9,0x9ff8,
	0x6e17,0x7e36,0x4e55,0x5e74,0x2e93,0x3eb2,0x0ed1,0x1ef0
};

CBL_CMD_LIST CMD_List = 
{
  .Erase = 0x00,      //2��3yAPP??������y?Y
  .WriteInfo = 0x01,  //����???����??��D�䨺y?Y?��1?2?��y�ꡧD��?e��?��??����?��y?Y��?��?
  .Write = 0x02,      //��??����??��D?��?D�䨺y?Y
  .Check = 0x03,      //?��2a?����?��?��??��??��?��?��������??1��?tD??��
  .SetBaudRate = 0x04,//����???����?2����??��
  .Excute = 0x05,     //?��DD1��?t
  .CmdSuccess = 0x08, //?����??��DD3��1|
  .CmdFaild = 0x09,   //?����??��DD����㨹
  
  .Opra = 0x0c,
  .Para = 0x0a,
  .Refe = 0x0d,  
  .Traj_set = 0x0e,
  .Traj_data = 0x0f,
  .Rt_cmd = 0x0b,
};
//extern CBL_CMD_LIST CMD_List;
/* Private variables ---------------------------------------------------------*/
u8 run_flag;

u8 can_traj_flag;
u16 traj_data_length;
u16 traj_data_count;
u16 traj_data_run_count;
u16 traj_data_run_act_count;
u16 traj_data_run_search_count;
s16 traj_data[5000];

s16 encoder16_cmd_dir;

enum {OPRA,PARA,REFE,TRAJ_SET,TRAJ_DATA,RT_CMD}can_rx_cmd;

u8 can_ctrl_cmd;
u16 can_para_cmd;
u16 can_fb_data[256];
u16 can_recieved_data[256];

//u8 sw_version[18]="3.0.0.20052501";//�ؽڴű�����ٶ���ֵ���
//u8 sw_version[18]="3.0.0.20052701";//��צ���ϻָ���motor_start ics_init_count�ƶ�
//u8 sw_version[18]="3.0.0.20052702";//ȡ���ؽڴű����
//u8 sw_version[18]="3.0.0.20060901";//˫�ű��л�+2/5�ؽ�ˮƽ����ز�
u8 sw_version[18]= SW_VERSION;//˫�ű��л�+2/5�ؽ�ˮƽ����ز�

//enum can_rx_cmd {OPRA,PARA,REFE};
/* Private function prototypes -----------------------------------------------*/
/* Private functions ---------------------------------------------------------*/

/**
  * @brief  Gets the sector of a given address
  * @param  None
  * @retval The sector of a given address
  */
uint32_t GetSector(uint32_t Address)
{
  uint32_t sector = 0;
  
  if((Address < ADDR_FLASH_SECTOR_1) && (Address >= ADDR_FLASH_SECTOR_0))
  {
    sector = FLASH_Sector_0;  
  }
  else if((Address < ADDR_FLASH_SECTOR_2) && (Address >= ADDR_FLASH_SECTOR_1))
  {
    sector = FLASH_Sector_1;  
  }
  else if((Address < ADDR_FLASH_SECTOR_3) && (Address >= ADDR_FLASH_SECTOR_2))
  {
    sector = FLASH_Sector_2;  
  }
  else if((Address < ADDR_FLASH_SECTOR_4) && (Address >= ADDR_FLASH_SECTOR_3))
  {
    sector = FLASH_Sector_3;  
  }
  else if((Address < ADDR_FLASH_SECTOR_5) && (Address >= ADDR_FLASH_SECTOR_4))
  {
    sector = FLASH_Sector_4;  
  }
  else if((Address < ADDR_FLASH_SECTOR_6) && (Address >= ADDR_FLASH_SECTOR_5))
  {
    sector = FLASH_Sector_5;  
  }
  else if((Address < ADDR_FLASH_SECTOR_7) && (Address >= ADDR_FLASH_SECTOR_6))
  {
    sector = FLASH_Sector_6;  
  }
  else if((Address < ADDR_FLASH_SECTOR_8) && (Address >= ADDR_FLASH_SECTOR_7))
  {
    sector = FLASH_Sector_7;  
  }
  else if((Address < ADDR_FLASH_SECTOR_9) && (Address >= ADDR_FLASH_SECTOR_8))
  {
    sector = FLASH_Sector_8;  
  }
  else if((Address < ADDR_FLASH_SECTOR_10) && (Address >= ADDR_FLASH_SECTOR_9))
  {
    sector = FLASH_Sector_9;  
  }
  else if((Address < ADDR_FLASH_SECTOR_11) && (Address >= ADDR_FLASH_SECTOR_10))
  {
    sector = FLASH_Sector_10;  
  }
  else/*(Address < FLASH_END_ADDR) && (Address >= ADDR_FLASH_SECTOR_11))*/
  {
    sector = FLASH_Sector_11;  
  }

  return sector;
}
/**
  * @brief  ��������д��ָ����ַ��Flash�� ��
  * @param  Address Flash��ʼ��ַ��
  * @param  Data ���ݴ洢����ʼ��ַ��
  * @param  DataNum �����ֽ�����
  * @retval ������д״̬��
  */
FLASH_Status CAN_BOOT_ProgramDatatoFlash(uint32_t StartAddr,uint8_t *pData,uint32_t DataNum) 
{
  FLASH_Status FLASHStatus=FLASH_COMPLETE;

  uint32_t *pDataTemp=(uint32_t *)pData;
  uint32_t i;

#if(BOOTX != 3)
  if(StartAddr<APPB_EXE_FLAG_START_ADDR){
#else
  if(StartAddr<0x08007800){
#endif
    return FLASH_ERROR_PGS;
  }
  /* Clear pending flags (if any) */  
  FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | 
                  FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR|FLASH_FLAG_PGSERR); 

  for(i=0;i<(DataNum>>2);i++)
  {
    IWDG_ReloadCounter();
    FLASHStatus = FLASH_ProgramWord(StartAddr, *pDataTemp);
    if (FLASHStatus == FLASH_COMPLETE){
      StartAddr += 4;
      pDataTemp++;
    }else{ 
      return FLASHStatus;
    }
  }
  return	FLASHStatus;
}
/**
  * @brief  ����ָ�����������Flash���� ��
  * @param  StartPage ��ʼ������ַ
  * @param  EndPage ����������ַ
  * @retval ��������״̬  
  */
FLASH_Status CAN_BOOT_ErasePage(uint32_t StartAddr,uint32_t EndAddr)
{
//  uint32_t i;
  FLASH_Status FLASHStatus=FLASH_COMPLETE;
  uint32_t StartSector, EndSector;
  uint32_t SectorCounter=0;
  
  FLASH_Unlock();
  /* Get the number of the start and end sectors */
  StartSector = GetSector(StartAddr);
  EndSector = GetSector(EndAddr);

  if(StartAddr<APP_EXE_FLAG_START_ADDR){
    return FLASH_ERROR_PGS;
  }
  /* Clear pending flags (if any) */  
  FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | 
                  FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR|FLASH_FLAG_PGSERR); 
  for (SectorCounter = StartSector; SectorCounter <= EndSector; SectorCounter += 8)
  {
    /* Device voltage range supposed to be [2.7V to 3.6V], the operation will
       be done by word */ 
    IWDG_ReloadCounter();
    FLASHStatus = FLASH_EraseSector(SectorCounter, VoltageRange_3);
    if (FLASHStatus != FLASH_COMPLETE)
    {
      FLASH_Lock();
      return FLASHStatus;
    }
  }
  FLASH_Lock();
  return FLASHStatus;
}



/**
  * @brief  ��ָ����Flash����ȡһ���ֵ�����
  * @param  Address ��ʼ��ȡ���ݵĵ�ַ��
	* @param  pData ���ݴ����ַ��
  * @retval ������ת״̬��
  */
uint16_t CAN_BOOT_GetAddrData(void)
{
  //return Read_CAN_Address();
  return can_IDR_mem;
}
/**
  * @brief  ���Ƴ�����ת��ָ��λ�ÿ�ʼִ�� ��
  * @param  Addr ����ִ�е�ַ��
  * @retval ������ת״̬��
  */
void CAN_BOOT_JumpToApplication(__IO uint32_t Addr)
{
	pFunction Jump_To_Application;
	__IO uint32_t JumpAddress; 
	/* Test if user code is programmed starting from address "ApplicationAddress" */
	if (((*(__IO uint32_t*)Addr) & 0x2FFE0000 ) == 0x20000000)
	{ 
	  /* Jump to user application */
	  JumpAddress = *(__IO uint32_t*) (Addr + 4);
	  Jump_To_Application = (pFunction) JumpAddress;
		__set_PRIMASK(1);//�ر������ж�
	  /* Initialize user application's Stack Pointer */
	  __set_MSP(*(__IO uint32_t*)Addr);
	  Jump_To_Application();
	}
}


/**
  * @brief  ִ�������·�������
  * @param  pRxMessage CAN������Ϣ
  * @retval ��
  */
void CAN_BOOT_ExecutiveCommand(CanRxMsg *pRxMessage)
{
  CanTxMsg TxMessage;
  uint8_t can_cmd = (pRxMessage->ExtId)&CMD_MASK;//ID��bit0~bit3λΪ������
  uint8_t can_addr = (pRxMessage->ExtId >> CMD_WIDTH);//ID��bit4~bit15λΪ�ڵ��ַ
//  uint32_t BaudRate;
  uint32_t exe_type;
  uint8_t i;

  uint8_t ret;
  uint16_t crc_data;
  uint32_t addr_offset;
  uint32_t FlashSize;
  static uint32_t start_addr = APP_START_ADDR;
  static uint32_t data_size=0;
  static uint32_t data_index=0;
#pragma pack(4)
  static uint8_t	data_temp[1028];
#pragma pack()

  
  can_ctrl_cmd = ((pRxMessage->ExtId)>>16)&0x0F;
  can_para_cmd = ((pRxMessage->ExtId)>>20);
  
  //�жϽ��յ����ݵ�ַ�Ƿ�ͱ��ڵ��ַƥ�䣬����ƥ����ֱ�ӷ��أ������κ�����
  if((can_addr!=CAN_BOOT_GetAddrData())&&(can_addr!=0)){
    return;
  }
  TxMessage.DLC = 0;
  TxMessage.ExtId = 0;
  TxMessage.IDE = CAN_Id_Extended;
  TxMessage.RTR = CAN_RTR_Data;
  
  if(can_cmd == CMD_List.Rt_cmd){
    can_rx_cmd = RT_CMD;
    can_recieved_data[can_para_cmd] = (u16)(CAN1_RxMessage.Data[2] + (CAN1_RxMessage.Data[3]<<8));
    if(can_para_cmd < 0x20)
       can_fb_data[can_para_cmd] = can_recieved_data[can_para_cmd];
    //if(can_addr != 0x00){
      TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess|(can_para_cmd<<20);
      //spd_line_fit_update();
      if(sys_state.bit.servo_upload_flag == 0)
      {
        TxMessage.Data[0] = RT_CAN_FBK_1;//encoder16_cmd_dir*torque_average;
        TxMessage.Data[1] = RT_CAN_FBK_1>>8;//encoder16_cmd_dir*torque_average>>8;
        TxMessage.Data[2] = RT_CAN_FBK_2;
        TxMessage.Data[3] = RT_CAN_FBK_2>>8;
#ifdef CLAW
        TxMessage.Data[4] = claw_position;
        TxMessage.Data[5] = claw_position>>8;
#else
  #ifndef SINGLE_TEST
        TxMessage.Data[4] = RT_CAN_FBK_3;
        TxMessage.Data[5] = RT_CAN_FBK_3>>8;
  #else       
        TxMessage.Data[4] = encoder16_cmd_dir*(spd_dif_motor/reducer_ratio);
        TxMessage.Data[5] = encoder16_cmd_dir*(spd_dif_motor/reducer_ratio)>>8;
  #endif
#endif
        TxMessage.Data[6] = RT_CAN_FBK_4;
        TxMessage.Data[7] = RT_CAN_FBK_4>>8;
      }
      else
      {
        TxMessage.Data[0] = encoder16_cmd_dir*servo_torque[servo_upload_count];
        TxMessage.Data[1] = encoder16_cmd_dir*servo_torque[servo_upload_count]>>8;
        TxMessage.Data[2] = encoder16_cmd_dir*servo_speed[servo_upload_count];
        TxMessage.Data[3] = encoder16_cmd_dir*servo_speed[servo_upload_count]>>8;
        TxMessage.Data[4] = encoder16_cmd_dir*servo_position[servo_upload_count];
        TxMessage.Data[5] = encoder16_cmd_dir*servo_position[servo_upload_count]>>8;
        TxMessage.Data[6] = can_fb_data[can_para_cmd];
        TxMessage.Data[7] = can_fb_data[can_para_cmd]>>8;//can_error_flag;//temperature_c;    
        if(servo_upload_count < 16000)
          servo_upload_count ++;
        else
        {
          servo_test_flag = 0;
          sys_state.bit.servo_upload_flag = 0;
        }
      }
      TxMessage.DLC = 8;
      CAN_WriteData(&TxMessage);
      rt_cmd_deal();
    //}
    return;
  }  
  
  if(can_cmd == CMD_List.Opra){
    can_rx_cmd = OPRA;
    can_opra();
    //if(can_addr != 0x00){
      TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
      TxMessage.Data[0] = CAN1_RxMessage.Data[0];
      TxMessage.Data[1] = 0;
      TxMessage.Data[2] = 0;
      TxMessage.Data[3] = 0;
      TxMessage.Data[4] = 0;
      TxMessage.Data[5] = 0;
      TxMessage.Data[6] = 0;
      TxMessage.Data[7] = 0;
      TxMessage.DLC = 8;
      CAN_WriteData(&TxMessage);
    //}
    return;
  }

  if(can_cmd == CMD_List.Refe){
    can_rx_cmd = REFE;
    if(can_addr != 0x00){
      if(pRxMessage->Data[0] == 0x01)//�ۺϲ�ѯ
      {
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = CAN_FBK_1;//can_error_flag;//temperature_c;
        TxMessage.Data[1] = CAN_FBK_2;
        TxMessage.Data[2] = CAN_FBK_2>>8;
        TxMessage.Data[3] = CAN_FBK_3;//backlash_structure.backlash_over;//encoder16_cmd_dir*spd_fit;
        TxMessage.Data[4] = CAN_FBK_3>>8;//backlash_structure.backlash_over>>8;//encoder16_cmd_dir*spd_fit>>8;
        TxMessage.Data[5] = CAN_FBK_4;
        TxMessage.Data[6] = CAN_FBK_4>>8;
        TxMessage.Data[7] = CAN_FBK_5;
#ifdef TEST_MODE
        TxMessage.Data[3] = hPhaseAOffset;
        TxMessage.Data[4] = hPhaseAOffset>>8;
        TxMessage.Data[5] = hPhaseCOffset;
        TxMessage.Data[6] = hPhaseCOffset>>8;
#endif
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x10)//��ѯ����PID����
      {
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x10;
        TxMessage.Data[1] = PID_Torque_InitStructure.hKp_Gain_set;
        TxMessage.Data[2] = PID_Torque_InitStructure.hKp_Gain_set>>8;
        TxMessage.Data[3] = PID_Torque_InitStructure.hKi_Gain_set;
        TxMessage.Data[4] = PID_Torque_InitStructure.hKi_Gain_set>>8;
        TxMessage.Data[5] = PID_Torque_InitStructure.hKd_Gain_set;
        TxMessage.Data[6] = PID_Torque_InitStructure.hKd_Gain_set>>8;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x11)//��ѯ�ٶ�PID����
      {
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x11;
        TxMessage.Data[1] = PID_Speed_InitStructure.hKp_Gain_set;
        TxMessage.Data[2] = PID_Speed_InitStructure.hKp_Gain_set>>8;
        TxMessage.Data[3] = PID_Speed_InitStructure.hKi_Gain_set;
        TxMessage.Data[4] = PID_Speed_InitStructure.hKi_Gain_set>>8;
        TxMessage.Data[5] = PID_Speed_InitStructure.hKd_Gain_set;
        TxMessage.Data[6] = PID_Speed_InitStructure.hKd_Gain_set>>8;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x12)//��ѯλ��PID����
      {
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x12;
        TxMessage.Data[1] = PID_Position_InitStructure.hKp_Gain_set;
        TxMessage.Data[2] = PID_Position_InitStructure.hKp_Gain_set>>8;
        TxMessage.Data[3] = PID_Position_InitStructure.hKi_Gain_set;
        TxMessage.Data[4] = PID_Position_InitStructure.hKi_Gain_set>>8;
        TxMessage.Data[5] = PID_Position_InitStructure.hKd_Gain_set;
        TxMessage.Data[6] = PID_Position_InitStructure.hKd_Gain_set>>8;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x13)//��ѯFLUX PID����
      {
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x13;
        TxMessage.Data[1] = PID_Flux_InitStructure.hKp_Gain_set;
        TxMessage.Data[2] = PID_Flux_InitStructure.hKp_Gain_set>>8;
        TxMessage.Data[3] = PID_Flux_InitStructure.hKi_Gain_set;
        TxMessage.Data[4] = PID_Flux_InitStructure.hKi_Gain_set>>8;
        TxMessage.Data[5] = PID_Flux_InitStructure.hKd_Gain_set;
        TxMessage.Data[6] = PID_Flux_InitStructure.hKd_Gain_set>>8;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x20)//��ѯ����DIV����
      {
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x20;
        TxMessage.Data[1] = PID_Torque_InitStructure.hKp_Divisor;
        TxMessage.Data[2] = PID_Torque_InitStructure.hKp_Divisor>>8;
        TxMessage.Data[3] = PID_Torque_InitStructure.hKi_Divisor;
        TxMessage.Data[4] = PID_Torque_InitStructure.hKi_Divisor>>8;
        TxMessage.Data[5] = PID_Torque_InitStructure.hKd_Divisor;
        TxMessage.Data[6] = PID_Torque_InitStructure.hKd_Divisor>>8;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x21)//��ѯ�ٶ�DIV����
      {
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x21;
        TxMessage.Data[1] = PID_Speed_InitStructure.hKp_Divisor;
        TxMessage.Data[2] = PID_Speed_InitStructure.hKp_Divisor>>8;
        TxMessage.Data[3] = PID_Speed_InitStructure.hKi_Divisor;
        TxMessage.Data[4] = PID_Speed_InitStructure.hKi_Divisor>>8;
        TxMessage.Data[5] = PID_Speed_InitStructure.hKd_Divisor;
        TxMessage.Data[6] = PID_Speed_InitStructure.hKd_Divisor>>8;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x22)//��ѯλ��DIV����
      {
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x22;
        TxMessage.Data[1] = PID_Position_InitStructure.hKp_Divisor;
        TxMessage.Data[2] = PID_Position_InitStructure.hKp_Divisor>>8;
        TxMessage.Data[3] = PID_Position_InitStructure.hKi_Divisor;
        TxMessage.Data[4] = PID_Position_InitStructure.hKi_Divisor>>8;
        TxMessage.Data[5] = PID_Position_InitStructure.hKd_Divisor;
        TxMessage.Data[6] = PID_Position_InitStructure.hKd_Divisor>>8;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x31)//��ѯICMU����1
      {
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x31;
        TxMessage.Data[1] = GX_M;
        TxMessage.Data[2] = GX_N;
        TxMessage.Data[3] = VOSS_M;
        TxMessage.Data[4] = VOSS_N;
        TxMessage.Data[5] = VOSC_M;
        TxMessage.Data[6] = VOSC_N;
        TxMessage.Data[7] = PH_M;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x32)//��ѯICMU����2
      {
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x32;
        TxMessage.Data[1] = PH_N;
        TxMessage.Data[2] = SPO_B;
        TxMessage.Data[3] = SPO_0;
        TxMessage.Data[4] = SPO_1;
        TxMessage.Data[5] = SPO_2;
        TxMessage.Data[6] = SPO_3;
        TxMessage.Data[7] = SPO_4;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x33)//��ѯICMU����3
      {
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x33;
        TxMessage.Data[1] = SPO_5;
        TxMessage.Data[2] = SPO_6;
        TxMessage.Data[3] = SPO_7;
        TxMessage.Data[4] = SPO_8;
        TxMessage.Data[5] = SPO_9;
        TxMessage.Data[6] = SPO_10;
        TxMessage.Data[7] = SPO_11;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x34)//��ѯICMU����4
      {
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x34;
        TxMessage.Data[1] = SPO_12;
        TxMessage.Data[2] = SPO_13;
        TxMessage.Data[3] = SPO_14;
        TxMessage.Data[4] = 0;
        TxMessage.Data[5] = 0;
        TxMessage.Data[6] = 0;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x40)//��ѯоƬID1
      {
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x40;
        TxMessage.Data[1] = MCU_ID[0];;
        TxMessage.Data[2] = MCU_ID[1];
        TxMessage.Data[3] = MCU_ID[2];
        TxMessage.Data[4] = MCU_ID[3];
        TxMessage.Data[5] = MCU_ID[4];
        TxMessage.Data[6] = MCU_ID[5];
        TxMessage.Data[7] = MCU_ID[6];
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x41)//��ѯоƬID2
      {
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x41;
        TxMessage.Data[1] = MCU_ID[7];;
        TxMessage.Data[2] = MCU_ID[8];
        TxMessage.Data[3] = MCU_ID[9];
        TxMessage.Data[4] = MCU_ID[10];
        TxMessage.Data[5] = MCU_ID[11];
        TxMessage.Data[6] = 0;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x42)//��ѯSN
      {
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x42;
        TxMessage.Data[1] = board_sn[0];;
        TxMessage.Data[2] = board_sn[1];
        TxMessage.Data[3] = board_sn[2];
        TxMessage.Data[4] = board_sn[3];
        TxMessage.Data[5] = board_sn[4];
        TxMessage.Data[6] = board_sn[5];
        TxMessage.Data[7] = board_sn[6];
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x43)//��ѯSN
      {
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x43;
        TxMessage.Data[1] = board_sn[7];
        TxMessage.Data[2] = board_sn[8];
        TxMessage.Data[3] = board_sn[9];
        TxMessage.Data[4] = board_sn[10];
        TxMessage.Data[5] = board_sn[11];
        TxMessage.Data[6] = board_sn[12];
        TxMessage.Data[7] = board_sn[13];
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x44)//��ѯ����ز�����
      {
        s32 fb_data = backlash_study_data_positive[pRxMessage->Data[1] + (pRxMessage->Data[2] << 8)];
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x44;
        TxMessage.Data[1] = fb_data;
        TxMessage.Data[2] = fb_data>>8;
        TxMessage.Data[3] = fb_data>>16;
        TxMessage.Data[4] = fb_data>>24;
        TxMessage.Data[5] = 0;
        TxMessage.Data[6] = 0;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x45)//��ѯ����ز�����
      {
        s32 fb_data = backlash_study_data_negative[pRxMessage->Data[1] + (pRxMessage->Data[2] << 8)];
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x45;
        TxMessage.Data[1] = fb_data;
        TxMessage.Data[2] = fb_data>>8;
        TxMessage.Data[3] = fb_data>>16;
        TxMessage.Data[4] = fb_data>>24;
        TxMessage.Data[5] = 0;
        TxMessage.Data[6] = 0;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x46)//��ѯIC-MU���Զ�У�����
      {
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x46;
        TxMessage.Data[1] = sys_state.bit.joint_encoder_nocal;
        TxMessage.Data[2] = ffft_structure.amplitude;
        TxMessage.Data[3] = ffft_structure.amplitude>>8;
        TxMessage.Data[4] = (s16)(ffft_structure.phase*1000);
        TxMessage.Data[5] = ((s16)(ffft_structure.phase*1000))>>8;
        TxMessage.Data[6] = ffft_structure.offset;
        TxMessage.Data[7] = ffft_structure.offset>>8;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x47)//��ѯ���ѧϰ���
      {
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x47;
        TxMessage.Data[1] = sys_state.bit.encoder_learn_flag;
        TxMessage.Data[2] = error_flag.bit.learn_flag;
        TxMessage.Data[3] = 0;
        TxMessage.Data[4] = 0;
        TxMessage.Data[5] = 0;
        TxMessage.Data[6] = 0;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
    }
    return;
  }  
  
  if(can_cmd == CMD_List.Para){
    can_rx_cmd = PARA;
    if(can_addr != 0x00){
      if(pRxMessage->Data[0] == 0x00)//����ID
      {
        read_memory();
        can_IDR_mem = pRxMessage->Data[1];
        
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x00;
        TxMessage.Data[1] = can_IDR_mem;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
        if(can_IDR_mem != 0)
          sys_state.bit.write_memory_flag = 1;
      }
      if(pRxMessage->Data[0] == 0x10)//��������PID����
      {
        PID_Torque_InitStructure.hKp_Gain_set = pRxMessage->Data[1] + (pRxMessage->Data[2] << 8);
        PID_Torque_InitStructure.hKi_Gain_set = pRxMessage->Data[3] + (pRxMessage->Data[4] << 8);
        PID_Torque_InitStructure.hKd_Gain_set = pRxMessage->Data[5] + (pRxMessage->Data[6] << 8);
        
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x10;
        TxMessage.Data[1] = PID_Torque_InitStructure.hKp_Gain_set;
        TxMessage.Data[2] = PID_Torque_InitStructure.hKp_Gain_set>>8;
        TxMessage.Data[3] = PID_Torque_InitStructure.hKi_Gain_set;
        TxMessage.Data[4] = PID_Torque_InitStructure.hKi_Gain_set>>8;
        TxMessage.Data[5] = PID_Torque_InitStructure.hKd_Gain_set;
        TxMessage.Data[6] = PID_Torque_InitStructure.hKd_Gain_set>>8;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x11)//�����ٶ�PID����
      {
        PID_Speed_InitStructure.hKp_Gain_set = pRxMessage->Data[1] + (pRxMessage->Data[2] << 8);
        PID_Speed_InitStructure.hKi_Gain_set = pRxMessage->Data[3] + (pRxMessage->Data[4] << 8);
        PID_Speed_InitStructure.hKd_Gain_set = pRxMessage->Data[5] + (pRxMessage->Data[6] << 8);
        
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x11;
        TxMessage.Data[1] = PID_Speed_InitStructure.hKp_Gain_set;
        TxMessage.Data[2] = PID_Speed_InitStructure.hKp_Gain_set>>8;
        TxMessage.Data[3] = PID_Speed_InitStructure.hKi_Gain_set;
        TxMessage.Data[4] = PID_Speed_InitStructure.hKi_Gain_set>>8;
        TxMessage.Data[5] = PID_Speed_InitStructure.hKd_Gain_set;
        TxMessage.Data[6] = PID_Speed_InitStructure.hKd_Gain_set>>8;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x12)//����λ��PID����
      {
        PID_Position_InitStructure.hKp_Gain_set = pRxMessage->Data[1] + (pRxMessage->Data[2] << 8);
        PID_Position_InitStructure.hKi_Gain_set = pRxMessage->Data[3] + (pRxMessage->Data[4] << 8);
        PID_Position_InitStructure.hKd_Gain_set = pRxMessage->Data[5] + (pRxMessage->Data[6] << 8);
        
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x12;
        TxMessage.Data[1] = PID_Position_InitStructure.hKp_Gain_set;
        TxMessage.Data[2] = PID_Position_InitStructure.hKp_Gain_set>>8;
        TxMessage.Data[3] = PID_Position_InitStructure.hKi_Gain_set;
        TxMessage.Data[4] = PID_Position_InitStructure.hKi_Gain_set>>8;
        TxMessage.Data[5] = PID_Position_InitStructure.hKd_Gain_set;
        TxMessage.Data[6] = PID_Position_InitStructure.hKd_Gain_set>>8;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x13)//����FLUX PID����
      {
        PID_Flux_InitStructure.hKp_Gain_set = pRxMessage->Data[1] + (pRxMessage->Data[2] << 8);
        PID_Flux_InitStructure.hKi_Gain_set = pRxMessage->Data[3] + (pRxMessage->Data[4] << 8);
        PID_Flux_InitStructure.hKd_Gain_set = pRxMessage->Data[5] + (pRxMessage->Data[6] << 8);
        
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x13;
        TxMessage.Data[1] = PID_Flux_InitStructure.hKp_Gain_set;
        TxMessage.Data[2] = PID_Flux_InitStructure.hKp_Gain_set>>8;
        TxMessage.Data[3] = PID_Flux_InitStructure.hKi_Gain_set;
        TxMessage.Data[4] = PID_Flux_InitStructure.hKi_Gain_set>>8;
        TxMessage.Data[5] = PID_Flux_InitStructure.hKd_Gain_set;
        TxMessage.Data[6] = PID_Flux_InitStructure.hKd_Gain_set>>8;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x14)//��λPID����
      {
        //PID_Init(&PID_Torque_InitStructure, &PID_Flux_InitStructure, &PID_Speed_InitStructure, &PID_Position_InitStructure);
        sys_state.bit.joint_encoder_cal_flag = 1;
        sys_state.bit.joint_encoder_nocal = 1;
        ffft_structure.cal_flag = 0;
        backlash_structure.init = 3;
        joint_encoder_cal_count = 0;
        sys_state.bit.joint_brake_flag = 0;
        motor_start();
        
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x14;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x15)//flash����PID����
      {
        read_memory();
        
        torque_Kp_mem = PID_Torque_InitStructure.hKp_Gain_set;
        torque_Ki_mem = PID_Torque_InitStructure.hKi_Gain_set;
        torque_Kd_mem = PID_Torque_InitStructure.hKd_Gain_set;
        torque_KpDiv_mem = PID_Torque_InitStructure.hKp_Divisor;
        torque_KiDiv_mem = PID_Torque_InitStructure.hKi_Divisor;
        torque_KdDiv_mem = PID_Torque_InitStructure.hKd_Divisor;
        
        speed_Kp_mem = PID_Speed_InitStructure.hKp_Gain_set;
        speed_Ki_mem = PID_Speed_InitStructure.hKi_Gain_set;
        speed_Kd_mem = PID_Speed_InitStructure.hKd_Gain_set;
        speed_KpDiv_mem = PID_Speed_InitStructure.hKp_Divisor;
        speed_KiDiv_mem = PID_Speed_InitStructure.hKi_Divisor;
        speed_KdDiv_mem = PID_Speed_InitStructure.hKd_Divisor;

        position_Kp_mem = PID_Position_InitStructure.hKp_Gain_set;
        position_Ki_mem = PID_Position_InitStructure.hKi_Gain_set;
        position_Kd_mem = PID_Position_InitStructure.hKd_Gain_set;
        position_KpDiv_mem = PID_Position_InitStructure.hKp_Divisor;
        position_KiDiv_mem = PID_Position_InitStructure.hKi_Divisor;
        position_KdDiv_mem = PID_Position_InitStructure.hKd_Divisor;
        
        flux_Kp_mem = PID_Flux_InitStructure.hKp_Gain_set;
        flux_Ki_mem = PID_Flux_InitStructure.hKi_Gain_set;
        flux_Kd_mem = PID_Flux_InitStructure.hKd_Gain_set;
        
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x15;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
        
        sys_state.bit.write_memory_flag = 1;
        //PID_Init_mem(&PID_Torque_InitStructure, &PID_Flux_InitStructure, &PID_Speed_InitStructure, &PID_Position_InitStructure);

      }
      if(pRxMessage->Data[0] == 0x16)//ѧϰ����ű�
      {
#ifndef CLAW
        if(State == IDLE)
#endif
        {
          MA300_Learn_error_sum = 0;
          MA300_Learn_angle_count = 0;
          sys_state.bit.encoder_learn_flag = 1;
          spd_reg.fOutMax = TRQ_MAX/2;	           //���ת������
          spd_reg.fOutMin = -TRQ_MAX/2;
        }
        CAN1_RxMessage.Data[0] = 0x00;
        can_opra();
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x16;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x17)//����ؽ���λ
      {
        read_memory();
        
        icmu_offset += stPosLoop.joint_encoder;
        
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x16;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
        
        sys_state.bit.write_memory_flag = 4;
      }
      if(pRxMessage->Data[0] == 0x18)//��ⱳ϶
      {
        PID_Speed_InitStructure.hLower_Limit_Output= -1000;
        PID_Speed_InitStructure.hUpper_Limit_Output= 1000;
        PID_Speed_InitStructure.wLower_Limit_Integral = -1000 * SP_KIDIV;
        PID_Speed_InitStructure.wUpper_Limit_Integral = 1000 * SP_KIDIV;  
        
//        spd_reg.fOutMax = TRQ_MAX/4;	           //���ת������
//        spd_reg.fOutMin = -TRQ_MAX/4;
//        
//        sys_state.bit.backlash_check_flag = 1;
//        backlash_check_count = 0;
        
        motor_start();
        sys_state.bit.joint_test_flag = 1;
        can_fb_data[PARA_TEST_JOINT] = 0;
        can_fb_data[PARA_STUDY_MOTOR] = 0;
        
        TxMessage.Data[0] = 0x18;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x20)//��������DIV����
      {
        PID_Torque_InitStructure.hKp_Divisor = pRxMessage->Data[1] + (pRxMessage->Data[2] << 8);
        PID_Torque_InitStructure.hKi_Divisor = pRxMessage->Data[3] + (pRxMessage->Data[4] << 8);
        PID_Torque_InitStructure.hKd_Divisor = pRxMessage->Data[5] + (pRxMessage->Data[6] << 8);
        
        PID_Flux_InitStructure.hKp_Divisor = PID_Torque_InitStructure.hKp_Divisor;
        PID_Flux_InitStructure.hKi_Divisor = PID_Torque_InitStructure.hKi_Divisor;
        PID_Flux_InitStructure.hKd_Divisor = PID_Torque_InitStructure.hKd_Divisor;        
        
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x20;
        TxMessage.Data[1] = PID_Torque_InitStructure.hKp_Divisor;
        TxMessage.Data[2] = PID_Torque_InitStructure.hKp_Divisor>>8;
        TxMessage.Data[3] = PID_Torque_InitStructure.hKi_Divisor;
        TxMessage.Data[4] = PID_Torque_InitStructure.hKi_Divisor>>8;
        TxMessage.Data[5] = PID_Torque_InitStructure.hKd_Divisor;
        TxMessage.Data[6] = PID_Torque_InitStructure.hKd_Divisor>>8;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x21)//�����ٶ�DIV����
      {
        PID_Speed_InitStructure.hKp_Divisor = pRxMessage->Data[1] + (pRxMessage->Data[2] << 8);
        PID_Speed_InitStructure.hKi_Divisor = pRxMessage->Data[3] + (pRxMessage->Data[4] << 8);
        PID_Speed_InitStructure.hKd_Divisor = pRxMessage->Data[5] + (pRxMessage->Data[6] << 8);
        
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x21;
        TxMessage.Data[1] = PID_Speed_InitStructure.hKp_Divisor;
        TxMessage.Data[2] = PID_Speed_InitStructure.hKp_Divisor>>8;
        TxMessage.Data[3] = PID_Speed_InitStructure.hKi_Divisor;
        TxMessage.Data[4] = PID_Speed_InitStructure.hKi_Divisor>>8;
        TxMessage.Data[5] = PID_Speed_InitStructure.hKd_Divisor;
        TxMessage.Data[6] = PID_Speed_InitStructure.hKd_Divisor>>8;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x22)//����λ��DIV����
      {
        PID_Position_InitStructure.hKp_Divisor = pRxMessage->Data[1] + (pRxMessage->Data[2] << 8);
        PID_Position_InitStructure.hKi_Divisor = pRxMessage->Data[3] + (pRxMessage->Data[4] << 8);
        PID_Position_InitStructure.hKd_Divisor = pRxMessage->Data[5] + (pRxMessage->Data[6] << 8);
        
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x22;
        TxMessage.Data[1] = PID_Position_InitStructure.hKp_Divisor;
        TxMessage.Data[2] = PID_Position_InitStructure.hKp_Divisor>>8;
        TxMessage.Data[3] = PID_Position_InitStructure.hKi_Divisor;
        TxMessage.Data[4] = PID_Position_InitStructure.hKi_Divisor>>8;
        TxMessage.Data[5] = PID_Position_InitStructure.hKd_Divisor;
        TxMessage.Data[6] = PID_Position_InitStructure.hKd_Divisor>>8;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x30)//����ű���λ����
      {
//        if(pRxMessage->Data[1] == 0)
//          motor_encoder_offset += 10;
//        else if(pRxMessage->Data[1] == 1)
//          motor_encoder_offset -= 10;
//        else if(pRxMessage->Data[1] == 2)
//        {
//          read_memory();
//          motor_encoder_offset_mem = motor_encoder_offset;
//          TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
//          TxMessage.Data[0] = 0x15;
//          TxMessage.DLC = 8;
//          CAN_WriteData(&TxMessage);
//          
//          sys_state.bit.write_memory_flag = 1;
//        }
          
        
        
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x23;
        TxMessage.Data[1] = 0;
        TxMessage.Data[2] = 0;
        TxMessage.Data[3] = 0;
        TxMessage.Data[4] = 0;
        TxMessage.Data[5] = 0;
        TxMessage.Data[6] = 0;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x31)//����ICMU����1
      {
        read_memory();
        GX_M = pRxMessage->Data[1];
        GX_N = pRxMessage->Data[2];
        VOSS_M = pRxMessage->Data[3];
        VOSS_N = pRxMessage->Data[4];
        VOSC_M = pRxMessage->Data[5];
        VOSC_N = pRxMessage->Data[6];
        PH_M = pRxMessage->Data[7];
        
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x31;
        TxMessage.Data[1] = GX_M;
        TxMessage.Data[2] = GX_N;
        TxMessage.Data[3] = VOSS_M;
        TxMessage.Data[4] = VOSS_N;
        TxMessage.Data[5] = VOSC_M;
        TxMessage.Data[6] = VOSC_N;
        TxMessage.Data[7] = PH_M;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x32)//����ICMU����2
      {
        //read_memory();
        PH_N = pRxMessage->Data[1];
        SPO_B = pRxMessage->Data[2];
        SPO_0 = pRxMessage->Data[3];
        SPO_1 = pRxMessage->Data[4];
        SPO_2 = pRxMessage->Data[5];
        SPO_3 = pRxMessage->Data[6];
        SPO_4 = pRxMessage->Data[7];
        
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x32;
        TxMessage.Data[1] = PH_N;
        TxMessage.Data[2] = SPO_B;
        TxMessage.Data[3] = SPO_0;
        TxMessage.Data[4] = SPO_1;
        TxMessage.Data[5] = SPO_2;
        TxMessage.Data[6] = SPO_3;
        TxMessage.Data[7] = SPO_4;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);       
      }
      if(pRxMessage->Data[0] == 0x33)//����ICMU����3
      {
        //read_memory();
        SPO_5 = pRxMessage->Data[1];
        SPO_6 = pRxMessage->Data[2];
        SPO_7 = pRxMessage->Data[3];
        SPO_8 = pRxMessage->Data[4];
        SPO_9 = pRxMessage->Data[5];
        SPO_10 = pRxMessage->Data[6];
        SPO_11 = pRxMessage->Data[7];
        
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x33;
        TxMessage.Data[1] = SPO_5;
        TxMessage.Data[2] = SPO_6;
        TxMessage.Data[3] = SPO_7;
        TxMessage.Data[4] = SPO_8;
        TxMessage.Data[5] = SPO_9;
        TxMessage.Data[6] = SPO_10;
        TxMessage.Data[7] = SPO_11;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);  
      }
      if(pRxMessage->Data[0] == 0x34)//����ICMU����4
      {
        //read_memory();
        SPO_12 = pRxMessage->Data[1];
        SPO_13= pRxMessage->Data[2];
        SPO_14 = pRxMessage->Data[3];
        
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0x34;
        TxMessage.Data[1] = SPO_12;
        TxMessage.Data[2] = SPO_13;
        TxMessage.Data[3] = SPO_14;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
        sys_state.bit.write_memory_flag = 1; 
      }
    }
    return;
  }
  
  if(can_cmd == CMD_List.Traj_set){
    can_rx_cmd = TRAJ_SET;
    if(can_addr != 0x00){
      if(pRxMessage->Data[0] == 0xAA)
      {
        can_traj_flag = 1;
        traj_data_length = pRxMessage->Data[1] + (pRxMessage->Data[2] << 8);
        traj_data_count = 0;
        
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.Data[0] = 0xAA;
        TxMessage.Data[1] = pRxMessage->Data[1];
        TxMessage.Data[2] = pRxMessage->Data[2];
        TxMessage.Data[3] = 0;
        TxMessage.Data[4] = 0;
        TxMessage.Data[5] = 0;
        TxMessage.Data[6] = 0;
        TxMessage.Data[7] = 0;
        TxMessage.DLC = 8;
        CAN_WriteData(&TxMessage);
      }
      if(pRxMessage->Data[0] == 0x55)
      {
        if(traj_data_count == traj_data_length)
        {
          can_traj_flag = 0;
          traj_data_run_count = 0;
          traj_data_run_act_count = 0;
          traj_data_run_search_count = 0;
          position_count = 0;
          
          TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
          TxMessage.Data[0] = 0x55;
          TxMessage.Data[1] = 0;
          TxMessage.Data[2] = 0;
          TxMessage.Data[3] = 0;
          TxMessage.Data[4] = 0;
          TxMessage.Data[5] = 0;
          TxMessage.Data[6] = 0;
          TxMessage.Data[7] = 0;
          TxMessage.DLC = 8;
          CAN_WriteData(&TxMessage);
        }
        else
        {
          TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
          TxMessage.Data[0] = 0xA5;
          TxMessage.Data[1] = 0;
          TxMessage.Data[2] = 0;
          TxMessage.Data[3] = 0;
          TxMessage.Data[4] = 0;
          TxMessage.Data[5] = 0;
          TxMessage.Data[6] = 0;
          TxMessage.Data[7] = 0;
          TxMessage.DLC = 8;
          CAN_WriteData(&TxMessage);
        }
      }
    }
    
    return;
  }
  
  if(can_cmd == CMD_List.Traj_data){
    can_rx_cmd = TRAJ_DATA;
    if(can_addr != 0x00){
      if(can_traj_flag == 1)
      {
        for(i=0;i<(pRxMessage->DLC/2);i++)
        {
          traj_data[traj_data_count] =  encoder16_cmd_dir*(pRxMessage->Data[i*2] + (pRxMessage->Data[i*2+1] << 8));
          traj_data_count ++;
          if(traj_data_count == traj_data_length)
          {
              TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
              TxMessage.Data[0] = 0;
              TxMessage.Data[1] = 0;
              TxMessage.Data[2] = 0;
              TxMessage.Data[3] = 0;
              TxMessage.Data[4] = 0;
              TxMessage.Data[5] = 0;
              TxMessage.Data[6] = 0;
              TxMessage.Data[7] = 0;
              TxMessage.DLC = 8;
              CAN_WriteData(&TxMessage);
              return;
          }
        }
      }
    }
    return;
  }
    

  if(can_addr!=0)
  {
    if(can_cmd == CMD_List.Erase){
#ifdef CLAW
      State = STOP;
      pwm_all_off();
#endif
      __set_PRIMASK(1);
      flash_write_enable(APPB_FLAG_Wpr_Sector);
      FLASH_Unlock();
      FlashSize = (pRxMessage->Data[0]<<24)|(pRxMessage->Data[1]<<16)|(pRxMessage->Data[2]<<8)|(pRxMessage->Data[3]<<0);

      if(FlashSize < 120000)
      {
#if ((BOOTX == 0) || (BOOTX == 2))
        flash_write_enable(APPB_FLAG_Wpr_Sector);
        ret = CAN_BOOT_ErasePage(APP_EXE_FLAG_START_ADDR,APP_START_ADDR+FlashSize);
        flash_write_disable(APPB_FLAG_Wpr_Sector);
#elif (BOOTX == 1)
        flash_write_enable(APPC_FLAG_Wpr_Sector);
        ret = CAN_BOOT_ErasePage(APP_EXE_FLAG_START_ADDR,APP_START_ADDR+FlashSize);
        flash_write_disable(APPC_FLAG_Wpr_Sector);      
#endif
      }
      
      FLASH_Lock();	
      __set_PRIMASK(0);
      if(can_addr != 0x00){
        if(ret==FLASH_COMPLETE){
          TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        }else{
          TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdFaild;
        }
        TxMessage.DLC = 0;
        CAN_WriteData(&TxMessage);
      }
      
      start_addr = APP_START_ADDR;
      
      return;
    }
    
    if(can_cmd == CMD_List.WriteInfo){
      __set_PRIMASK(1);
      addr_offset = (pRxMessage->Data[0]<<24)|(pRxMessage->Data[1]<<16)|(pRxMessage->Data[2]<<8)|(pRxMessage->Data[3]<<0);
          start_addr = APP_START_ADDR+addr_offset;
      data_size = (pRxMessage->Data[4]<<24)|(pRxMessage->Data[5]<<16)|(pRxMessage->Data[6]<<8)|(pRxMessage->Data[7]<<0);
      data_index = 0;
      __set_PRIMASK(0);
      if(can_addr != 0x00){
        TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
        TxMessage.DLC = 0;
        CAN_WriteData(&TxMessage);
      }
    }
      
    if(can_cmd == CMD_List.Write){
      if((data_index<data_size)&&(data_index<1026)){
        __set_PRIMASK(1);
        for(i=0;i<pRxMessage->DLC;i++){
          data_temp[data_index++] = pRxMessage->Data[i];
        }
        __set_PRIMASK(0);
      }
      if((data_index>=data_size)||(data_index>=1026)){
        crc_data = crc16_ccitt(data_temp,data_size-2);//???����?��?��?��y?Y��?CRCD��?����?����?�診y?Y����??D?
        if(crc_data==((data_temp[data_size-2]<<8)|(data_temp[data_size-1]))){
          __set_PRIMASK(1);
          FLASH_Unlock();
          ret = CAN_BOOT_ProgramDatatoFlash(start_addr,data_temp,data_size-2);
          FLASH_Lock();	
          __set_PRIMASK(0);
          if(can_addr != 0x00){
            if(ret==FLASH_COMPLETE){
              crc_data = crc16_ccitt((const unsigned char*)(start_addr),data_size-2);//?����???D�䨨?Flash?D��?��y?Y??DDCRCD��?����?��������D�䨨?Flash��?��y?Y?T?��
              if(crc_data!=((data_temp[data_size-2]<<8)|(data_temp[data_size-1]))){
                TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdFaild;
              }else{
                TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
              }
            }else{
              TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdFaild;
            }
            TxMessage.DLC = 0;
            CAN_WriteData(&TxMessage);
          }
        }else{
          TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdFaild;
          TxMessage.DLC = 0;
          CAN_WriteData(&TxMessage);
        }
      }
      return;
    }
  }
 

  if(can_cmd == CMD_List.Check){
    if(can_addr != 0x00){
      TxMessage.ExtId = (CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
      TxMessage.Data[0] = 0;//?�¡�?��?o?��?��?��??��
#if(BOOTX == 0)
      TxMessage.Data[1] = 0;
#elif(BOOTX == 1)
      TxMessage.Data[1] = 1;
#elif(BOOTX == 2)
      TxMessage.Data[1] = 2;
#endif
      TxMessage.Data[2] = 0;//��?��?��?o?��?��?��??��
      TxMessage.Data[3] = 2;
      TxMessage.Data[4] = (uint8_t)(FW_TYPE>>24);
      TxMessage.Data[5] = (uint8_t)(FW_TYPE>>16);
      TxMessage.Data[6] = (uint8_t)(FW_TYPE>>8);
      TxMessage.Data[7] = (uint8_t)(FW_TYPE>>0);
      TxMessage.DLC = 8;
      CAN_WriteData(&TxMessage);
    }
    return;
  }

  if(can_cmd == CMD_List.Excute){
    exe_type = (pRxMessage->Data[0]<<24)|(pRxMessage->Data[1]<<16)|(pRxMessage->Data[2]<<8)|(pRxMessage->Data[3]<<0);
    if(exe_type == CAN_BL_APP)
    {
      if((*((uint32_t *)APPB_START_ADDR)!=0xFFFFFFFF)){
        CAN_BOOT_JumpToApplication(APP_START_ADDR);
      }
    }
    return;
  }
}

void fb_data_deal(void)
{
  voltage_fb = h_BusV_Average*VOLTAGE_FB_INDEX/32767;
  temperature_fb = temperature_c*100;
  
  can_fb_data[PARA_REFE_ICMU_OFFSET] = icmu_offset;
  
  can_fb_data[PARA_ERROR] = error_flag.abyte;
  
  can_fb_data[PARA_TEMPERATURE] = temperature_fb;
  
  can_fb_data[PARA_VOLTAGE] = voltage_fb;
  
  can_fb_data[PARA_DCCURRENT] = dc_current_fb;
  
  if(State == RUN)
    can_fb_data[PARA_REFE_EN] = 1;
  else
    can_fb_data[PARA_REFE_EN] = 0;

  can_fb_data[PARA_REFE_BRAKE] = sys_state.bit.joint_brake_flag | sys_state.bit.brake_release_flag;  
  
  can_fb_data[PARA_REFE_ENCODER] = motor_encoder_offset;
  
  can_fb_data[PARA_REFE_POSITION_KP] = (u16)(servo_para_structure.position_kp*100.0+0.5);
  can_fb_data[PARA_REFE_SPEED_KP] = (u16)(servo_para_structure.speed_kp*100.0+0.5);
  can_fb_data[PARA_REFE_SPEED_IT] = (u16)(servo_para_structure.speed_it*10.0+0.5);
  can_fb_data[PARA_REFE_TORQUE_CMD_FILTER] = (u16)(servo_para_structure.torque_cmd_filter*100.0+0.5);
  
#if(BOOTX == 0)
  can_fb_data[PARA_CHECK_SECTOR] = 0xAAAA;
  can_fb_data[PARA_CHECK_SECTOR_2] = 0xAAAA;
#elif(BOOTX == 1)
  can_fb_data[PARA_CHECK_SECTOR] = 0xBBBB;
  can_fb_data[PARA_CHECK_SECTOR_2] = 0xBBBB;
#elif(BOOTX == 2)
  can_fb_data[PARA_CHECK_SECTOR] = 0xCCCC;
  can_fb_data[PARA_CHECK_SECTOR_2] = 0xCCCC;
#endif

}

void version_sn_init(void)
{
  for(u8 i=0;i<9;i++)
  {
    can_fb_data[PARA_VERSION_0_1+i] = sw_version[i*2] | (sw_version[i*2+1] << 8);
  }
  for(u8 i=0;i<7;i++)
  {
    can_fb_data[PARA_SN_0_1+i] = board_sn[i*2] | (board_sn[i*2+1] << 8);
  }
}

inline unsigned short crc16_ccitt(const unsigned char *buf, unsigned int len)
{
  register unsigned int counter;
  register unsigned short crc = 0;
  for( counter = 0; counter < len; counter++)
    crc = (crc<<8) ^ crc16tab[((crc>>8) ^ *(unsigned char *)buf++)&0x00FF];
  return crc;
}

void can_fct_feecback(void)
{
  CanTxMsg TxMessage;
  TxMessage.IDE = CAN_Id_Extended;
  TxMessage.RTR = CAN_RTR_Data;
  can_para_cmd = PARA_FCT_JOINT;
  TxMessage.ExtId = 0xD100018;//(CAN_BOOT_GetAddrData()<<CMD_WIDTH)|CMD_List.CmdSuccess;
  TxMessage.Data[0] = encoder16_cmd_dir*torque_average;
  TxMessage.Data[1] = encoder16_cmd_dir*torque_average>>8;
  TxMessage.Data[2] = encoder16_cmd_dir*spd_fit;
  TxMessage.Data[3] = encoder16_cmd_dir*spd_fit>>8;     
  TxMessage.Data[4] = encoder16_cmd_dir*stPosLoop.joint_encoder;
  TxMessage.Data[5] = encoder16_cmd_dir*stPosLoop.joint_encoder>>8;
  TxMessage.Data[6] = can_fb_data[can_para_cmd];
  TxMessage.Data[7] = can_fb_data[can_para_cmd]>>8;
  TxMessage.DLC = 8;
  CAN_WriteData(&TxMessage);
}
/*********************************END OF FILE**********************************/

