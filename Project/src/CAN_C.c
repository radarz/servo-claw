//#include "stm32f10x_lib.h"
#include "stm32f10x_MClib.h"
#include "MC_Globals.h"
#include "CAN.h"
#include "stm32f4xx.h"

void Groub_main(void);
void Debug_main(void);
void Run_main(void);


//qcan
typedef union
{
    struct
    {
		u8	 err_count;
		unsigned can_err_data:1;
		unsigned Send_Data:1;
		unsigned Send_err :1;
    }byte;
   u16  all_inf;
}CAN_FLAG;

extern CAN_FLAG Can_Flag;

CAN_FLAG Can_Flag;

typedef union{
  struct
  {
	unsigned SA_addr :8;				//源地址
	unsigned PS_addr :8;				//目标地址
	unsigned PF :8;						//报文类型
	unsigned DP :1;						//页码
	unsigned R :1;						//保留
    unsigned P:3;						//优先级
	unsigned null:3;
  } bit;
  u32 abyte;
}CAN_ID_DEF;

CAN_ID_DEF  CanRxID,CanTxID;
CAN_ID_TYPE Rx_ID;
CAN_ID_TYPE Tx_ID;
CAN_SAVE MY_CAN;
//CAN_FLAG Can_Flag;
CanRxMsg RxMessage;
CanTxMsg TxMessage;
CanRxCmd RxCmd;

CAN_FilterTypeDef CAN_FilterData;
CAN_FilterTypeDef CAN_FilterMaskData;
u8 TransmitMailbox_table[3];


u8 My_ID = 0;
u8 read_flag = 0;
u8 Mailbox_count = 0;
u8 Motor_scal_num = 1;
u8 clear_num = 0;

u8 send_seq;


u8 can_voltage_send_L;
u8 can_voltage_send_H;
u8 can_trip_L;
u8 can_trip_H;
u8 can_current;
u8 can_torque_H;
u8 can_torque_L;
u8 can_wheel_speed;
u8 can_error_display;
u8 can_status_display;
u8 can_switch_status;

u8 can_speed_cmd;


u8 bms_battry1_err_p;			//故障等级
u8 bms_battry1_err_id;			//故障代码
u8 bms_battry1_err_time;			//故障次数
u8 bms_battry1_err_wz;			//故障位置


u8 bms_battry2_err_p;			//故障等级
u8 bms_battry2_err_id;			//故障代码
u8 bms_battry2_err_time;			//故障次数
u8 bms_battry2_err_wz;			//故障位置

u8 bms_battry3_err_p;			//故障等级
u8 bms_battry3_err_id;			//故障代码
u8 bms_battry3_err_time;			//故障次数
u8 bms_battry3_err_wz;			//故障位置

u16 bms_battry_v;
u16 bms_battry_i;
u8 bms_battry_soc;
u8 bms_battry_soh;
u8 bms_battry_life_flag;

u16 bms_battry_max_v;
u16 bms_battry_min_v;
u8 bms_battry_max_t;
u8 bms_battry_min_t;

u8 bms_battry_bit_max_v;
u8 bms_battry_bit_min_v;
u8 bms_battry_bit_max_t;
u8 bms_battry_bit_min_t;


unsigned long uart_error_count;

unsigned  int can_send_delay,can_send_five,can_send_code;

void CAN_Configuration(void)
{
  GPIO_InitTypeDef      GPIO_InitStructure;
  CAN_InitTypeDef       CAN_InitStructure;
      
    /* Enable GPIOB clock */
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);
      
    /* Configure CAN pin: RX */
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL ;
  GPIO_Init(GPIOB, &GPIO_InitStructure);  
  
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP ;
  GPIO_Init(GPIOB, &GPIO_InitStructure);   
    

    /* Connect CAN pins to AF9 */  
  GPIO_PinAFConfig(GPIOB, GPIO_PinSource8, GPIO_AF_CAN1);
  GPIO_PinAFConfig(GPIOB, GPIO_PinSource9, GPIO_AF_CAN1); 

      CAN_DeInit(CAN1);			// CAN register init
      CAN_StructInit(&CAN_InitStructure);

      CAN_InitStructure.CAN_TTCM = DISABLE;
      CAN_InitStructure.CAN_ABOM = DISABLE;
      CAN_InitStructure.CAN_AWUM = DISABLE;
      CAN_InitStructure.CAN_NART = DISABLE;
      CAN_InitStructure.CAN_RFLM = DISABLE;
      CAN_InitStructure.CAN_TXFP = DISABLE;
      CAN_InitStructure.CAN_Mode = CAN_Mode_Normal;//CAN_Mode_LoopBack
      CAN_InitStructure.CAN_SJW = CAN_SJW_1tq;
      //100k
      //CAN_InitStructure.CAN_BS1 = CAN_BS1_4tq;
      //CAN_InitStructure.CAN_BS2 = CAN_BS2_5tq;
      //CAN_InitStructure.CAN_Prescaler = 36;
      //500k
     // CAN_InitStructure.CAN_BS1 = CAN_BS1_6tq;
     // CAN_InitStructure.CAN_BS2 = CAN_BS2_5tq;
    //  CAN_InitStructure.CAN_Prescaler = 6;
	  
	  //250k
      CAN_InitStructure.CAN_BS1 = CAN_BS1_5tq;//CAN_BS1_6tq;
      CAN_InitStructure.CAN_BS2 = CAN_BS2_4tq;//CAN_BS2_5tq;
      CAN_InitStructure.CAN_Prescaler = 42;//12;
	  
	  
      CAN_Init(CAN1,&CAN_InitStructure);		// CAN cell init

      //CAN_FilterInitStructure.CAN_FilterNumber = 0;  滤波器设定 ，0，1，2，
 //     CAN_FilterData.STID = (ID_SCOUR_Master | (temp_id << 4)) & CAN_STID_LIMT;   //  XSJ
      CAN_FilterData.STID = 0x00000000;//0x71 & CAN_STID_LIMT;   //
      if(master_flag == 1)
        CAN_FilterData.EXID = 0x10002000;//CAN_EXID_NUM & CAN_EXID_LIMT;
      else
        CAN_FilterData.EXID = 0x10002000;//CAN_EXID_NUM & CAN_EXID_LIMT;
      CAN_FilterData.IDE = 1;
      CAN_FilterData.RTR = 0;

      CAN_FilterMaskData.STID = 0x00000000;//CAN_STID_CHK & CAN_STID_LIMT;
      CAN_FilterMaskData.EXID = 0x0000FF00;//CAN_EXID_CHK & CAN_EXID_LIMT;
      CAN_FilterMaskData.IDE = 1;
      CAN_FilterMaskData.RTR = 0;

      CAN_Filter_ini(0,&CAN_FilterData,&CAN_FilterMaskData);

	  ////////////////////////////////////////////////////////////////
      CAN_FilterData.STID = 0x00000000;//0x71 & CAN_STID_LIMT;   //
      CAN_FilterData.EXID = 0x10009000;//CAN_EXID_NUM & CAN_EXID_LIMT;
      CAN_FilterData.IDE = 1;
      CAN_FilterData.RTR = 0;

      CAN_FilterMaskData.STID = 0x00000000;//CAN_STID_CHK & CAN_STID_LIMT;
      CAN_FilterMaskData.EXID = 0x0000FF00;//CAN_EXID_CHK & CAN_EXID_LIMT;
      CAN_FilterMaskData.IDE = 1;
      CAN_FilterMaskData.RTR = 0;

      CAN_Filter_ini(1,&CAN_FilterData,&CAN_FilterMaskData);
        
      //return PASSED;
}





void CAN_Filter_ini(u8 Filter_NUM,CAN_FilterTypeDef* CAN_FilterID,CAN_FilterTypeDef* CAN_FilterCHKID)
{
  CAN_FilterInitTypeDef  CAN_FilterInitStructure;
  u32 temp_data;
  if(Filter_NUM > 13)
    return;

  CAN_FilterInitStructure.CAN_FilterNumber = Filter_NUM;

  temp_data = CAN_FilterID_INI(CAN_FilterID);

  CAN_FilterInitStructure.CAN_FilterIdLow = (u16)temp_data;
  CAN_FilterInitStructure.CAN_FilterIdHigh = (u16)(temp_data >> 16);
  temp_data = CAN_FilterID_INI(CAN_FilterCHKID);

 // temp_data = 0;
  
  CAN_FilterInitStructure.CAN_FilterMaskIdLow = (u16)temp_data;
  CAN_FilterInitStructure.CAN_FilterMaskIdHigh = (u16)(temp_data >> 16);
  CAN_FilterInitStructure.CAN_FilterMode = CAN_FilterMode_IdMask;
  CAN_FilterInitStructure.CAN_FilterScale = CAN_FilterScale_32bit;

  CAN_FilterInitStructure.CAN_FilterFIFOAssignment = CAN_FilterFIFO0;
  CAN_FilterInitStructure.CAN_FilterFIFOAssignment = 0;
  CAN_FilterInitStructure.CAN_FilterActivation = ENABLE;
  CAN_FilterInit(&CAN_FilterInitStructure);	// CAN filter init
  return;
}




u32 CAN_FilterID_INI(CAN_FilterTypeDef* CAN_FilterPRDATA)
{
    u16 tempregist;
    u32 returndata;
    tempregist = 0;
    tempregist |= (u16) (0xffe0 & (u16)(CAN_FilterPRDATA->STID << 5));
    tempregist |= (u16) (0x001f &(u16)(CAN_FilterPRDATA->EXID >> 13));
    returndata = tempregist;
    tempregist = 0;
    tempregist |= (u16)(0xfff8 &  (u16)(CAN_FilterPRDATA->EXID << 3));


    if(CAN_FilterPRDATA->IDE == 0)
      tempregist &= 0xfffb;
    else
      tempregist |= 0x0004;

    if(CAN_FilterPRDATA->RTR == 0)
      tempregist &= 0xfffd;
    else
      tempregist |= 0x0002;

    returndata = (returndata << 16) + tempregist;
    return(returndata);
}





////////////////////////////////////////////
//CAN read
//
////////////////////////////////////////////
u8 CAN_READ(void)                           //read em100
{
    if(CAN_MessagePending(CAN1,CAN_FIFO0) > 0)
    {
      CAN_Receive(CAN1,CAN_FIFO0,&RxMessage);
	  CanRxID.abyte = RxMessage.ExtId;
	  RxCmd.Data[0] = RxMessage.Data[0];
	  RxCmd.Data[1] = RxMessage.Data[1];
	  RxCmd.Data[2] = RxMessage.Data[2];
	  RxCmd.Data[3] = RxMessage.Data[3];
	  RxCmd.Data[4] = RxMessage.Data[4];
	  RxCmd.Data[5] = RxMessage.Data[5];
	  RxCmd.Data[6] = RxMessage.Data[6];
	  RxCmd.Data[7] = RxMessage.Data[7];
      return 1;
    }
    else
      return 0;
}
///////////////////////////////////////////
//////////////////////////////////////////////

u8 CAN_SEND(void)    //
{
    u8 TransmitMailbox;
    u32 voltage_temp;
	TxMessage.StdId = 0;
	
    if(Can_Flag.byte.Send_Data > 0)    // send
    {
        TxMessage.StdId = 0x00;
		
		CanTxID.bit.SA_addr = VCU_ID;
		CanTxID.bit.PS_addr = ALL_ID;
		
		//if(can_send_code == 1)			//200ms
		{
		  	CanTxID.bit.P = 4;
		  	CanTxID.bit.PF = 1;
			//error_flag.abyte 
			TxMessage.Data[0] = encoder_data >> 8;//(u8)error_flag.abyte;    //故障代码L
			TxMessage.Data[1] = encoder_data;//(error_flag.abyte >> 8);    //故障代码H
			TxMessage.Data[2] = RxCmd.Data[2];//(u8)km_sum_send;    //累计行驶里程L
			TxMessage.Data[3] = 0;//(u8)(km_sum_send >> 8);	  //累计行驶里程M
			TxMessage.Data[4] = (u8)(voltage_temp);//(u8)(km_sum_send >>5 16);    //累计行驶里程H
			TxMessage.Data[5] = (u8)((voltage_temp)>>8);//(u8)(km_sum_send >> 24);	  //累计行驶里程HH
			TxMessage.Data[6] = 0xAA;//(u8)(current_temp);//0;    //
			TxMessage.Data[7] = 0x55;//(u8)((current_temp)>>8);	  //MCU 
		}
		/*else if(can_send_code == 2)		//5s
		{
		  	CanTxID.bit.P = 6;
		  	CanTxID.bit.PF = 97;
		//	voltage_average = current_average;  pwm_duty_on 
			TxMessage.Data[0] = (u8)speed_km_h;    //速度L
			TxMessage.Data[1] = (u8)(speed_km_h >> 8);    //速度H
			TxMessage.Data[2] = 0;    //输出功率L
			TxMessage.Data[3] = 0;	  //输出功率H
			TxMessage.Data[4] = 0;    //输出扭矩L
			TxMessage.Data[5] = 0;	  //输出扭矩H
			TxMessage.Data[6] = km_left;//bms_battry_soc / 2;   //剩余行驶里程
			TxMessage.Data[7] = 0;	  //		
		}
		else
		{
		  
		}*/
		//can_send_code = 0;
		CanTxID.bit.DP = 0;
		CanTxID.bit.R = 0;
		
		TxMessage.ExtId = 0x10007000;//CanTxID.abyte;//0x1041f4e5;//0x00d000;
        TxMessage.RTR = CAN_RTR_DATA;
        TxMessage.IDE = CAN_ID_EXT;
        TxMessage.DLC = 8;	  
		
		
	
		
	  /*
      if(send_seq == 0)      //to 0x81
      {
        TxMessage.StdId = 0x81;
        TxMessage.RTR = CAN_RTR_DATA;
        TxMessage.IDE = CAN_ID_STD;
        TxMessage.DLC = 8;
      }
      else
      {
        TxMessage.StdId = 0x82;
        TxMessage.RTR = CAN_RTR_DATA;
        TxMessage.IDE = CAN_ID_STD;
        TxMessage.DLC = 2;
      }
	  */
    }

    if(Mailbox_count > 2)
      Mailbox_count = 2;

    TransmitMailbox = CAN_Transmit(CAN1,&TxMessage);

    if(TransmitMailbox == CAN_NO_MB)
      return 0;
    else
    {
      TransmitMailbox_table[Mailbox_count ++] = TransmitMailbox;
      if(Mailbox_count > 2)
        Mailbox_count = 0;
      return 1;
    }
}

//////////////////////////////////////////////
u8 check_TransmitMainlbox(u8 TransmitMainlbox_num)
{
  if(CAN_TransmitStatus(CAN1,TransmitMainlbox_num) == CANTXOK)
  {
    return 1;
  }
  else
  {
    return 0;
  }
}
/////////////////////////////////////////////

////////////////////////////////////////////////////////
////////////////////////////////////////////////////////
void CAN_CMD_MANAGE(void)         //send data em100
{
  	CanRxID.abyte = RxMessage.ExtId;
	/*if((CanRxID.bit.SA_addr == Display_ID))
	{
	  
	}
	else if(CanRxID.bit.SA_addr == BMS_ID)*/
	{
	  if(CanRxID.bit.PF == 16)
	  {
		bms_battry1_err_p = RxCmd.Data[1];
		bms_battry1_err_id = RxCmd.Data[2];
		bms_battry1_err_time = RxCmd.Data[3];
		bms_battry1_err_wz = RxCmd.Data[4];
	  }
	  else if(CanRxID.bit.PF == 17)
	  {
		bms_battry_v = RxCmd.Data[1];
		bms_battry_v = (bms_battry_v << 8) + RxCmd.Data[0];
		
		bms_battry_i = RxCmd.Data[3];
		bms_battry_i = (bms_battry_i << 8) + RxCmd.Data[2];
		bms_battry_soc = RxCmd.Data[4];
		bms_battry_soh = RxCmd.Data[5];
		bms_battry_life_flag = RxCmd.Data[7];
		
	  }
	  else if(CanRxID.bit.PF == 18)
	  {
		bms_battry_max_v = RxCmd.Data[1];
		bms_battry_max_v = (bms_battry_max_v << 8) + RxCmd.Data[0];
		bms_battry_min_v = RxCmd.Data[3];
		bms_battry_min_v = (bms_battry_min_v << 8) + RxCmd.Data[2];
		bms_battry_max_t = RxCmd.Data[4];
		bms_battry_min_t = RxCmd.Data[5];
		
	  }
	  else if(CanRxID.bit.PF == 19)
	  {
		bms_battry_bit_max_v = RxCmd.Data[0];
		bms_battry_bit_min_v = RxCmd.Data[1];
		bms_battry_bit_max_t = RxCmd.Data[2];
		bms_battry_bit_min_t = RxCmd.Data[3];
		
	  }
	  else if(CanRxID.bit.PF == 20)
	  {
		bms_battry2_err_p = RxCmd.Data[1];
		bms_battry2_err_id = RxCmd.Data[2];
		bms_battry2_err_time = RxCmd.Data[3];
		bms_battry2_err_wz = RxCmd.Data[4];		
	  }
	  else if(CanRxID.bit.PF == 21)
	  {
		bms_battry3_err_p = RxCmd.Data[1];
		bms_battry3_err_id = RxCmd.Data[2];
		bms_battry3_err_time = RxCmd.Data[3];
		bms_battry3_err_wz = RxCmd.Data[4];
	  }
	  else
	  {
		
	  }

	}
	/*else
	{
	  
	}*/
//    can_speed_cmd = RxCmd.Data[1];
 //   can_switch_status = RxCmd.Data[0];
	
  //  uart_error_count = 0;
    error_flag.bit.uart_error_flag = 0;
}

/*
	struct
	{
		u16 command;
		uint8_t  ID_M;
		unsigned  fine_k : 2;
		unsigned  fine_l : 6;
		u16 time;
		u16 speed;
	}byte;
	uint8_t Data[8];
*/
/////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////

/////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////

////////////////////////////////////////////////////////
////调试模式数据处理函数,
////对主机有回复数据,
////回复当前的ID号与电机转向.
////////////////////////////////////////////////////////
void Debug_main(void)                         //no use
{



}

///////////////////////////////////////////////////////////////////////////
void Run_main(void)               //send data em100
{

}




////////////////////////////////////////////////////////
void can_main(void)
{
	if(CAN_READ() == 1)
	{
	      CAN_CMD_MANAGE();     
              Can_Flag.byte.Send_Data = 1;
	}

	if(Can_Flag.byte.Send_Data > 0)
	{
		CAN_SEND();				//can数据发送
		Can_Flag.byte.Send_Data = 0;
	}
        
}

void can_send(void)
{
      can_send_delay ++;
	
    if(can_send_delay >= 50)		//200ms
    {
      Can_Flag.byte.Send_Data = 1;
      can_send_delay = 0;
      can_send_code = 1;
      //ssendTMON();
    }
    else if(can_send_delay == 25)			//200ms
    {
      can_send_five ++;
      if(can_send_five > 5)
      {
        Can_Flag.byte.Send_Data = 1;
        can_send_five = 0;
        can_send_code = 2;	//
      }
    }
}
/////////////////////////////////////////////////////




/////////////////////////////////////////////////////




///////////////////////////////////////////////////















