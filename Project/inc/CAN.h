void CAN_Configuration(void);
u8 check_TransmitMainlbox(u8 TransmitMainlbox_num);
void CAN_CMD_MANAGE(void);
void can_send(void);

#define CAN_STID_LIMT  0x03ff
#define CAN_EXID_LIMT  0x0003ffff

#define ID_SCOUR_Master     0x0000
#define ID_SCOUR_Slave      0x0400

#define GRbase_ID       0
#define DEbase_ID       63
#define RUNbase_ID      1
/*
#define GROBLE_ID       (ID_SCOUR_Master | (GRbase_ID << 4))
#define DEBUG_ID        (ID_SCOUR_Master | (DEbase_ID << 4))
#define RUN_ID          (ID_SCOUR_Master | (RUNbase_ID << 4))
 */ //XSJ
#define GROBLE_ID       0x71
#define DEBUG_ID        0x71
#define RUN_ID          0x71

//#define CAN_STID_CHK    0x07f0                          //检测位     XSJ
#define CAN_STID_CHK    0x07FF                          //检测位
#define CAN_EXID_CHK    0                               //

#define CAN_STID_NUM    RUN_ID                              // ID号
#define CAN_EXID_NUM    0

#define SPEED_CMD   0x00
#define FLAG_READ_ONE	0x01
#define FLAG_READ_MUL	0x02
#define READ_ERR_BANK	0x0F
#define READ_ERR_MOTOR	0x0E

#define Display_ID		(u8)23			//仪表
//#define Display_ID		(u8)0x10001000			//仪表
//#define BMS_ID			(u8)244			//电池
#define BMS_ID			(u8)0x10002000			//电池
#define VCU_ID			(u8)240			//电机驱动
//#define ALL_ID			(u8)255			//
#define ALL_ID			(u8)0x10002000			//
//#define ALL_CMD   0x00


typedef struct
{
  u16  STID;
  u32  EXID;
  u8   IDE;
  u8   RTR;
}CAN_FilterTypeDef;

typedef union
{
    struct
    {
        unsigned ID_CMD :4;             //
        unsigned ID : 6;                //
        unsigned ID_SCOUR:1;            //

    }CAN_ID_DATA;
   u16  STID;
}CAN_ID_TYPE;

typedef union
{
    struct
    {
       u16 ID;
       unsigned CW_CCW:1;
    }byte;
   u32  all_inf;
}CAN_SAVE;





u8 CAN_SEND(void);

u32 CAN_FilterID_INI(CAN_FilterTypeDef* CAN_FilterPRDATA);

void CAN_Filter_ini(u8 Filter_NUM,CAN_FilterTypeDef* CAN_FilterID,CAN_FilterTypeDef* CAN_FilterCHKID);

u8 CAN_READ(void);
void can_main(void);

/////////////////////////////////////qcan
typedef union
{
	struct
	{
		u16 command;
		u8  ID_M;
		unsigned  fine_k : 2;
		unsigned  fine_l : 6;
		u16 time;
		u16 speed;
	}byte;
	u8 Data[8];
} CanRxCmd;

extern CanRxCmd RxCmd;