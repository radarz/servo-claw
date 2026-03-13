/**
******************************************************************************
* @file    Project/STM32F4xx_StdPeriph_Templates/main.c
* @author  MCD Application Team
* @version V1.8.0
* @date    04-November-2016
* @brief   Main program body
******************************************************************************
* @attention
*
* <h2><center>&copy; COPYRIGHT 2016 STMicroelectronics</center></h2>
*
* Licensed under MCD-ST Liberty SW License Agreement V2, (the "License");
* You may not use this file except in compliance with the License.
* You may obtain a copy of the License at:
*
*        http://www.st.com/software_license_agreement_liberty_v2
*
* Unless required by applicable law or agreed to in writing, software
* distributed under the License is distributed on an "AS IS" BASIS,
* WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
* See the License for the specific language governing permissions and
* limitations under the License.
*
******************************************************************************
*/

/* Includes ------------------------------------------------------------------*/
#include "main.h"
// #include "stm32f10x_lib.h"
#include "stm32f10x_MClib.h"
#include "MC_Globals.h"
#include "CAN.h"
#include "can_app.h"
#include "can_driver.h"
#include "stm32f4xx_rcc.h"
#include "string.h"

#include "mb.h"     //mbus
#include "mbport.h" //mbus

// #define REG_INPUT_START 1000//mbus
// #define REG_INPUT_NREGS 4//mbus

#define REG_INPUT_START 1  // mbus
#define REG_INPUT_NREGS 20 // mbus
// #define REG_HOLDING_START 	0x1001//mbus
// #define REG_HOLDING_NREGS 	50//4097//mbus
#define REG_HOLDING_START 0x9C41 // mbus    40001
#define REG_HOLDING_NREGS 200    // 4097//mbus

// 40001地址       电机位置    写       0-100
// 40002地址       电机扭矩    写       0-100
// 40003地址       电压数据    读       电压值*100
// 40004地址       激光测距    读       单位mm
// 40005地址       DO控制      写       0关闭，1打开
// 40006地址       位置反馈    读       0-100
// 40007地址       扭矩反馈    读       0-100
// 40008地址       学习电机    写       0x55AA 学习
// 40100地址       FCT测试     写       0x00AA 开始测试

static USHORT usRegInputStart = REG_INPUT_START;     // mbus
static USHORT usRegInputBuf[REG_INPUT_NREGS];        // mbus
static USHORT usRegHoldingStart = REG_HOLDING_START; // mbus
USHORT usRegHoldingBuf[REG_HOLDING_NREGS];           // mbus

// #define REG_HOLDING_START_FUN 	0xF001//mbus
// #define REG_HOLDING_NREGS_FUN 	2816//mbus
//
// static USHORT   usRegHoldingStart_fun = REG_HOLDING_START_FUN;//mbus
// static USHORT   usRegHoldingBuf_fun[REG_HOLDING_NREGS_FUN];//mbus

u8 send_buf1[20];      // dyl
s16 spd_cmd_slave_mod; // dyl

uint16_t Voltage24v; // dyl

// dyl
u16 master_to_slave_list[13] = {
    0x100, 0x101, 0x102, 0x103, 0x108, 0x201, 0x202, 0x203, 0x204, 0x207, 0x208, 0x209, 0x210};
u16 slave_to_master_list[8] = {
    0x006, 0x007, 0x009, 0x00B, 0x014, 0x015, 0x016, 0x017};
u8 master_slave_count; // dyl

unsigned char ucRxData[100]; // dyl
unsigned char ucRxFinish;    // dyl
int VL53L1_Data;             // dyl
int VL53L1_Distance;         // dyl

u16 spi1_rx_buffer[2];
u16 spi1_tx_buffer[2] = {0xA600, 0x0000};

u16 spi3_rx_buffer[2];
u16 spi3_tx_buffer[2] = {0x8021, 0xFFFF};

// s8 joint_dir_table[6] = {-1,1,-1,1,-1,0};//5J
// s8 joint_dir_table[6] = {-1,1,-1,-1,1,-1};//6J
// s8 joint_dir_table[6] = {-1,-1,1,1,1,-1};//URï¿½ï¿½ï¿½ï¿½unsure
s8 joint_dir_table[6] = {-1, -1, 1, -1, -1, -1}; // UR

u8 test_joint_tpye;

u8 yyz_test_count;

float yyz_float;

/** @addtogroup Template_Project
 * @{
 */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
static __IO uint32_t uwTimingDelay;
RCC_ClocksTypeDef RCC_Clocks;

u32 bmf;
u8 study_flag;
u8 master_flag = 1;
u8 master_port_high_count;
u8 master_port_low_count;

s16 can_speed_cmd;
s16 foc_speed_cmd;
s16 can_torque_cmd;
float foc_iq_cmd;
s16 can_position_cmd;
s16 can_position_cmd_pre;
u16 can_inertia;

u32 can_IDR_mem;
u32 motor_abs_dir_mem;
u32 motor_encoder_offset_mem;
u32 joint_abs_dir_mem;
u32 joint_abs_offset_mem;
u32 torque_Kp_mem;
u32 torque_Ki_mem;
u32 torque_Kd_mem;
u32 torque_KpDiv_mem;
u32 torque_KiDiv_mem;
u32 torque_KdDiv_mem;
u32 speed_Kp_mem;
u32 speed_Ki_mem;
u32 speed_Kd_mem;
u32 speed_KpDiv_mem;
u32 speed_KiDiv_mem;
u32 speed_KdDiv_mem;
u32 position_Kp_mem;
u32 position_Ki_mem;
u32 position_Kd_mem;
u32 position_KpDiv_mem;
u32 position_KiDiv_mem;
u32 position_KdDiv_mem;
u32 flux_Kp_mem;
u32 flux_Ki_mem;
u32 flux_Kd_mem;

u16 joint_brake_count;
u32 brake_release_count;
u16 joint_brake_l2_count;

s16 iq_teach;

static unsigned char data[4] = {0x12, 0x34, 0x56, 0x78};

u8 can_rec, can_tec, can_rec_max, can_tec_max, can_error_flag; // can_dbg

u16 can_ob[16];
u16 can_ob_count;

s8 GX_M;
s8 GX_N;
s8 VOSS_M;
s8 VOSS_N;
s8 VOSC_M;
s8 VOSC_N;
s8 PH_M;
s8 PH_N;
s8 SPO_B;
s8 SPO_0;
s8 SPO_1;
s8 SPO_2;
s8 SPO_3;
s8 SPO_4;
s8 SPO_5;
s8 SPO_6;
s8 SPO_7;
s8 SPO_8;
s8 SPO_9;
s8 SPO_10;
s8 SPO_11;
s8 SPO_12;
s8 SPO_13;
s8 SPO_14;

u8 MCU_ID[16];

s16 voltage_fb;
s16 temperature_fb;

u16 joint_stop_delay;
float joint_stop_iq;
float joint_stop_iq_save;
u8 test_joint_rotate_flag;
s16 test_joint_rotate_position;

s16 test_count;
s16 motor_encoder_data_test_save;

s32 refe_log_memory[LOG_MEMORY_LENGTH];

ffft_struct_t ffft_structure;

u8 recieved_board_sn[14];
u8 board_sn[14]; // ={'S','S','2','0','0','8','0','3','0','0','1','6','0','1'};

u32 SectorsWRPStatus = 0xFFF;

u8 PwrOnFlag = 0;
/* Private function prototypes -----------------------------------------------*/
static void Delay(__IO uint32_t nTime);
void GPIO_Configuration(void);
void TIM2_hall_ini(void);
void TIM_encoder_interface_ini(void);
void TIM3_brake_ini(void);
void TIM4_ini(void);  // dyl
void UART3_MBS(void); // mbus
void DACConfig(void);
void IWDG_Config(uint8_t prv, uint16_t rlv);
void TIM_encoder_interface_ini(void);

/* Private functions ---------------------------------------------------------*/

// mbus
eMBErrorCode
eMBRegInputCB(UCHAR *pucRegBuffer, USHORT usAddress, USHORT usNRegs)
{
  eMBErrorCode eStatus = MB_ENOERR;
  int iRegIndex;

  if ((usAddress >= REG_INPUT_START) && (usAddress + usNRegs <= REG_INPUT_START + REG_INPUT_NREGS))
  {
    iRegIndex = (int)(usAddress - usRegInputStart);
    while (usNRegs > 0)
    {
      *pucRegBuffer++ =
          (unsigned char)(usRegInputBuf[iRegIndex] >> 8);
      *pucRegBuffer++ =
          (unsigned char)(usRegInputBuf[iRegIndex] & 0xFF);
      iRegIndex++;
      usNRegs--;
    }
  }
  else
  {
    eStatus = MB_ENOREG;
  }

  return eStatus;
}

eMBErrorCode
eMBRegHoldingCB(UCHAR *pucRegBuffer, USHORT usAddress, USHORT usNRegs,
                eMBRegisterMode eMode)
{
  eMBErrorCode eStatus = MB_ENOERR;
  int iRegIndex;

  if ((usAddress >= REG_HOLDING_START) &&
      ((usAddress + usNRegs) <= (REG_HOLDING_START + REG_HOLDING_NREGS)))
  {
    iRegIndex = (int)(usAddress - usRegHoldingStart);
    switch (eMode)
    {
    case MB_REG_READ: // ¶Á MB_REG_READ = 0
      while (usNRegs > 0)
      {
        *pucRegBuffer++ = (u8)(usRegHoldingBuf[iRegIndex] >> 8);
        *pucRegBuffer++ = (u8)(usRegHoldingBuf[iRegIndex] & 0xFF);
        iRegIndex++;
        usNRegs--;
      }
      break;

    case MB_REG_WRITE: // Ð´ MB_REG_WRITE = 0
      while (usNRegs > 0)
      {
        usRegHoldingBuf[iRegIndex] = *pucRegBuffer++ << 8;
        usRegHoldingBuf[iRegIndex] |= *pucRegBuffer++;
        iRegIndex++;
        usNRegs--;
      }
    }
  }
  //  else if((usAddress >= REG_HOLDING_START_FUN)&&\
//          ((usAddress+usNRegs) <= (REG_HOLDING_START_FUN + REG_HOLDING_NREGS_FUN)))
  //  {
  //    iRegIndex = (int)(usAddress - usRegHoldingStart_fun);
  //    switch(eMode)
  //    {
  //      case MB_REG_READ://¶Á MB_REG_READ = 0
  //      while(usNRegs > 0)
  //      {
  //        *pucRegBuffer++ = (u8)(usRegHoldingBuf_fun[iRegIndex] >> 8);
  //        *pucRegBuffer++ = (u8)(usRegHoldingBuf_fun[iRegIndex] & 0xFF);
  //        iRegIndex++;
  //        usNRegs--;
  //      }
  //      break;
  //
  //      case MB_REG_WRITE://Ð´ MB_REG_WRITE = 0
  //      while(usNRegs > 0)
  //      {
  //        usRegHoldingBuf_fun[iRegIndex] = *pucRegBuffer++ << 8;
  //        usRegHoldingBuf_fun[iRegIndex] |= *pucRegBuffer++;
  //        iRegIndex++;
  //        usNRegs--;
  //      }
  //    }
  //  }
  else // ´íÎó
  {
    eStatus = MB_ENOREG;
  }

  // modbus_deal();

  rt_cmd_deal(); // dyl

  return eStatus;
}

eMBErrorCode
eMBRegCoilsCB(UCHAR *pucRegBuffer, USHORT usAddress, USHORT usNCoils,
              eMBRegisterMode eMode)
{
  return MB_ENOREG;
}

eMBErrorCode
eMBRegDiscreteCB(UCHAR *pucRegBuffer, USHORT usAddress, USHORT usNDiscrete)
{
  return MB_ENOREG;
}

// dyl
void TIM4_ini(void)
{
  TIM_TimeBaseInitTypeDef TIM_HALLTimeBaseInitStructure;
  TIM_ICInitTypeDef TIM_HALLICInitStructure;
  //  NVIC_InitTypeDef        NVIC_InitHALLStructure;
  GPIO_InitTypeDef GPIO_InitStructure;

  /* TIM2 clock source enable */
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
  /* Enable GPIOA, clock */
  //  RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);

  GPIO_StructInit(&GPIO_InitStructure);
  /* Configure PA.00,01 ,02 as Hall sensors input */
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4 | GPIO_Pin_5;
  //  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
  //  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;

  GPIO_Init(GPIOB, &GPIO_InitStructure);

  // Timer configuration in Clear on capture mode
  TIM_DeInit(TIM4);

  TIM_TimeBaseStructInit(&TIM_HALLTimeBaseInitStructure);
  // Set full 16-bit working range
  TIM_HALLTimeBaseInitStructure.TIM_Period = 60000; // U16_MAX;
  TIM_HALLTimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
  TIM_TimeBaseInit(TIM4, &TIM_HALLTimeBaseInitStructure);

  TIM_ICStructInit(&TIM_HALLICInitStructure);
  TIM_HALLICInitStructure.TIM_Channel = TIM_Channel_1;
  TIM_HALLICInitStructure.TIM_ICPolarity = TIM_ICPolarity_Falling;
  TIM_HALLICInitStructure.TIM_ICFilter = 0x0B;

  TIM_ICInit(TIM4, &TIM_HALLICInitStructure);

  TIM_HALLICInitStructure.TIM_Channel = TIM_Channel_2;
  TIM_ICInit(TIM4, &TIM_HALLICInitStructure);

  // Force the HALL_TIMER prescaler with immediate access (no need of an update event)
  TIM_PrescalerConfig(TIM4, (u16)((u16)1124u),
                      TIM_PSCReloadMode_Immediate);
  TIM_InternalClockConfig(TIM4);

  // Enables the XOR of channel 1, channel2 and channel3
  // TIM_SelectHallSensor(TIM2, ENABLE);

  TIM_SelectInputTrigger(TIM4, TIM_TS_TI1FP1);
  // TIM_SelectSlaveMode(HALL_TIMER,TIM_SlaveMode_Reset);

  // Source of Update event is only counter overflow/underflow
  TIM_UpdateRequestConfig(TIM4, TIM_UpdateSource_Regular);

  TIM_SetCounter(TIM4, 0);
  TIM_Cmd(TIM4, ENABLE);
}

void UART3_MBS(void) // mbus
{

  USART_InitTypeDef USART_InitStructure;
  //  NVIC_InitTypeDef NVIC_InitStructure;

  RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

  USART_InitStructure.USART_BaudRate = MB_Uart_Bot;                               // ¨°?¡ã?¨¦¨¨???a9600;
  USART_InitStructure.USART_WordLength = USART_WordLength_8b;                     // ¡Á?3¡è?a8??¨ºy?Y??¨º?
  USART_InitStructure.USART_StopBits = USART_StopBits_1;                          // ¨°???¨ª¡ê?1??
  USART_InitStructure.USART_Parity = USART_Parity_No;                             //?T????D¡ê?¨¦??
  USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //?T¨®2?t¨ºy?Y¨¢¡Â????
  USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;                 // ¨º?¡¤¡é?¡ê¨º?

  USART_Init(USART3, &USART_InitStructure);      // 3?¨º??¡¥¡ä??¨²
  USART_ITConfig(USART3, USART_IT_RXNE, ENABLE); //?a???D??
  USART_ITConfig(USART3, USART_IT_TC, DISABLE);  // mbus
  USART_Cmd(USART3, ENABLE);                     // ¨º1?¨¹¡ä??¨²
}

////dyl
// static void USART_NVIC_Configuration(void)
//{
//   NVIC_InitTypeDef NVIC_InitStructure;
//   NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
//
//   NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
//   NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
//   NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
//   NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
//   NVIC_Init(&NVIC_InitStructure);
// }

// dyl
void Modbus_USART_Config(void)
{
  GPIO_InitTypeDef GPIO_InitStructure;
  USART_InitTypeDef USART_InitStructure;
  NVIC_InitTypeDef NVIC_InitStructure;
  NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
  GPIO_Init(GPIOC, &GPIO_InitStructure);

  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
  GPIO_Init(GPIOC, &GPIO_InitStructure);

  GPIO_PinAFConfig(GPIOC, GPIO_PinSource11, GPIO_AF_USART3);
  GPIO_PinAFConfig(GPIOC, GPIO_PinSource10, GPIO_AF_USART3);

  USART_InitStructure.USART_BaudRate = MB_Uart_Bot;
  USART_InitStructure.USART_WordLength = USART_WordLength_8b;
  USART_InitStructure.USART_StopBits = USART_StopBits_1;
  USART_InitStructure.USART_Parity = USART_Parity_No;
  USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
  USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
  USART_Init(USART3, &USART_InitStructure);

  NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
  NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
  NVIC_Init(&NVIC_InitStructure);

  USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);

  USART_Cmd(USART3, ENABLE);
}

// dyl
void USART4_Config(void)
{
  GPIO_InitTypeDef GPIO_InitStructure;
  USART_InitTypeDef USART_InitStructure;
  NVIC_InitTypeDef NVIC_InitStructure;
  NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE);

  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
  GPIO_Init(GPIOA, &GPIO_InitStructure);

  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1;
  GPIO_Init(GPIOA, &GPIO_InitStructure);

  GPIO_PinAFConfig(GPIOA, GPIO_PinSource0, GPIO_AF_UART4);
  GPIO_PinAFConfig(GPIOA, GPIO_PinSource1, GPIO_AF_UART4);

  USART_InitStructure.USART_BaudRate = MB_Uart_Bot;
  USART_InitStructure.USART_WordLength = USART_WordLength_8b;
  USART_InitStructure.USART_StopBits = USART_StopBits_1;
  USART_InitStructure.USART_Parity = USART_Parity_No;
  USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
  USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
  USART_Init(UART4, &USART_InitStructure);

  NVIC_InitStructure.NVIC_IRQChannel = UART4_IRQn;
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
  NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
  NVIC_Init(&NVIC_InitStructure);

  USART_ITConfig(UART4, USART_IT_RXNE, ENABLE);

  USART_Cmd(UART4, ENABLE);
}

// dyl
void USART5_Config(void)
{
  GPIO_InitTypeDef GPIO_InitStructure;
  USART_InitTypeDef USART_InitStructure;
  NVIC_InitTypeDef NVIC_InitStructure;
  NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC | RCC_AHB1Periph_GPIOD, ENABLE);
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART5, ENABLE);

  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12;
  GPIO_Init(GPIOC, &GPIO_InitStructure);

  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
  GPIO_Init(GPIOD, &GPIO_InitStructure);

  GPIO_PinAFConfig(GPIOC, GPIO_PinSource12, GPIO_AF_UART5);
  GPIO_PinAFConfig(GPIOD, GPIO_PinSource2, GPIO_AF_UART5);

  USART_InitStructure.USART_BaudRate = MB_Uart_Bot;
  USART_InitStructure.USART_WordLength = USART_WordLength_8b;
  USART_InitStructure.USART_StopBits = USART_StopBits_1;
  USART_InitStructure.USART_Parity = USART_Parity_No;
  USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
  USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
  USART_Init(UART5, &USART_InitStructure);

  NVIC_InitStructure.NVIC_IRQChannel = UART5_IRQn;
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
  NVIC_InitStructure.NVIC_IRQChannelSubPriority = 3;
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
  NVIC_Init(&NVIC_InitStructure);

  USART_ITConfig(UART5, USART_IT_RXNE, ENABLE);

  USART_Cmd(UART5, ENABLE);
}

// dyl
void holding_register_init(void) // mbus
{
  /*usRegHoldingBuf_fun[0x200] = 900;//600;//spd_pid_p_mod
  usRegHoldingBuf_fun[0x201] = 15;//10;//spd_pid_i_mod
  usRegHoldingBuf_fun[0x202] = 22;//spd_pid_chg_freq_mod
  usRegHoldingBuf_fun[0x203] = 900;//800;//spd_pid_p_mod
  usRegHoldingBuf_fun[0x204] = 15;//20;//spd_pid_i_mod
  usRegHoldingBuf_fun[0x207] = 30;//flux_pid_p_mod
  usRegHoldingBuf_fun[0x208] = 6;//flux_pid_i_mod
  usRegHoldingBuf_fun[0x209] = 30;//turque_pid_p_mod
  usRegHoldingBuf_fun[0x210] = 7;//turque_pid_i_mod*/

  //  usRegHoldingBuf_fun[0x200] = 25;//150;//750;//600;//spd_pid_p_mod
  //  usRegHoldingBuf_fun[0x201] = 2;//10;//126;//10;//spd_pid_i_mod
  //  usRegHoldingBuf_fun[0x202] = 110;//spd_pid_chg_freq_mod
  //  usRegHoldingBuf_fun[0x203] = 5;//50;//spd_pid_p_mod
  //  usRegHoldingBuf_fun[0x204] = 2;//2;//20;//spd_pid_i_mod
  //  usRegHoldingBuf_fun[0x207] = 1000;//4190;//flux_pid_p_mod 2000
  //  usRegHoldingBuf_fun[0x208] = 30;//130;//flux_pid_i_mod  65
  //  usRegHoldingBuf_fun[0x209] = 1000;//4190;//turque_pid_p_mod 2000
  //  usRegHoldingBuf_fun[0x210] = 30;//130;//turque_pid_i_mod  65
}

// dyl
void Get_VL53L1_Value(unsigned char *ucFlag)
{
  unsigned char *p;

  if (*ucFlag == 1)
  {
    p = (unsigned char *)strstr((char *)ucRxData, "d:");
    while (*p != 'm')
    {
      if (*p >= '0' && *p <= '9')
        VL53L1_Data = VL53L1_Data * 10 + (*p - '0');
      p++;
    }
    VL53L1_Distance = VL53L1_Data;
    // printf("distance:%dmm\r\n",VL53L1_Data);

    usRegHoldingBuf[3] = VL53L1_Distance;

    *ucFlag = 0;
    VL53L1_Data = 0;
  }
}

/**
 * @brief  Main program
 * @param  None
 * @retval None
 */
int main(void)
{
  //  s16 temp;
  //  float sin_theta,cos_theta;

  //  GPIO_InitTypeDef GPIO_InitStructure;
  flash_write_disable(Mem_Wpr_Sector | Sn_Wpr_Sector | Encoder_Wpr_Sector | APPB_FLAG_Wpr_Sector | APPC_FLAG_Wpr_Sector);
#if (BOOTX == 0)
  if (*((uint32_t *)APPB_EXE_FLAG_START_ADDR) == 0x78563412)
  {
    CAN_BOOT_JumpToApplication(APPB_START_ADDR);
  }
  else if (*((uint32_t *)APPC_EXE_FLAG_START_ADDR) == 0x78563412)
  {
    CAN_BOOT_JumpToApplication(APPC_START_ADDR);
  }

  /*!< At this stage the microcontroller clock setting is already configured,
  this is done through SystemInit() function which is called from startup
  files before to branch to application main.
  To reconfigure the default setting of SystemInit() function,
  refer to system_stm32f4xx.c file */
  RCC_GetClocksFreq(&RCC_Clocks);
#else
  RCC_GetClocksFreq(&RCC_Clocks);
#if (BOOTX == 1)
  if (*((uint32_t *)APPB_EXE_FLAG_ADDR) != 0x78563412)
  {
    //__align(4) static unsigned char data[4]={0x12,0x34,0x56,0x78};
    flash_write_enable(APPB_FLAG_Wpr_Sector);
    FLASH_Unlock();
    CAN_BOOT_ProgramDatatoFlash(APPB_EXE_FLAG_ADDR, data, 4);
    FLASH_Lock();
    flash_write_disable(APPB_FLAG_Wpr_Sector);
  }
  if (*((uint32_t *)APPC_EXE_FLAG_ADDR) != 0xFFFFFFFF)
  {
    //__align(4) static unsigned char data[4]={0x12,0x34,0x56,0x78};
    flash_write_enable(APPC_FLAG_Wpr_Sector);
    FLASH_Unlock();
    CAN_BOOT_ErasePage(APPC_EXE_FLAG_START_ADDR, APPC_EXE_FLAG_START_ADDR);
    FLASH_Lock();
    flash_write_disable(APPC_FLAG_Wpr_Sector);
  }
#elif (BOOTX == 2)
  if (*((uint32_t *)APPC_EXE_FLAG_ADDR) != 0x78563412)
  {
    //__align(4) static unsigned char data[4]={0x12,0x34,0x56,0x78};
    flash_write_enable(APPC_FLAG_Wpr_Sector);
    FLASH_Unlock();
    CAN_BOOT_ProgramDatatoFlash(APPC_EXE_FLAG_ADDR, data, 4);
    FLASH_Lock();
    flash_write_disable(APPC_FLAG_Wpr_Sector);
  }
  if (*((uint32_t *)APPB_EXE_FLAG_ADDR) != 0xFFFFFFFF)
  {
    //__align(4) static unsigned char data[4]={0x12,0x34,0x56,0x78};
    flash_write_enable(APPB_FLAG_Wpr_Sector);
    FLASH_Unlock();
    CAN_BOOT_ErasePage(APPB_EXE_FLAG_START_ADDR, APPB_EXE_FLAG_START_ADDR);
    FLASH_Lock();
    flash_write_disable(APPB_FLAG_Wpr_Sector);
  }
#endif
#endif

  // servo_interpolation();
  // arm_sqrt_f32(100,yyz_obf);

  //  Stat_Curr_a_b.qI_Component1 = -2500;
  //  Stat_Curr_a_b.qI_Component2 = 2350;
  //  Stat_Curr_alfa_beta = Clarke(Stat_Curr_a_b);
  //  Stat_Curr_q_d_sample = Park(Stat_Curr_alfa_beta,5000);
  //  Stat_Volt_q_d.qV_Component1 = 32767;
  //  Stat_Volt_q_d.qV_Component2 = 0;
  //
  //  dc_current_cal();
  //
  //  stInputPara.ffUdc = 48.0;
  //  stTrqLoop.fThetaFbk = 23384;
  //
  //  stInputPara.ffIa = (float)(-Stat_Curr_a_b.qI_Component1/PHASE_CURRENT_RATIO);//ftbm
  //  stInputPara.ffIb = (float)(-Stat_Curr_a_b.qI_Component2/PHASE_CURRENT_RATIO);
  //
  //  stTrqLoop.fIuFbk = stInputPara.ffIa;
  //  stTrqLoop.fIvFbk = stInputPara.ffIb;
  //
  //  stTrqLoop.fIuFlt = stTrqLoop.fIuFbk;//ʱ�䳣��0��1ms
  //  stTrqLoop.fIvFlt = stTrqLoop.fIvFbk;
  //
  //  stTrqLoop.fIalpha = stTrqLoop.fIuFlt;  //(a-fb/2-c/2)*2/3
  //  stTrqLoop.fIBeta = (stTrqLoop.fIuFlt + 2 * stTrqLoop.fIvFlt) * 0.5773502618963; // 1/sqrt(3) = 0.57735026918963
  //
  //  sin_theta = arm_sin_f32(stTrqLoop.fThetaFbk);
  //  cos_theta = arm_cos_f32(stTrqLoop.fThetaFbk);
  //  stTrqLoop.fId = stTrqLoop.fIalpha * cos_theta + stTrqLoop.fIBeta * sin_theta;
  //  stTrqLoop.fIq = stTrqLoop.fIBeta * cos_theta - stTrqLoop.fIalpha * sin_theta;
  //  stVolLoop.fUqRefReal = 48.0/1.732;
  //  stVolLoop.fUdRefReal = 0;
  //
  //  dc_current_cal_float();

  //  //delay_init(168);
  __set_PRIMASK(0); //?a??����?D??

  SysTick_Config(RCC_Clocks.HCLK_Frequency / 2000);

  read_memory();
  read_encoder();
  read_sn();
  version_sn_init();
  SysInit();
  //  CAN_Configuration_bl(1000000);
  init_ram();
  read_log_memory();

  RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE); // mbus
  eMBInit(MB_RTU, 0x01, 0, MB_Uart_Bot, MB_PAR_NONE);  // mbus

  eMBEnable(); // mbus
  // dyl  NVIC_Configuration();//mbus

  //  TIM4_ini();//dyl

  // PID_Init_mem(&PID_Torque_InitStructure, &PID_Flux_InitStructure, &PID_Speed_InitStructure, &PID_Position_InitStructure);

  GPIO_Configuration();

  Modbus_USART_Config(); // dyl

  USART4_Config(); // dyl
  USART5_Config(); // dyl

#if (BRAKE_MODE == 1)
  TIM3_brake_ini();
#endif
  Delay(1000);
#ifndef ICMU_CAL
  init_spi_joint();
  IC_HAUS_ini();
  // IC_HAUS_read();
  Delay(500);
#endif

#if (SENSOR != INC_CODER)
  init_spi_motor();
#endif
  // GPIO_Configuration();
  // GPIOA->BSRRL = GPIO_Pin_12;
  // Delay(500);

  // MCODER_READ_START();//mps read start
  //  //SPI_I2S_SendData(SPI3,0x0000);
  //  SPI_I2S_SendData(SPI3,0x8E66);
  //  while(SPI_I2S_GetFlagStatus(SPI3, SPI_I2S_FLAG_RXNE) == RESET)
  //  {
  //    if(tim1_dir() == 0)
  //    {
  //      error_flag.bit.motor_encoder_error = 1;
  //      break;
  //    }
  //  }
  //  bmf = (SPI3->DR & 0xFFFF);
  //  MCODER_READ_END();

#ifdef THREE_SHUNT
  SVPWM_3ShuntInit();
#elif defined ICS_SENSORS
  SVPWM_IcsInit();
#elif defined SINGLE_SHUNT
  SVPWM_1ShuntInit();
#endif

  // CAN_Configuration();

#if (SENSOR == HALL)
  TIM2_hall_ini();
#elif (SENSOR == INC_CODER)
  // TIM3_encoder_ini();
  TIM_encoder_interface_ini();
  sys_state.bit.encoder_learn_flag = 1;
#endif

  /* TIM1 Counter Clock stopped when the core is halted */
  DBGMCU_Config(DBGMCU_TIM1_STOP, ENABLE);
  DBGMCU_APB2PeriphConfig(DBGMCU_TIM1_STOP, ENABLE);
  // Init Bus voltage and Temperature average
  MCL_Init_Arrays();

  pwm_all_off();
  // GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);  //tim2_remap//tbm
  // GPIO_PinRemapConfig(GPIO_FullRemap_TIM2, ENABLE);

  TIM_CtrlPWMOutputs(TIM1, ENABLE);
  while (tim1_dir() == 0)
  {
    TIM_ClearFlag(TIM1, TIM_FLAG_Update);
  }
  TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);

  /* Add your application code here */
  /* Insert 50 ms delay */
  Delay(100);
#ifdef SERVO_TEST
  DACConfig();
#endif
  // IWDG_Config(IWDG_Prescaler_64 ,1250);

  //  sys_state.bit.fct_flag = 1;
  //  sys_state.bit.encoder_learn_flag = 0;
  //  spi1_tx_buffer[0] = 0x5555;
  //  spi1_tx_buffer[1] = 0x5555;

  // �ϵ�ֱ���ٶȻ�
  //   State = IDLE;
  //   motor_start();
  //   can_speed_cmd = 100;
  //   can_work_mode = SPEED_LOOP;

  /* Infinite loop */
  //  sys_state.bit.fct_flag = 1;
  //  sys_state.bit.encoder_learn_flag = 0;

  DO_OFF();
  usRegHoldingBuf[9] |= (1 << 0); // 上传夹爪重新上电的信息
  uwTimingDelay = 10000;
  u8 poweronflag = 1;
  while (1)
  {
    // dyl    modbus_deal();
    eMBPoll(); // mbus

    Get_VL53L1_Value(&ucRxFinish); // dyl

    Voltage24v = h_BusV_Average * VOLTAGE_FB_INDEX / 32767; // dyl
    usRegHoldingBuf[2] = Voltage24v;

    // dyl
    if (usRegHoldingBuf[4] == 1)
    {
      DO_ON();
    }
    else if (usRegHoldingBuf[4] == 0)
    {
      DO_OFF();
    }

    if (usRegHoldingBuf[90] == 1) // 关闭上电自动找行程
    {
      usRegHoldingBuf[90] = 0;
      poweronflag = 0;
    }

    if (usRegHoldingBuf[91] == 1) // 关闭上电自动找行程
    {
      usRegHoldingBuf[91] = 0;
      poweronflag = 0;
      claw_distance_mem = 0xFFFFFFFF;
      if (sys_state.bit.encoder_learn_flag == 5) // 夹爪是否已学习
      {
        claw_init_flag = 1;
        claw_init_block_count = 0;
        State = IDLE;
        motor_start();
      }
    }      
    
    if (uwTimingDelay == 0 && poweronflag == 1) 
    {
      poweronflag = 0;
      if (sys_state.bit.encoder_learn_flag == 5) // 夹爪是否已学习
      {
        claw_init_flag = 1;
        claw_init_block_count = 0;
        State = IDLE;
        motor_start();
      }
    }

    if (usRegHoldingBuf[8] == 1) // 测量夹爪极限位置指令
    {
      usRegHoldingBuf[8] = 0;
      if (sys_state.bit.encoder_learn_flag == 5) // 夹爪是否已学习
      {
        claw_init_flag = 1;
        claw_init_block_count = 0;
        State = IDLE;
        motor_start();
      }
    }

    if (PwrOnFlag == 1)
    {
      PwrOnFlag = 0;
      usRegHoldingBuf[9] &= ~(1 << 0); // 上电标志清零
    }

    if (usRegHoldingBuf[100] == 0x00AA)
    {
      usRegHoldingBuf[100] = 0;
      usRegHoldingBuf[99] = 0;
      sys_state.bit.fct_flag = 1;
      usRegHoldingBuf[4] = 1;
    }

    if (usRegHoldingBuf[101] == 0x55AA) // 学磁编指令，由[7]变为[101]
    {
      usRegHoldingBuf[101] = 0;
      if ((sys_state.bit.encoder_learn_flag == 0) || (sys_state.bit.encoder_learn_flag == 5))
        sys_state.bit.encoder_learn_flag = 1;
    }

    if (ffft_structure.cal_flag == 1)
    {
      ffft_structure.number = joint_encoder_cal_log_i;
      ffft_structure.data = joint_encoder_cal_log;
      ffft(&ffft_structure);
      ffft_structure.cal_flag = 2;
    }

    fb_data_deal();

    if (CAN1_CanRxMsgFlag)
    {
      can_rec = CAN1->ESR >> 24; // can_dbg
      if (can_rec > can_rec_max)
        can_rec_max = can_rec;
      can_tec = CAN1->ESR >> 16;
      if (can_tec > can_tec_max)
        can_tec_max = can_tec;
      can_error_flag = CAN1->ESR;

      CAN_BOOT_ExecutiveCommand(&CAN1_RxMessage);
      CAN1_CanRxMsgFlag = 0;
    }

#ifdef CLAW
    if (motor_encoder_offset != -1)
    {
      if (error_flag.abyte == 0)
      {
        motor_start();
      }
    }
#endif

#ifdef TEST_REDUCER
    motor_start();
#endif

#ifdef TEST_NOPOWER
    State = INIT;
#endif

    switch (State)
    {
    case IDLE: // Idle state
      break;

    case INIT:
      // if(ph_current_zero_count == 178)//724chk
      {
        MCL_Init();
        TB_Set_StartUp_Timeout(3000);
        pwm_enable();
        if (ph_current_zero_count == 178) // 724chk
          State = RUN;                    // START;    //adh
      }
      break;

    case START:
      // passage to state RUN is performed by startup functions;
      break;

    case RUN: // motor running
#ifdef ENCODER
      if (ENC_ErrorOnFeedback() == TRUE)
      {
        MCL_SetFault(SPEED_FEEDBACK);
      }
#elif defined HALL_SENSORS
      if (HALL_IsTimedOut())
      {
        MCL_SetFault(SPEED_FEEDBACK);
      }
      if (HALL_GetSpeed() == HALL_MAX_SPEED)
      {
        MCL_SetFault(SPEED_FEEDBACK);
      }
#elif defined NO_SPEED_SENSORS

#endif
      break;

    case STOP: // motor stopped
      // shutdown power
      /* Main PWM Output Disable */
      // TIM_CtrlPWMOutputs(TIM1, DISABLE);	//YNF
      /*U_AD();
      V_AD();
      W_AD();
      TIM1->EGR |= 0x0020;*/
      pwm_all_off(); // YZF

      State = WAIT;

#ifdef THREE_SHUNT
      SVPWM_3ShuntAdvCurrentReading(DISABLE);
#endif
#ifdef SINGLE_SHUNT
      SVPWM_1ShuntAdvCurrentReading(DISABLE);
#endif
      Stat_Volt_alfa_beta.qV_Component1 = Stat_Volt_alfa_beta.qV_Component2 = 0;

#ifdef ICS_SENSORS
      SVPWM_IcsCalcDutyCycles(Stat_Volt_alfa_beta);
#elif defined THREE_SHUNT
      SVPWM_3ShuntCalcDutyCycles(Stat_Volt_alfa_beta);
#endif
      TB_Set_Delay_500us(500); // 1 sec delay //YPF
      break;

    case WAIT: // wait state
      if (TB_Delay_IsElapsed() == TRUE)
      {
#ifdef ENCODER
        if (ENC_Get_Mechanical_Speed() == 0)
        {
          State = IDLE;
        }
#elif defined HALL_SENSORS
        if (HALL_IsTimedOut())
        {
          State = IDLE;
        }
#elif defined NO_SPEED_SENSORS
        // STO_InitSpeedBuffer();//tbm
        State = IDLE;
#endif
      }
      break;

    case FAULT:
      if (MCL_ClearFault() == TRUE)
      {
        if (wGlobal_Flags & SPEED_CONTROL == SPEED_CONTROL)
        {
          // bMenu_index = CONTROL_MODE_MENU_1;
        }
        else
        {
          // bMenu_index = CONTROL_MODE_MENU_6;
        }
#if defined NO_SPEED_SENSORS
        // STO_InitSpeedBuffer();//tbm
#endif
        State = IDLE;
        wGlobal_Flags |= FIRST_START;
      }
      break;

    default:
      break;
    }
  }
}

/**
 * @brief  Inserts a delay time.
 * @param  nTime: specifies the delay time length, in milliseconds.
 * @retval None
 */
void Delay(__IO uint32_t nTime)
{
  uwTimingDelay = nTime;

  while (uwTimingDelay != 0)
    ;
}

/**
 * @brief  Decrements the TimingDelay variable.
 * @param  None
 * @retval None
 */
void TimingDelay_Decrement(void)
{
  if (uwTimingDelay != 0x00)
  {
    uwTimingDelay--;
  }
}

#ifdef USE_FULL_ASSERT

/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* User can add his own implementation to report the file name and line number,
  ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */

  /* Infinite loop */
  while (1)
  {
  }
}
#endif

/**
 * @}
 */

void GPIO_Configuration(void)
{
#ifdef F18D_1D0
  GPIO_InitTypeDef GPIO_InitStructure;

  /* Enable GPIOA, GPIOB, GPIOC, clock */
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);

  /* Configure output function */
#if (BRAKE_MODE == 0)
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_Init(GPIOA, &GPIO_InitStructure);

  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_Init(GPIOC, &GPIO_InitStructure);

  BRAKE_F()
  joint_brake_count = 500;
#endif
  sys_state.bit.joint_brake_flag = 1;

  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1; // Driver EN
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_Init(GPIOB, &GPIO_InitStructure);

  GPIOB->BSRRL = GPIO_Pin_1;

  // dyl  /* Configure input function */
  //   GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
  //   GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
  //   GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
  //   GPIO_Init(GPIOB, &GPIO_InitStructure);
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_Init(GPIOB, &GPIO_InitStructure);

#ifdef TEST_REDUCER
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_Init(GPIOB, &GPIO_InitStructure);
  TEST_REDUCER_LAMP_OFF();

  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
  GPIO_Init(GPIOC, &GPIO_InitStructure);
#endif

#endif

  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_7;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_Init(GPIOB, &GPIO_InitStructure);
}

void ph_current_ref(void)
{
  u32 i = 0;
  TIM1->CCR1 = 0; // YQF
  TIM1->CCR2 = 0;
  TIM1->CCR3 = 0;
  pwm_enable(); // YZF
  /*TB_Set_StartUp_Timeout(500);
  while(!TB_StartUp_Timeout_IsElapsed())
  {
}*/
  while (i < 10000000)
  {
    i++;
  }

#ifdef THREE_SHUNT
  SVPWM_3ShuntCurrentReadingCalibration();
#elif defined ICS_SENSORS
  SVPWM_IcsCurrentReadingCalibration();
#elif defined SINGLE_SHUNT
  SVPWM_1ShuntCurrentReadingCalibration();
#endif
  // pwm_all_off();
  // if((hPhaseAOffset < 35140) && (hPhaseAOffset > 33140) && (hPhaseBOffset < 35140) && (hPhaseBOffset > 33140) && (hPhaseCOffset < 35140) && (hPhaseCOffset > 33140))
  //   if((hPhaseAOffset < 33200) && (hPhaseAOffset > 31200) && (hPhaseBOffset < 33200) && (hPhaseBOffset > 31200) && (hPhaseCOffset < 33200) && (hPhaseCOffset > 31200))
  //     ph_ref_study_flag = 1;
  //   else
  //     error_flag.bit.study_err_flag = 1;
  /*hPhaseAOffset=29719;
  hPhaseBOffset=29814;
  hPhaseCOffset=29661;*/
}

void write(u32 data1, u32 data2, u32 data3, u32 data4, u32 data5, u32 data6, u32 data7, u32 data8, u32 data9, u32 data10, u32 data11, u32 data12, u32 data13, u32 data14, u32 data15, u32 data16, u32 data17, u32 data18)
{
  FLASH_Status FLASHStatus = FLASH_COMPLETE;
  uint32_t StartSector, EndSector;
  uint32_t SectorCounter = 0;

  FLASH_Unlock(); // tbm

  /* Get the number of the start and end sectors */
  StartSector = GetSector(Mem_StartAddr);
  EndSector = GetSector(Mem_EndAddr);

  /* Clear pending flags (if any) */
  FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                  FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
  for (SectorCounter = StartSector; SectorCounter <= EndSector; SectorCounter += 8)
  {
    /* Device voltage range supposed to be [2.7V to 3.6V], the operation will
    be done by word */
    FLASHStatus = FLASH_EraseSector(SectorCounter, VoltageRange_3);
    if (FLASHStatus != FLASH_COMPLETE)
    {
      FLASH_Lock();
    }
  }

  FLASH_ProgramWord(Mem_StartAddr, data1);
  //  FLASH_ProgramWord(StartAddr + 4,data2);
  //  FLASH_ProgramWord(StartAddr + 8,data3);
  //  FLASH_ProgramWord(StartAddr + 12,data4);
  //  FLASH_ProgramWord(StartAddr + 16,data5);
  //  FLASH_ProgramWord(StartAddr + 20,data6);
  //  FLASH_ProgramWord(StartAddr + 24,data7);
  //  FLASH_ProgramWord(StartAddr + 28,data8);
  //  FLASH_ProgramWord(StartAddr + 32,data9);
  //  FLASH_ProgramWord(StartAddr + 36,data10);
  //  FLASH_ProgramWord(StartAddr + 40,data11);
  //  FLASH_ProgramWord(StartAddr + 44,data12);
  //  FLASH_ProgramWord(StartAddr + 48,data13);
  //  FLASH_ProgramWord(StartAddr + 52,data14);
  //  FLASH_ProgramWord(StartAddr + 56,data15);
  //  FLASH_ProgramWord(StartAddr + 60,data16);
  //  FLASH_ProgramWord(StartAddr + 64,data17);
  //  FLASH_ProgramWord(StartAddr + 68,data18);
  FLASH_Lock();
}

void write_memory(void)
{
#ifdef MEMORY_WRITE
  FLASH_Status FLASHStatus = FLASH_COMPLETE;
  uint32_t StartSector, EndSector;
  uint32_t SectorCounter = 0;
  DI()
  //  GPIOA->BSRRL = GPIO_Pin_4;//IC-MU read end
  //  MCODER_READ_END//mps read end

  FLASH_Unlock(); // tbm

  /* Get the number of the start and end sectors */
  StartSector = GetSector(Mem_StartAddr);
  EndSector = GetSector(Mem_EndAddr);

  /* Clear pending flags (if any) */
  FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                  FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
  for (SectorCounter = StartSector; SectorCounter <= EndSector; SectorCounter += 8)
  {
    /* Device voltage range supposed to be [2.7V to 3.6V], the operation will
    be done by word */
    FLASHStatus = FLASH_EraseSector(SectorCounter, VoltageRange_3);
    if (FLASHStatus != FLASH_COMPLETE)
    {
      FLASH_Lock();
    }
  }

  FLASH_ProgramWord(Mem_StartAddr, can_IDR_mem);
  FLASH_ProgramWord(Mem_StartAddr + 4, claw_distance_mem);
  FLASH_ProgramWord(Mem_StartAddr + 12, torque_Kp_mem);
  FLASH_ProgramWord(Mem_StartAddr + 16, torque_Ki_mem);
  FLASH_ProgramWord(Mem_StartAddr + 20, torque_Kd_mem);
  FLASH_ProgramWord(Mem_StartAddr + 24, torque_KpDiv_mem);
  FLASH_ProgramWord(Mem_StartAddr + 28, torque_KiDiv_mem);
  FLASH_ProgramWord(Mem_StartAddr + 32, torque_KdDiv_mem);
  FLASH_ProgramWord(Mem_StartAddr + 36, speed_Kp_mem);
  FLASH_ProgramWord(Mem_StartAddr + 40, speed_Ki_mem);
  FLASH_ProgramWord(Mem_StartAddr + 44, speed_Kd_mem);
  FLASH_ProgramWord(Mem_StartAddr + 48, speed_KpDiv_mem);
  FLASH_ProgramWord(Mem_StartAddr + 52, speed_KiDiv_mem);
  FLASH_ProgramWord(Mem_StartAddr + 56, speed_KdDiv_mem);
  FLASH_ProgramWord(Mem_StartAddr + 60, position_Kp_mem);
  FLASH_ProgramWord(Mem_StartAddr + 64, position_Ki_mem);
  FLASH_ProgramWord(Mem_StartAddr + 68, position_Kd_mem);
  FLASH_ProgramWord(Mem_StartAddr + 72, position_KpDiv_mem);
  FLASH_ProgramWord(Mem_StartAddr + 76, position_KiDiv_mem);
  FLASH_ProgramWord(Mem_StartAddr + 80, position_KdDiv_mem);
  FLASH_ProgramWord(Mem_StartAddr + 84, flux_Kp_mem);
  FLASH_ProgramWord(Mem_StartAddr + 88, flux_Ki_mem);
  FLASH_ProgramWord(Mem_StartAddr + 92, flux_Kd_mem);

  FLASH_ProgramWord(Mem_StartAddr + 100, motor_abs_dir_mem);
  FLASH_ProgramWord(Mem_StartAddr + 104, motor_encoder_offset_mem);

  FLASH_ProgramWord(Mem_StartAddr + 108, joint_abs_dir_mem);
  FLASH_ProgramWord(Mem_StartAddr + 112, joint_abs_offset_mem);

  // FLASH_ProgramWord(Mem_StartAddr + 116,icmu_offset);

  FLASH_ProgramWord(Mem_StartAddr + 120, GX_M);
  FLASH_ProgramWord(Mem_StartAddr + 124, GX_N);
  FLASH_ProgramWord(Mem_StartAddr + 128, VOSS_M);
  FLASH_ProgramWord(Mem_StartAddr + 132, VOSS_N);
  FLASH_ProgramWord(Mem_StartAddr + 136, VOSC_M);
  FLASH_ProgramWord(Mem_StartAddr + 140, VOSC_N);
  FLASH_ProgramWord(Mem_StartAddr + 144, PH_M);
  FLASH_ProgramWord(Mem_StartAddr + 148, PH_N);
  FLASH_ProgramWord(Mem_StartAddr + 152, SPO_B);
  FLASH_ProgramWord(Mem_StartAddr + 156, SPO_0);
  FLASH_ProgramWord(Mem_StartAddr + 160, SPO_1);
  FLASH_ProgramWord(Mem_StartAddr + 164, SPO_2);
  FLASH_ProgramWord(Mem_StartAddr + 168, SPO_3);
  FLASH_ProgramWord(Mem_StartAddr + 172, SPO_4);
  FLASH_ProgramWord(Mem_StartAddr + 176, SPO_5);
  FLASH_ProgramWord(Mem_StartAddr + 180, SPO_6);
  FLASH_ProgramWord(Mem_StartAddr + 184, SPO_7);
  FLASH_ProgramWord(Mem_StartAddr + 188, SPO_8);
  FLASH_ProgramWord(Mem_StartAddr + 192, SPO_9);
  FLASH_ProgramWord(Mem_StartAddr + 196, SPO_10);
  FLASH_ProgramWord(Mem_StartAddr + 200, SPO_11);
  FLASH_ProgramWord(Mem_StartAddr + 204, SPO_12);
  FLASH_ProgramWord(Mem_StartAddr + 208, SPO_13);
  FLASH_ProgramWord(Mem_StartAddr + 212, SPO_14);

  FLASH_ProgramWord(Mem_StartAddr + 216, ffft_structure.amplitude);
  FLASH_ProgramWord(Mem_StartAddr + 220, (s16)(ffft_structure.phase * 1000));
  FLASH_ProgramWord(Mem_StartAddr + 224, ffft_structure.offset);
  FLASH_ProgramWord(Mem_StartAddr + 228, ffft_structure.encoder_data_offset_positive);
  FLASH_ProgramWord(Mem_StartAddr + 232, ffft_structure.encoder_data_offset_negative);
  FLASH_ProgramWord(Mem_StartAddr + 236, ffft_structure.encoder_data_offset);

  u16 temp_i = 240;
  for (u16 i = 0; i < 512; i++)
  {
    FLASH_ProgramWord(Mem_StartAddr + temp_i, backlash_study_data_positive[i]);
    temp_i += 4;
  }
  for (u16 i = 0; i < 512; i++)
  {
    FLASH_ProgramWord(Mem_StartAddr + temp_i, backlash_study_data_negative[i]);
    temp_i += 4;
  }

  FLASH_Lock();

  //  CAN_Configuration_bl(1000000);

  while (((tim1_dir() == 0) && (TIM1->CNT < 1000)) || (tim1_dir() > 0)) // ���ϼ�����>1000���˳�,��֤�Ƚ�pwm�ж�
  {
  }
  ADC1->SR = ~(u32)ADC_FLAG_JEOC;
  TIM_ClearFlag(TIM1, TIM_FLAG_Update);
  EI()
#endif
}

void write_sn(void)
{
#ifdef SN_WRITE
  FLASH_Status FLASHStatus = FLASH_COMPLETE;
  uint32_t StartSector, EndSector;
  uint32_t SectorCounter = 0;
  DI()
  //  GPIOA->BSRRL = GPIO_Pin_4;//IC-MU read end
  //  MCODER_READ_END//mps read end

  FLASH_Unlock(); // tbm

  /* Get the number of the start and end sectors */
  StartSector = GetSector(Sn_StartAddr);
  EndSector = GetSector(Sn_EndAddr);

  /* Clear pending flags (if any) */
  FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                  FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
  for (SectorCounter = StartSector; SectorCounter <= EndSector; SectorCounter += 8)
  {
    /* Device voltage range supposed to be [2.7V to 3.6V], the operation will
    be done by word */
    FLASHStatus = FLASH_EraseSector(SectorCounter, VoltageRange_3);
    if (FLASHStatus != FLASH_COMPLETE)
    {
      FLASH_Lock();
    }
  }

  for (u8 i = 0; i < 14; i++)
  {
    FLASH_ProgramWord(Sn_StartAddr + i * 4, board_sn[i]);
  }

  FLASH_Lock();

  while (((tim1_dir() == 0) && (TIM1->CNT < 1000)) || (tim1_dir() > 0)) // ���ϼ�����>1000���˳�,��֤�Ƚ�pwm�ж�
  {
  }
  ADC1->SR = ~(u32)ADC_FLAG_JEOC;
  TIM_ClearFlag(TIM1, TIM_FLAG_Update);
  EI()
#endif
}

void write_encoder(void)
{
#ifdef ENCODER_WRITE
  FLASH_Status FLASHStatus = FLASH_COMPLETE;
  uint32_t StartSector, EndSector;
  uint32_t SectorCounter = 0;
  DI()
  //  GPIOA->BSRRL = GPIO_Pin_4;//IC-MU read end
  //  MCODER_READ_END//mps read end

  FLASH_Unlock(); // tbm

  /* Get the number of the start and end sectors */
  StartSector = GetSector(Encoder_StartAddr);
  EndSector = GetSector(Encoder_EndAddr);

  /* Clear pending flags (if any) */
  FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                  FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
  for (SectorCounter = StartSector; SectorCounter <= EndSector; SectorCounter += 8)
  {
    /* Device voltage range supposed to be [2.7V to 3.6V], the operation will
    be done by word */
    FLASHStatus = FLASH_EraseSector(SectorCounter, VoltageRange_3);
    if (FLASHStatus != FLASH_COMPLETE)
    {
      FLASH_Lock();
    }
  }

  if (icmu_offset != 0)
  {
    FLASH_ProgramWord(Encoder_StartAddr, icmu_offset);
    FLASH_ProgramWord(Encoder_StartAddr + 128, icmu_offset);
    FLASH_ProgramWord(Encoder_StartAddr + 5000, icmu_offset);
    FLASH_ProgramWord(Encoder_StartAddr + 10000, icmu_offset);
    FLASH_ProgramWord(Encoder_StartAddr + 20000, icmu_offset);
  }
  FLASH_Lock();

  while (((tim1_dir() == 0) && (TIM1->CNT < 1000)) || (tim1_dir() > 0)) // ���ϼ�����>1000���˳�,��֤�Ƚ�pwm�ж�
  {
  }
  ADC1->SR = ~(u32)ADC_FLAG_JEOC;
  TIM_ClearFlag(TIM1, TIM_FLAG_Update);
  EI()
#endif
}

void write_log_memory(void)
{
  FLASH_Status FLASHStatus = FLASH_COMPLETE;
  uint32_t StartSector, EndSector;
  uint32_t SectorCounter = 0;
  DI()

  FLASH_Unlock(); // tbm

  /* Get the number of the start and end sectors */
  StartSector = GetSector(Log_StartAddr);
  EndSector = GetSector(Log_EndAddr);

  /* Clear pending flags (if any) */
  FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                  FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
  for (SectorCounter = StartSector; SectorCounter <= EndSector; SectorCounter += 8)
  {
    /* Device voltage range supposed to be [2.7V to 3.6V], the operation will
    be done by word */
    FLASHStatus = FLASH_EraseSector(SectorCounter, VoltageRange_3);
    if (FLASHStatus != FLASH_COMPLETE)
    {
      FLASH_Lock();
    }
  }

  for (u16 i = 0; i < LOG_MEMORY_LENGTH; i++)
  {
    FLASH_ProgramWord(Log_StartAddr + i * 4, log_memory[i]);
  }

  FLASH_Lock();

  while (((tim1_dir() == 0) && (TIM1->CNT < 1000)) || (tim1_dir() > 0)) // ���ϼ�����>1000���˳�,��֤�Ƚ�pwm�ж�
  {
  }
  ADC1->SR = ~(u32)ADC_FLAG_JEOC;
  TIM_ClearFlag(TIM1, TIM_FLAG_Update);
  EI()
}

void read_log_memory(void)
{
  for (u16 i = 0; i < LOG_MEMORY_LENGTH; i++)
  {
    refe_log_memory[i] = *(__IO uint32_t *)(Log_StartAddr + i * 4);
  }
}

void read_sn(void)
{
  for (u8 i = 0; i < 14; i++)
  {
    board_sn[i] = *(__IO uint32_t *)(Sn_StartAddr + i * 4);
  }
}

void read_encoder(void)
{
  u32 icmu_offset_mem;
  icmu_offset_mem = *(__IO uint32_t *)(Encoder_StartAddr);

  //  if(icmu_offset_mem == 0xFFFFFFFF)
  //  {
  //    icmu_offset_mem_old = *(__IO uint32_t*)(Mem_StartAddr+116);
  //    if(icmu_offset_mem_old != 0xFFFFFFFF)
  //    {
  //      icmu_offset = icmu_offset_mem_old;
  //      write_encoder();
  //    }
  //    else
  //      icmu_offset = icmu_offset_mem_old;
  //  }
  //  else
  icmu_offset = icmu_offset_mem;
}

void read_memory(void)
{
  for (u8 i = 0; i < 12; i++)
  {
    MCU_ID[i] = *(__IO u32 *)(0x1FFF7A10 + i);
  }

#ifndef CLAW
  can_IDR_mem = *(__IO uint32_t *)(Mem_StartAddr);

  if (can_IDR_mem == 0xFFFFFFFF)
    can_IDR_mem = 1;

  if ((can_IDR_mem < 1) || (can_IDR_mem > 6))
    can_IDR_mem = 7;
#else
  can_IDR_mem = 9;
#endif
  claw_distance_mem = *(__IO uint32_t *)(Mem_StartAddr + 4);
    
  // icmu_offset = (*(__IO uint32_t*)(Mem_StartAddr+116));
  GX_M = *(__IO uint32_t *)(Mem_StartAddr + 120);
  GX_N = *(__IO uint32_t *)(Mem_StartAddr + 124);
  VOSS_M = *(__IO uint32_t *)(Mem_StartAddr + 128);
  VOSS_N = *(__IO uint32_t *)(Mem_StartAddr + 132);
  VOSC_M = *(__IO uint32_t *)(Mem_StartAddr + 136);
  VOSC_N = *(__IO uint32_t *)(Mem_StartAddr + 140);
  PH_M = *(__IO uint32_t *)(Mem_StartAddr + 144);
  PH_N = *(__IO uint32_t *)(Mem_StartAddr + 148);
  SPO_B = *(__IO uint32_t *)(Mem_StartAddr + 152);
  SPO_0 = *(__IO uint32_t *)(Mem_StartAddr + 156);
  SPO_1 = *(__IO uint32_t *)(Mem_StartAddr + 160);
  SPO_2 = *(__IO uint32_t *)(Mem_StartAddr + 164);
  SPO_3 = *(__IO uint32_t *)(Mem_StartAddr + 168);
  SPO_4 = *(__IO uint32_t *)(Mem_StartAddr + 172);
  SPO_5 = *(__IO uint32_t *)(Mem_StartAddr + 176);
  SPO_6 = *(__IO uint32_t *)(Mem_StartAddr + 180);
  SPO_7 = *(__IO uint32_t *)(Mem_StartAddr + 184);
  SPO_8 = *(__IO uint32_t *)(Mem_StartAddr + 188);
  SPO_9 = *(__IO uint32_t *)(Mem_StartAddr + 192);
  SPO_10 = *(__IO uint32_t *)(Mem_StartAddr + 196);
  SPO_11 = *(__IO uint32_t *)(Mem_StartAddr + 200);
  SPO_12 = *(__IO uint32_t *)(Mem_StartAddr + 204);
  SPO_13 = *(__IO uint32_t *)(Mem_StartAddr + 208);
  SPO_14 = *(__IO uint32_t *)(Mem_StartAddr + 212);

#ifndef CLAW
  if (sys_state.bit.write_memory_flag != 3)
  {
    ffft_structure.amplitude = *(__IO uint32_t *)(Mem_StartAddr + 216);
    ffft_structure.phase = (s16) * (__IO uint32_t *)(Mem_StartAddr + 220) / 1000.0f;
    ffft_structure.offset = *(__IO uint32_t *)(Mem_StartAddr + 224);
    ffft_structure.encoder_data_offset_positive = *(__IO uint32_t *)(Mem_StartAddr + 228);
    ffft_structure.encoder_data_offset_negative = *(__IO uint32_t *)(Mem_StartAddr + 232);
    ffft_structure.encoder_data_offset = *(__IO uint32_t *)(Mem_StartAddr + 236);

    u16 temp_i = 240;
    for (u16 i = 0; i < 512; i++)
    {
      backlash_study_data_positive[i] = *(__IO uint32_t *)(Mem_StartAddr + temp_i);
      temp_i += 4;
    }
    for (u16 i = 0; i < 512; i++)
    {
      backlash_study_data_negative[i] = *(__IO uint32_t *)(Mem_StartAddr + temp_i);
      temp_i += 4;
    }
  }

  backlash_structure.backlash_over = (s16)(ffft_structure.encoder_data_offset_positive - ffft_structure.encoder_data_offset_negative) / 2 - 1000;
  backlash_structure.backlash_on = backlash_structure.backlash_over - 500;
  backlash_structure.backlash_leave = backlash_structure.backlash_on - 500;
  if ((backlash_structure.backlash_over > 1000) && (backlash_structure.backlash_over < 4000) && (can_IDR_mem < 6))
    backlash_structure.init = 1;

  if ((ffft_structure.amplitude > 200) || (ffft_structure.amplitude == 0) || (ffft_structure.phase > 3.2f) || (ffft_structure.phase < -3.2f) || (ffft_structure.offset > 400) || (ffft_structure.offset < -400))
  {
    ffft_structure.amplitude = 0;
    ffft_structure.phase = 0;
    ffft_structure.offset = 0;
    sys_state.bit.joint_encoder_nocal = 1;
  }
  else
    sys_state.bit.joint_encoder_nocal = 0;
#endif

  if (can_IDR_mem == 1) //
  {
    iq_teach = 500;
    encoder16_cmd_dir = joint_dir_table[0] * ICHAUS_DIR;

    RIGID_SET = 10;                             // �ն�
    INERTIA_LOAD = 2.0f;                        // ���صĹ�����
    I_MS_ILOOP = 0.6;                           // ����������ʱ�䳣��  ��λ��ms
    TRQ_MAX = 2.4f;                             // ���Ť��
    L__H_MOTOR = L__H_MOTOR_6620;               // ������ֵ ��λ:L
    R_MOTOR = R_MOTOR_6620;                     // �������ֵ ��λ:ŷķ
    VPK_PERKRPM_MOTOR = VPK_PERKRPM_MOTOR_6620; // 1000r/minʱ�ߵ�ѹ��ֵ
    INERTIA_MOTOR = INERTIA_MOTOR_6620;         // ����Ĺ���  ��λ��kg*m^2
    servo_para_structure.position_kp = 10.0;
    C1A_MV = 100.0;
    reducer_ratio = REDUCER_RATIO_B;
  }
  else if (can_IDR_mem == 2) //
  {
    iq_teach = 500;
    encoder16_cmd_dir = joint_dir_table[1] * ICHAUS_DIR;

    RIGID_SET = 10;      // 6640���
    INERTIA_LOAD = 6.0f; // ���صĹ�����
    I_MS_ILOOP = 0.6;    // ����������ʱ�䳣��  ��λ��ms
    TRQ_MAX = 2.4f;
    L__H_MOTOR = L__H_MOTOR_6640;               // 0.00225f   //������ֵ ��λ:L
    R_MOTOR = R_MOTOR_6640;                     // �������ֵ ��λ:ŷķ
    VPK_PERKRPM_MOTOR = VPK_PERKRPM_MOTOR_6640; // 1000r/minʱ�ߵ�ѹ��ֵ  0.35
    INERTIA_MOTOR = INERTIA_MOTOR_6640;         // ����Ĺ���  ��λ��kg*m^2
    servo_para_structure.position_kp = 10.0;
    C1A_MV = 100.0;
    reducer_ratio = REDUCER_RATIO_B;
  }
  else if (can_IDR_mem == 3) //
  {
    iq_teach = 100;
    encoder16_cmd_dir = joint_dir_table[2] * ICHAUS_DIR;

    RIGID_SET = 10;
    INERTIA_LOAD = 8.5f; // ���صĹ�����
    I_MS_ILOOP = 0.6;    // ����������ʱ�䳣��  ��λ��ms
    TRQ_MAX = 2.4f;
    L__H_MOTOR = L__H_MOTOR_6620;               // ������ֵ ��λ:L
    R_MOTOR = R_MOTOR_6620;                     // �������ֵ ��λ:ŷķ
    VPK_PERKRPM_MOTOR = VPK_PERKRPM_MOTOR_6620; // 1000r/minʱ�ߵ�ѹ��ֵ
    INERTIA_MOTOR = INERTIA_MOTOR_6620;         // ����Ĺ���  ��λ��kg*m^2
    servo_para_structure.position_kp = 10.0f;   // 8.0;//6.0f
    C1A_MV = 100.0;
    reducer_ratio = REDUCER_RATIO_B;
  }
  else if (can_IDR_mem == 4) //
  {
    iq_teach = 0;
    encoder16_cmd_dir = joint_dir_table[3] * ICHAUS_DIR;

    RIGID_SET = 16;
    INERTIA_LOAD = 2.0f; // ���صĹ�����
    I_MS_ILOOP = 0.6;    // ����������ʱ�䳣��  ��λ��ms
    TRQ_MAX = 1.2f;
    L__H_MOTOR = L__H_MOTOR_5020;               // ������ֵ ��λ:L
    R_MOTOR = R_MOTOR_5020;                     // �������ֵ ��λ:ŷķ
    VPK_PERKRPM_MOTOR = VPK_PERKRPM_MOTOR_5020; // 1000r/minʱ�ߵ�ѹ��ֵ
    INERTIA_MOTOR = INERTIA_MOTOR_5020;         // ����Ĺ���  ��λ��kg*m^2
    servo_para_structure.position_kp = 10.0f;
    C1A_MV = 200.0;
    reducer_ratio = REDUCER_RATIO_S;
  }
  else if (can_IDR_mem == 5) //
  {
    iq_teach = 0;
    encoder16_cmd_dir = joint_dir_table[4] * ICHAUS_DIR;

    RIGID_SET = 16;
    INERTIA_LOAD = 1.5f; // ���صĹ�����
    I_MS_ILOOP = 0.6;    // ����������ʱ�䳣��  ��λ��ms
    TRQ_MAX = 1.2f;
    L__H_MOTOR = L__H_MOTOR_5020;               // ������ֵ ��λ:L
    R_MOTOR = R_MOTOR_5020;                     // �������ֵ ��λ:ŷķ
    VPK_PERKRPM_MOTOR = VPK_PERKRPM_MOTOR_5020; // 1000r/minʱ�ߵ�ѹ��ֵ
    INERTIA_MOTOR = INERTIA_MOTOR_5020;         // ����Ĺ���  ��λ��kg*m^2
    servo_para_structure.position_kp = 10.0f;
    C1A_MV = 200.0;
    reducer_ratio = REDUCER_RATIO_S;
  }
  else if (can_IDR_mem == 6) //
  {
    iq_teach = 0;
    encoder16_cmd_dir = joint_dir_table[5] * ICHAUS_DIR;

    RIGID_SET = 16;
    INERTIA_LOAD = 1.0f; // ���صĹ�����
    I_MS_ILOOP = 0.6;    // ����������ʱ�䳣��  ��λ��ms
    TRQ_MAX = 1.2f;
    L__H_MOTOR = L__H_MOTOR_5020;               // ������ֵ ��λ:L
    R_MOTOR = R_MOTOR_5020;                     // �������ֵ ��λ:ŷķ
    VPK_PERKRPM_MOTOR = VPK_PERKRPM_MOTOR_5020; // 1000r/minʱ�ߵ�ѹ��ֵ
    INERTIA_MOTOR = INERTIA_MOTOR_5020;         // ����Ĺ���  ��λ��kg*m^2
    servo_para_structure.position_kp = 10.0f;
    C1A_MV = 200.0;
    reducer_ratio = REDUCER_RATIO_S;
  }
  else if (can_IDR_mem == 9) //
  {
    iq_teach = 500;
    encoder16_cmd_dir = joint_dir_table[0] * ICHAUS_DIR;

    RIGID_SET = 10;      // �ն�
    INERTIA_LOAD = 2.0f; // ���صĹ�����
    I_MS_ILOOP = 0.6;    // ����������ʱ�䳣��  ��λ��ms
    TRQ_MAX = 0.1f;      // 2.4f;          //���Ť��
    //    L__H_MOTOR = L__H_MOTOR_CLAW1;//������ֵ ��λ:L
    //    R_MOTOR = R_MOTOR_CLAW1;//�������ֵ ��λ:ŷķ
    //    VPK_PERKRPM_MOTOR = VPK_PERKRPM_MOTOR_CLAW1;//1000r/minʱ�ߵ�ѹ��ֵ
    //    INERTIA_MOTOR = INERTIA_MOTOR_CLAW1;//����Ĺ���  ��λ��kg*m^2
    servo_para_structure.position_kp = 8.0;
    C1A_MV = 510.9;
    reducer_ratio = REDUCER_RATIO_B;

    // claw_torque_cmd = TRQ_MAX*0.2;
    claw_torque_cmd = TRQ_MAX * 0.3;
  }

#if (MOTOR_TYPE == CLAW2)
  L__H_MOTOR = L__H_MOTOR_CLAW2;               // ������ֵ ��λ:L
  R_MOTOR = R_MOTOR_CLAW2;                     // �������ֵ ��λ:ŷķ
  VPK_PERKRPM_MOTOR = VPK_PERKRPM_MOTOR_CLAW2; // 1000r/minʱ�ߵ�ѹ��ֵ
  INERTIA_MOTOR = INERTIA_MOTOR_CLAW2;         // ����Ĺ���  ��λ��kg*m^2
//    RIGID_SET = 1;
//    position_kp = 0.1;//
#endif

  // RIGID_SET = can_IDR_mem;

  //  speed_kp = fRigidSetTable[RIGID_SET][KP_SPEED];
  //  speed_it = fRigidSetTable[RIGID_SET][KI_SPEED];
  //  torque_cmd_filter = fRigidSetTable[RIGID_SET][KT_FILTER];

  // #if (ICS2_SENSOR == 71240)
  //   C1A_MV = 132.0;
  // #elif (ICS2_SENSOR == 1200)
  //   if(can_IDR_mem < 4)
  //     C1A_MV = 120.0;
  //   else
  //     C1A_MV = 240.0;
  // #endif

  wr_data[0] = 0x8800;
  wr_data[1] = 0x0500;
  // 0x00=0,0x40=0
  if (GX_M >= 0)
    wr_data[2] = GX_M << 8;
  else
    wr_data[2] = (0x40 - GX_M) << 8;
  if (GX_N >= 0)
    wr_data[3] = GX_N << 8;
  else
    wr_data[3] = (0x40 - GX_N) << 8;
  if (VOSS_M >= 0)
    wr_data[4] = VOSS_M << 8;
  else
    wr_data[4] = (0x40 - VOSS_M) << 8;
  if (VOSS_N >= 0)
    wr_data[5] = VOSS_N << 8;
  else
    wr_data[5] = (0x40 - VOSS_N) << 8;
  if (VOSC_M >= 0)
    wr_data[6] = VOSC_M << 8;
  else
    wr_data[6] = (0x40 - VOSC_M) << 8;
  if (VOSC_N >= 0)
    wr_data[7] = VOSC_N << 8;
  else
    wr_data[7] = (0x40 - VOSC_N) << 8;
  if (PH_M >= 0)
    wr_data[8] = PH_M << 8;
  else
    wr_data[8] = (0x40 - PH_M) << 8;
  if (PH_N >= 0)
    wr_data[9] = PH_N << 8;
  else
    wr_data[9] = (0x40 - PH_N) << 8;
  // 0x0=0,0x7=7,0x8=-8,0xF=-1
  if (SPO_B >= 0)
    wr_data[10] = SPO_B << 8;
  else
    wr_data[10] = (0x10 + SPO_B) << 8;
  if (SPO_0 >= 0)
    wr_data[10] |= (SPO_0 << 12);
  else
    wr_data[10] |= ((0x10 + SPO_0) << 12);
  if (SPO_1 >= 0)
    wr_data[11] = SPO_1 << 8;
  else
    wr_data[11] = (0x10 + SPO_1) << 8;
  if (SPO_2 >= 0)
    wr_data[11] |= (SPO_2 << 12);
  else
    wr_data[11] |= ((0x10 + SPO_2) << 12);
  if (SPO_3 >= 0)
    wr_data[12] = SPO_3 << 8;
  else
    wr_data[12] = (0x10 + SPO_3) << 8;
  if (SPO_4 >= 0)
    wr_data[12] |= (SPO_4 << 12);
  else
    wr_data[12] |= ((0x10 + SPO_4) << 12);
  if (SPO_5 >= 0)
    wr_data[13] = SPO_5 << 8;
  else
    wr_data[13] = (0x10 + SPO_5) << 8;
  if (SPO_6 >= 0)
    wr_data[13] |= (SPO_6 << 12);
  else
    wr_data[13] |= ((0x10 + SPO_6) << 12);
  if (SPO_7 >= 0)
    wr_data[14] = SPO_7 << 8;
  else
    wr_data[14] = (0x10 + SPO_7) << 8;
  if (SPO_8 >= 0)
    wr_data[14] |= (SPO_8 << 12);
  else
    wr_data[14] |= ((0x10 + SPO_8) << 12);
  if (SPO_9 >= 0)
    wr_data[15] = SPO_9 << 8;
  else
    wr_data[15] = (0x10 + SPO_9) << 8;
  if (SPO_10 >= 0)
    wr_data[15] |= (SPO_10 << 12);
  else
    wr_data[15] |= ((0x10 + SPO_10) << 12);
  if (SPO_11 >= 0)
    wr_data[16] = SPO_11 << 8;
  else
    wr_data[16] = (0x10 + SPO_11) << 8;
  if (SPO_12 >= 0)
    wr_data[16] |= (SPO_12 << 12);
  else
    wr_data[16] |= ((0x10 + SPO_12) << 12);
  if (SPO_13 >= 0)
    wr_data[17] = SPO_13 << 8;
  else
    wr_data[17] = (0x10 + SPO_13) << 8;
  if (SPO_14 >= 0)
    wr_data[17] |= (SPO_14 << 12);
  else
    wr_data[17] |= ((0x10 + SPO_14) << 12);

  wr_data[18] = 0x0300;

  torque_Kp_mem = *(__IO uint32_t *)(Mem_StartAddr + 12);
  torque_Ki_mem = *(__IO uint32_t *)(Mem_StartAddr + 16);
  torque_Kd_mem = *(__IO uint32_t *)(Mem_StartAddr + 20);
  torque_KpDiv_mem = *(__IO uint32_t *)(Mem_StartAddr + 24);
  torque_KiDiv_mem = *(__IO uint32_t *)(Mem_StartAddr + 28);
  torque_KdDiv_mem = *(__IO uint32_t *)(Mem_StartAddr + 32);

  speed_Kp_mem = *(__IO uint32_t *)(Mem_StartAddr + 36);
  speed_Ki_mem = *(__IO uint32_t *)(Mem_StartAddr + 40);
  speed_Kd_mem = *(__IO uint32_t *)(Mem_StartAddr + 44);
  speed_KpDiv_mem = *(__IO uint32_t *)(Mem_StartAddr + 48);
  speed_KiDiv_mem = *(__IO uint32_t *)(Mem_StartAddr + 52);
  speed_KdDiv_mem = *(__IO uint32_t *)(Mem_StartAddr + 56);

  position_Kp_mem = *(__IO uint32_t *)(Mem_StartAddr + 60);
  position_Ki_mem = *(__IO uint32_t *)(Mem_StartAddr + 64);
  position_Kd_mem = *(__IO uint32_t *)(Mem_StartAddr + 68);
  position_KpDiv_mem = *(__IO uint32_t *)(Mem_StartAddr + 72);
  position_KiDiv_mem = *(__IO uint32_t *)(Mem_StartAddr + 76);
  position_KdDiv_mem = *(__IO uint32_t *)(Mem_StartAddr + 80);

  flux_Kp_mem = *(__IO uint32_t *)(Mem_StartAddr + 84);
  flux_Ki_mem = *(__IO uint32_t *)(Mem_StartAddr + 88);
  flux_Kd_mem = *(__IO uint32_t *)(Mem_StartAddr + 92);

  motor_abs_dir_mem = *(__IO uint32_t *)(Mem_StartAddr + 100);
  motor_encoder_offset_mem = *(__IO uint32_t *)(Mem_StartAddr + 104); // 1#:19912,2#:-3281,4#:24281

  //  for(u8 i=0;i<14;i++)
  //  {
  //    board_sn[i] = *(__IO uint32_t*)(Mem_StartAddr+216+i*4);
  //  }

  joint_abs_dir_mem = *(__IO uint32_t *)(Mem_StartAddr + 108);
  joint_abs_offset_mem = *(__IO uint32_t *)(Mem_StartAddr + 112);

  if (motor_abs_dir_mem == 0xFFFFFFFF)
    motor_abs_dir_mem = 1;
  if (joint_abs_dir_mem == 0xFFFFFFFF)
    joint_abs_dir_mem = 1;

  if (torque_Kp_mem == 0xFFFFFFFF)
    torque_Kp_mem = PID_TORQUE_KP_DEFAULT;
  if (torque_Ki_mem == 0xFFFFFFFF)
    torque_Ki_mem = PID_TORQUE_KI_DEFAULT;
  if (torque_Kd_mem == 0xFFFFFFFF)
    torque_Kd_mem = PID_TORQUE_KD_DEFAULT;
  if (torque_KpDiv_mem == 0xFFFFFFFF)
    torque_KpDiv_mem = TF_KPDIV;
  if (torque_KiDiv_mem == 0xFFFFFFFF)
    torque_KiDiv_mem = TF_KIDIV;
  if (torque_KdDiv_mem == 0xFFFFFFFF)
    torque_KdDiv_mem = TF_KDDIV;

  if (speed_Kp_mem == 0xFFFFFFFF)
    speed_Kp_mem = PID_SPEED_KP_DEFAULT;
  if (speed_Ki_mem == 0xFFFFFFFF)
    speed_Ki_mem = PID_SPEED_KI_DEFAULT;
  if (speed_Kd_mem == 0xFFFFFFFF)
    speed_Kd_mem = PID_SPEED_KD_DEFAULT;
  if (speed_KpDiv_mem == 0xFFFFFFFF)
    speed_KpDiv_mem = SP_KPDIV;
  if (speed_KiDiv_mem == 0xFFFFFFFF)
    speed_KiDiv_mem = SP_KIDIV;
  if (speed_KdDiv_mem == 0xFFFFFFFF)
    speed_KdDiv_mem = SP_KDDIV;

  if (position_Kp_mem == 0xFFFFFFFF)
    position_Kp_mem = PID_POSITION_KP_DEFAULT;
  if (position_Ki_mem == 0xFFFFFFFF)
    position_Ki_mem = PID_POSITION_KI_DEFAULT;
  if (position_Kd_mem == 0xFFFFFFFF)
    position_Kd_mem = PID_POSITION_KD_DEFAULT;
  if (position_KpDiv_mem == 0xFFFFFFFF)
    position_KpDiv_mem = POS_KPDIV;
  if (position_KiDiv_mem == 0xFFFFFFFF)
    position_KiDiv_mem = POS_KIDIV;
  if (position_KdDiv_mem == 0xFFFFFFFF)
    position_KdDiv_mem = POS_KDDIV;

  if (flux_Kp_mem == 0xFFFFFFFF)
    flux_Kp_mem = PID_FLUX_KP_DEFAULT;
  if (flux_Ki_mem == 0xFFFFFFFF)
    flux_Ki_mem = PID_FLUX_KI_DEFAULT;
  if (flux_Kd_mem == 0xFFFFFFFF)
    flux_Kd_mem = PID_FLUX_KD_DEFAULT;
}

void init_ram(void)
{
  if (motor_encoder_offset_mem == 0xFFFFFFFF)
  {
    motor_encoder_offset = 0;
    // sys_state.bit.encoder_learn_flag = 1;
  }
  else
  {
    motor_encoder_offset = motor_encoder_offset_mem;
    sys_state.bit.encoder_learn_flag = 5;
  }

  //  voltage_adj = (s32)(VOLTAGE_RATIO*45)/2;
  //  voltage_adj_cut = (s32)(VOLTAGE_RATIO*42)/2;
  //  voltage_adj_h = (s32)(VOLTAGE_RATIO*55)/2;

  voltage_adj = (s32)(VOLTAGE_RATIO * VOLTAGE_ADJ_V);
  voltage_adj_cut = (s32)(VOLTAGE_RATIO * VOLTAGE_ADJ_CUT_V);
  voltage_adj_h = (s32)(VOLTAGE_RATIO * VOLTAGE_ADJ_H_V);
}

void TIM3_brake_ini(void)
{
  TIM_TimeBaseInitTypeDef TIM3_TimeBaseStructure;
  TIM_OCInitTypeDef TIM3_OCInitStructure;
  GPIO_InitTypeDef GPIO_InitStructure;

  /* TIM3 clock source enable */
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
  /* Enable GPIOB, clock */
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);

  /* TIM3 Peripheral Configuration -------------------------------------------*/
  /* TIM3 Registers reset */
  TIM_DeInit(TIM3);
  TIM_TimeBaseStructInit(&TIM3_TimeBaseStructure);
  /* Time Base configuration */
  TIM3_TimeBaseStructure.TIM_Prescaler = 0; // 0x0;//tbm
  TIM3_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_CenterAligned1;
  TIM3_TimeBaseStructure.TIM_Period = 2500;
  TIM3_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV2;

  // Initial condition is REP=0 to set the UPDATE only on the underflow
  TIM3_TimeBaseStructure.TIM_RepetitionCounter = 0;
  TIM_TimeBaseInit(TIM3, &TIM3_TimeBaseStructure);

  TIM_OCStructInit(&TIM3_OCInitStructure);
  /* Channel 1, 2,3 in PWM mode */
  TIM3_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
  TIM3_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
  TIM3_OCInitStructure.TIM_OutputNState = TIM_OutputNState_Enable;
  TIM3_OCInitStructure.TIM_Pulse = 0; // 0x505; //dummy value
  TIM3_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
  TIM3_OCInitStructure.TIM_OCNPolarity = TIM_OCNPolarity_High;
  TIM3_OCInitStructure.TIM_OCIdleState = TIM_OCIdleState_Reset;
  TIM3_OCInitStructure.TIM_OCNIdleState = TIM_OCNIdleState_Reset; // LOW_SIDE_POLARITY;

  TIM_OC1Init(TIM3, &TIM3_OCInitStructure);

  // GPIO_StructInit(&GPIO_InitStructure);
  /* GPIOB Configuration: Channel 1 Output */

  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN;
  GPIO_Init(GPIOB, &GPIO_InitStructure);

  /* Connect TIM3 pins to AF2 */
  GPIO_PinAFConfig(GPIOB, GPIO_PinSource4, GPIO_AF_TIM3);

  /* Enables the TIM3 Preload on CC1 Register */
  TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);

  /* TIM3 counter enable */
  TIM_Cmd(TIM3, ENABLE);
}

void init_spi_joint(void)
{
  SPI_InitTypeDef SPI_InitStructure;
  GPIO_InitTypeDef GPIO_InitStructure;
  DMA_InitTypeDef DMA_InitStructure;

  /* Peripheral Clock Enable -------------------------------------------------*/
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_SPI1, ENABLE);

  /* Enable GPIO clocks */
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);

  /* Enable DMA clock */
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2, ENABLE);

  /* SPI GPIO Configuration --------------------------------------------------*/
  /* GPIO Deinitialisation */
  //  GPIO_DeInit(SPIx_SCK_GPIO_PORT);
  //  GPIO_DeInit(SPIx_MISO_GPIO_PORT);
  //  GPIO_DeInit(SPIx_MOSI_GPIO_PORT);

  /* Connect SPI pins to AF5 */
  GPIO_PinAFConfig(GPIOA, GPIO_PinSource5, GPIO_AF_SPI1);
  GPIO_PinAFConfig(GPIOA, GPIO_PinSource6, GPIO_AF_SPI1);
  GPIO_PinAFConfig(GPIOA, GPIO_PinSource7, GPIO_AF_SPI1);

  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN;

  /* SPI SCK pin configuration */
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5;
  GPIO_Init(GPIOA, &GPIO_InitStructure);

  /* SPI  MISO pin configuration */
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6;
  GPIO_Init(GPIOA, &GPIO_InitStructure);

  /* SPI  MOSI pin configuration */
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_7;
  GPIO_Init(GPIOA, &GPIO_InitStructure);

  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4;
  GPIO_Init(GPIOA, &GPIO_InitStructure);

  JCODER_READ_END();

  /* SPI configuration -------------------------------------------------------*/
  SPI_I2S_DeInit(SPI1);
  SPI_InitStructure.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
  SPI_InitStructure.SPI_Mode = SPI_Mode_Master;
  SPI_InitStructure.SPI_DataSize = SPI_DataSize_16b;
  SPI_InitStructure.SPI_CPOL = SPI_CPOL_Low;
  SPI_InitStructure.SPI_CPHA = SPI_CPHA_1Edge;
  SPI_InitStructure.SPI_NSS = SPI_NSS_Soft;
  SPI_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_128;
  SPI_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;
  SPI_InitStructure.SPI_CRCPolynomial = 7;

  SPI_Init(SPI1, &SPI_InitStructure);

  SPI_NSSInternalSoftwareConfig(SPI1, SPI_NSSInternalSoft_Set);

  SPI_Cmd(SPI1, ENABLE);

  /* DMA configuration -------------------------------------------------------*/
  /* Deinitialize DMA Streams */
  DMA_DeInit(SPI1_TX_DMA_STREAM);
  DMA_DeInit(SPI1_RX_DMA_STREAM);

  /* Configure DMA Initialization Structure */
  DMA_InitStructure.DMA_BufferSize = SPI1_BUFFERSIZE;
  DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Disable;
  DMA_InitStructure.DMA_FIFOThreshold = DMA_FIFOThreshold_1QuarterFull;
  DMA_InitStructure.DMA_MemoryBurst = DMA_MemoryBurst_Single;
  DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_HalfWord;
  DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
  DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;
  DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)(&(SPI1->DR));
  DMA_InitStructure.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;
  DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
  DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
  DMA_InitStructure.DMA_Priority = DMA_Priority_High;
  /* Configure TX DMA */
  DMA_InitStructure.DMA_Channel = SPI1_TX_DMA_CHANNEL;
  DMA_InitStructure.DMA_DIR = DMA_DIR_MemoryToPeripheral;
  DMA_InitStructure.DMA_Memory0BaseAddr = (u32)spi1_tx_buffer; //(uint32_t)aTxBuffer ;
  DMA_Init(SPI1_TX_DMA_STREAM, &DMA_InitStructure);
  /* Configure RX DMA */
  DMA_InitStructure.DMA_Channel = SPI1_RX_DMA_CHANNEL;
  DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralToMemory;
  DMA_InitStructure.DMA_Memory0BaseAddr = (u32)spi1_rx_buffer; //(uint32_t)aRxBuffer ;
  DMA_Init(SPI1_RX_DMA_STREAM, &DMA_InitStructure);

  //  DMA_Cmd(SPI1_TX_DMA_STREAM,ENABLE);
  SPI_I2S_DMACmd(SPI1, SPI_I2S_DMAReq_Tx, ENABLE);
  SPI_I2S_DMACmd(SPI1, SPI_I2S_DMAReq_Rx, ENABLE);
}

void init_spi_mps(void)
{
  SPI_InitTypeDef SPI_InitStructure;
  GPIO_InitTypeDef GPIO_InitStructure;
  //  DMA_InitTypeDef DMA_InitStructure;

  u16 temp;

  /* Peripheral Clock Enable -------------------------------------------------*/
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_SPI3, ENABLE);

  /* Enable GPIO clocks */
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);

  /* Enable DMA clock */
  // RCC_AHB1PeriphClockCmd(SPIx_DMA_CLK, ENABLE);

  /* SPI GPIO Configuration --------------------------------------------------*/
  /* GPIO Deinitialisation */
  //  GPIO_DeInit(SPIx_SCK_GPIO_PORT);
  //  GPIO_DeInit(SPIx_MISO_GPIO_PORT);
  //  GPIO_DeInit(SPIx_MOSI_GPIO_PORT);

  /* Connect SPI pins to AF5 */
  // del  GPIO_PinAFConfig(GPIOC, GPIO_PinSource10, GPIO_AF_SPI3);
  // del  GPIO_PinAFConfig(GPIOC, GPIO_PinSource11, GPIO_AF_SPI3);
  // del  GPIO_PinAFConfig(GPIOC, GPIO_PinSource12, GPIO_AF_SPI3);

  // del  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
  // del  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  // del  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  // del  GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_DOWN;

  /* SPI SCK pin configuration */
  // del  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
  // del  GPIO_Init(GPIOC, &GPIO_InitStructure);

  /* SPI  MISO pin configuration */
  // del  GPIO_InitStructure.GPIO_Pin =  GPIO_Pin_11;
  // del  GPIO_Init(GPIOC, &GPIO_InitStructure);

  /* SPI  MOSI pin configuration */
  // del  GPIO_InitStructure.GPIO_Pin =  GPIO_Pin_12;
  // del  GPIO_Init(GPIOC, &GPIO_InitStructure);

  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15;
  GPIO_Init(GPIOA, &GPIO_InitStructure);

  MCODER_READ_END();

  /* SPI configuration -------------------------------------------------------*/
#if (SENSOR == ABS_AMS_CODER)
  SPI_I2S_DeInit(SPI3);
  SPI_InitStructure.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
  SPI_InitStructure.SPI_Mode = SPI_Mode_Master;
  SPI_InitStructure.SPI_DataSize = SPI_DataSize_16b;
  SPI_InitStructure.SPI_CPOL = SPI_CPOL_Low;
  SPI_InitStructure.SPI_CPHA = SPI_CPHA_2Edge;
  SPI_InitStructure.SPI_NSS = SPI_NSS_Soft;
  SPI_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_16;
  SPI_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;
  SPI_InitStructure.SPI_CRCPolynomial = 7;

#elif (SENSOR == ABS_MPS_CODER)
  SPI_I2S_DeInit(SPI3);
  SPI_InitStructure.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
  SPI_InitStructure.SPI_Mode = SPI_Mode_Master;
  SPI_InitStructure.SPI_DataSize = SPI_DataSize_16b;
  SPI_InitStructure.SPI_CPOL = SPI_CPOL_High;
  SPI_InitStructure.SPI_CPHA = SPI_CPHA_2Edge;
  SPI_InitStructure.SPI_NSS = SPI_NSS_Soft;
  SPI_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_16;
  SPI_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;
  SPI_InitStructure.SPI_CRCPolynomial = 7;
#endif
  SPI_Init(SPI3, &SPI_InitStructure);

  SPI_NSSInternalSoftwareConfig(SPI3, SPI_NSSInternalSoft_Set);

  SPI_Cmd(SPI3, ENABLE);

  // mps������Ӧ�ٶ�
  MCODER_READ_START(); // mps read start
  SPI_I2S_SendData(SPI3, 0x4E00);
  while (SPI_I2S_GetFlagStatus(SPI3, SPI_I2S_FLAG_RXNE) == RESET)
  {
  }
  temp = (SPI3->DR & 0xFFFF);
  MCODER_READ_END();
  for (u16 i = 0; i < 1000; i++)
  {
  }
  MCODER_READ_START();
  SPI_I2S_SendData(SPI3, 0x0000);
  while (SPI_I2S_GetFlagStatus(SPI3, SPI_I2S_FLAG_RXNE) == RESET)
  {
  }
  temp = (SPI3->DR & 0xFFFF);
  MCODER_READ_END();
  while (temp != 0x6600)
  {
    for (u16 i = 0; i < 1000; i++)
    {
    }
    MCODER_READ_START();
    SPI_I2S_SendData(SPI3, 0x8E66);
    while (SPI_I2S_GetFlagStatus(SPI3, SPI_I2S_FLAG_RXNE) == RESET)
    {
    }
    temp = (SPI3->DR & 0xFFFF);
    MCODER_READ_END();
    // error_flag.bit.motor_encoder_error = 1;
    for (u16 i = 0; i < 1000; i++)
    {
    }
    MCODER_READ_START(); // mps read start
    SPI_I2S_SendData(SPI3, 0x4E00);
    while (SPI_I2S_GetFlagStatus(SPI3, SPI_I2S_FLAG_RXNE) == RESET)
    {
    }
    temp = (SPI3->DR & 0xFFFF);
    MCODER_READ_END();
    for (u16 i = 0; i < 1000; i++)
    {
    }
    MCODER_READ_START();
    SPI_I2S_SendData(SPI3, 0x0000);
    while (SPI_I2S_GetFlagStatus(SPI3, SPI_I2S_FLAG_RXNE) == RESET)
    {
    }
    temp = (SPI3->DR & 0xFFFF);
    MCODER_READ_END();
  }
}

void init_spi_5012(void)
{
  SPI_InitTypeDef SPI_InitStructure;
  GPIO_InitTypeDef GPIO_InitStructure;
  DMA_InitTypeDef DMA_InitStructure;

  /* Peripheral Clock Enable -------------------------------------------------*/
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_SPI3, ENABLE);

  /* Enable GPIO clocks */
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);

  /* Enable DMA clock */
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE);

  /* SPI GPIO Configuration --------------------------------------------------*/

  /* Connect SPI pins to AF5 */
  GPIO_PinAFConfig(GPIOB, GPIO_PinSource3, GPIO_AF_SPI3);
  GPIO_PinAFConfig(GPIOB, GPIO_PinSource4, GPIO_AF_SPI3);
  GPIO_PinAFConfig(GPIOB, GPIO_PinSource5, GPIO_AF_SPI3);

  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;

  /* SPI SCK pin configuration */
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
  GPIO_Init(GPIOB, &GPIO_InitStructure);

  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
  /* SPI  MISO pin configuration */
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4;
  GPIO_Init(GPIOB, &GPIO_InitStructure);

  /* SPI  MOSI pin configuration */
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5;
  GPIO_Init(GPIOB, &GPIO_InitStructure);

  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15;
  GPIO_Init(GPIOA, &GPIO_InitStructure);

  MCODER_READ_END();

  /* SPI configuration -------------------------------------------------------*/
  SPI_I2S_DeInit(SPI3);
  SPI_InitStructure.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
  SPI_InitStructure.SPI_Mode = SPI_Mode_Master;
  SPI_InitStructure.SPI_DataSize = SPI_DataSize_16b;
  SPI_InitStructure.SPI_CPOL = SPI_CPOL_Low;
  SPI_InitStructure.SPI_CPHA = SPI_CPHA_2Edge;
  SPI_InitStructure.SPI_NSS = SPI_NSS_Soft;
  SPI_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_16;
  SPI_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;
  SPI_InitStructure.SPI_CRCPolynomial = 7;

  SPI_Init(SPI3, &SPI_InitStructure);

  SPI_NSSInternalSoftwareConfig(SPI3, SPI_NSSInternalSoft_Set);

  SPI_Cmd(SPI3, ENABLE);

  /* DMA configuration -------------------------------------------------------*/
  /* Deinitialize DMA Streams */
  DMA_DeInit(SPI3_TX_DMA_STREAM);
  DMA_DeInit(SPI3_RX_DMA_STREAM);

  /* Configure DMA Initialization Structure */
  DMA_InitStructure.DMA_BufferSize = SPI3_BUFFERSIZE;
  DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Disable;
  DMA_InitStructure.DMA_FIFOThreshold = DMA_FIFOThreshold_1QuarterFull;
  DMA_InitStructure.DMA_MemoryBurst = DMA_MemoryBurst_Single;
  DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_HalfWord;
  DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
  DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;
  DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)(&(SPI3->DR));
  DMA_InitStructure.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;
  DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
  DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
  DMA_InitStructure.DMA_Priority = DMA_Priority_High;
  /* Configure TX DMA */
  DMA_InitStructure.DMA_Channel = SPI3_TX_DMA_CHANNEL;
  DMA_InitStructure.DMA_DIR = DMA_DIR_MemoryToPeripheral;
  DMA_InitStructure.DMA_Memory0BaseAddr = (u32)spi3_tx_buffer; //(uint32_t)aTxBuffer ;
  DMA_Init(SPI3_TX_DMA_STREAM, &DMA_InitStructure);
  /* Configure RX DMA */
  DMA_InitStructure.DMA_Channel = SPI3_RX_DMA_CHANNEL;
  DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralToMemory;
  DMA_InitStructure.DMA_Memory0BaseAddr = (u32)spi3_rx_buffer; //(uint32_t)aRxBuffer ;
  DMA_Init(SPI3_RX_DMA_STREAM, &DMA_InitStructure);

  //  DMA_Cmd(SPI3_TX_DMA_STREAM,ENABLE);
  SPI_I2S_DMACmd(SPI3, SPI_I2S_DMAReq_Tx, ENABLE);
  SPI_I2S_DMACmd(SPI3, SPI_I2S_DMAReq_Rx, ENABLE);
}

void can_opra(void)
{
  position_cmd_discrete_flag = 2;
  if (CAN1_RxMessage.Data[0] == 0x01)
  {
    motor_stop();
  }
  else if (CAN1_RxMessage.Data[0] == 0x00)
  {
    motor_start();
  }
  else if (CAN1_RxMessage.Data[0] == 0x02)
  {
    can_work_mode = TORQUE_LOOP;
    can_torque_cmd = encoder16_cmd_dir * (CAN1_RxMessage.Data[1] + (CAN1_RxMessage.Data[2] << 8));
  }
  else if (CAN1_RxMessage.Data[0] == 0x03)
  {
    can_work_mode = SPEED_LOOP;
    can_speed_cmd = encoder16_cmd_dir * (CAN1_RxMessage.Data[1] + (CAN1_RxMessage.Data[2] << 8));
  }
  else if (CAN1_RxMessage.Data[0] == 0x04)
  {
    can_work_mode = POSITION_LOOP;
    can_position_cmd = encoder16_cmd_dir * (CAN1_RxMessage.Data[1] + (CAN1_RxMessage.Data[2] << 8));
  }
  else if (CAN1_RxMessage.Data[0] == 0x05)
  {
    can_work_mode = TRAJ_LOOP;
  }
  else if (CAN1_RxMessage.Data[0] == 0x06)
  {
    if (CAN1_RxMessage.Data[1] == 0x01)
    {
      can_speed_cmd = 0;
      //      PID_Speed_InitStructure.hLower_Limit_Output= -iq_teach;   //Lower Limit for Output limitation //YPF
      //      PID_Speed_InitStructure.hUpper_Limit_Output= iq_teach;   //Upper Limit for Output limitation
      //      PID_Speed_InitStructure.wLower_Limit_Integral = -iq_teach * SP_KIDIV;
      //      PID_Speed_InitStructure.wUpper_Limit_Integral = iq_teach * SP_KIDIV;
      work_mode = SPEED_LOOP;
    }
    else
    {
      can_position_cmd = stPosLoop.joint_encoder;
      //      PID_Speed_InitStructure.hLower_Limit_Output= -IQMAX;   //Lower Limit for Output limitation //YPF
      //      PID_Speed_InitStructure.hUpper_Limit_Output= IQMAX;   //Upper Limit for Output limitation
      //      PID_Speed_InitStructure.wLower_Limit_Integral = -IQMAX * SP_KIDIV;
      //      PID_Speed_InitStructure.wUpper_Limit_Integral = IQMAX * SP_KIDIV;
      work_mode = POSITION_LOOP;
    }
  }
  else if (CAN1_RxMessage.Data[0] == 0x10)
  {
    if ((CAN1_RxMessage.Data[1] == 0x00) && (sys_state.bit.joint_brake_flag == 0))
    {
      sys_state.bit.joint_brake_flag = 1;
      joint_brake_count = 500;
    }
    else if ((CAN1_RxMessage.Data[1] == 0x01) && (sys_state.bit.joint_brake_flag == 1))
    {
      // if(State == RUN)
      brake_release_init();
      //      else
      //        sys_state.bit.joint_brake_flag = 0;
    }
  }
}

void rt_cmd_deal(void)
{
#ifdef CLAW
  usRegHoldingBuf[5] = claw_position;
  usRegHoldingBuf[6] = claw_torque;;

  if (claw_init_flag == 3)
  {
    claw_position_cmd = usRegHoldingBuf[0] * claw_distance / 100;
    claw_torque_cmd = TRQ_MAX * (0.3 + usRegHoldingBuf[1] * 0.007);
  }
  // claw_torque_cmd = TRQ_MAX*(CAN1_RxMessage.Data[1]*0.01);
  if (claw_torque_cmd > TRQ_MAX)
    claw_torque_cmd = TRQ_MAX;
#else
  float fTemp;
  can_torque_ref = (float)(encoder16_cmd_dir * (s16)(CAN1_RxMessage.Data[6] + (CAN1_RxMessage.Data[7] << 8))) / 1000;
  can_inertia = CAN1_RxMessage.Data[4] + (CAN1_RxMessage.Data[5] << 8);
  if (can_ctrl_cmd == 0x00)
  {
  }
  else if (can_ctrl_cmd == 0x01)
  {
    can_work_mode = TORQUE_LOOP;
    can_torque_cmd = encoder16_cmd_dir * (CAN1_RxMessage.Data[0] + (CAN1_RxMessage.Data[1] << 8));
  }
  else if (can_ctrl_cmd == 0x02)
  {
    can_work_mode = SPEED_LOOP;
    can_speed_cmd = encoder16_cmd_dir * (CAN1_RxMessage.Data[0] + (CAN1_RxMessage.Data[1] << 8));
  }
  else if (can_ctrl_cmd == 0x03)
  {
    yyz_test_count = 3;
    if (yyz_test_count < 3)
      yyz_test_count++;
    if (yyz_test_count == 1)
    {
      motor_start();
    }
    else if (yyz_test_count == 2)
    {
      if (sys_state.bit.joint_brake_flag == 1)
      {
        brake_release_init();
      }
    }
    else
    {
#ifndef SINGLE_TEST
      can_work_mode = POSITION_LOOP;
      can_position_cmd = encoder16_cmd_dir * (CAN1_RxMessage.Data[0] + (CAN1_RxMessage.Data[1] << 8));
      if (position_loop_init_count_down > 0)
        position_loop_init_count_down--;
      else
        position_cmd_error_threshold = 1000;
      // can_speed_cmd_dif = (s16)(can_position_cmd - can_position_cmd_pre)*480000/65536;
      can_speed_cmd_dif = (s16)(can_position_cmd - can_position_cmd_pre) * reducer_ratio * 60000 / 65536;
      can_position_cmd_pre = can_position_cmd;
#else
      can_work_mode = SPEED_LOOP; // POSITION_LOOP;

      if ((motor_encoder_data > 0) && (motor_encoder_data_test_save <= 0) && (motor_encoder_data < 16384))
        test_count++;
      else if ((motor_encoder_data < 0) && (motor_encoder_data_test_save >= 0) && (motor_encoder_data > -16384))
        test_count--;
      motor_encoder_data_test_save = motor_encoder_data;

      if (test_count >= 4)
        can_speed_cmd = -76;
      else if (test_count <= -4)
        can_speed_cmd = 76;

      if ((can_speed_cmd != 76) && (can_speed_cmd != -76))
        can_speed_cmd = -76;

#endif
    }
  }
  if (can_para_cmd == PARA_EN)
  {
    if (CAN1_RxMessage.Data[2] == 0x00)
    {
      motor_start();
    }
    else
    {
      motor_stop();
      sys_state.bit.joint_brake_flag = 1;
    }
  }
  else if (can_para_cmd == PARA_BRAKE)
  {
    if (CAN1_RxMessage.Data[2] == 0x00)
    {
      if (sys_state.bit.joint_brake_flag == 0)
      {
        sys_state.bit.joint_brake_flag = 1;
        joint_brake_count = 500;
      }
    }
    else if (CAN1_RxMessage.Data[2] == 0x01)
    {
      if (sys_state.bit.joint_brake_flag == 1)
      {
        brake_release_init();
      }
    }
  }
  else if (can_para_cmd == PARA_CHECK_BACKLASH)
  {
    PID_Speed_InitStructure.hLower_Limit_Output = -1000;
    PID_Speed_InitStructure.hUpper_Limit_Output = 1000;
    PID_Speed_InitStructure.wLower_Limit_Integral = -1000 * SP_KIDIV;
    PID_Speed_InitStructure.wUpper_Limit_Integral = 1000 * SP_KIDIV;

    spd_reg.fOutMax = TRQ_MAX / 4; // ���ת������
    spd_reg.fOutMin = -TRQ_MAX / 4;

    sys_state.bit.backlash_check_flag = 1;
    backlash_check_count = 0;
  }
  else if (can_para_cmd == PARA_TEST_REDUCER)
  {
    sys_state.bit.reducer_test_flag = CAN1_RxMessage.Data[2];
  }
  else if (can_para_cmd == PARA_TEST_JOINT)
  {
    if (CAN1_RxMessage.Data[2] == 0x01)
    {
      motor_start();
      sys_state.bit.joint_test_flag = 1;
      can_fb_data[PARA_TEST_JOINT] = 0;
      can_fb_data[PARA_STUDY_MOTOR] = 0;
      test_joint_tpye = CAN1_RxMessage.Data[3];
      test_joint_tpye |= 0x80;
    }
  }
  else if (can_para_cmd == PARA_STUDY_MOTOR)
  {
    if (CAN1_RxMessage.Data[2] == 0x01)
    {
      sys_state.bit.encoder_learn_flag = 1;
      can_fb_data[PARA_TEST_JOINT] = 0;
      can_fb_data[PARA_STUDY_MOTOR] = 0;
    }
  }
  else if (can_para_cmd == PARA_TEST_JOINT_ROTATE)
  {
    test_joint_rotate_flag = 1;
    test_joint_rotate_position = stPosLoop.joint_encoder - 30000;
  }
  else if (can_para_cmd == PARA_SERVO_UPLOAD)
  {
    sys_state.bit.servo_upload_flag = 1;
    servo_test_flag = 1;
    servo_buffer_count = 0;
    servo_upload_count = 0;
  }
#ifdef FCT_TEST
  else if (can_para_cmd == PARA_FCT_JOINT)
  {
    if (CAN1_RxMessage.Data[2] == 0x01)
    {
      sys_state.bit.fct_flag = 1;
      sys_state.bit.encoder_learn_flag = 0;
      can_fb_data[PARA_FCT_JOINT] = 0;
      spi1_tx_buffer[0] = 0x5555;
      spi1_tx_buffer[1] = 0x5555;
      can_error_count = 0;
    }
  }
#endif
  else if (can_para_cmd == PARA_PID_SAVE)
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

    sys_state.bit.write_memory_flag = 1;
    // PID_Init_mem(&PID_Torque_InitStructure, &PID_Flux_InitStructure, &PID_Speed_InitStructure, &PID_Position_InitStructure);
  }
  else if (can_para_cmd == PARA_SERVO_SEND)
  {
#ifdef MANUAL_PID
    servo_para_structure.position_kp = (float)can_recieved_data[PARA_POSITION_KP] / 100.0;
    servo_para_structure.speed_kp = (float)can_recieved_data[PARA_SPEED_KP] / 100.0;
    servo_para_structure.speed_it = (float)can_recieved_data[PARA_SPEED_IT] / 10.0;
    servo_para_structure.torque_cmd_filter = (float)can_recieved_data[PARA_TORQUE_CMD_FILTER] / 100.0;

    stTrqLoop.fIqCmdFltCoef = LpfCoefCalFloat(PERIOD_PWM * 1000.0f, servo_para_structure.torque_cmd_filter);
    stSpdLoop.fKp = servo_para_structure.speed_kp;
    stSpdLoop.fKi = servo_para_structure.speed_it;
    spd_reg.fKp = stSpdLoop.fKp * C2PI * INERTIA_MOTOR * (1.0f + INERTIA_LOAD) * SPD_RPM_TO_RAD;
    spd_reg.fKi = PERIOD_PWM_M1K / (stSpdLoop.fKi);
    stPosLoop.fPosion_KP = (float)servo_para_structure.position_kp * 60 / ENCODER_PERCIRCLE;
#endif
    servo_para_structure.rc_control = 1;
    servo_para_structure.index = (float)can_recieved_data[PARA_POSITION_KP] / 100.0;
  }
  else if (can_para_cmd == PARA_SERVO_INDEX)
  {
    servo_para_structure.rc_control = 1;
    servo_para_structure.index = (float)can_recieved_data[can_para_cmd] / 100.0;
  }
  else if ((can_para_cmd >= PARA_SEND_SN_0_1) && (can_para_cmd <= PARA_SEND_SN_12_13))
  {
    recieved_board_sn[(can_para_cmd - PARA_SEND_SN_0_1) * 2] = CAN1_RxMessage.Data[2];
    recieved_board_sn[(can_para_cmd - PARA_SEND_SN_0_1) * 2 + 1] = CAN1_RxMessage.Data[3];
  }
  else if (can_para_cmd == PARA_FLASH_SN)
  {
    State = STOP;
    pwm_all_off();
    for (u8 i = 0; i < 14; i++)
    {
      board_sn[i] = recieved_board_sn[i];
    }
    // version_sn_init();
    sys_state.bit.write_memory_flag = 2;
  }
  else if (can_para_cmd == PARA_SET_ZERO)
  {
    State = STOP;
    sys_state.bit.joint_brake_flag = 1;
    JOINT_BRAKE_ON();
    pwm_all_off();
    read_memory();
    icmu_offset += stPosLoop.joint_encoder - encoder16_cmd_dir * (u16)(CAN1_RxMessage.Data[2] + (CAN1_RxMessage.Data[3] << 8));
    sys_state.bit.write_memory_flag = 4;
  }
  else if (can_para_cmd == PARA_SET_ICMU_OFFSET)
  {
    State = STOP;
    sys_state.bit.joint_brake_flag = 1;
    JOINT_BRAKE_ON();
    pwm_all_off();
    read_memory();
    icmu_offset = CAN1_RxMessage.Data[2] + (CAN1_RxMessage.Data[3] << 8);
    sys_state.bit.write_memory_flag = 4;
  }
  else if (can_para_cmd == PARA_EXCUTE_APP)
  {
    if (can_recieved_data[can_para_cmd] == 0x00FB)
      CAN_BOOT_JumpToApplication(APPB_START_ADDR);
    else if (can_recieved_data[can_para_cmd] == 0x00FC)
      CAN_BOOT_JumpToApplication(APPC_START_ADDR);
  }
#endif
}

void motor_start(void)
{
  if (State == IDLE)
  {
    ics_init_count = 0;
    State = INIT;
    can_work_mode = SPEED_LOOP;
    work_mode = SPEED_LOOP;
    ;
    can_speed_cmd = 0;
    foc_speed_cmd = 0;
  }
  else if (joint_stop_delay > 0)
  {
    joint_stop_delay = 0;
    can_work_mode = SPEED_LOOP;
    work_mode = SPEED_LOOP;
    can_speed_cmd = 0;
    foc_speed_cmd = 0;
  }
}

void motor_stop(void)
{
  if ((State == RUN) || (State == INIT))
  {
    if ((spd_dif_motor < 328) && (spd_dif_motor > -328)) // 1��0.5Ȧ
    {
      joint_stop_delay = 16000;
      joint_stop_iq = iq_filter; // stTrqLoop.fIq;
      joint_stop_iq_save = joint_stop_iq;
    }
    else
    {
      joint_stop_delay = 1;
      joint_stop_iq = 0;
      joint_stop_iq_save = joint_stop_iq;
    }
  }
}

void brake_release_init(void)
{
  sys_state.bit.brake_release_flag = 1;
  sys_state.bit.joint_brake_flag = 0;
  joint_brake_count = 500;
  brake_release_count = 0;
  joint_brake_l2_count = 0;
}

#ifdef SERVO_TEST
void DACConfig(void)
{
  // 输出电压计算公式�?/span>
  // Vout = VREF×DOR/4095 = 参考电压×DAC数据寄存器�?4095

  GPIO_InitTypeDef GPIO_InitStruct;
  DAC_InitTypeDef DAC_InitStructure;

  GPIO_InitStruct.GPIO_Pin = GPIO_Pin_4 | GPIO_Pin_5;
  GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AN;
  GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStruct.GPIO_PuPd = GPIO_PuPd_NOPULL;
  GPIO_InitStruct.GPIO_Speed = GPIO_Speed_100MHz;
  GPIO_Init(GPIOA, &GPIO_InitStruct);

  // DAC Periph clock enable
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_DAC, ENABLE);

  // DAC channel 1 Configuration
  DAC_InitStructure.DAC_Trigger = DAC_Trigger_Software;
  DAC_InitStructure.DAC_WaveGeneration = DAC_WaveGeneration_None;
  DAC_InitStructure.DAC_OutputBuffer = DAC_OutputBuffer_Enable;
  DAC_InitStructure.DAC_LFSRUnmask_TriangleAmplitude = DAC_LFSRUnmask_Bit0;
  DAC_Init(DAC_Channel_1, &DAC_InitStructure);

  // Enable DAC Channel1
  DAC_Cmd(DAC_Channel_1, ENABLE);

  // DAC channel 2 Configuration
  DAC_InitStructure.DAC_Trigger = DAC_Trigger_Software;
  DAC_InitStructure.DAC_WaveGeneration = DAC_WaveGeneration_None;
  DAC_InitStructure.DAC_OutputBuffer = DAC_OutputBuffer_Enable;
  DAC_InitStructure.DAC_LFSRUnmask_TriangleAmplitude = DAC_LFSRUnmask_Bit0;
  DAC_Init(DAC_Channel_2, &DAC_InitStructure);

  // Enable DAC Channel1
  DAC_Cmd(DAC_Channel_2, ENABLE);
}
#endif

void IWDG_Config(uint8_t prv, uint16_t rlv)
{
  // ʹ�� Ԥ��Ƶ�Ĵ���PR����װ�ؼĴ���RLR��д
  IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);

  // ����Ԥ��Ƶ��ֵ
  IWDG_SetPrescaler(prv);

  // ������װ�ؼĴ���ֵ
  IWDG_SetReload(rlv);

  // ����װ�ؼĴ�����ֵ�ŵ���������
  IWDG_ReloadCounter();

  // ʹ�� IWDG
  IWDG_Enable();
}

void TIM_encoder_interface_ini(void)
{
  TIM_TimeBaseInitTypeDef TIM_HALLTimeBaseInitStructure;
  TIM_ICInitTypeDef TIM_HALLICInitStructure;
  NVIC_InitTypeDef NVIC_InitStructure;
  GPIO_InitTypeDef GPIO_InitStructure;

  /* TIM5 clock source enable */
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5, ENABLE);
  /* Enable GPIOA, clock */
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);

  /* Configure PA.00,01 ,02 as Hall sensors input */
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1; //|GPIO_Pin_8;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_Init(GPIOA, &GPIO_InitStructure);

  GPIO_PinAFConfig(GPIOA, GPIO_PinSource0, GPIO_AF_TIM5);
  GPIO_PinAFConfig(GPIOA, GPIO_PinSource1, GPIO_AF_TIM5);

  //  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;
  //  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
  //  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
  //  GPIO_Init(GPIOC, &GPIO_InitStructure);

  // Timer configuration in Clear on capture mode
  TIM_DeInit(TIM5);

  TIM_TimeBaseStructInit(&TIM_HALLTimeBaseInitStructure);
  // Set full 16-bit working range
  TIM_HALLTimeBaseInitStructure.TIM_Period = TIM_ENCODER_PERIOD; // 880*4-1;
  TIM_HALLTimeBaseInitStructure.TIM_Prescaler = 0;
  TIM_HALLTimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
  TIM_HALLTimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
  TIM_TimeBaseInit(TIM5, &TIM_HALLTimeBaseInitStructure);

  TIM_EncoderInterfaceConfig(TIM5, TIM_EncoderMode_TI12, TIM_ICPolarity_BothEdge, TIM_ICPolarity_BothEdge); // ʹ�ñ�����ģʽ3�������½�������
  // TIM_EncoderInterfaceConfig(TIM5, TIM_EncoderMode_TI1, TIM_ICPolarity_Rising ,TIM_ICPolarity_Rising);

  TIM_ICStructInit(&TIM_HALLICInitStructure);

  TIM_HALLICInitStructure.TIM_ICFilter = 0; // ѡ������Ƚ��˲���
  TIM_HALLICInitStructure.TIM_ICPolarity = TIM_ICPolarity_Rising;
  TIM_HALLICInitStructure.TIM_Channel = TIM_Channel_1;
  TIM_ICInit(TIM5, &TIM_HALLICInitStructure); // ��TIM_ICInitStructure�е�ָ��������ʼ��TIM3

  TIM_HALLICInitStructure.TIM_Channel = TIM_Channel_2;
  TIM_ICInit(TIM5, &TIM_HALLICInitStructure); // ��TIM_ICInitStructure�е�ָ��������ʼ��TIM3

  NVIC_InitStructure.NVIC_IRQChannel = TIM5_IRQn;
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
  NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
  NVIC_Init(&NVIC_InitStructure);
  TIM_ClearFlag(TIM5, TIM_FLAG_Update);      // ���TIM3�ĸ��±�־λ
  TIM_ITConfig(TIM5, TIM_IT_Update, ENABLE); // ʹ���ж�

  //  TIM_ARRPreloadConfig(TIM4, ENABLE);//ʹ��Ԥװ��
  //  TIM_ClearFlag(TIM3, TIM_FLAG_Update);//���TIM3�ĸ��±�־λ
  //  TIM_ITConfig(TIM3, TIM_IT_Update, ENABLE);//���и����ж�
  // Reset counter
  TIM_SetCounter(TIM5, 0);

  TIM_Cmd(TIM5, ENABLE); // ����TIM3��ʱ��
}

void flash_write_disable(u32 wpr_sector)
{
  SectorsWRPStatus = FLASH_OB_GetWRP() & wpr_sector; // 0x00 设置成功
  yyz_ob_t[0] = 999;
  if (SectorsWRPStatus != 0x00)
  {
    yyz_ob_t[0] = 321;
    FLASH_OB_Unlock();
    FLASH_OB_WRPConfig(wpr_sector, ENABLE);
    FLASH_OB_Launch();
    FLASH_OB_Lock();
  }
}

void flash_write_enable(u32 wpr_sector)
{
  FLASH_OB_Unlock();
  FLASH_OB_WRPConfig(wpr_sector, DISABLE);
  FLASH_OB_Launch();
  SectorsWRPStatus = FLASH_OB_GetWRP() & wpr_sector;
  FLASH_OB_Lock();
}

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
