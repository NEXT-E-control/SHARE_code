#include "string.h"
#include "stdlib.h"
#include "bsp_uart.h"
#include "control_logic.h"
#include "remote_control.h"
#include "imu.h"

#define OneByteDelay 2

#define PackHeaderLen 7
#define PIDSeBuffLen 12


uint8_t Command_Re_Buff[CommandReBuffLen];//串口控制命令接收缓存
uint8_t command_se_buff[CommandSeBuffLen];//串口控制命令发送缓存
uint8_t Command_Ch_Buff[CommandCsReBuffLen];//串口底盘数据接收缓存

//uint8_t cs_command_se_buff[PackHeaderLen + ChassisSeBuffLen];//7+8
uint8_t pid_command_se_buff[PackHeaderLen + PIDSeBuffLen];//7+12
//uint8_t at_cs_se_buff[PackHeaderLen + ATCSSeBuffLen];//7+3

uint8_t command_se_len[CommandNum] = {0};
uint8_t vcan_buff[10];
uint8_t command_data_len = 0;

void ControlPack(uint8_t *point, uint32_t uart_value);

extern DMA_HandleTypeDef hdma_usart1_rx;

// test function
//int u32tempdat = -13464;
//uint32_t uint1 = 344564;
//float floatempdat = 3.1415926535;
//UsartSendString(&huart2, "usart send byte data: \r\n");
//UsartSendByte(&huart2, 0x63);
//UsartSendString(&huart2, "\r\nusart send str len10 data: \r\n");
//UsartSendStrLength(&huart2, buf, 10);
//UsartSendString(&huart2, "\r\nusart send str data: \r\n");
//UsartSendString(&huart2, buf);
//UsartSendString(&huart2, "\r\nusart send int data: \r\n");
//UsartSendIntdata(&huart2, u32tempdat);
//UsartSendString(&huart2, "\r\nusart send uint data: \r\n");
//UsartSendData(&huart2, uint1);
//UsartSendString(&huart2, "\r\nusart send float data: \r\n");
//UsartSendFloatdat(&huart2, floatempdat);
//UsartSendString(&huart2, "\r\n");

void BSP_UART_IRQHandler(UART_HandleTypeDef *huart)
{
  uint32_t cr1its;
  uint32_t rx_len;
  if(huart->Instance == USART1)
  {
    if(huart->Instance->SR & UART_FLAG_RXNE)//接收到数据
    {
      __HAL_UART_CLEAR_PEFLAG(huart);
    }
    else if(huart->Instance->SR & UART_FLAG_IDLE)
    {
      static uint16_t this_time_rx_len = 0;

      __HAL_UART_CLEAR_PEFLAG(huart);
      //disable DMA
      //失效DMA
      __HAL_DMA_DISABLE(huart->hdmarx);
      //get receive data length, length = set_data_length - remain_length
      //获取接收数据长度,长度 = 设定长度 - 剩余长度
      this_time_rx_len = huart->RxXferSize - huart->hdmarx->Instance->NDTR;
      //reset set_data_lenght
      //重新设定数据长度
      huart->hdmarx->Instance->NDTR = 36;

      if ((huart->hdmarx->Instance->CR & DMA_SxCR_CT) == RESET)
      {
        //set memory buffer 1
        //设定缓冲区1
        huart->hdmarx->Instance->CR |= DMA_SxCR_CT;
        //enable DMA
        //使能DMA
        __HAL_DMA_ENABLE(huart->hdmarx);
        if(this_time_rx_len == 18)
        {
          LoadRCData(0);
        }
      }
      else
      {
        //设定缓冲区2
        DMA1_Stream1->CR &= ~(DMA_SxCR_CT);
        //enable DMA
        //使能DMA
        __HAL_DMA_ENABLE(huart->hdmarx);
        if(this_time_rx_len == 18)
        {
          LoadRCData(1);
        }
      }
    }
  }
  else if(( __HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE) != RESET)) //idle标志被置位
  {
    __HAL_UART_CLEAR_IDLEFLAG(huart); //清除标志位
    cr1its = huart->Instance->SR;   //清除状态寄存器SR（F0的HAL库USART_TypeDef结构体中名字为ISR：USART Interrupt and status register），读取SR可以清楚该寄存器
    cr1its = huart->Instance->DR; //读取数据寄存器中的数据,读取DR（F0中为RDR：USART Receive Data register）
    HAL_UART_DMAStop(huart);

    cr1its = huart->hdmarx->Instance->NDTR;  //获取DMA中未传输的数据个数，NDTR寄存器分析见下面
    rx_len = huart->RxXferSize - cr1its;  //总计数减去未传输的数据个数，得到已经接收的数据个数

    if(huart->Instance == USART6)//视觉系统 10ms
    {
      ControlPack(Command_Re_Buff, rx_len);
    }
    else if(huart->Instance == UART8)//底盘 10ms
    {
      ControlPack(Command_Ch_Buff, rx_len);
    }
    else if(huart->Instance == USART1)//DBUS 14ms间隔 DMA接收
    {
      //LoadRCData();
      //HAL_GPIO_TogglePin(DBUG_IO_GPIO_Port, DBUG_IO_Pin);
    }
    /*
    		if(__HAL_UART_GET_FLAG(huart, UART_FLAG_RXNE) != RESET) //接收到数据
      {
        __HAL_UART_CLEAR_PEFLAG(huart);
      }
    	else
    		*/
    HAL_UART_Receive_DMA(huart, huart->pRxBuffPtr, huart->RxXferSize);
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if(huart->Instance == UART7)
  {
    PacketDecode();
  }

}

// 0 AE 1 EA 2 LEN_L 3 LEN_H 4 CMD DATA -2 EF -1 FE -0 \0
void ControlPack(uint8_t *point, uint32_t length)
{
  uint16_t i, command_length = 0;
  if(length > 7)
  {
    for(i = 0; i < length; i++)
    {
      if((point[i] == 0XAE ) && (point[i + 1] == 0XEA)) //找到包头
      {
        i = i + 2;
        command_length = point[i] | point[i + 1] << 8;
        i = i + 3;
        if(command_length > 0 && command_length < length
            && point[i + command_length] == 0xEF
            && point[i + 1 + command_length] == 0xFE
          )
        {
          DJIMotorWriteDataInBuff(point, i - 1);
          i = i + 1 + command_length;
        }
      }
    }
  }
}

uint8_t * GetCMDPoint(enum UART_CMD cmd, uint8_t * len)
{
  uint8_t * command_se_buff;
  switch(cmd)
  {
  case SET_PID:
    command_se_buff = pid_command_se_buff;
    *len = sizeof(pid_command_se_buff);
    break;
  /*case SET_RPM:
    command_se_buff = cs_command_se_buff;
    *len = sizeof(cs_command_se_buff);
    break;*/
  default:
    *len = 0;
    break;
  }
  return command_se_buff;
}

uint8_t * GetCMDID(enum UART_CMD cmd, uint8_t * id)
{
  uint8_t * command_se_buff, len;
  command_se_buff = GetCMDPoint(cmd, &len);
  if(len != 0)
  {
    switch(cmd)
    {
    case SET_PID:
      *id = 1;
      break;
    case SET_RPM:
      *id = 2;
      break;
    default:
      *id = 0;
      break;
    }
  }
  else
  {
    *id = 0;
  }

  return command_se_buff;
}

uint8_t * GetCMDPointByID(uint8_t id)
{
  uint8_t * command_se_buff;
  switch(id)
  {
  case 0:
    command_se_buff = pid_command_se_buff;
    break;
  /*case 1:
    command_se_buff = cs_command_se_buff;
    break;*/
  default:
    break;
  }
  return command_se_buff;
}

void SetPackgeHeader(enum UART_CMD cmd, uint16_t length)
{
  uint8_t * command_se_buff, len;
  command_se_buff = GetCMDPoint(cmd, &len);
  if(len != 0)
  {
    memset(command_se_buff, 0, len);

    command_se_buff[0] = 0xAE;
    command_se_buff[1] = 0xEA;

    command_se_buff[2] = length;
    command_se_buff[3] = length >> 8;

    command_se_buff[4] = cmd;
  }
}

void SetPackgeEnd(enum UART_CMD cmd, uint8_t i)
{
  uint8_t * command_se_buff, id;
  command_se_buff = GetCMDID(cmd, &id);
  if(id != 0)
  {
    command_se_buff[i++] = 0xEF;
    command_se_buff[i++] = 0xFE;
    command_se_len[id - 1] = i;
  }
}

/*void SetChasissSpeed(int16_t v1, int16_t v2, int16_t v3, int16_t v4)
{
  uint8_t i = 5;
  SetPackgeHeader(SET_RPM, ChassisSeBuffLen);

  memcpy(&cs_command_se_buff[i], &v1, 2);
  i += 2;
  memcpy(&cs_command_se_buff[i], &v2, 2);
  i += 2;
  memcpy(&cs_command_se_buff[i], &v3, 2);
  i += 2;
  memcpy(&cs_command_se_buff[i], &v4, 2);
  i += 2;

  SetPackgeEnd(SET_RPM, i);
}*/

void SetChassissPID(float kp, float ki, float kd, uint8_t motor_id)
{
  uint8_t i = 5;
  SetPackgeHeader(SET_PID, PIDSeBuffLen);

  memcpy(&pid_command_se_buff[i], &kp, 4);
  i += 4;
  memcpy(&pid_command_se_buff[i], &ki, 4);
  i += 4;
  memcpy(&pid_command_se_buff[i], &kd, 4);
  pid_command_se_buff[i++] = motor_id;

  SetPackgeEnd(SET_PID, i);
}

/*void ControlAutoChassis(uint8_t action, uint16_t data)
{
  uint8_t i = 5;
  SetPackgeHeader(AUTO_CHASISS_CONTROL, ATCSSeBuffLen);

  memcpy(&at_cs_se_buff[i], &action, 1);
  i += 1;
  memcpy(&at_cs_se_buff[i], &data, 2);
  i += 2;

  SetPackgeEnd(AUTO_CHASISS_CONTROL, i);
}*/

void LoadCommandDataToBuff(void)
{
  /*uint8_t i = 0, *data_point;
  command_data_len = 0;
  for(i = 0; i < CommandNum; i++)
  {
    if(command_se_len[i] != 0)
    {
      data_point = GetCMDPointByID(i);
      memcpy(&command_se_buff[command_data_len], data_point, command_se_len[i]);
      command_data_len = command_data_len + command_se_len[i];
      command_se_len[i] = 0;
    }
  }*/
}

void SendControlMsg()
{
  //HAL_GPIO_TogglePin(DBUG_IO_GPIO_Port, DBUG_IO_Pin);
  /*LoadCommandDataToBuff();
  if(command_data_len != 0)
  {
    HAL_UART_Transmit_DMA(CSCommandUART, (uint8_t*)command_se_buff, command_data_len);
  }*/
}

void vcan_sendware(void *wareaddr, uint16_t waresize)
{
  uint16_t size = 2;
#define CMD_WARE     3
  //HAL_UART_DMAStop(&huart3);
  vcan_buff[0] = CMD_WARE; //串口调试 使用的前命令
  vcan_buff[1] = ~CMD_WARE;
  size += waresize;
  vcan_buff[size] = ~CMD_WARE;//串口调试 使用的后命令
  vcan_buff[size + 1] = CMD_WARE;
  size += 2;
  memcpy(&vcan_buff[2], wareaddr, waresize);

  //HAL_UART_Transmit_DMA(&huart3, (uint8_t*)&vcan_buff[0], size);//huart6
  //HAL_UART_Transmit_DMA(&huart3, (uint8_t*)vcan_buff, data_tmp);
}

HAL_StatusTypeDef BSP_UART_Enable_IDLE_DMA_Receive(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size)
{
  __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);
  return HAL_UART_Receive_DMA(huart, pData, Size);
}

/*****************  发送一个字符 **********************/
void UsartSendByte(UART_HandleTypeDef * huart, uint8_t ch)
{
  HAL_UART_Transmit(huart, &ch, 1, OneByteDelay);
}

///*****************  指定长度的发送字符串 **********************/
void UsartSendStrLength(UART_HandleTypeDef * huart, uint8_t *str, uint32_t strlen)
{
  HAL_UART_Transmit(huart, str, strlen, strlen * OneByteDelay);
}

/*****************  发送字符串 **********************/
void UsartSendString(UART_HandleTypeDef * huart, uint8_t *buf)
{
  uint32_t strlen = 0;
  for(strlen = 0; strlen < 10000; strlen++)
  {
    if(buf[strlen] == '\0')
    {
      break;
    }
  }
  if(strlen > 0 && strlen != 10000)
  {
    HAL_UART_Transmit(huart, buf, strlen, strlen * OneByteDelay);
  }

}

/***********  带符号整形数据发送函数 ***************/
void UsartSendIntdata(UART_HandleTypeDef * huart, int32_t s32tempdat) //USART1~UART5   u32tempdat：-2147483648~2147483647
{
  uint8_t temp[11], i;
  uint32_t gg;
  if(s32tempdat < 0)
  {
    s32tempdat = s32tempdat * (-1);
    UsartSendByte(huart, '-');

  }
  gg = s32tempdat;
  temp[0] = '\0'; //为了符合字符串输出函数结束符
  i = 1;
  while((gg / 10) != 0)
  {
    temp[i] = gg % 10 + 48;
    gg = gg / 10;
    i++;
  }
  temp[i] = gg % 10 + 48; //ASCALL character code conversion

  for(; i > 0; i--)
  {
    UsartSendByte(huart, temp[i]);
  }
}

/***********  无符号整形数据发送函数  ***************/
void UsartSendData(UART_HandleTypeDef * huart, uint32_t u32tempdat) //USART1~UART5   u32tempdat：0~4294967296
{
  uint8_t temp[11], i;
  uint32_t gg;
  gg = u32tempdat;
  temp[0] = '\0'; //为了符合字符串输出函数结束符
  i = 1;
  while((gg / 10) != 0)
  {
    temp[i] = gg % 10 + 48;
    gg = gg / 10;
    i++;
  }
  temp[i] = gg % 10 + 48; //ASCALL character code conversion

  for(; i > 0; i--)
  {
    UsartSendByte(huart, temp[i]);
  }
}
/*******  浮点数据发送函数 精确到小数点后三位 ********/
void UsartSendFloatdat(UART_HandleTypeDef * huart, float floatempdat)
{
  int m, n;
  float R;
  uint8_t chartemp[5];
  R = floatempdat;
  m = R / 1;
  n = (R - m) * 1000;
  if(n < 0) n = -n;

  UsartSendIntdata(huart, m);
  UsartSendByte (huart, '.');
  chartemp[0] = n / 100 + 48;
  chartemp[1] = n / 10 % 10 + 48;
  chartemp[2] = n % 10 + 48;
  chartemp[3] = ' ';
  chartemp[4] = '\0';
  UsartSendString(huart, chartemp);
}

#ifdef ActiveCPURunTimeCollect
uint8_t CPU_RunInfo[400];
void PrintCPUstatus()
{
  memset(CPU_RunInfo, 0, 400); //信息缓冲区清零
  vTaskList((char *)&CPU_RunInfo); //获取任务运行时间信息
  UsartSendString(DebugUART, "---------------------------------------------\r\n");
  UsartSendString(DebugUART, "任务名 任务状态 优先级 剩余栈 任务序号\r\n");
  UsartSendString(DebugUART, CPU_RunInfo);
  UsartSendString(DebugUART, "---------------------------------------------\r\n");
  memset(CPU_RunInfo, 0, 400); //信息缓冲区清零
  vTaskGetRunTimeStats((char *)&CPU_RunInfo);
  UsartSendString(DebugUART, "任务名 运行计数 使用率\r\n");
  UsartSendString(DebugUART, CPU_RunInfo);
  UsartSendString(DebugUART, "---------------------------------------------\r\n\n");
}
#endif

