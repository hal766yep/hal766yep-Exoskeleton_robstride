#include "RobStride.h"
#include "string.h"
#include "main.h"
#include <iostream>
#include "usart.h"
#include "RobStride.h"
#include <vector>
#include <cstdint>
#include <algorithm> // std::search
#include <array>	 // std::array
#define P_MIN -12.5f
#define P_MAX 12.5f
#define V_MIN -44.0f
#define V_MAX 44.0f
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 5.0f
#define T_MIN -17.0f
#define T_MAX 17.0f

uint32_t Mailbox; // 定义邮箱变量

/*******************************************************************************
 * @功能     		: RobStride电机实例化的构造函数
 * @参数         : CAN ID
 * @返回值 			: void
 * @概述  				: 初始化电机ID。
 *******************************************************************************/
RobStride_Motor::RobStride_Motor(uint8_t CAN_Id, bool MIT_mode)
{
	CAN_ID = CAN_Id;
	Master_CAN_ID = 0xFD;
	Motor_Set_All.set_motor_mode = move_control_mode;
	MIT_Mode = MIT_mode;
	MIT_Type = operationControl;
}
RobStride_Motor::RobStride_Motor(float (*Offset_MotoFunc)(float Motor_Tar), uint8_t CAN_Id, bool MIT_mode)
{
	CAN_ID = CAN_Id;
	Master_CAN_ID = 0xFD;
	Motor_Set_All.set_motor_mode = move_control_mode;
	Motor_Offset_MotoFunc = Offset_MotoFunc;
	MIT_Mode = MIT_mode;
	MIT_Type = operationControl;
}
/*******************************************************************************
 * @功能     		: uint16_t型转float型浮点数
 * @参数1        : 需要转换的值
 * @参数2        : x的最小值
 * @参数3        : x的最大值
 * @参数4        : 需要转换的进制数
 * @返回值 			: 十进制的float型浮点数
 * @概述  				: None
 *******************************************************************************/
float uint16_to_float(uint16_t x, float x_min, float x_max, int bits)
{
	uint32_t span = (1 << bits) - 1;
	x &= span;
	float offset = x_max - x_min;
	return offset * x / span + x_min;
}
/*******************************************************************************
 * @功能     		: float浮点数转int型
 * @参数1        : 需要转换的值
 * @参数2        : x的最小值
 * @参数3        : x的最大值
 * @参数4        : 需要转换的进制数
 * @返回值 			: 十进制的int型整数
 * @概述  				: None
 *******************************************************************************/
int float_to_uint(float x, float x_min, float x_max, int bits)
{
	float span = x_max - x_min;
	float offset = x_min;
	if (x > x_max)
		x = x_max;
	else if (x < x_min)
		x = x_min;
	return (int)((x - offset) * ((float)((1 << bits) - 1)) / span);
}
/*******************************************************************************
 * @功能     		: uint8_t数组转float浮点数
 * @参数        	: 需要转换的数组
 * @返回值 			: 十进制的float型浮点数
 * @概述  				: None
 *******************************************************************************/
float Byte_to_float(uint8_t *bytedata)
{
	uint32_t data = bytedata[7] << 24 | bytedata[6] << 16 | bytedata[5] << 8 | bytedata[4];
	float data_float = *(float *)(&data);
	return data_float;
}
/*******************************************************************************
 * @功能     	: MIT错位码 转换至 私有模式错位码
 * @参数        	: MIT错位码
 * @返回值 		: uint8_t
 * @概述  		: None
 *******************************************************************************/
uint8_t mapFaults(uint16_t fault16)
{
	uint8_t fault8 = 0;

	if (fault16 & (1 << 14))
		fault8 |= (1 << 4); // 过载故障
	if (fault16 & (1 << 7))
		fault8 |= (1 << 5); // 未标定
	if (fault16 & (1 << 3))
		fault8 |= (1 << 3); // 磁编码故障
	if (fault16 & (1 << 2))
		fault8 |= (1 << 0); // 欠压故障
	if (fault16 & (1 << 1))
		fault8 |= (1 << 1); // 驱动故障
	if (fault16 & (1 << 0))
		fault8 |= (1 << 2); // 过温

	return fault8;
}
// int count_num = 0 ;
/*******************************************************************************
 * @功能     	: 接收处理函数		（通信类型2 17应答帧 0应答帧）
 * @参数1        : 接收到的数据
 * @参数2        : 接收到的CANID
 * @返回值 		: None
 * @概述  		: drw只有通过通信17发送以后才有值
 *******************************************************************************/
void RobStride_Motor::RobStride_Motor_Analysis(uint8_t *DataFrame, uint32_t ID_ExtId)
{
	if (MIT_Mode)
	{
		if ((ID_ExtId & 0xFF) == 0XFD)
		{
			if (DataFrame[3] == 0x00 && DataFrame[4] == 0x00 && DataFrame[5] == 0x00 && DataFrame[6] == 0x00 && DataFrame[7] == 0x00)
			{
				uint16_t fault16 = 0;
				memcpy(&fault16, &DataFrame[1], 2);
				error_code = mapFaults(fault16);
			}
			else
			{
				Pos_Info.Angle = uint16_to_float((DataFrame[1] << 8) | (DataFrame[2]), P_MIN, P_MAX, 16);
				Pos_Info.Speed = uint16_to_float((DataFrame[3] << 4) | (DataFrame[4] >> 4), V_MIN, V_MAX, 12);
				Pos_Info.Torque = uint16_to_float((DataFrame[4] << 8) | (DataFrame[5]), T_MIN, T_MAX, 12);
				Pos_Info.Temp = ((DataFrame[6] << 8) | DataFrame[7]) * 0.1;
			}
		}
		else
		{
			memcpy(&Unique_ID, DataFrame, 8);
		}
	}
	else
	{
		printf("CAN_ID = %u\n", uint8_t((ID_ExtId & 0xFF00) >> 8));
		printf("ID_ExtId = %u\n", ID_ExtId);
		if (uint8_t((ID_ExtId & 0xFF00) >> 8) == CAN_ID)
		{
			if (int((ID_ExtId & 0x3F000000) >> 24) == 2)
			{
				// Pos_Info.Angle = uint16_to_float(DataFrame[0] << 8 | DataFrame[1], P_MIN, P_MAX, 16);
				// Pos_Info.Speed = uint16_to_float(DataFrame[2] << 8 | DataFrame[3], V_MIN, V_MAX, 16);
				// Pos_Info.Torque = uint16_to_float(DataFrame[4] << 8 | DataFrame[5], T_MIN, T_MAX, 16);
				// Pos_Info.Temp = (DataFrame[6] << 8 | DataFrame[7]) * 0.1;
				// error_code = uint8_t((ID_ExtId & 0x3F0000) >> 16);
				// Pos_Info.pattern = uint8_t((ID_ExtId & 0xC00000) >> 22);
				Pos_Info.Angle = uint16_to_float(DataFrame[0] << 8 | DataFrame[1], P_MIN, P_MAX, 16);
				printf("Angle = %f\n", Pos_Info.Angle);

				Pos_Info.Speed = uint16_to_float(DataFrame[2] << 8 | DataFrame[3], V_MIN, V_MAX, 16);
				printf("Speed = %f\n", Pos_Info.Speed);

				Pos_Info.Torque = uint16_to_float(DataFrame[4] << 8 | DataFrame[5], T_MIN, T_MAX, 16);
				printf("Torque = %f\n", Pos_Info.Torque);

				Pos_Info.Temp = (DataFrame[6] << 8 | DataFrame[7]) * 0.1;
				printf("Temp = %f\n", Pos_Info.Temp);

				error_code = uint8_t((ID_ExtId & 0x3F0000) >> 16);
				printf("error_code = %u\n", error_code);

				Pos_Info.pattern = uint8_t((ID_ExtId & 0xC00000) >> 22);
				printf("pattern = %u\n", Pos_Info.pattern);
			}
			else if (int((ID_ExtId & 0x3F000000) >> 24) == 17)
			{
				for (int index_num = 0; index_num <= 13; index_num++)
				{
					if ((DataFrame[1] << 8 | DataFrame[0]) == Index_List[index_num])
					{
						switch (index_num)
						{
						case 0:
							drw.run_mode.data = uint8_t(DataFrame[4]);
							printf("run_mode = %f\n", drw.run_mode.data);
							break;

						case 1:
							drw.iq_ref.data = Byte_to_float(DataFrame);
							printf("iq_ref = %f\n", drw.iq_ref.data);
							break;

						case 2:
							drw.spd_ref.data = Byte_to_float(DataFrame);
							printf("spd_ref = %f\n", drw.spd_ref.data);
							break;

						case 3:
							drw.imit_torque.data = Byte_to_float(DataFrame);
							printf("imit_torque = %f\n", drw.imit_torque.data);
							break;

						case 4:
							drw.cur_kp.data = Byte_to_float(DataFrame);
							printf("cur_kp = %f\n", drw.cur_kp.data);
							break;

						case 5:
							drw.cur_ki.data = Byte_to_float(DataFrame);
							printf("cur_ki = %f\n", drw.cur_ki.data);
							break;

						case 6:
							drw.cur_filt_gain.data = Byte_to_float(DataFrame);
							printf("cur_filt_gain = %f\n", drw.cur_filt_gain.data);
							break;

						case 7:
							drw.loc_ref.data = Byte_to_float(DataFrame);
							printf("loc_ref = %f\n", drw.loc_ref.data);
							break;

						case 8:
							drw.limit_spd.data = Byte_to_float(DataFrame);
							printf("limit_spd = %f\n", drw.limit_spd.data);
							break;

						case 9:
							drw.limit_cur.data = Byte_to_float(DataFrame);
							printf("limit_cur = %f\n", drw.limit_cur.data);
							break;

						case 10:
							drw.mechPos.data = Byte_to_float(DataFrame);
							printf("mechPos = %f\n", drw.mechPos.data);
							break;

						case 11:
							drw.iqf.data = Byte_to_float(DataFrame);
							printf("iqf = %f\n", drw.iqf.data);
							break;

						case 12:
							drw.mechVel.data = Byte_to_float(DataFrame);
							printf("mechVel = %f\n", drw.mechVel.data);
							break;

						case 13:
							drw.VBUS.data = Byte_to_float(DataFrame);
							printf("VBUS = %f\n", drw.VBUS.data);
							break;
						}
					}
				}
			}
			else if ((uint8_t)((ID_ExtId & 0xFF)) == 0xFE)
			{
				CAN_ID = uint8_t((ID_ExtId & 0xFF00) >> 8);
				memcpy(&Unique_ID, DataFrame, 8);
			}
		}
	}
}
/*******************************************************************************
 * @功能     		: RobStride电机获取设备ID和MCU（通信类型0）
 * @参数         : None
 * @返回值 			: void
 * @概述  				: None
 *******************************************************************************/
void RobStride_Motor::RobStride_Get_CAN_ID()
{
	uint8_t txdata[8] = {0};	   // 发送数据
	CAN_TxHeaderTypeDef TxMessage; // 发送邮箱
	TxMessage.IDE = CAN_ID_EXT;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.ExtId = Communication_Type_Get_ID << 24 | Master_CAN_ID << 8 | CAN_ID;
	HAL_CAN_AddTxMessage(&TxMessage, txdata, &Mailbox); // 发送CAN消息
}
/*******************************************************************************
 * @功能     		: RobStride电机运控模式  （通信类型1）
 * @参数1        : 力矩（-4Nm~4Nm）
 * @参数2        : 目标角度(-4π~4π)
 * @参数3        : 目标角速度(-30rad/s~30rad/s)
 * @参数4        : Kp(0.0~500.0)
 * @参数5        : Kp(0.0~5.0)
 * @返回值 			: void
 * @概述  				: None
 *******************************************************************************/
void RobStride_Motor::RobStride_Motor_move_control(float Torque, float Angle, float Speed, float Kp, float Kd)
{
	uint8_t txdata[8] = {0};	   // 发送数据
	CAN_TxHeaderTypeDef TxMessage; // 发送邮箱
	Motor_Set_All.set_Torque = Torque;
	Motor_Set_All.set_angle = Angle;
	Motor_Set_All.set_speed = Speed;
	Motor_Set_All.set_Kp = Kp;
	Motor_Set_All.set_Kd = Kd;
	if (drw.run_mode.data != 0)
	{
		Set_RobStride_Motor_parameter(0X7005, move_control_mode, Set_mode); // 设置电机模式
		Get_RobStride_Motor_parameter(0x7005);
		Enable_Motor();
		Motor_Set_All.set_motor_mode = move_control_mode;
	}
	if (Pos_Info.pattern != 2)
	{
		Enable_Motor();
	}
	TxMessage.IDE = CAN_ID_EXT;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.ExtId = Communication_Type_MotionControl << 24 | float_to_uint(Motor_Set_All.set_Torque, T_MIN, T_MAX, 16) << 8 | CAN_ID;
	txdata[0] = float_to_uint(Motor_Set_All.set_angle, P_MIN, P_MAX, 16) >> 8;
	txdata[1] = float_to_uint(Motor_Set_All.set_angle, P_MIN, P_MAX, 16);
	txdata[2] = float_to_uint(Motor_Set_All.set_speed, V_MIN, V_MAX, 16) >> 8;
	txdata[3] = float_to_uint(Motor_Set_All.set_speed, V_MIN, V_MAX, 16);
	txdata[4] = float_to_uint(Motor_Set_All.set_Kp, KP_MIN, KP_MAX, 16) >> 8;
	txdata[5] = float_to_uint(Motor_Set_All.set_Kp, KP_MIN, KP_MAX, 16);
	txdata[6] = float_to_uint(Motor_Set_All.set_Kd, KD_MIN, KD_MAX, 16) >> 8;
	txdata[7] = float_to_uint(Motor_Set_All.set_Kd, KD_MIN, KD_MAX, 16);
	HAL_CAN_AddTxMessage(&TxMessage, txdata, &Mailbox); // 发送CAN消息
}
// MIT模式使能
void RobStride_Motor::RobStride_Motor_MIT_Enable()
{
	uint8_t txdata[8] = {0};   // 定义发送数据数组
	CAN_TxHeaderTypeDef txMsg; // 发送邮箱
	txMsg.StdId = CAN_ID;
	txMsg.IDE = CAN_ID_STD;
	txMsg.DLC = 8;
	txdata[0] = 0xFF;
	txdata[1] = 0xFF;
	txdata[2] = 0xFF;
	txdata[3] = 0xFF;
	txdata[4] = 0xFF;
	txdata[5] = 0xFF;
	txdata[6] = 0xFF;
	txdata[7] = 0xFC;
	HAL_CAN_AddTxMessage(&txMsg, txdata, &Mailbox);
}

// MIT模式失能
void RobStride_Motor::RobStride_Motor_MIT_Disable()
{
	uint8_t txdata[8] = {0};   // 定义发送数据数组
	CAN_TxHeaderTypeDef txMsg; // 发送邮箱
	txMsg.StdId = CAN_ID;
	txMsg.IDE = CAN_ID_STD;
	txMsg.DLC = 8;
	txdata[0] = 0xFF;
	txdata[1] = 0xFF;
	txdata[2] = 0xFF;
	txdata[3] = 0xFF;
	txdata[4] = 0xFF;
	txdata[5] = 0xFF;
	txdata[6] = 0xFF;
	txdata[7] = 0xFD;
	HAL_CAN_AddTxMessage(&txMsg, txdata, &Mailbox);
}

// MIT模式清除或检查错误
void RobStride_Motor::RobStride_Motor_MIT_ClearOrCheckError(uint8_t F_CMD)
{
	uint8_t txdata[8] = {0};   // 定义发送数据数组
	CAN_TxHeaderTypeDef txMsg; // 发送邮箱
	txMsg.StdId = CAN_ID;	   // 设置标准ID
	txMsg.IDE = CAN_ID_STD;	   // 设置标识符类型
	txMsg.RTR = CAN_RTR_DATA;  // 设置远程传输请求
	txMsg.DLC = 8;			   // 设置数据长度
	txdata[0] = 0xFF;
	txdata[1] = 0xFF;
	txdata[2] = 0xFF;
	txdata[3] = 0xFF;
	txdata[4] = 0xFF;
	txdata[5] = 0xFF;
	txdata[6] = F_CMD;
	txdata[7] = 0xFB;
	HAL_CAN_AddTxMessage(&txMsg, txdata, &Mailbox); // 发送CAN消息
}

// MIT设置电机运行模式
void RobStride_Motor::RobStride_Motor_MIT_SetMotorType(uint8_t F_CMD)
{
	uint8_t txdata[8] = {0};   // 定义发送数据数组
	CAN_TxHeaderTypeDef txMsg; // 发送邮箱
	txMsg.StdId = CAN_ID;	   // 设置标准ID
	txMsg.IDE = CAN_ID_STD;	   // 设置标识符类型
	txMsg.RTR = CAN_RTR_DATA;  // 设置远程传输请求
	txMsg.DLC = 8;			   // 设置数据长度
	txdata[0] = 0xFF;
	txdata[1] = 0xFF;
	txdata[2] = 0xFF;
	txdata[3] = 0xFF;
	txdata[4] = 0xFF;
	txdata[5] = 0xFF;
	txdata[6] = F_CMD;
	txdata[7] = 0xFC;
	HAL_CAN_AddTxMessage(&txMsg, txdata, &Mailbox); // 发送CAN消息
}

// MIT设置电机ID
void RobStride_Motor::RobStride_Motor_MIT_SetMotorId(uint8_t F_CMD)
{
	uint8_t txdata[8] = {0};   // 定义发送数据数组
	CAN_TxHeaderTypeDef txMsg; // 发送邮箱
	txMsg.StdId = CAN_ID;	   // 设置标准ID
	txMsg.IDE = CAN_ID_STD;	   // 设置标识符类型
	txMsg.RTR = CAN_RTR_DATA;  // 设置远程传输请求
	txMsg.DLC = 8;			   // 设置数据长度
	txdata[0] = 0xFF;
	txdata[1] = 0xFF;
	txdata[2] = 0xFF;
	txdata[3] = 0xFF;
	txdata[4] = 0xFF;
	txdata[5] = 0xFF;
	txdata[6] = F_CMD;
	txdata[7] = 0x01;
	HAL_CAN_AddTxMessage(&txMsg, txdata, &Mailbox); // 发送CAN消息
}

// MIT控制模式
void RobStride_Motor::RobStride_Motor_MIT_Control(float Angle, float Speed, float Kp, float Kd, float Torque)
{
	uint8_t txdata[8] = {0};   // 定义发送数据数组
	CAN_TxHeaderTypeDef txMsg; // 发送邮箱
	txMsg.StdId = CAN_ID;	   // 设置标准ID
	txMsg.IDE = CAN_ID_STD;	   // 设置标识符类型
	txMsg.RTR = CAN_RTR_DATA;  // 设置远程传输请求
	txMsg.DLC = 8;			   // 设置数据长度
	txdata[0] = float_to_uint(Angle, P_MIN, P_MAX, 16) >> 8;
	txdata[1] = float_to_uint(Angle, P_MIN, P_MAX, 16);
	txdata[2] = float_to_uint(Speed, V_MIN, V_MAX, 12) >> 4;
	txdata[3] = float_to_uint(Speed, V_MIN, V_MAX, 12) << 4 | float_to_uint(Kp, KP_MIN, KP_MAX, 12) >> 8;
	txdata[4] = float_to_uint(Kp, KP_MIN, KP_MAX, 12);
	txdata[5] = float_to_uint(Kd, KD_MIN, KD_MAX, 12) >> 4;
	txdata[6] = float_to_uint(Kd, KD_MIN, KD_MAX, 12) << 4 | float_to_uint(Torque, T_MIN, T_MAX, 12) >> 8;
	txdata[7] = float_to_uint(Torque, T_MIN, T_MAX, 12);
	HAL_CAN_AddTxMessage(&txMsg, txdata, &Mailbox); // 发送CAN消息
}

// MIT位置模式
void RobStride_Motor::RobStride_Motor_MIT_PositionControl(float position_rad, float speed_rad_per_s)
{
	uint8_t txdata[8] = {0};						// 定义发送数据数组
	CAN_TxHeaderTypeDef txMsg;						// 发送邮箱
	txMsg.StdId = (1 << 8) | CAN_ID;				// 设置标准ID
	txMsg.IDE = CAN_ID_STD;							// 设置标识符类型
	txMsg.RTR = CAN_RTR_DATA;						// 设置远程传输请求
	txMsg.DLC = 8;									// 设置数据长度
	memcpy(&txdata[0], &position_rad, 4);			// 将位置数据复制到发送数据数组中
	memcpy(&txdata[4], &speed_rad_per_s, 4);		// 将速度数据复制到发送数据数组中
	HAL_CAN_AddTxMessage(&txMsg, txdata, &Mailbox); // 发送CAN消息
}
// MIT模式速度控制实现
void RobStride_Motor::RobStride_Motor_MIT_SpeedControl(float speed_rad_per_s, float current_limit)
{
	uint8_t txdata[8] = {0};   // 定义发送数据数组
	CAN_TxHeaderTypeDef txMsg; // 发送邮箱
	txMsg.StdId = (2 << 8) | CAN_ID;
	txMsg.IDE = CAN_ID_STD;	  // 设置标识符类型
	txMsg.RTR = CAN_RTR_DATA; // 设置远程传输请求
	txMsg.DLC = 8;			  // 设置数据长度
	memcpy(&txdata[0], &speed_rad_per_s, 4);
	memcpy(&txdata[4], &current_limit, 4);
	HAL_CAN_AddTxMessage(&txMsg, txdata, &Mailbox);
}

// MIT零点设置模式
void RobStride_Motor::RobStride_Motor_MIT_SetZeroPos()
{
	uint8_t txdata[8] = {0};   // 定义发送数据数组
	CAN_TxHeaderTypeDef txMsg; // 发送邮箱
	txMsg.StdId = CAN_ID;	   // 设置标准ID
	txMsg.IDE = CAN_ID_STD;	   // 设置标识符类型
	txMsg.RTR = CAN_RTR_DATA;  // 设置远程传输请求
	txMsg.DLC = 8;			   // 设置数据长度
	txdata[0] = 0xFF;
	txdata[1] = 0xFF;
	txdata[2] = 0xFF;
	txdata[3] = 0xFF;
	txdata[4] = 0xFF;
	txdata[5] = 0xFF;
	txdata[6] = 0xFF;
	txdata[7] = 0xFE;
	HAL_CAN_AddTxMessage(&txMsg, txdata, &Mailbox); // 发送CAN消息
}

/*******************************************************************************
 * @功能     		: RobStride电机位置模式(PP插补位置模式控制)
 * @参数1        : 目标角速度(-30rad/s~30rad/s)
 * @参数2        : 目标角度(-4π~4π)
 * @返回值 			: void
 * @概述  				: None
 *******************************************************************************/
void RobStride_Motor::RobStride_Motor_Pos_control(float Speed, float Angle)
{
	Motor_Set_All.set_speed = Speed;
	Motor_Set_All.set_angle = Angle;
	//		Motor_Set_All.set_limit_speed = vel_max;
	//		Motor_Set_All.set_acceleration = acc_set;
	//		if (drw.run_mode.data != 1 && Pos_Info.pattern == 2)
	if (drw.run_mode.data != 1)
	{
		Set_RobStride_Motor_parameter(0X7005, Pos_control_mode, Set_mode); // 设置电机模式
		Get_RobStride_Motor_parameter(0x7005);
		Motor_Set_All.set_motor_mode = Pos_control_mode;
		Enable_Motor();
		Set_RobStride_Motor_parameter(0X7024, Motor_Set_All.set_limit_speed, Set_parameter);
		Set_RobStride_Motor_parameter(0X7025, Motor_Set_All.set_acceleration, Set_parameter);
	}
	//  Sleep(1);
	Set_RobStride_Motor_parameter(0X7016, Motor_Set_All.set_angle, Set_parameter);
}
/*******************************************************************************
 * @功能     		: RobStride电机位置模式(CSP位置模式控制)
 * @参数1        : 目标角度(-4π~4π)
 * @参数2        : 目标角速度(0rad/s~44rad/s)
 * @返回值 				: void
 * @概述  				: None
 *******************************************************************************/
void RobStride_Motor::RobStride_Motor_CSP_control(float Angle, float limit_spd)
{
	if (MIT_Mode)
	{
		RobStride_Motor_MIT_PositionControl(Angle, limit_spd);
	}
	else
	{
		Motor_Set_All.set_angle = Angle;
		Motor_Set_All.set_limit_speed = limit_spd;
		if (drw.run_mode.data != 1)
		{
			Set_RobStride_Motor_parameter(0X7005, CSP_control_mode, Set_mode);
			Get_RobStride_Motor_parameter(0x7005);
			Enable_Motor();
			Set_RobStride_Motor_parameter(0X7017, Motor_Set_All.set_limit_speed, Set_parameter);
		}
		//  Sleep(1);
		Set_RobStride_Motor_parameter(0X7016, Motor_Set_All.set_angle, Set_parameter);
	}
}

/*******************************************************************************
 * @功能     		: RobStride电机速度模式
 * @参数1        : 目标角速度(-30rad/s~30rad/s)
 * @参数2        : 目标电流限制(0~23A)
 * @返回值 			: void
 * @概述  				: None
 *******************************************************************************/
uint8_t count_set_motor_mode_Speed = 0;
void RobStride_Motor::RobStride_Motor_Speed_control(float Speed, float limit_cur)
{
	Motor_Set_All.set_speed = Speed;
	Motor_Set_All.set_limit_cur = limit_cur;
	if (drw.run_mode.data != 2)
	{
		Set_RobStride_Motor_parameter(0X7005, Speed_control_mode, Set_mode); // 设置电机模式
		Get_RobStride_Motor_parameter(0x7005);
		Enable_Motor();
		Motor_Set_All.set_motor_mode = Speed_control_mode;
		Set_RobStride_Motor_parameter(0X7018, Motor_Set_All.set_limit_cur, Set_parameter);
		Set_RobStride_Motor_parameter(0X7022, 10, Set_parameter);
		//		Set_RobStride_Motor_parameter(0X7022, Motor_Set_All.set_acceleration, Set_parameter);
	}
	Set_RobStride_Motor_parameter(0X700A, Motor_Set_All.set_speed, Set_parameter);
}
/*******************************************************************************
 * @功能     		: RobStride电机电流模式
 * @参数         : 目标电流(-23~23A)
 * @返回值 			: void
 * @概述  				: None
 *******************************************************************************/
uint8_t count_set_motor_mode = 0;
void RobStride_Motor::RobStride_Motor_current_control(float current)
{
	Motor_Set_All.set_current = current;
	output = Motor_Set_All.set_current;
	if (Motor_Set_All.set_motor_mode != 3)
	{
		Set_RobStride_Motor_parameter(0X7005, Elect_control_mode, Set_mode); // 设置电机模式
		Get_RobStride_Motor_parameter(0x7005);
		Motor_Set_All.set_motor_mode = Elect_control_mode;
		Enable_Motor();
	}
	Set_RobStride_Motor_parameter(0X7006, Motor_Set_All.set_current, Set_parameter);
}
/*******************************************************************************
 * @功能     	: RobStride电机零点模式(电机回到机械零点)
 * @参数         : None
 * @返回值 		: void
 * @概述  		: None
 *******************************************************************************/
void RobStride_Motor::RobStride_Motor_Set_Zero_control()
{
	Set_RobStride_Motor_parameter(0X7005, Set_Zero_mode, Set_mode); // 设置电机模式
}
/*******************************************************************************
 * @功能     		: RobStride电机使能 （通信类型3）
 * @参数         : None
 * @返回值 			: void
 * @概述  				: None
 *******************************************************************************/
void RobStride_Motor::Enable_Motor()
{
	if (MIT_Mode)
	{
		RobStride_Motor_MIT_Enable();
	}
	else
	{
		uint8_t txdata[8] = {0};	   // 发送数据
		CAN_TxHeaderTypeDef TxMessage; // 发送邮箱

		TxMessage.IDE = CAN_ID_EXT;
		TxMessage.RTR = CAN_RTR_DATA;
		TxMessage.DLC = 8;
		TxMessage.ExtId = Communication_Type_MotorEnable << 24 | Master_CAN_ID << 8 | CAN_ID;
		HAL_CAN_AddTxMessage(&TxMessage, txdata, &Mailbox); // 发送CAN消息
	}
}
/*******************************************************************************
 * @功能     		: RobStride电机失能 （通信类型4）
 * @参数         : 是否清除错误位（0不清除 1清除）
 * @返回值 			: void
 * @概述  				: None
 *******************************************************************************/
void RobStride_Motor::Disenable_Motor(uint8_t clear_error)
{
	if (MIT_Mode)
	{
		RobStride_Motor_MIT_Disable();
	}
	else
	{
		uint8_t txdata[8] = {0};	   // 发送数据
		CAN_TxHeaderTypeDef TxMessage; // 发送邮箱

		txdata[0] = clear_error;
		TxMessage.IDE = CAN_ID_EXT;
		TxMessage.RTR = CAN_RTR_DATA;
		TxMessage.DLC = 8;
		TxMessage.ExtId = Communication_Type_MotorStop << 24 | Master_CAN_ID << 8 | CAN_ID;
		HAL_CAN_AddTxMessage(&TxMessage, txdata, &Mailbox); // 发送CAN消息
		Set_RobStride_Motor_parameter(0X7005, move_control_mode, Set_mode);
	}
}
/*******************************************************************************
 * @功能     		: RobStride电机写入参数 （通信类型18）
 * @参数1        : 参数地址
 * @参数2        : 参数数值
 * @参数3        : 选择是传入控制模式 还是其他参数 （Set_mode设置控制模式 Set_parameter设置参数）
 * @返回值 			: void
 * @概述  				: None
 *******************************************************************************/
void RobStride_Motor::Set_RobStride_Motor_parameter(uint16_t Index, float Value, char Value_mode)
{
	uint8_t txdata[8] = {0};	   // 发送数据
	CAN_TxHeaderTypeDef TxMessage; // 发送邮箱
	TxMessage.IDE = CAN_ID_EXT;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.ExtId = Communication_Type_SetSingleParameter << 24 | Master_CAN_ID << 8 | CAN_ID;
	txdata[0] = Index;
	txdata[1] = Index >> 8;
	txdata[2] = 0x00;
	txdata[3] = 0x00;
	if (Value_mode == 'p')
	{
		memcpy(&txdata[4], &Value, 4);
	}
	else if (Value_mode == 'j')
	{
		Motor_Set_All.set_motor_mode = int(Value);
		txdata[4] = (uint8_t)Value;
		txdata[5] = 0x00;
		txdata[6] = 0x00;
		txdata[7] = 0x00;
	}
	HAL_CAN_AddTxMessage(&TxMessage, txdata, &Mailbox); // 发送CAN消息
}
/*******************************************************************************
 * @功能     		: RobStride电机单个参数读取 （通信类型17）
 * @参数         : 参数地址
 * @返回值 			: void
 * @概述  				: None
 *******************************************************************************/
void RobStride_Motor::Get_RobStride_Motor_parameter(uint16_t Index)
{
	uint8_t txdata[8] = {0};	   // 发送数据
	CAN_TxHeaderTypeDef TxMessage; // 发送邮箱
	txdata[0] = Index;
	txdata[1] = Index >> 8;
	TxMessage.IDE = CAN_ID_EXT;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.ExtId = Communication_Type_GetSingleParameter << 24 | Master_CAN_ID << 8 | CAN_ID;
	HAL_CAN_AddTxMessage(&TxMessage, txdata, &Mailbox); // 发送CAN消息
}
/*******************************************************************************
 * @功能     		: RobStride电机设置CAN_ID （通信类型7）
 * @参数         : 修改后（预设）CANID
 * @返回值 			: void
 * @概述  				: None
 *******************************************************************************/
void RobStride_Motor::Set_CAN_ID(uint8_t Set_CAN_ID)
{
	Disenable_Motor(0);
	uint8_t txdata[8] = {0};	   // 发送数据
	CAN_TxHeaderTypeDef TxMessage; // 发送邮箱
	TxMessage.IDE = CAN_ID_EXT;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.ExtId = Communication_Type_Can_ID << 24 | Set_CAN_ID << 16 | Master_CAN_ID << 8 | CAN_ID;
	HAL_CAN_AddTxMessage(&TxMessage, txdata, &Mailbox); // 发送CAN消息
}
/*******************************************************************************
 * @功能     		: RobStride电机设置机械零点 （通信类型6）
 * @参数         : None
 * @返回值 			: void
 * @概述  				: 会把当前电机位置设为机械零位， 会先失能电机, 再使能电机
 *******************************************************************************/
void RobStride_Motor::Set_ZeroPos()
{
	Disenable_Motor(0);			   // 失能电机
	uint8_t txdata[8] = {0};	   // 发送数据
	CAN_TxHeaderTypeDef TxMessage; // 发送邮箱
	TxMessage.IDE = CAN_ID_EXT;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.ExtId = Communication_Type_SetPosZero << 24 | Master_CAN_ID << 8 | CAN_ID;
	txdata[0] = 1;
	HAL_CAN_AddTxMessage(&TxMessage, txdata, &Mailbox); // 发送CAN消息
	Enable_Motor();
}

/*******************************************************************************
 * @功能     		: RobStride电机数据保存 （通信类型22）
 * @参数      		: None
 * @返回值 				: void
 * @概述  				: 会把当前单参数写入表中的数据写为默认值，重新上电后参数保持为此指令运行时的参数
 *******************************************************************************/
void RobStride_Motor::RobStride_Motor_MotorDataSave()
{
	uint8_t txdata[8] = {0};	   // 发送数据
	CAN_TxHeaderTypeDef TxMessage; // 发送邮箱
	TxMessage.IDE = CAN_ID_EXT;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.ExtId = Communication_Type_MotorDataSave << 24 | Master_CAN_ID << 8 | CAN_ID;
	txdata[0] = 0x01;
	txdata[1] = 0x02;
	txdata[2] = 0x03;
	txdata[3] = 0x04;
	txdata[4] = 0x05;
	txdata[5] = 0x06;
	txdata[6] = 0x07;
	txdata[7] = 0x08;
	HAL_CAN_AddTxMessage(&TxMessage, txdata, &Mailbox); // 发送CAN消息
}

/*******************************************************************************
* @功能     		: RobStride电机波特率修改 （通信类型23）
* @参数      		: 波特率模式:	 01（1M）
									02（500K）
									03（250K）
									04（125K）
* @返回值 				: void
* @概述  				: 将电机波特率修改为对应的值，例如参数为01，波特率修改为1M
*******************************************************************************/
void RobStride_Motor::RobStride_Motor_BaudRateChange(uint8_t F_CMD)
{
	uint8_t txdata[8] = {0};	   // 发送数据
	CAN_TxHeaderTypeDef TxMessage; // 发送邮箱
	TxMessage.IDE = CAN_ID_EXT;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.ExtId = Communication_Type_BaudRateChange << 24 | Master_CAN_ID << 8 | CAN_ID;
	txdata[0] = 0x01;
	txdata[1] = 0x02;
	txdata[2] = 0x03;
	txdata[3] = 0x04;
	txdata[4] = 0x05;
	txdata[5] = 0x06;
	txdata[6] = F_CMD;
	txdata[7] = 0x08;									// 这一字节无所谓，填什么都可以，这里写的是0x08
	HAL_CAN_AddTxMessage(&TxMessage, txdata, &Mailbox); // 发送CAN消息
}

/*******************************************************************************
* @功能     		: RobStride电机主动上报设置 （通信类型24）
* @参数      		: 上报模式：	00（关闭）
														01（开启）
* @返回值 				: void
* @概述  				: 开启/关闭 电机主动上报，默认上报周期为10ms
*******************************************************************************/
void RobStride_Motor::RobStride_Motor_ProactiveEscalationSet(uint8_t F_CMD)
{
	uint8_t txdata[8] = {0};	   // 发送数据
	CAN_TxHeaderTypeDef TxMessage; // 发送邮箱
	TxMessage.IDE = CAN_ID_EXT;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.ExtId = Communication_Type_ProactiveEscalationSet << 24 | Master_CAN_ID << 8 | CAN_ID;
	txdata[0] = 0x01;
	txdata[1] = 0x02;
	txdata[2] = 0x03;
	txdata[3] = 0x04;
	txdata[4] = 0x05;
	txdata[5] = 0x06;
	txdata[6] = F_CMD;
	txdata[7] = 0x08;									// 这一字节无所谓，填什么都可以，这里写的是0x08
	HAL_CAN_AddTxMessage(&TxMessage, txdata, &Mailbox); // 发送CAN消息
}

/*******************************************************************************
* @功能     		: RobStride电机协议修改 （通信类型25）
* @参数      		: 协议类型：		00（私有协议）
										01（Canopen）
										02（MIT协议）
* @返回值 				: void
* @概述  				: None
*******************************************************************************/
void RobStride_Motor::RobStride_Motor_MIT_MotorModeSet(uint8_t F_CMD)
{
	uint8_t txdata[8] = {0};	   // 发送数据
	CAN_TxHeaderTypeDef TxMessage; // 发送邮箱
	TxMessage.IDE = CAN_ID_STD;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.StdId = CAN_ID;
	txdata[0] = 0xFF;
	txdata[1] = 0xFF;
	txdata[2] = 0xFF;
	txdata[3] = 0xFF;
	txdata[4] = 0xFF;
	txdata[5] = 0xFF;
	txdata[6] = F_CMD;
	txdata[7] = 0xFD;									// 这一字节无所谓，填什么都可以，这里写的是0x08
	HAL_CAN_AddTxMessage(&TxMessage, txdata, &Mailbox); // 发送CAN消息
}

/*******************************************************************************
 * @功能     		: RobStride电机数据的参数地址初始化
 * @参数         : 数据的参数地址数组
 * @返回值 			: void
 * @概述  				: 会在创建电机类时自动调用
 *******************************************************************************/
data_read_write::data_read_write(const uint16_t *index_list)
{
	run_mode.index = index_list[0];
	iq_ref.index = index_list[1];
	spd_ref.index = index_list[2];
	imit_torque.index = index_list[3];
	cur_kp.index = index_list[4];
	cur_ki.index = index_list[5];
	cur_filt_gain.index = index_list[6];
	loc_ref.index = index_list[7];
	limit_spd.index = index_list[8];
	limit_cur.index = index_list[9];
	mechPos.index = index_list[10];
	iqf.index = index_list[11];
	mechVel.index = index_list[12];
	VBUS.index = index_list[13];
	rotation.index = index_list[14];
}

void RobStride_Motor::RobStride_Motor_MotorModeSet(uint8_t F_CMD)
{
	uint8_t txdata[8] = {0};	   // 发送数据
	CAN_TxHeaderTypeDef TxMessage; // 发送邮箱
	TxMessage.IDE = CAN_ID_EXT;
	TxMessage.RTR = CAN_RTR_DATA;
	TxMessage.DLC = 8;
	TxMessage.ExtId = Communication_Type_MotorModeSet << 24 | Master_CAN_ID << 8 | CAN_ID;
	txdata[0] = 0x01;
	txdata[1] = 0x02;
	txdata[2] = 0x03;
	txdata[3] = 0x04;
	txdata[4] = 0x05;
	txdata[5] = 0x06;
	txdata[6] = F_CMD;
	txdata[7] = 0x08;									// 这个一位随便填，此处填0x08
	HAL_CAN_AddTxMessage(&TxMessage, txdata, &Mailbox); // 发送CAN消息
}
RobStride_Motor RobStride_01(0x7F, false);
void handleMotorMode(int mode)
{
	switch (mode)
	{
	// ===== 普通模式接口 =====
	case 0: // 使能（普通模式）
		RobStride_01.Enable_Motor();
		break;
	case 1: // 失能（普通模式）
		RobStride_01.Disenable_Motor(1);
		break;
	case 2: // 运控模式
		Sleep(5);
		RobStride_01.RobStride_Motor_move_control(5, 0, 0, 0.0, 0.0);
		break;
	case 3: // PP位置模式
		RobStride_01.RobStride_Motor_Pos_control(2.0, 2);
		Sleep(5);
		break;
	case 4: // CSP位置模式
		RobStride_01.RobStride_Motor_CSP_control(2.0, 2.0);
		Sleep(5);
		break;
	case 5: // 速度模式
		RobStride_01.RobStride_Motor_Speed_control(3.5, 5.0);
		Sleep(5);
		break;
	case 6: // 电流模式
		Sleep(5);
		RobStride_01.RobStride_Motor_current_control(1.2);
		break;
	case 7: // 设置机械零点
		RobStride_01.Set_ZeroPos();
		break;
	case 8: // 读取参数
		RobStride_01.Get_RobStride_Motor_parameter(0x7014);
		break;
	case 9: // 设置参数
		RobStride_01.Set_RobStride_Motor_parameter(0x7014, 0.35f, Set_parameter);
		break;
	// case 10:											 // 协议切换（如切MIT协议/Canopen/私有协议）
	// 	RobStride_01.RobStride_Motor_MotorModeSet(0x02); // 0x02=MIT
	// 	break;

	// // ===== MIT模式接口（只能用MIT专用函数！） =====
	// case 11: // MIT 使能
	// 	RobStride_01.RobStride_Motor_MIT_Enable();
	// 	break;
	// case 12: // MIT 失能
	// 	RobStride_01.RobStride_Motor_MIT_Disable();
	// 	break;
	// case 13: // MIT 综合控制
	// 	RobStride_01.RobStride_Motor_MIT_SetMotorType(0x01);
	// 	RobStride_01.RobStride_Motor_MIT_Enable();
	// 	Sleep(5);
	// 	RobStride_01.RobStride_Motor_MIT_Control(0, 0, 0, 0, -1.0f);
	// 	break;
	// case 14: // MIT 位置控制
	// 	RobStride_01.RobStride_Motor_MIT_SetMotorType(0x01);
	// 	RobStride_01.RobStride_Motor_MIT_Enable();
	// 	Sleep(5);
	// 	RobStride_01.RobStride_Motor_MIT_PositionControl(1.57f, 3.0f);
	// 	break;
	// case 15: // MIT 速度控制
	// 	RobStride_01.RobStride_Motor_MIT_SetMotorType(0x02);
	// 	RobStride_01.RobStride_Motor_MIT_Enable();
	// 	Sleep(5);
	// 	RobStride_01.RobStride_Motor_MIT_SpeedControl(4.5f, 3.2f);
	// 	break;
	// case 16: // MIT 零点设置（运行前需保证 MIT_Type != positionControl）
	// 	RobStride_01.RobStride_Motor_MIT_SetZeroPos();
	// 	break;
	// case 17: // MIT 清错
	// 	RobStride_01.RobStride_Motor_MIT_ClearOrCheckError(0x01);
	// 	break;
	// case 18: // MIT 设置电机运行模式
	// 	RobStride_01.RobStride_Motor_MIT_SetMotorType(0x01);
	// 	break;
	// case 19: // MIT 设置电机ID
	// 	RobStride_01.RobStride_Motor_MIT_SetMotorId(0x05);
	// 	break;
	// case 20: // 主动上报
	// 	RobStride_01.RobStride_Motor_ProactiveEscalationSet(0x00);
	// 	break;
	// case 21: // 波特率修改
	// 	RobStride_01.RobStride_Motor_BaudRateChange(0x01);
	// 	break;
	// case 22: // MIT 参数保存
	// 	RobStride_01.RobStride_Motor_MotorDataSave();
	// 	break;
	// case 23: // MIT 协议切换（如切MIT协议/Canopen/私有协议）
	// 	RobStride_01.RobStride_Motor_MIT_MotorModeSet(0x00);
	// 	break;
	default:
		std::cout << "Unknown mode" << std::endl;
		break;
	}
}
// void HAL_CAN_AddTxMessage(const CAN_TxHeaderTypeDef *pHeader,
// 						  const uint8_t aData[], uint32_t *pTxMailbox)
// {
// 	if (hSerial == INVALID_HANDLE_VALUE)
// 		return; // 串口未打开，直接返回

// 	DWORD bytesWritten;
// 	bool result = WriteFile(hSerial, aData, pHeader->DLC, &bytesWritten, NULL);

// 	if (!result || bytesWritten != pHeader->DLC)
// 	{
// 		printf("[ERROR] Serial write failed! Requested: %u, Written: %lu\n",
// 			   pHeader->DLC, bytesWritten);
// 	}
// 	printf("[CAN->Serial HEX] ");
// 	for (DWORD i = 0; i < bytesWritten; i++)
// 	{
// 		printf("%02X ", (unsigned char)aData[i]);
// 	}
// 	printf("\n");
// }
// }
extern void HAL_CAN_AddTxMessage_Std(const CAN_TxHeaderTypeDef *pHeader,
									 const uint8_t aData[],
									 uint32_t *pTxMailbox);
extern void HAL_CAN_AddTxMessage_EXT(const CAN_TxHeaderTypeDef *pHeader,
									 const uint8_t aData[],
									 uint32_t *pTxMailbox);
extern void HAL_CAN_AddTxMessage(const CAN_TxHeaderTypeDef *pHeader,
								 const uint8_t aData[],
								 uint32_t *pTxMailbox)
{
	if (hSerial == INVALID_HANDLE_VALUE)
		return; // 串口未打开，直接返回

	if (pHeader->IDE == CAN_ID_EXT)
	{
		HAL_CAN_AddTxMessage_EXT(pHeader, aData, pTxMailbox);
	}
	else
	{
		HAL_CAN_AddTxMessage_Std(pHeader, aData, pTxMailbox);
	}
}
void HAL_CAN_AddTxMessage_EXT(const CAN_TxHeaderTypeDef *pHeader,
							  const uint8_t aData[],
							  uint32_t *pTxMailbox)
{
	if (hSerial == INVALID_HANDLE_VALUE)
		return; // 串口未打开，直接返回

	// 构建封装的CAN帧: [帧头][CAN_ID][DLC][DATA][帧尾]
	uint8_t canFrame[19]; // 最大长度：2字节帧头 + 4字节ID + 1字节DLC + 最多8字节数据 + 2字节帧尾
	uint8_t frameLen = 0;

	// 1. 添加封装帧头 "AT" (0x41 0x54)
	canFrame[frameLen++] = 0x41; // 'A'
	canFrame[frameLen++] = 0x54; // 'T'

	// 2. 添加CAN ID (4字节，大端序，包含控制位)
	uint32_t canId = 0;
	if (pHeader->IDE == CAN_ID_EXT)
	{
		// 扩展帧：29位ID + 控制位
		canId = (pHeader->ExtId & 0x1FFFFFFF) << 3; // 29位ID左移3位
		canId |= 0x04;								// IDE位 = 1 (位2)
		if (pHeader->RTR == CAN_RTR_REMOTE)
		{
			canId |= 0x02; // RTR位 = 1 (位1)
		}
		// 位0保持为0 (r0位)
	}
	else
	{
		// 标准帧：11位ID扩展到29位格式
		canId = ((uint32_t)(pHeader->StdId & 0x7FF)) << 18; // 11位ID放在高位
		// IDE位 = 0，表示标准帧
		if (pHeader->RTR == CAN_RTR_REMOTE)
		{
			canId |= 0x02; // RTR位 = 1
		}
	}

	// 按大端序存储4字节CAN ID
	canFrame[frameLen++] = (canId >> 24) & 0xFF;
	canFrame[frameLen++] = (canId >> 16) & 0xFF;
	canFrame[frameLen++] = (canId >> 8) & 0xFF;
	canFrame[frameLen++] = canId & 0xFF;

	// 3. 添加数据长度码 (DLC)
	canFrame[frameLen++] = pHeader->DLC & 0x0F;

	// 4. 添加数据字段（根据DLC长度）
	if (pHeader->RTR == CAN_RTR_DATA)
	{
		// 数据帧：添加实际数据，长度由DLC决定
		for (uint32_t i = 0; i < pHeader->DLC && i < 8; i++)
		{
			canFrame[frameLen++] = aData[i];
		}
	}
	// 远程帧不包含数据字段

	// 5. 添加封装帧尾 CRLF (0x0D 0x0A)
	canFrame[frameLen++] = 0x0D; // CR
	canFrame[frameLen++] = 0x0A; // LF

	// 发送完整的封装CAN帧
	DWORD bytesWritten;
	bool result = WriteFile(hSerial, canFrame, frameLen, &bytesWritten, NULL);

	if (!result || bytesWritten != frameLen)
	{
		printf("[ERROR] Serial write failed! Requested: %u, Written: %lu\n",
			   frameLen, bytesWritten);
		return;
	}

	// 设置邮箱ID（模拟硬件行为）
	if (pTxMailbox != NULL)
	{
		*pTxMailbox = 0; // 假设使用邮箱0
	}

	// 打印发送的封装帧
	printf("[Encapsulated Frame] ");
	for (DWORD i = 0; i < bytesWritten; i++)
	{
		printf("%02X ", canFrame[i]);
	}
	printf("\n");

	// 解析并显示CAN信息
	printf("[Frame Analysis]\n");
	printf("  Header: %02X %02X (AT)\n", canFrame[0], canFrame[1]);

	if (pHeader->IDE == CAN_ID_EXT)
	{
		printf("  ExtID: 0x%08X (29-bit)\n", pHeader->ExtId);

		// 按您的协议解析ID字段
		uint32_t extractedId = (canId >> 3) & 0x1FFFFFFF; // 提取29位ID
		uint8_t commType = (extractedId >> 21) & 0xFF;	  // 通信类型
		uint8_t reserved = (extractedId >> 13) & 0xFF;	  // 预留字段
		uint8_t hostId = (extractedId >> 5) & 0xFF;		  // 主机ID
		uint8_t deviceId = extractedId & 0x1F;			  // 设备ID

		printf("  ID Fields: CommType=0x%02X, Reserved=0x%02X, HostID=0x%02X, DeviceID=0x%02X\n",
			   commType, reserved, hostId, deviceId);
	}
	else
	{
		printf("  StdID: 0x%03X (11-bit)\n", pHeader->StdId);
	}

	printf("  DLC: %u, RTR: %s, Frame Length: %u bytes\n",
		   pHeader->DLC,
		   (pHeader->RTR == CAN_RTR_REMOTE) ? "Remote" : "Data",
		   frameLen);

	if (pHeader->RTR == CAN_RTR_DATA && pHeader->DLC > 0)
	{
		printf("  Data (%u bytes): ", pHeader->DLC);
		for (uint32_t i = 0; i < pHeader->DLC && i < 8; i++)
		{
			printf("%02X ", aData[i]);
		}
		printf("\n");
	}
	else if (pHeader->RTR == CAN_RTR_REMOTE)
	{
		printf("  Remote Frame: No data bytes\n");
	}

	printf("  Tail: %02X %02X (CRLF)\n", canFrame[frameLen - 2], canFrame[frameLen - 1]);
	printf("\n");
}
void HAL_CAN_AddTxMessage_Std(const CAN_TxHeaderTypeDef *pHeader,
							  const uint8_t aData[],
							  uint32_t *pTxMailbox)
{
	if (hSerial == INVALID_HANDLE_VALUE)
		return; // 串口未打开

	// 封装帧缓冲区: [帧头][CAN_ID(4B)][DLC][DATA][帧尾]
	uint8_t canFrame[19];
	uint8_t frameLen = 0;

	// 1. 添加帧头 "AT"
	canFrame[frameLen++] = 0x41; // 'A'
	canFrame[frameLen++] = 0x54; // 'T'

	// 2. 构建标准帧 CAN ID (32bit 格式)
	uint32_t canId = 0;

	// 标准帧 ID 占 11 位 (bit31-bit21)
	canId = ((uint32_t)(pHeader->StdId & 0x7FF)) << 21;

	// IDE = 0（标准帧，不用设置 bit2）
	// RTR = 1 -> 远程帧 (bit1)
	if (pHeader->RTR == CAN_RTR_REMOTE)
	{
		canId |= 0x02;
	}

	// Bit0 固定为 0

	// 按大端序写入 4 字节 CAN ID
	canFrame[frameLen++] = (canId >> 24) & 0xFF;
	canFrame[frameLen++] = (canId >> 16) & 0xFF;
	canFrame[frameLen++] = (canId >> 8) & 0xFF;
	canFrame[frameLen++] = canId & 0xFF;

	// 3. DLC
	canFrame[frameLen++] = pHeader->DLC & 0x0F;

	// 4. 数据字段
	if (pHeader->RTR == CAN_RTR_DATA)
	{
		for (uint32_t i = 0; i < pHeader->DLC && i < 8; i++)
		{
			canFrame[frameLen++] = aData[i];
		}
	}

	// 5. 帧尾 CRLF
	canFrame[frameLen++] = 0x0D;
	canFrame[frameLen++] = 0x0A;

	// 串口发送
	DWORD bytesWritten;
	bool result = WriteFile(hSerial, canFrame, frameLen, &bytesWritten, NULL);

	if (!result || bytesWritten != frameLen)
	{
		printf("[ERROR] Serial write failed! Requested: %u, Written: %lu\n",
			   frameLen, bytesWritten);
		return;
	}

	if (pTxMailbox != NULL)
	{
		*pTxMailbox = 0;
	}

	// 打印调试信息
	printf("[Encapsulated Std Frame] ");
	for (DWORD i = 0; i < bytesWritten; i++)
	{
		printf("%02X ", canFrame[i]);
	}
	printf("\n");

	printf("[Frame Analysis]\n");
	printf("  StdID: 0x%03X (11-bit)\n", pHeader->StdId);
	printf("  DLC: %u, RTR: %s, FrameLen: %u bytes\n",
		   pHeader->DLC,
		   (pHeader->RTR == CAN_RTR_REMOTE) ? "Remote" : "Data",
		   frameLen);

	if (pHeader->RTR == CAN_RTR_DATA && pHeader->DLC > 0)
	{
		printf("  Data (%u bytes): ", pHeader->DLC);
		for (uint32_t i = 0; i < pHeader->DLC && i < 8; i++)
		{
			printf("%02X ", aData[i]);
		}
		printf("\n");
	}
	else if (pHeader->RTR == CAN_RTR_REMOTE)
	{
		printf("  Remote Frame: No data\n");
	}

	printf("  Tail: %02X %02X (CRLF)\n", canFrame[frameLen - 2], canFrame[frameLen - 1]);
	printf("\n");
}

// 全局变量
CAN_RxHeaderTypeDef RXHeader;
uint8_t RxData[8];

/**
 * @brief 解析自定义通信帧，并存入 CAN 接收结构体
 * @param frameBuf 原始通信帧缓冲区
 * @param len      缓冲区长度
 * @return HAL_StatusTypeDef HAL_OK 成功, HAL_ERROR 失败
 */
HAL_StatusTypeDef Parse_Custom_CANFrame(uint8_t *frame, uint16_t len)
{
	static std::vector<uint8_t> frameBuf;
	frameBuf.insert(frameBuf.end(), frame, frame + len); // 将新接收的帧数据添加到缓冲区
	if (frameBuf.size() < 9)
		return HAL_ERROR; // 最小长度 = 帧头(2) + 扩展ID(4) + DLC(1) + 帧尾(2)

	// 1. 检查帧头
	std::array<uint8_t, 2> pattern = {0x41, 0x54};

	auto it = std::search(frameBuf.begin(), frameBuf.end(),
						  pattern.begin(), pattern.end());

	if (it != frameBuf.end())
	{
		// 找到了 "0x41 0x54"，删除帧头前的数据
		frameBuf.erase(frameBuf.begin(), it);
	}
	else
	{
		// 没找到，清空缓冲区
		frameBuf.clear();
	}

	// 2. 提取扩展帧ID (4字节)
	uint32_t rawId = (frameBuf[2] << 24) | (frameBuf[3] << 16) | (frameBuf[4] << 8) | frameBuf[5];

	// 协议要求: 去掉右边2位 (即右移2位)
	uint32_t realId = rawId >> 3;

	// 3. 数据长度
	uint8_t dlc = frameBuf[6];
	if (dlc > 8)
		return HAL_ERROR; // CAN 数据最大8字节

	// 4. 拷贝数据
	memcpy(RxData, &frameBuf[7], dlc);

	// 5. 检查帧尾
	if (!(frameBuf[7 + dlc] == 0x0D && frameBuf[7 + dlc + 1] == 0x0A))
		return HAL_ERROR;

	// 6. 填充 CAN_RxHeaderTypeDef
	RXHeader.IDE = CAN_ID_EXT;	 // 扩展帧
	RXHeader.ExtId = realId;	 // 转换后的真实ID
	RXHeader.RTR = CAN_RTR_DATA; // 数据帧
	RXHeader.DLC = dlc;			 // 数据长度
	RXHeader.StdId = 0;			 // 无效（扩展帧不用）
	RXHeader.Timestamp = 0;		 // 可选
								 // RXHeader.FilterMatchIndex = 0; // 可选
	if (RXHeader.IDE == CAN_ID_EXT)
	{
		RobStride_01.RobStride_Motor_Analysis(RxData, RXHeader.ExtId);
	}
	else
	{
		RobStride_01.RobStride_Motor_Analysis(RxData, RXHeader.StdId);
	}
	frameBuf.erase(frameBuf.begin(), frameBuf.begin() + 7 + dlc + 2); // 删除已处理的帧数据
	Parse_Custom_CANFrame(frameBuf.data(), 0);						  // 递归处理剩余数据
	return HAL_OK;
}
