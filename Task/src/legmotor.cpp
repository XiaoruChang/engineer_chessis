/**
 ******************************************************************************
 * @file    legmotor.cpp
 * @brief   4310电机位置环任务
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */
/* Includes ------------------------------------------------------------------*/
#include "cmsis_os.h"
#include "dvc_motor.hpp"
#include "dvc_remotecontrol.hpp"
#include "drv_can.h"
#include "drv_uart.h"
#include "fdcan.h"
#include "usart.h"
#include <cstring>

/* Typedef -------------------------------------------------------------------*/

/* Define --------------------------------------------------------------------*/

/* Macro ---------------------------------------------------------------------*/

/* Variables -----------------------------------------------------------------*/
SimplePID::PIDParam dm4310PositionPIDParam = {
	12.0f,
	0.3f,
	0.05f,
	10.0f,
	2.0f
};

SimplePID dm4310PositionPID(SimplePID::PID_POSITION, dm4310PositionPIDParam);

constexpr fp32 DR16_STICK_DEAD_ZONE     = 0.05f;
constexpr fp32 DM4310_PMAX              = 3.141593f;
constexpr fp32 DM4310_VMAX              = 45.0f;
constexpr fp32 DM4310_TMAX              = 18.0f;
constexpr uint8_t DM4310_CONTROL_ID     = 0x01;
constexpr uint8_t DM4310_MASTER_FEED_ID = 0x11;
constexpr fp32 DM4310_TARGET_POSITION   = 1.0f;

Dr16RemoteControl dr16(DR16_STICK_DEAD_ZONE);
MotorDM4310 legMotor(DM4310_CONTROL_ID, DM4310_MASTER_FEED_ID, DM4310_PMAX, DM4310_VMAX, DM4310_TMAX, &dm4310PositionPID);

/* Function prototypes -------------------------------------------------------*/
extern "C" void dr16LegMotorITCallback(uint8_t *buffer, uint16_t length);
extern "C" void legMotorCan1RxCallback(can_rx_message_t *pRxMsg);

/* User code -----------------------------------------------------------------*/
extern "C" void Chassis_Task(void *argument)
{
	CAN_Init(&hfdcan1, legMotorCan1RxCallback);
	UART_Init(&huart3, dr16LegMotorITCallback, 18);

	bool_t isTargetPositionEnabled = false;

	for (;;) {
		dr16.updateEvent();

		if (dr16.getKeyboardKeyEvent(Dr16RemoteControl::KeyboardKeyIndex::KEY_R)
			== RemoteControl::KeyEvent::KEY_TOGGLE_RELEASE_PRESS) {
			isTargetPositionEnabled = !isTargetPositionEnabled;
			if (!isTargetPositionEnabled) {
				legMotor.resetCurrentRevolutionsToZero();
			}
		}

		if (dr16.getRightSwitchStatus() == RemoteControl::SwitchStatus3Pos::SWITCH_DOWN) {
			legMotor.openloopControl(0.0f);
		} else {
			if (isTargetPositionEnabled) {
				legMotor.revolutionsClosedloopControl(DM4310_TARGET_POSITION);
			} else {
				legMotor.revolutionsClosedloopControl(0.0f);
			}
		}

		uint8_t txData[8];
		memcpy(txData, legMotor.getMotorControlData(), sizeof(txData));
		FDCAN_TxHeaderTypeDef txHeader = *legMotor.getMotorControlHeader();
		CAN_Send_Data(&hfdcan1, &txHeader, txData);

		osDelay(1);
	}
}

extern "C" void dr16LegMotorITCallback(uint8_t *buffer, uint16_t length)
{
	(void)length;
	dr16.receiveRxDataFromISR(buffer);
}

extern "C" void legMotorCan1RxCallback(can_rx_message_t *pRxMsg)
{
	legMotor.decodeCanRxMessageFromISR(pRxMsg);
}
