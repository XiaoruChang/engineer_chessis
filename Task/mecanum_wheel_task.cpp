/**
 ******************************************************************************
 * @file    mecanum_wheel_task.cpp
 * @brief   麦轮解算
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */
/* Includes ------------------------------------------------------------------*/
#include "mecanum_wheel_task.hpp"
#include "drv_misc.h"
#include "projdefs.h"
#include "dvc_motor.hpp"
#include "dvc_remotecontrol.hpp"
#include "usart.h"
#include <stdio.h>
#include <string.h>
#include "cmsis_os.h"

/* Typedef -------------------------------------------------------------------*/

/* Define --------------------------------------------------------------------*/

/* Macro ---------------------------------------------------------------------*/

/* Variables -----------------------------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/* User code -----------------------------------------------------------------*/

SimplePID::PIDParam param = {
    150.0f,  // Kp
    50.0f,   // Ki
    0.0f,    // Kd
    5000.0f, // outputLimit
    0.0f     // intergralLimit
};
SimplePID::PIDParam front_left_PID_param = {
    150.0f,  // Kp
    50.0f,   // Ki
    0.0f,    // Kd
    5000.0f, // outputLimit
    0.0f     // intergralLimit
};
SimplePID front_left_PID(SimplePID::PID_POSITION, param);
SimplePID front_right_PID(SimplePID::PID_POSITION, param);
SimplePID rear_left_PID(SimplePID::PID_POSITION, param);
SimplePID rear_right_PID(SimplePID::PID_POSITION, param);
// Motor

MotorM3508 motor_front_left(7, &front_left_PID);
MotorM3508 motor_front_right(5, &front_right_PID);
MotorM3508 motor_rear_left(3, &rear_left_PID);
MotorM3508 motor_rear_right(2, &rear_right_PID);
// 设置遥控器摇杆死区为 0.05
constexpr float DR16_STICK_DEAD_ZONE = 0.05f;
Dr16RemoteControl dr16(DR16_STICK_DEAD_ZONE);

// RemoteControl
// 初始化遥控器

extern "C" void dr16ITCallback(uint8_t *Buffer, uint16_t Length);
extern "C" void can1RxCallback(can_rx_message_t *pRxMsg);
inline void transmitMotorsControlData();

// 定义参数，调试时修正
#define MAX_FORWARD_SPEED 500.0f // 向前为正 m/s
#define MAX_RIGHT_SPEED   500.0f // 向右为正 m/s
#define MAX_ANGULAR_SPEED 500.0f // 逆时针为正 rad/s
typedef struct {
    float vy; // 整车目标前后速度 m/s   ；前正
    float vx; // 整车目标左右速度 m/s   ；右正
    float vw; // 整车目标角速度 rad/s   ；逆时针正
} MecanumWheelTargetSpeed;

// 底盘参数，以实际值为准
#define rx 0.38f // 底盘横向轮距的一半 m
#define ry 0.38f // 底盘纵向轮距的一半 m
MecanumWheelTargetSpeed targetSpeed = {0.0f, 0.0f, 0.0f};
volatile float motor_front_left_speed;
volatile float motor_front_right_speed;
volatile float motor_rear_left_speed;
volatile float motor_rear_right_speed;

extern "C" void test_task(void *argument)
{

    CAN_Init(&hfdcan1, can1RxCallback);      // 初始化FDCAN1
    CAN_Init(&hfdcan2, can1RxCallback);      // 初始化FDCAN2
    UART_Init(&huart5, dr16ITCallback, 18); // 初始化USART5用于接收DR16遥控器数据

    while (1) {
        dr16.updateEvent();    // 更新遥控器事件
        dr16.getLeftStickX();  // 获取左摇杆X轴数据
        dr16.getLeftStickY();  // 获取左摇杆Y轴数据
        dr16.getRightStickX(); // 获取右摇杆X轴数据
        dr16.getRightStickY(); // 获取右摇杆Y轴数据
        // 将遥控器指令解算为整车目标转速

        targetSpeed.vy = -dr16.getLeftStickY() * MAX_FORWARD_SPEED;  // 前后速度 m/s
        targetSpeed.vx = -dr16.getLeftStickX() * MAX_RIGHT_SPEED;    // 左右速度 m/s
        targetSpeed.vw = -dr16.getRightStickX() * MAX_ANGULAR_SPEED; // 角速度 rad/s  (变号，向右拨动拨杆顺时针旋转；与定义逆时针为正符号相反)

        // 将整车目标转速解算为四轮目标转速
        motor_front_left_speed  = (targetSpeed.vx + targetSpeed.vy - (rx + ry) * targetSpeed.vw);
        motor_front_right_speed = (-targetSpeed.vx + targetSpeed.vy + (rx + ry) * targetSpeed.vw);
        motor_rear_left_speed   = (-targetSpeed.vx + targetSpeed.vy - (rx + ry) * targetSpeed.vw);
        motor_rear_right_speed  = (targetSpeed.vx + targetSpeed.vy + (rx + ry) * targetSpeed.vw);

        // 安全模式
        if (dr16.getRightSwitchStatus() == RemoteControl::SwitchStatus3Pos::SWITCH_DOWN) // 切换到速度闭环
        {
            motor_front_left.openloopControl(0.0f);
            motor_front_right.openloopControl(0.0f);
            motor_rear_left.openloopControl(0.0f);
            motor_rear_right.openloopControl(0.0f);

        } else // 切换到开环控制
        {
            motor_front_left.angularVelocityClosedloopControl(motor_front_left_speed);
            motor_front_right.angularVelocityClosedloopControl(-motor_front_right_speed);
            motor_rear_left.angularVelocityClosedloopControl(motor_rear_left_speed);
            motor_rear_right.angularVelocityClosedloopControl(-motor_rear_right_speed);
        }

        // transmitMotorsControlData(); // 发送电机控制数据

        // 添加任务延时，避免占用所有CPU时间
        osDelay(1); // 延时1ms  //可以考录改为5ms，降低CPU占用
    }
}

extern "C" void dr16ITCallback(uint8_t *Buffer, uint16_t Length)
{
    dr16.receiveRxDataFromISR(Buffer);
}

extern "C" void can1RxCallback(can_rx_message_t *pRxMsg)
{

    motor_front_left.decodeCanRxMessageFromISR(pRxMsg);
    motor_front_right.decodeCanRxMessageFromISR(pRxMsg);
    motor_rear_left.decodeCanRxMessageFromISR(pRxMsg);
    motor_rear_right.decodeCanRxMessageFromISR(pRxMsg);
}

/**
 * @brief 发送电机控制数据
 */
inline void transmitMotorsControlData()
{
    MotorGM6020 comMotor = motor_front_right + motor_rear_left + motor_rear_right + motor_front_left;
    FDCAN_TxHeaderTypeDef txHeader = *comMotor.getMotorControlHeader();
    uint8_t txData[8];
    memcpy(txData, comMotor.getMotorControlData(), sizeof(txData));
    CAN_Send_Data(&hfdcan1, &txHeader, txData);
}