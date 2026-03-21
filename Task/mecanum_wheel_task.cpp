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
#include <dvc_vofa.hpp>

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

SimplePID::PIDParam track_speed_pid_param = {
    120.0f,   // Kp
    8.0f,     // Ki
    0.0f,     // Kd
    10000.0f, // outputLimit
    5000.0f   // intergralLimit
};
SimplePID track_left_speed_pid(SimplePID::PID_POSITION, track_speed_pid_param);
SimplePID track_right_speed_pid(SimplePID::PID_POSITION, track_speed_pid_param);

constexpr fp32 DM4310_PMAX = MATH_PI;
constexpr fp32 DM4310_VMAX = 45.0f;
constexpr fp32 DM4310_TMAX = 18.0f;
// User configurable target angle for the left-middle + right-middle switch combo.



SimplePID::PIDParam leg_motor_outer_position_pid_param = {
    100.0f,       // Kp
    0.0f,        // Ki
    0.0f,        // Kd
    10000.0f,       // outputLimit (rad/s)
    0.0f         // intergralLimit
};
SimplePID::PIDParam leg_motor_inner_speed_pid_param = {
    1.0f,        // Kp
    0.0f,       // Ki
    0.0f,        // Kd
    DM4310_TMAX, // outputLimit (N·m)
    0.0f         // intergralLimit
};

CascadePID leg_front_left_cascade_pid(leg_motor_outer_position_pid_param, leg_motor_inner_speed_pid_param);
CascadePID leg_front_right_cascade_pid(leg_motor_outer_position_pid_param, leg_motor_inner_speed_pid_param);
CascadePID leg_rear_left_cascade_pid(leg_motor_outer_position_pid_param, leg_motor_inner_speed_pid_param);
CascadePID leg_rear_right_cascade_pid(leg_motor_outer_position_pid_param, leg_motor_inner_speed_pid_param);

MotorDM4310 leg_motor_front_left(0x01,
                                 0x05,
                                 DM4310_PMAX,
                                 DM4310_VMAX,
                                 DM4310_TMAX,
                                 &leg_front_left_cascade_pid);
MotorDM4310 leg_motor_front_right(0x02,
                                  0x06,
                                  DM4310_PMAX,
                                  DM4310_VMAX,
                                  DM4310_TMAX,
                                                                    &leg_front_right_cascade_pid);
MotorDM4310 leg_motor_rear_left(0x03,
                                0x07,
                                DM4310_PMAX,
                                DM4310_VMAX,
                                DM4310_TMAX,
                                                                &leg_rear_left_cascade_pid);
MotorDM4310 leg_motor_rear_right(0x04,
                                 0x08,
                                 DM4310_PMAX,
                                 DM4310_VMAX,
                                 DM4310_TMAX,
                                                                 &leg_rear_right_cascade_pid);
// Motor

MotorM3508 motor_front_left(2, &front_left_PID);
MotorM3508 motor_front_right(1, &front_right_PID);
MotorM3508 motor_rear_left(4, &rear_left_PID);
MotorM3508 motor_rear_right(3, &rear_right_PID);
MotorM3508 motor_track_left(5, &track_left_speed_pid);
MotorM3508 motor_track_right(6, &track_right_speed_pid);
// 设置遥控器摇杆死区为 0.05
constexpr fp32 DR16_STICK_DEAD_ZONE = 0.05f;
constexpr fp32 TASK_PERIOD_S        = 0.001f;
Dr16RemoteControl dr16(DR16_STICK_DEAD_ZONE);

// RemoteControl
// 初始化遥控器

extern "C" void dr16ITCallback(uint8_t *Buffer, uint16_t Length);
extern "C" void can1RxCallback(can_rx_message_t *pRxMsg);
extern "C" void can2RxCallback(can_rx_message_t *pRxMsg);
inline void transmitMotorsControlData();

// 定义参数，调试时修正
#define MAX_FORWARD_SPEED 500.0f // 向前为正 m/s
#define MAX_RIGHT_SPEED   500.0f // 向右为正 m/s
#define MAX_ANGULAR_SPEED 500.0f // 逆时针为正 rad/s
constexpr fp32 TRACK_MAX_TARGET_SPEED = 120.0f; // 履带电机最大目标角速度(rad/s)，按需修改

typedef struct {
    float vy; // 整车目标前后速度 m/s   ；前正
    float vx; // 整车目标左右速度 m/s   ；右正
    float vw; // 整车目标角速度 rad/s   ；逆时针正
} MecanumWheelTargetSpeed;

// 底盘参数，以实际值为准
#define rx 0.38f // 底盘横向轮距的一半 m
#define ry 0.38f // 底盘纵向轮距的一半 m
MecanumWheelTargetSpeed targetSpeed = {0.0f, 0.0f, 0.0f};

bool legPositionInitialized                  = false;
float target_leg_angle                       = 0.0f; // 用于积分记录前腿电机的目标位置
float target_rear_leg_angle                  = 0.0f; // 用于积分记录后腿电机的目标位置

volatile float motor_front_left_speed;
volatile float motor_front_right_speed;
volatile float motor_rear_left_speed;
volatile float motor_rear_right_speed;

extern "C" void test_task(void *argument)
{
    CAN_Init(&hfdcan1, can1RxCallback);      // 初始化FDCAN1
    osDelay(5); // 底层库有问题，必须在CAN_Init后添加短暂延时，否则CAN通信会异常
    CAN_Init(&hfdcan2, can2RxCallback);      // 初始化FDCAN2
    UART_Init(&huart5, dr16ITCallback, 18); // 初始化USART5用于接收DR16遥控器数据
    Vofa<10> vofa; // 创建一个包含4个数据项的Vofa实例
    vofa.Init(); // 初始化Vofa实例
   
    while (1) {
        dr16.updateEvent();    // 更新遥控器事件
        const fp32 leftStickX  = dr16.getLeftStickX();  // 获取左摇杆X轴数据
        const fp32 leftStickY  = dr16.getLeftStickY();  // 获取左摇杆Y轴数据
        const fp32 rightStickX = dr16.getRightStickX(); // 获取右摇杆X轴数据
        const fp32 rightStickY = dr16.getRightStickY(); // 获取右摇杆Y轴数据

        const auto rightSwitchStatus = dr16.getRightSwitchStatus();
        const auto leftSwitchStatus  = dr16.getLeftSwitchStatus();

        // 将遥控器指令解算为整车目标转速

        targetSpeed.vy = -leftStickY * MAX_FORWARD_SPEED; // 前后速度 m/s
        targetSpeed.vx = -leftStickX * MAX_RIGHT_SPEED;   // 左右速度 m/s
        targetSpeed.vw = -rightStickX * MAX_ANGULAR_SPEED; // 角速度 rad/s  (变号，向右拨动拨杆顺时针旋转；与定义逆时针为正符号相反)

        fp32 trackTargetSpeed = rightStickY * TRACK_MAX_TARGET_SPEED;

        // 若在左上+右中，或左上+右上的控腿模式，屏蔽右摇杆对底盘旋转、履带、和轮电机的影响
        if ((leftSwitchStatus == RemoteControl::SwitchStatus3Pos::SWITCH_UP) &&
            ((rightSwitchStatus == RemoteControl::SwitchStatus3Pos::SWITCH_MIDDLE) || 
             (rightSwitchStatus == RemoteControl::SwitchStatus3Pos::SWITCH_UP))) {
            targetSpeed.vw = 0.0f;          // 右摇杆X不控制旋转
            trackTargetSpeed = 0.0f;        // 右摇杆Y不控制履带
        }

        // 仅在上述两状态下使用右摇杆控制腿
        bool isLegControlMode = (leftSwitchStatus == RemoteControl::SwitchStatus3Pos::SWITCH_UP) &&
            ((rightSwitchStatus == RemoteControl::SwitchStatus3Pos::SWITCH_MIDDLE) || 
             (rightSwitchStatus == RemoteControl::SwitchStatus3Pos::SWITCH_UP));

        // 将整车目标转速解算为四轮目标转速
        motor_front_left_speed  = (targetSpeed.vx + targetSpeed.vy - (rx + ry) * targetSpeed.vw);
        motor_front_right_speed = (-targetSpeed.vx + targetSpeed.vy + (rx + ry) * targetSpeed.vw);
        motor_rear_left_speed   = (-targetSpeed.vx + targetSpeed.vy - (rx + ry) * targetSpeed.vw);
        motor_rear_right_speed  = (targetSpeed.vx + targetSpeed.vy + (rx + ry) * targetSpeed.vw);

        // 左拨杆下位时仅履带电机可动，其它底盘电机无力
        if (leftSwitchStatus == RemoteControl::SwitchStatus3Pos::SWITCH_DOWN)
        {
            motor_front_left.openloopControl(0.0f);
            motor_front_right.openloopControl(0.0f);
            motor_rear_left.openloopControl(0.0f);
            motor_rear_right.openloopControl(0.0f);
            motor_track_left.angularVelocityClosedloopControl(trackTargetSpeed);
            motor_track_right.angularVelocityClosedloopControl(-trackTargetSpeed);

        } else
        {
            motor_front_left.angularVelocityClosedloopControl(motor_front_left_speed);
            motor_front_right.angularVelocityClosedloopControl(-motor_front_right_speed);
            motor_rear_left.angularVelocityClosedloopControl(-motor_rear_left_speed);
            motor_rear_right.angularVelocityClosedloopControl(motor_rear_right_speed);

            // 两个拨杆均在上时履带电机全速正转，其他非下位状态履带电机停转
            if ((leftSwitchStatus == RemoteControl::SwitchStatus3Pos::SWITCH_UP) &&
                (rightSwitchStatus == RemoteControl::SwitchStatus3Pos::SWITCH_UP)) {
                motor_track_left.angularVelocityClosedloopControl(TRACK_MAX_TARGET_SPEED);
                motor_track_right.angularVelocityClosedloopControl(-TRACK_MAX_TARGET_SPEED);
            } else {
                motor_track_left.angularVelocityClosedloopControl(0.0f);
                motor_track_right.angularVelocityClosedloopControl(0.0f);
            }
        }

        if (leftSwitchStatus == RemoteControl::SwitchStatus3Pos::SWITCH_DOWN) {
            leg_motor_front_left.openloopControl(0.0f);
            leg_motor_front_right.openloopControl(0.0f);
            leg_motor_rear_left.openloopControl(0.0f);
            leg_motor_rear_right.openloopControl(0.0f);
            legPositionInitialized = false;
        } else {
            if (!legPositionInitialized &&
                leg_motor_front_left.isMotorConected() &&
                leg_motor_front_right.isMotorConected() &&
                leg_motor_rear_left.isMotorConected() &&
                leg_motor_rear_right.isMotorConected()) {
                legPositionInitialized       = true;
            }

            if (legPositionInitialized) {
                if (isLegControlMode) {
                    // 右摇杆Y轴作为速度输入对位置进行积分，实现摇杆回中时位置保持
                    target_leg_angle += rightStickY * 0.002f; // 0.002f 为控制速度的灵敏度参数可以根据实际效果调节
                    target_rear_leg_angle += rightStickX * 0.002f; // 右摇杆X轴控制后腿
                    
                    // 限制目标角度不超过电机最大允许值
                    if (target_leg_angle > DM4310_PMAX) target_leg_angle = DM4310_PMAX;
                    if (target_leg_angle < -DM4310_PMAX) target_leg_angle = -DM4310_PMAX;

                    if (target_rear_leg_angle > DM4310_PMAX) target_rear_leg_angle = DM4310_PMAX;
                    if (target_rear_leg_angle < -DM4310_PMAX) target_rear_leg_angle = -DM4310_PMAX;

                    leg_motor_front_left.angleClosedloopControl(target_leg_angle);
                    leg_motor_front_right.angleClosedloopControl(-target_leg_angle*0.3f);
                    leg_motor_rear_left.angleClosedloopControl(target_rear_leg_angle);
                    leg_motor_rear_right.angleClosedloopControl(-target_rear_leg_angle);
                } else if (rightSwitchStatus == RemoteControl::SwitchStatus3Pos::SWITCH_MIDDLE) {
                    leg_motor_front_left.angleClosedloopControl(0.0f);
                    leg_motor_front_right.angleClosedloopControl(0.0f);
                    leg_motor_rear_left.angleClosedloopControl(0.0f);
                    leg_motor_rear_right.angleClosedloopControl(0.0f);
                }
            } else {
                leg_motor_front_left.openloopControl(0.0f);
                leg_motor_front_right.openloopControl(0.0f);
                leg_motor_rear_left.openloopControl(0.0f);
                leg_motor_rear_right.openloopControl(0.0f);
            }
        }

        transmitMotorsControlData(); // 发送电机控制数据
       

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
    motor_track_left.decodeCanRxMessageFromISR(pRxMsg);
    motor_track_right.decodeCanRxMessageFromISR(pRxMsg);
}

extern "C" void can2RxCallback(can_rx_message_t *pRxMsg)
{
    leg_motor_front_left.decodeCanRxMessageFromISR(pRxMsg);
    leg_motor_front_right.decodeCanRxMessageFromISR(pRxMsg);
    leg_motor_rear_left.decodeCanRxMessageFromISR(pRxMsg);
    leg_motor_rear_right.decodeCanRxMessageFromISR(pRxMsg);

}

/**
 * @brief 发送电机控制数据
 */
inline void transmitMotorsControlData()
{
    MotorGM6020 comMotor  = motor_front_left + motor_front_right + motor_rear_left + motor_rear_right; // 通过重载运算符+实现多个电机控制数据的合并，实际应用中可以根据需要选择合适的合并方式   
    MotorGM6020 comMotor2 = motor_track_right + motor_track_left; // 通过重载运算符+实现多个电机控制数据的合并，实际应用中可以根据需要选择合适的合并方式
    uint8_t txData[8];
    FDCAN_TxHeaderTypeDef txHeader = *comMotor.getMotorControlHeader();
    memcpy(txData, comMotor.getMotorControlData(), sizeof(txData));
    CAN_Send_Data(&hfdcan1, &txHeader, txData);

    FDCAN_TxHeaderTypeDef txHeader2 = *comMotor2.getMotorControlHeader();
    memcpy(txData, comMotor2.getMotorControlData(), sizeof(txData));
    CAN_Send_Data(&hfdcan1, &txHeader2, txData);

     FDCAN_TxHeaderTypeDef legTxHeader1 = *leg_motor_front_left.getMotorControlHeader();
     memcpy(txData, leg_motor_front_left.getMotorControlData(), sizeof(txData));
     CAN_Send_Data(&hfdcan2, &legTxHeader1, txData);

    FDCAN_TxHeaderTypeDef legTxHeader2 = *leg_motor_front_right.getMotorControlHeader();
    memcpy(txData, leg_motor_front_right.getMotorControlData(), sizeof(txData));
    CAN_Send_Data(&hfdcan2, &legTxHeader2, txData);

    FDCAN_TxHeaderTypeDef legTxHeader3 = *leg_motor_rear_left.getMotorControlHeader();
    memcpy(txData, leg_motor_rear_left.getMotorControlData(), sizeof(txData));
    CAN_Send_Data(&hfdcan2, &legTxHeader3, txData);

    FDCAN_TxHeaderTypeDef legTxHeader4 = *leg_motor_rear_right.getMotorControlHeader();
    memcpy(txData, leg_motor_rear_right.getMotorControlData(), sizeof(txData));
    CAN_Send_Data(&hfdcan2, &legTxHeader4, txData);
}