#include "robomaster_motor_group.hpp"
#include <cstring>
#include <cmath>
#include <algorithm>
#include <cstdio>

RobomasterMotorGroup::RobomasterMotorGroup(CAN_HandleTypeDef* hcan, const std::array<RobomasterMotor*, RM_CAN_MOTOR_NUM>& motors)
    : hcan_(hcan), motors_(motors)
{
}

void RobomasterMotorGroup::SetMotorOutput(uint8_t motorIndex, float percentage) {
    if (motorIndex < RM_CAN_MOTOR_NUM && motors_[motorIndex] != nullptr) {
        motors_[motorIndex]->SetOutput(percentage);
    }
}

void RobomasterMotorGroup::SendCommands() {
    uint8_t txData[8];
    uint32_t mailbox;
    CAN_TxHeaderTypeDef txHeader;
    txHeader.IDE = CAN_ID_STD;
    txHeader.RTR = CAN_RTR_DATA;
    txHeader.DLC = 8;
    txHeader.TransmitGlobalTime = DISABLE;

    // グループ1: モーター 0～3
    for (uint8_t i = 0; i < 4; ++i) {
        int16_t cmd = motors_[i]->getCommand();
        txData[i * 2] = (cmd >> 8) & 0xFF;
        txData[i * 2 + 1] = cmd & 0xFF;
    }
    txHeader.StdId = group1Id_;
    HAL_CAN_AddTxMessage(hcan_, &txHeader, txData, &mailbox);

    // グループ2: モーター 4～7
    for (uint8_t i = 0; i < 4; ++i) {
        int16_t cmd = motors_[i + 4]->getCommand();
        txData[i * 2] = (cmd >> 8) & 0xFF;
        txData[i * 2 + 1] = cmd & 0xFF;
    }
    txHeader.StdId = group2Id_;
    HAL_CAN_AddTxMessage(hcan_, &txHeader, txData, &mailbox);
}

void RobomasterMotorGroup::ProcessFeedback(const CAN_RxHeaderTypeDef &rx_header, const uint8_t rx_data[8]) {
    // 受信CAN IDが 0x201～0x208 であると仮定
    if (rx_header.StdId < RM_CAN_ID_1 || rx_header.StdId > RM_CAN_ID_8) {
        return;
    }
    uint8_t index = RM_CAN_GET_INDEX(rx_header.StdId);
    if (index >= RM_CAN_MOTOR_NUM) return;

    // 各モーター自身でCANフィードバックを更新する
    motors_[index]->UpdateFeedbackFromCAN(rx_data);
}

void RobomasterMotorGroup::PrintFeedback(uint8_t motorIndex) const {
    if (motorIndex < RM_CAN_MOTOR_NUM && motors_[motorIndex] != nullptr) {
        auto motor = motors_[motorIndex];
        printf("Motor %d: Raw Angle = %u, Converted Angle = %.2f deg, Raw RPM = %d, Converted RPM = %.2f, Angular Velocity = %.2f rad/s, Linear Speed = %.2f m/s, Current = %.2f, Temp = %d\n\r",
               motorIndex,
               motor->GetRawAngle(),
               motor->GetConvertedAngle(),
               motor->GetRawSpeed(),
               motor->GetConvertedRPM(),
               motor->GetConvertedAngularVelocity(),
               motor->GetConvertedLinearSpeed(),
               (static_cast<float>(motor->GetRawCurrent()) / 16384.0f) * 20.0f,
               motor->GetTemperature());
    }
}
