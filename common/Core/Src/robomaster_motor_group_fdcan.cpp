#include "robomaster_motor_group_fdcan.hpp"
#include <cstring>
#include <cmath>
#include <algorithm>
#include <cstdio>

RobomasterMotorGroupFdcan::RobomasterMotorGroupFdcan(FDCAN_HandleTypeDef* hfdcan, const std::array<RobomasterMotor*, RM_CAN_MOTOR_NUM>& motors)
    : hfdcan_(hfdcan), motors_(motors)
{
}

void RobomasterMotorGroupFdcan::SetMotorOutput(uint8_t motorIndex, float percentage) {
    if (motorIndex < RM_CAN_MOTOR_NUM && motors_[motorIndex] != nullptr) {
        motors_[motorIndex]->SetOutput(percentage);
    }
}

void RobomasterMotorGroupFdcan::SendCommands() {
    uint8_t txData[8];
    uint32_t mailbox;
    FDCAN_TxHeaderTypeDef txHeader;
    txHeader.IdType = FDCAN_STANDARD_ID;
    txHeader.TxFrameType = FDCAN_DATA_FRAME;
    txHeader.DataLength = FDCAN_DLC_BYTES_8;
    txHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    txHeader.BitRateSwitch = FDCAN_BRS_OFF;
    txHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    txHeader.MessageMarker = 0;

    // グループ1: モーター 0～3
    for (uint8_t i = 0; i < 4; ++i) {
        int16_t cmd = motors_[i]->getCommand();
        txData[i * 2] = (cmd >> 8) & 0xFF;
        txData[i * 2 + 1] = cmd & 0xFF;
    }
    txHeader.Identifier = group1Id_;
    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan_, &txHeader, txData);

    // グループ2: モーター 4～7
    for (uint8_t i = 0; i < 4; ++i) {
        int16_t cmd = motors_[i + 4]->getCommand();
        txData[i * 2] = (cmd >> 8) & 0xFF;
        txData[i * 2 + 1] = cmd & 0xFF;
    }
    txHeader.Identifier = group2Id_;
    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan_, &txHeader, txData);
}

void RobomasterMotorGroupFdcan::ProcessFeedback(const FDCAN_RxHeaderTypeDef &rx_header, const uint8_t rx_data[8]) {
    // 受信CAN IDが 0x201～0x208 であると仮定
    if (rx_header.Identifier < RM_CAN_ID_1 || rx_header.Identifier > RM_CAN_ID_8) {
        return;
    }
    uint8_t index = RM_CAN_GET_INDEX(rx_header.Identifier);
    if (index >= RM_CAN_MOTOR_NUM) return;

    // 各モーター自身でCANフィードバックを更新する
    motors_[index]->UpdateFeedbackFromCAN(rx_data);
}

void RobomasterMotorGroupFdcan::PrintFeedback(uint8_t motorIndex) const {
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