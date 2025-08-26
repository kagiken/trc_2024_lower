#ifndef ROBOMASTER_MOTOR_GROUP_FDCAN_HPP
#define ROBOMASTER_MOTOR_GROUP_FDCAN_HPP

#include "robomaster_motor.hpp"
#include "fdcan.h"
#include <array>
#include <cstdint>

static constexpr uint32_t RM_CAN_ID_1 = 0x201;
static constexpr uint32_t RM_CAN_ID_2 = 0x202;
static constexpr uint32_t RM_CAN_ID_3 = 0x203;
static constexpr uint32_t RM_CAN_ID_4 = 0x204;
static constexpr uint32_t RM_CAN_ID_5 = 0x205;
static constexpr uint32_t RM_CAN_ID_6 = 0x206;
static constexpr uint32_t RM_CAN_ID_7 = 0x207;
static constexpr uint32_t RM_CAN_ID_8 = 0x208;
static constexpr uint8_t RM_CAN_MOTOR_NUM = 8;
constexpr uint8_t RM_CAN_GET_INDEX(uint32_t id) {
    return static_cast<uint8_t>(id - RM_CAN_ID_1);
}

/**
 * @brief RobomasterMotorGroup クラス
 *
 * 8個のロボマスター用モーターのポインタを保持し、
 * 送信は固定のCAN IDを用いて行います。
 * 固定のCAN IDは以下のとおりです:
 *   - グループ1 (モーター0～3): 0x200
 *   - グループ2 (モーター4～7): 0x1FF
 */
class RobomasterMotorGroupFdcan {
public:
    /**
     * @brief コンストラクタ
     * @param hcan CAN通信に使用するハンドル
     * @param motors 8個のロボマスター用モーターへのポインタ群
     */
    RobomasterMotorGroupFdcan(FDCAN_HandleTypeDef* hfdcan, const std::array<RobomasterMotor*, RM_CAN_MOTOR_NUM>& motors);
    virtual ~RobomasterMotorGroupFdcan() {}

    void SetMotorOutput(uint8_t motorIndex, float percentage);
    void SendCommands();
    // CANから受信したフィードバックを各モーターに転送する
    void ProcessFeedback(const FDCAN_RxHeaderTypeDef &rx_header, const uint8_t rx_data[8]);
    // 各モーターのフィードバック情報を出力する
    void PrintFeedback(uint8_t motorIndex) const;

    FDCAN_HandleTypeDef* getHandle() const { return hfdcan_; }
    
private:
    FDCAN_HandleTypeDef* hfdcan_;
    static constexpr uint32_t group1Id_ = 0x200; 
    static constexpr uint32_t group2Id_ = 0x1FF; 
    std::array<RobomasterMotor*, RM_CAN_MOTOR_NUM> motors_;
};

#endif // ROBOMASTER_MOTOR_GROUP_FDCAN_HPP