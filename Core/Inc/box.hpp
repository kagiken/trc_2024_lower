#ifndef BOX_AUTO_HPP
#define BOX_AUTO_HPP
#ifndef ARM_CONTROLLER_HPP
#define ARM_CONTROLLER_HPP

#include "main.h"
#include "robomaster_motor.hpp" // RoboMasterモータークラスのヘッダ

// アームの一連の動作（シーケンス）の状態を定義
typedef enum {
    SEQ_IDLE,
    SEQ_OPENING,
    SEQ_LOWERING,
    SEQ_RAISING,
    SEQ_CLOSING,
    SEQ_DONE
} ArmSequenceState_t;

class ArmController {
public:
    // コンストラクタ（設計図から実体を作るときに呼ばれる）
    ArmController(RobomasterMotor* box_motor, RobomasterMotor* arm_motor);

    // 「開く→下げる→閉じる」シーケンスを開始する
    void startDownSequence();

    // 「開く→上げる→閉じる」シーケンスを開始する
    void startUpSequence();

    // 状態機械（ステートマシン）を実行する（メインループで常に呼び出す）
    void run();
    void printDebugInfo(const char* arm_name);

private:
    // このアームが操作するモーター
    RobomasterMotor* box_motor_;
    RobomasterMotor* arm_motor_;

    // 各アームが持つ、それぞれの状態とタイマー
    ArmSequenceState_t current_state_;
    uint32_t timer_;

    // 完了判定を行う、内部だけで使う関数
    bool isBoxOpenComplete();
    bool isBoxCloseComplete();
    bool isArmDownComplete();
    bool isArmUpComplete();

    const char* getStateString() const;
};

#endif // ARM_CONTROLLER_HPP
// enum BoxAutoState {
//     BOX_AUTO_START,
//     BOX_AUTO_STEP2,
//     BOX_AUTO_STEP3,
//     BOX_AUTO_STEP4,
//     BOX_IDLE,
//     BOX_OPEN,
//     BOX_ARM_DOWN,
//     BOX_CLOSE,
//     BOX_ARM_UP,
//     BOX_DONE
// };

// void Receive_Ros_Command();
// void setup_box();
// void start_auto_collect_box();
// int box_manual_control(int manual_command);
// void collect_box();

// int box_open();
// int box_close();
// int arm_down();
// int arm_up();


#endif