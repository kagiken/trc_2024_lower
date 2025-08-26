#pragma once

#include "odrive_enums.h"
#include "odrive_can_helpers.hpp"
#include "odrive_can_simple_messages.hpp"

// 同期処理用定数（非同期版では request() 等は使用しません）
#define REQUEST_PENDING 0xff

// ハードウェアインターフェース用ラッパーマクロ（STM32用ラッパーと合わせて使用）
#define CREATE_CAN_INTF_WRAPPER(TIntf) \
    static inline ODriveCanIntfWrapper wrap_can_intf(TIntf& intf) { \
        return { \
            &intf, \
            [](void* intf, uint32_t id, uint8_t length, const uint8_t* data) -> bool { \
                return sendMsg(*(TIntf*)intf, id, length, data); \
            }, \
            [](void* intf) { pumpEvents(*(TIntf*)intf); } \
        }; \
    }

struct ODriveCanIntfWrapper {
    bool sendMsg(uint32_t id, uint8_t length, const uint8_t* data) {
        return (*send_msg_)(can_intf_, id, length, data);
    }
    void pump_events() {
        (*pump_events_)(can_intf_);
    }
    void* can_intf_;
    bool (*send_msg_)(void* intf, uint32_t id, uint8_t length, const uint8_t* data);
    void (*pump_events_)(void* intf);
};

class ODriveCAN {
public:
    // コンストラクタ：初期化済みのCANラッパーとノードIDを指定
    ODriveCAN(const ODriveCanIntfWrapper& can_intf, uint32_t node_id)
        : can_intf_(can_intf), node_id_(node_id)
    {
        // 内部保存領域はゼロ初期化（必要に応じて初期値を設定）
    }

        // 送信コマンド用関数（各種セット系はそのまま）
        /**
     * @brief エラー状態をクリアするコマンドを送信します。
     * @return true 送信成功、false 送信失敗。
     */
    bool clearErrors();

    /**
     * @brief ODrive の軸状態を変更するコマンドを送信します。
     * @param requested_state 変更先の軸状態を指定します。指定できる状態は ODriveAxisState 列挙型で定義されています。  
     *   **AXIS_STATE_UNDEFINED (0):** 状態が未定義です。通常、明示的にこの状態に遷移させることはありません。
     * - **AXIS_STATE_IDLE (1):** 軸がアイドル状態となり、モーターは駆動されずに待機します。
     * - **AXIS_STATE_STARTUP_SEQUENCE (2):** 起動シーケンス中の状態で、システムの初期化や安全チェックが行われます。
     * - **AXIS_STATE_FULL_CALIBRATION_SEQUENCE (3):** フルキャリブレーションシーケンスを実行し、モーター、エンコーダ、電流測定の校正が行われます。
     * - **AXIS_STATE_MOTOR_CALIBRATION (4):** モーターキャリブレーションのみを実施します。
     * - **AXIS_STATE_ENCODER_INDEX_SEARCH (6):** エンコーダのインデックス検出を行い、正確な位置決めの基準を取得します。
     * - **AXIS_STATE_ENCODER_OFFSET_CALIBRATION (7):** エンコーダのオフセットを校正し、正しい位置推定を可能にします。
     * - **AXIS_STATE_CLOSED_LOOP_CONTROL (8):** 閉ループ制御状態に遷移し、PID制御などを通じて目標値に従いモーターを駆動します。
     * - **AXIS_STATE_LOCKIN_SPIN (9):** ロックインスピン状態に遷移し、エンコーダの初期キャリブレーションを行う際に使用されます。
     * - **AXIS_STATE_ENCODER_DIR_FIND (10):** エンコーダの方向を検出するための状態です。
     * - **AXIS_STATE_HOMING (11):** ホーミング操作中の状態で、機械的な原点検出が行われます。
     * - **AXIS_STATE_ENCODER_HALL_POLARITY_CALIBRATION (12):** エンコーダのホールセンサの極性を校正します。
     * - **AXIS_STATE_ENCODER_HALL_PHASE_CALIBRATION (13):** エンコーダのホールセンサの位相を校正し、正確な位置検出を実現します。
     * - **AXIS_STATE_ANTICOGGING_CALIBRATION (14):** アンチコギングキャリブレーションを実施し、モーターのコギング現象を低減します。
     * - **AXIS_STATE_HARMONIC_CALIBRATION (15):** ハーモニックキャリブレーションを行い、モーターの特性に基づいた補正を行います。
     * - **AXIS_STATE_HARMONIC_CALIBRATION_COMMUTATION (16):** ハーモニックキャリブレーションに伴うコミューテーション状態です。
     * @return true 送信成功、false 送信失敗。
     */
    bool setState(ODriveAxisState requested_state);

    /**
     * @brief コントローラモードと入力モードを設定するコマンドを送信します。
     * @param control_mode 制御モードを指定します。これは ODriveControlMode 列挙型に定義される値であり、例として以下が含まれます：
     * - CONTROL_MODE_VOLTAGE_CONTROL (0): 直接電圧制御。入力信号をそのまま電圧として適用します。
     * - CONTROL_MODE_TORQUE_CONTROL (1): トルク制御。指定されたトルク指令に従ってモーターを制御します。
     * - CONTROL_MODE_VELOCITY_CONTROL (2): 速度制御。目標速度に向けてモーターの出力を調整します。
     * - CONTROL_MODE_POSITION_CONTROL (3): 位置制御。目標位置に達するように制御します。
     *
     * @param input_mode 入力モードを指定します。これは ODriveInputMode 列挙型に定義される値であり、例として以下が挙げられます：
     * - INPUT_MODE_INACTIVE (0): 入力信号は無視され、外部からの制御は行われません。
     * - INPUT_MODE_PASSTHROUGH (1): 入力信号をそのまま利用して制御を行います。
     * - INPUT_MODE_VEL_RAMP (2): 速度ランプモード。急激な変化を抑え、スムーズな速度変化を実現します。
     * - INPUT_MODE_POS_FILTER (3): 位置フィルタモード。入力位置にフィルタをかけ、制御信号を滑らかにします。
     * - INPUT_MODE_TRAP_TRAJ (5): トラペゾイダル軌道生成モード。滑らかな加速・減速を実現するための軌道計画が適用されます。
     * @return true 送信成功、false 送信失敗。
     */
    bool setControllerMode(uint8_t control_mode, uint8_t input_mode);

    /**
     * @brief 目標位置と（オプションで）速度およびトルクのフィードフォワード値を設定するコマンドを送信します。
     * @param position 目標位置（単位：回転数、例: rev）。
     * @param velocity_feedforward 速度フィードフォワード値（単位：rev/s、デフォルトは 0.0）。
     * @param torque_feedforward トルクフィードフォワード値（単位：Nm、デフォルトは 0.0）。
     * @return true 送信成功、false 送信失敗。
     */
    bool setPosition(float position, float velocity_feedforward = 0.0f, float torque_feedforward = 0.0f);

    /**
     * @brief 目標速度と（オプションで）トルクフィードフォワード値を設定するコマンドを送信します。
     * @param velocity 目標速度（単位：rev/s）。
     * @param torque_feedforward トルクフィードフォワード値（単位：Nm、デフォルトは 0.0）。
     * @return true 送信成功、false 送信失敗。
     */
    bool setVelocity(float velocity, float torque_feedforward = 0.0f);

    /**
     * @brief 目標トルクを設定するコマンドを送信します。
     * @param torque 目標トルク（単位：Nm）。
     * @return true 送信成功、false 送信失敗。
     */
    bool setTorque(float torque);

    /**
     * @brief 速度リミットおよび電流（ソフトマックス）制限を設定するコマンドを送信します。
     * @param velocity_limit 速度リミット（単位：rev/s）。
     * @param current_soft_max 電流リミット（単位：A）。
     * @return true 送信成功、false 送信失敗。
     */
    bool setLimits(float velocity_limit, float current_soft_max);

    /**
     * @brief 位置制御のゲイン（Pos_Gain）を設定するコマンドを送信します。
     * @param pos_gain 位置ゲイン（単位：適宜、システムに依存）。
     * @return true 送信成功、false 送信失敗。
     */
    bool setPosGain(float pos_gain);

    /**
     * @brief 速度制御のゲイン（Vel_Gain）および積分ゲイン（Vel_Integrator_Gain）を設定するコマンドを送信します。
     * @param vel_gain 速度ゲイン（単位：Nm/(rev/s) など）。
     * @param vel_integrator_gain 速度積分ゲイン（単位：Nm/rev など）。
     * @return true 送信成功、false 送信失敗。
     */
    bool setVelGains(float vel_gain, float vel_integrator_gain);

    /**
     * @brief 絶対位置を設定するコマンドを送信します。
     * @param abs_pos 絶対位置（単位：rev）。
     * @return true 送信成功、false 送信失敗。
     */
    bool setAbsolutePosition(float abs_pos);

    /**
     * @brief トラペゾイダル軌道移動時の最大速度を設定するコマンドを送信します。
     * @param vel_limit 最大速度（単位：rev/s）。
     * @return true 送信成功、false 送信失敗。
     */
    bool setTrapezoidalVelLimit(float vel_limit);

    /**
     * @brief トラペゾイダル軌道移動時の加速リミットおよび減速リミットを設定するコマンドを送信します。
     * @param accel_limit 加速リミット（単位：rev/s^2）。
     * @param decel_limit 減速リミット（単位：rev/s^2）。
     * @return true 送信成功、false 送信失敗。
     */
    bool setTrapezoidalAccelLimits(float accel_limit, float decel_limit);

    /**
     * @brief リセットコマンドを送信します。
     * @param action リセット動作（例: 0 = Reboot、1 = Save Configuration、2 = Erase Configuration など）。
     * @return true 送信成功、false 送信失敗。
     */
    bool reset(uint8_t action = 0);

    // ゲッター：各受信メッセージの最新値を取得
    /**
     * @return const volatile Get_Encoder_Estimates_msg_t& 最新のエンコーダフィードバックメッセージ（位置・速度推定）。
     */
    const volatile Get_Encoder_Estimates_msg_t& getLatestFeedback() const { return m_feedback; }
    
    /**
     * @return const volatile Heartbeat_msg_t& 最新のハートビートメッセージ（軸状態、エラー状態、手続き結果）。
     */
    const volatile Heartbeat_msg_t& getLatestHeartbeat() const { return m_heartbeat; }
    
    /**
     * @return const volatile Get_Torques_msg_t& 最新のトルク情報メッセージ（目標トルクと実測トルク）。
     */
    const volatile Get_Torques_msg_t& getLatestTorques() const { return m_torques; }
    
    /**
     * @return const volatile Get_Version_msg_t& 最新のバージョン情報メッセージ（ファームウェア・ハードウェアのバージョン）。
     */
    const volatile Get_Version_msg_t& getLatestVersion() const { return m_version; }
    
    /**
     * @return const volatile Get_Error_msg_t& 最新のエラーメッセージ（エラー状態、ディスアーム理由）。
     */
    const volatile Get_Error_msg_t& getLatestError() const { return m_error; }
    
    /**
     * @return const volatile Get_Temperature_msg_t& 最新の温度情報メッセージ（FET温度、モーター温度）。
     */
    const volatile Get_Temperature_msg_t& getLatestTemperature() const { return m_temperature; }
    
    /**
     * @return const volatile Get_Iq_msg_t& 最新のIQ情報メッセージ（設定電流、実測電流）。
     */
    const volatile Get_Iq_msg_t& getLatestIq() const { return m_iq; }
    
    /**
     * @return const volatile Get_Bus_Voltage_Current_msg_t& 最新のDCバス電圧・電流情報メッセージ。
     */
    const volatile Get_Bus_Voltage_Current_msg_t& getLatestBusVI() const { return m_busVI; }
    
    /**
     * @return const volatile Get_Powers_msg_t& 最新の電力情報メッセージ（電気的パワー、機械的パワー）。
     */
    const volatile Get_Powers_msg_t& getLatestPowers() const { return m_powers; }
    
    /**
     * @return const volatile Address_msg_t& 最新のアドレス情報メッセージ（ノードID、シリアル番号、接続ID）。
     */
    const volatile Address_msg_t& getLatestAddress() const { return m_address; }
    
    /**
     * @return const volatile Estop_msg_t& 最新のエマージェンシーストップ（Estop）メッセージ。
     */
    const volatile Estop_msg_t& getLatestEstop() const { return m_estop; }
    

    // ハードウェア側（割り込みやポーリング）から呼び出す受信処理
    void onReceive(uint32_t id, uint8_t length, const uint8_t* data);

    // テンプレートによる送信関数
    template<typename T>
    bool send(const T& msg) {
        uint8_t data[8] = {};
        msg.encode_buf(data);
        return can_intf_.sendMsg((node_id_ << kNodeIdShift) | msg.cmd_id, msg.msg_length, data);
    }

    /**
     * @brief キャリブレーションと閉ループへの移行を自動で行い、最終的に軸が閉ループ状態であるかを返します。
     *
     * この関数は最新のハートビートメッセージから軸の状態を取得し、以下の処理を行います：
     * - 未キャリブレーション（AXIS_STATE_UNDEFINED）の場合：キャリブレーションを開始するため、AXIS_STATE_FULL_CALIBRATION_SEQUENCE を送信します。
     * - キャリブレーション中（AXIS_STATE_FULL_CALIBRATION_SEQUENCE、AXIS_STATE_MOTOR_CALIBRATION、AXIS_STATE_ENCODER_OFFSET_CALIBRATION 等）の場合：何もしません。
     * - キャリブレーション済みでアイドル状態（AXIS_STATE_IDLE）の場合：閉ループ状態に移行するため、AXIS_STATE_CLOSED_LOOP_CONTROL を送信します。
     * - 既に閉ループ状態（AXIS_STATE_CLOSED_LOOP_CONTROL）の場合：true を返します。
     *
     * @return true 軸が閉ループ状態の場合
     * @return false それ以外の場合
     */
    bool ensureClosedLoop();

private:
    // CANインターフェースのラッパー
    ODriveCanIntfWrapper can_intf_;
    uint32_t node_id_;

    static const uint8_t kNodeIdShift = 5;
    static const uint8_t kCmdIdBits = 0x1F;

    // 各受信メッセージの内部保存領域（volatileにして最新値が常に読み出せるように）
    volatile Get_Encoder_Estimates_msg_t m_feedback;
    volatile Heartbeat_msg_t            m_heartbeat;
    volatile Get_Torques_msg_t          m_torques;
    volatile Get_Version_msg_t          m_version;
    volatile Get_Error_msg_t            m_error;
    volatile Get_Temperature_msg_t      m_temperature;
    volatile Get_Iq_msg_t               m_iq;
    volatile Get_Bus_Voltage_Current_msg_t m_busVI;
    volatile Get_Powers_msg_t           m_powers;
    volatile Address_msg_t              m_address;
    volatile Estop_msg_t                m_estop;
};
