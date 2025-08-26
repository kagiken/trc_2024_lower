# ODriveCAN STM32 モジュール
このモジュールは、STM32 マイコン上で ODrive（モーター制御ボード）との CAN 通信を行うためのライブラリ群です。ODriveCAN モジュールは、コマンド送信および受信メッセージの非同期処理を実現し、ユーザーは主に以下の関数を利用してモーターの状態制御やフィードバックの取得が可能です。

## 開発過程
[ODriveArduino](https://github.com/odriverobotics/ODriveArduino/tree/master)を参考にできるだけ基の関数を維持したままSTM32用に書き換えたモジュールです。  
但し、CAN割り込みでの動作を想定しているためブロッキングではなく、**非同期で処理できるように一部関数が大幅に書き換えられています**。

## ファイル構成
* can_helpers.hpp  
CAN 信号のビット操作（エンコード／デコード）を行う低レベルのヘルパー関数が定義されています。CAN バッファ内のデータを読み書きする際の共通処理がまとめられています。

* can_simple_messages.hpp  
ODrive との通信に用いる各種 CAN メッセージ（例：バージョン、ハートビート、エラー、フィードバックなど）の定義が記述されています。各メッセージはエンコード／デコード関数を備えており、メッセージフォーマットが統一されています。

* ODriveSTM32CAN.hpp  
STM32 の HAL ライブラリを使用した CAN 通信のハードウェア固有ラッパーです。CAN メッセージの送受信を抽象化し、ODriveCAN クラスから利用できるようにしています。

* ODriveCAN.h / ODriveCAN.cpp  
ODrive へのコマンド送信や、受信メッセージの非同期処理を行う高レベルなインターフェースです。
主な送信コマンド関数（後述）と、受信した最新のメッセージを内部に保持し、ゲッター関数を通じて読み出す仕組みが実装されています。

## 主な関数の説明
以下は、主に main で呼び出す可能性のある送信コマンド関数とその引数の説明です。
### 送信コマンド用関数
* bool clearErrors()  
ODrive のエラー状態をクリアするコマンドを送信します。  
@return 送信成功なら true、失敗なら false。  

* bool setState(ODriveAxisState requested_state)  
ODrive の軸状態を変更するためのコマンドです。  
@param requested_state: 変更先の軸状態（例: AXIS_STATE_IDLE、AXIS_STATE_FULL_CALIBRATION_SEQUENCE など）。  
@return 成功時は true。

* bool setControllerMode(uint8_t control_mode, uint8_t input_mode)  
ODrive の制御モードと入力モードを設定するコマンドです。  
@param control_mode: 制御モード。例として CONTROL_MODE_VOLTAGE_CONTROL（0）、CONTROL_MODE_TORQUE_CONTROL（1）、CONTROL_MODE_VELOCITY_CONTROL（2）、CONTROL_MODE_POSITION_CONTROL（3）など。   
@param input_mode: 入力モード。例として INPUT_MODE_INACTIVE（0）、INPUT_MODE_PASSTHROUGH（1）、INPUT_MODE_VEL_RAMP（2）、INPUT_MODE_POS_FILTER（3）、INPUT_MODE_TRAP_TRAJ（5）など。  
@return 成功時は true。

* bool setPosition(float position, float velocity_feedforward = 0.0f, float torque_feedforward = 0.0f)  
目標位置を設定するコマンドです。  
@param position: 目標位置（単位：回転数、例：rev）。  
@param velocity_feedforward: オプションの速度フィードフォワード値（rev/s）。  
@param torque_feedforward: オプションのトルクフィードフォワード値（Nm）。  
@return 成功時は true。  

* bool setVelocity(float velocity, float torque_feedforward = 0.0f)  
目標速度を設定するコマンドです。  
@param velocity: 目標速度（rev/s）。  
@param torque_feedforward: オプションのトルクフィードフォワード値（Nm）。  
@return 成功時は true。  

* bool setTorque(float torque)  
目標トルクを設定するコマンドです。  
@param torque: 目標トルク（Nm）。  
@return 成功時は true。  

* bool setLimits(float velocity_limit, float current_soft_max)  
速度リミットおよび電流（ソフトマックス）制限を設定するコマンドです。  
@param velocity_limit: 速度リミット（rev/s）。  
@param current_soft_max: 電流制限（A）。  
@return 成功時は true。  

* bool setPosGain(float pos_gain)  
位置制御ゲインを設定するコマンドです。  
@param pos_gain: 位置ゲイン（システムに依存した単位）。  
@return 成功時は true。  

* bool setVelGains(float vel_gain, float vel_integrator_gain)  
速度制御ゲインおよび速度積分ゲインを設定するコマンドです。  
@param vel_gain: 速度ゲイン（例: Nm/(rev/s)）。  
@param vel_integrator_gain: 速度積分ゲイン（例: Nm/rev）。  
@return 成功時は true。  

* bool setAbsolutePosition(float abs_pos)  
絶対位置を設定するコマンドです。  
@param abs_pos: 絶対位置（rev）。  
@return 成功時は true。  

* bool setTrapezoidalVelLimit(float vel_limit)  
トラペゾイダル軌道移動時の最大速度を設定するコマンドです。  
@param vel_limit: 最大速度（rev/s）。  
@return 成功時は true。  

* bool setTrapezoidalAccelLimits(float accel_limit, float decel_limit)  
トラペゾイダル軌道移動時の加速および減速リミットを設定するコマンドです。  
@param accel_limit: 加速リミット（rev/s²）。  
@param decel_limit: 減速リミット（rev/s²）。  
@return 成功時は true。  

* bool reset(uint8_t action = 0)  
ODrive のリセットコマンドを送信します。  
@param action: リセットの動作を指定します。例えば、0 なら再起動、1 なら設定の保存、2 なら設定の消去など。  
@return 成功時は true。  

### 受信データ取得用ゲッター関数
ODriveCAN は、受信した最新の各種フィードバック・応答メッセージを内部に保持しています。これらの最新値は、以下のゲッター関数から取得できます。
* getLatestFeedback()  
最新のエンコーダフィードバック（位置・速度）を返します。

* getLatestHeartbeat()  
最新のハートビート（軸状態、エラー、手続き結果など）を返します。

* getLatestTorques()  
最新のトルク情報（目標トルク、実測トルク）を返します。

* getLatestVersion()  
最新のバージョン情報（ファームウェア・ハードウェアのバージョン）を返します。

* getLatestError()  
最新のエラーメッセージ（エラー状態、ディスアーム理由など）を返します。

* getLatestTemperature()  
最新の温度情報（FET温度、モーター温度）を返します。

* getLatestIq()  
最新の IQ（設定電流と実測電流）を返します。

* getLatestBusVI()  
最新の DCバス電圧・電流情報を返します。

* getLatestPowers()  
最新の電力情報（電気的・機械的パワー）を返します。

* getLatestAddress()  
最新のアドレス情報（ノードID、シリアル番号、接続ID）を返します。

*  getLatestEstop()
最新のエマージェンシーストップ（Estop）メッセージを返します。

## 使い方の概要
```cpp
#include  "odrive_stm_can.hpp"

int main() {
    // STM32用CANラッパー作成
    ODriveCanIntfWrapper can_wrapper = wrap_can_intf(hcan1);
    // ODrive のノードID（例: 0）を指定してインスタンス作成
    uint32_t odrive_node_id = 0;
    static ODriveCAN odrive0(can_wrapper, odrive_node_id);

    odrive0.setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
    odrive0.setControllerMode(ODriveControlMode::CONTROL_MODE_VELOCITY_CONTROL, 1);

    float targetVelocity = 5.0f;
    odrive0.setVelocity(targetVelocity);

    while(1) {
        printf("odrive0 velocity: %f\n\r", g_odrive0->getLatestFeedback().Vel_Estimate);
    }
}


// CAN割り込み
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan) {
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK) {
        g_odrive0->onReceive((rx_header.IDE == CAN_ID_EXT) ? (rx_header.ExtId | 0x80000000) : rx_header.StdId, rx_header.DLC, rx_data);
    }
}

```
