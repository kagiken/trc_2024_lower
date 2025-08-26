// GPIOモードの設定（各GPIOピンの機能を選択）
// 参考: https://docs.odriverobotics.com/ (「GPIO」関連の項目)
enum ODriveGpioMode {
    GPIO_MODE_DIGITAL                        = 0,  // デジタル入出力モード
    GPIO_MODE_DIGITAL_PULL_UP                = 1,  // 内部プルアップ抵抗付きデジタル入出力
    GPIO_MODE_DIGITAL_PULL_DOWN              = 2,  // 内部プルダウン抵抗付きデジタル入出力
    GPIO_MODE_ANALOG_IN                      = 3,  // アナログ入力モード
    GPIO_MODE_UART_A                         = 4,  // UART（シリアル通信）機能 A用
    GPIO_MODE_UART_B                         = 5,  // UART（シリアル通信）機能 B用
    GPIO_MODE_UART_C                         = 6,  // UART（シリアル通信）機能 C用
    GPIO_MODE_CAN_A                          = 7,  // CANバス通信用（モードA）
    GPIO_MODE_I2C_A                          = 8,  // I2C通信用（モードA）
    GPIO_MODE_SPI_A                          = 9,  // SPI通信用（モードA）
    GPIO_MODE_PWM                            = 10, // PWM出力モード（パルス幅変調）
    GPIO_MODE_ENC0                           = 11, // エンコーダ入力モード0
    GPIO_MODE_ENC1                           = 12, // エンコーダ入力モード1
    GPIO_MODE_ENC2                           = 13, // エンコーダ入力モード2
    GPIO_MODE_MECH_BRAKE                     = 14, // 機械的ブレーキ制御用
    GPIO_MODE_STATUS                         = 15, // 状態表示用（ステータス出力）
    GPIO_MODE_BRAKE_RES                      = 16, // ブレーキ抵抗制御用
    GPIO_MODE_AUTO                           = 17, // 自動割り当て（ピンの使用状況に応じた自動設定）
};

// ストリームプロトコルの種類
// （ODriveがシリアルや標準出力にデータを送る際のプロトコルを選択）
enum ODriveStreamProtocolType {
    STREAM_PROTOCOL_TYPE_FIBRE               = 0,  // Fibreプロトコル（専用のプロトコル）
    STREAM_PROTOCOL_TYPE_ASCII               = 1,  // ASCIIテキストベースのプロトコル
    STREAM_PROTOCOL_TYPE_STDOUT              = 2,  // 標準出力（stdout）への出力
    STREAM_PROTOCOL_TYPE_ASCII_AND_STDOUT    = 3,  // ASCII出力と標準出力の両方
    STREAM_PROTOCOL_TYPE_OTHER               = 4,  // その他のプロトコル
};

// CANメッセージ用プロトコルの種類
// （ODriveがCANバスで使用するプロトコル。ここでは「シンプル」なプロトコルが定義される）
enum ODriveProtocol {
    PROTOCOL_NONE                            = 0x00000000,  // プロトコル未設定（使用しない）
    PROTOCOL_SIMPLE                          = 0x00000001,  // シンプルCANプロトコル（基本的なCANメッセージ交換）
};

// 軸の状態を示す列挙型
// （ODriveの各軸がどの状態にあるかを示す。キャリブレーション、閉ループ制御などの状態が含まれる）
enum ODriveAxisState {
    AXIS_STATE_UNDEFINED                     = 0,  // 未定義の状態
    AXIS_STATE_IDLE                          = 1,  // アイドル状態（待機中）
    AXIS_STATE_STARTUP_SEQUENCE              = 2,  // スタートアップシーケンス中
    AXIS_STATE_FULL_CALIBRATION_SEQUENCE     = 3,  // フルキャリブレーションシーケンス中
    AXIS_STATE_MOTOR_CALIBRATION             = 4,  // モータキャリブレーション中
    AXIS_STATE_ENCODER_INDEX_SEARCH          = 6,  // エンコーダインデックスパルス探索中
    AXIS_STATE_ENCODER_OFFSET_CALIBRATION    = 7,  // エンコーダオフセットキャリブレーション中
    AXIS_STATE_CLOSED_LOOP_CONTROL           = 8,  // 閉ループ制御中
    AXIS_STATE_LOCKIN_SPIN                   = 9,  // ロックインスピン（ロックインキャリブレーション）中
    AXIS_STATE_ENCODER_DIR_FIND              = 10, // エンコーダの方向確認中
    AXIS_STATE_HOMING                        = 11, // ホーミング（原点復帰）中
    AXIS_STATE_ENCODER_HALL_POLARITY_CALIBRATION = 12, // ホールセンサ極性キャリブレーション中
    AXIS_STATE_ENCODER_HALL_PHASE_CALIBRATION = 13, // ホールセンサ位相キャリブレーション中
    AXIS_STATE_ANTICOGGING_CALIBRATION       = 14, // アンチコギング補償キャリブレーション中
    AXIS_STATE_HARMONIC_CALIBRATION          = 15, // ハーモニックキャリブレーション中
    AXIS_STATE_HARMONIC_CALIBRATION_COMMUTATION = 16, // ハーモニックキャリブレーションに伴うコミュテーション調整中
};

// コントローラの制御モード
// （ODriveがモータ制御を行う際の入力信号の解釈方法を指定）
enum ODriveControlMode {
    CONTROL_MODE_VOLTAGE_CONTROL             = 0,  // 電圧制御モード（オープンループ）※ジンバルモータ用(?)
    CONTROL_MODE_TORQUE_CONTROL              = 1,  // トルク制御モード
    CONTROL_MODE_VELOCITY_CONTROL            = 2,  // 速度制御モード（クローズドループ）
    CONTROL_MODE_POSITION_CONTROL            = 3,  // 位置制御モード（クローズドループ）
};

// コンポーネントの状態を表す列挙型
// （各サブシステムの動作状況や応答の状態を示す）
enum ODriveComponentStatus {
    COMPONENT_STATUS_NOMINAL                 = 0,  // 正常動作中
    COMPONENT_STATUS_NO_RESPONSE             = 1,  // 応答なし
    COMPONENT_STATUS_INVALID_RESPONSE_LENGTH = 2,  // 応答長が不正
    COMPONENT_STATUS_PARITY_MISMATCH         = 3,  // パリティエラー
    COMPONENT_STATUS_ILLEGAL_HALL_STATE      = 4,  // ホールセンサ状態が不正
    COMPONENT_STATUS_POLARITY_NOT_CALIBRATED = 5,  // 極性キャリブレーション未実施
    COMPONENT_STATUS_PHASES_NOT_CALIBRATED   = 6,  // フェーズキャリブレーション未実施
    COMPONENT_STATUS_NUMERICAL_ERROR         = 7,  // 数値演算エラー
    COMPONENT_STATUS_MISSING_INPUT           = 8,  // 入力信号が不足
    COMPONENT_STATUS_RELATIVE_MODE           = 9,  // 相対モードでの動作
    COMPONENT_STATUS_UNCONFIGURED            = 10, // 未設定
    COMPONENT_STATUS_OVERSPEED               = 11, // 速度超過
    COMPONENT_STATUS_INDEX_NOT_FOUND         = 12, // エンコーダインデックスが検出できず
    COMPONENT_STATUS_BAD_CONFIG              = 13, // 設定不良
    COMPONENT_STATUS_NOT_ENABLED             = 14, // 有効化されていない
    COMPONENT_STATUS_SPINOUT_DETECTED        = 15, // スピンアウト（急激な逆転など）が検出された
};

// ODriveのエラーコード（ビットマスク）
// それぞれのビットが異なるエラー状態を示す
enum ODriveError {
    ODRIVE_ERROR_NONE                        = 0x00000000,  // エラーなし
    ODRIVE_ERROR_INITIALIZING                = 0x00000001,  // 初期化中のエラー
    ODRIVE_ERROR_SYSTEM_LEVEL                = 0x00000002,  // システムレベルのエラー
    ODRIVE_ERROR_TIMING_ERROR                = 0x00000004,  // タイミングエラー
    ODRIVE_ERROR_MISSING_ESTIMATE            = 0x00000008,  // 状態推定値が得られない
    ODRIVE_ERROR_BAD_CONFIG                  = 0x00000010,  // 設定不良エラー
    ODRIVE_ERROR_DRV_FAULT                   = 0x00000020,  // ドライバ側の障害
    ODRIVE_ERROR_MISSING_INPUT               = 0x00000040,  // 入力信号不足
    ODRIVE_ERROR_DC_BUS_OVER_VOLTAGE         = 0x00000100,  // DCバス電圧が上限を超えている
    ODRIVE_ERROR_DC_BUS_UNDER_VOLTAGE        = 0x00000200,  // DCバス電圧が下限を下回っている
    ODRIVE_ERROR_DC_BUS_OVER_CURRENT         = 0x00000400,  // DCバス電流が過大
    ODRIVE_ERROR_DC_BUS_OVER_REGEN_CURRENT   = 0x00000800,  // DCバス再生電流が過大
    ODRIVE_ERROR_CURRENT_LIMIT_VIOLATION     = 0x00001000,  // 電流制限違反
    ODRIVE_ERROR_MOTOR_OVER_TEMP             = 0x00002000,  // モータ温度過高
    ODRIVE_ERROR_INVERTER_OVER_TEMP          = 0x00004000,  // インバータ温度過高
    ODRIVE_ERROR_VELOCITY_LIMIT_VIOLATION    = 0x00008000,  // 速度制限違反
    ODRIVE_ERROR_POSITION_LIMIT_VIOLATION    = 0x00010000,  // 位置制限違反
    ODRIVE_ERROR_WATCHDOG_TIMER_EXPIRED      = 0x01000000,  // ウォッチドッグタイマーのタイムアウト
    ODRIVE_ERROR_ESTOP_REQUESTED             = 0x02000000,  // 緊急停止要求
    ODRIVE_ERROR_SPINOUT_DETECTED            = 0x04000000,  // スピンアウトが検出された
    ODRIVE_ERROR_BRAKE_RESISTOR_DISARMED     = 0x08000000,  // ブレーキ抵抗が非アーム状態
    ODRIVE_ERROR_THERMISTOR_DISCONNECTED     = 0x10000000,  // サーミスタが接続されていない
    ODRIVE_ERROR_CALIBRATION_ERROR           = 0x40000000,  // キャリブレーションエラー
};

// プロシージャの結果コード
// （キャリブレーションやその他の手続きの結果を示す）
enum ODriveProcedureResult {
    PROCEDURE_RESULT_SUCCESS                 = 0,  // 手続き成功
    PROCEDURE_RESULT_BUSY                    = 1,  // 手続き中（ビジー状態）
    PROCEDURE_RESULT_CANCELLED               = 2,  // 手続きがキャンセルされた
    PROCEDURE_RESULT_DISARMED                = 3,  // システムがディスアーム状態
    PROCEDURE_RESULT_NO_RESPONSE             = 4,  // 応答なし
    PROCEDURE_RESULT_POLE_PAIR_CPR_MISMATCH  = 5,  // ポールペア数/CPR不一致
    PROCEDURE_RESULT_PHASE_RESISTANCE_OUT_OF_RANGE = 6,  // 位相抵抗値が許容範囲外
    PROCEDURE_RESULT_PHASE_INDUCTANCE_OUT_OF_RANGE = 7,  // 位相インダクタンス値が許容範囲外
    PROCEDURE_RESULT_UNBALANCED_PHASES       = 8,  // フェーズ間の不均衡が検出された
    PROCEDURE_RESULT_INVALID_MOTOR_TYPE      = 9,  // 無効なモータタイプが指定された
    PROCEDURE_RESULT_ILLEGAL_HALL_STATE      = 10, // ホールセンサの状態が不正
    PROCEDURE_RESULT_TIMEOUT                 = 11, // タイムアウト
    PROCEDURE_RESULT_HOMING_WITHOUT_ENDSTOP  = 12, // エンドストップ未使用でのホーミング試行
    PROCEDURE_RESULT_INVALID_STATE           = 13, // 不正な状態での手続き要求
    PROCEDURE_RESULT_NOT_CALIBRATED          = 14, // キャリブレーション未実施
    PROCEDURE_RESULT_NOT_CONVERGING          = 15, // 収束せず手続き失敗
};

// エンコーダの識別子
// （ODriveで使用可能な各種エンコーダの種類を示す）
enum ODriveEncoderId {
    ENCODER_ID_NONE                          = 0,  // エンコーダなし
    ENCODER_ID_INC_ENCODER0                  = 1,  // インクリメンタルエンコーダ 0
    ENCODER_ID_INC_ENCODER1                  = 2,  // インクリメンタルエンコーダ 1
    ENCODER_ID_INC_ENCODER2                  = 3,  // インクリメンタルエンコーダ 2
    ENCODER_ID_SENSORLESS_ESTIMATOR          = 4,  // センサレス推定器（位置推定アルゴリズム）
    ENCODER_ID_SPI_ENCODER0                  = 5,  // SPI接続エンコーダ 0
    ENCODER_ID_SPI_ENCODER1                  = 6,  // SPI接続エンコーダ 1
    ENCODER_ID_SPI_ENCODER2                  = 7,  // SPI接続エンコーダ 2
    ENCODER_ID_HALL_ENCODER0                 = 8,  // ホールセンサエンコーダ 0
    ENCODER_ID_HALL_ENCODER1                 = 9,  // ホールセンサエンコーダ 1
    ENCODER_ID_RS485_ENCODER0                = 10, // RS485接続エンコーダ 0
    ENCODER_ID_RS485_ENCODER1                = 11, // RS485接続エンコーダ 1
    ENCODER_ID_RS485_ENCODER2                = 12, // RS485接続エンコーダ 2
    ENCODER_ID_ONBOARD_ENCODER0              = 13, // ボード内蔵エンコーダ 0
    ENCODER_ID_ONBOARD_ENCODER1              = 14, // ボード内蔵エンコーダ 1
};

// SPIエンコーダの動作モード
// （各SPIエンコーダチップに合わせた設定モード）
enum ODriveSpiEncoderMode {
    SPI_ENCODER_MODE_DISABLED                = 0, // SPIエンコーダ無効
    SPI_ENCODER_MODE_RLS                     = 1, // RLSモード（特定のSPIエンコーダチップ用）
    SPI_ENCODER_MODE_AMS                     = 2, // AMSモード（AMS製エンコーダ用）
    SPI_ENCODER_MODE_CUI                     = 3, // CUIモード（CUI製エンコーダ用）
    SPI_ENCODER_MODE_AEAT                    = 4, // AEATモード（AEAT製エンコーダ用）
    SPI_ENCODER_MODE_MA732                   = 5, // MA732モード（MA732製エンコーダ用）
    SPI_ENCODER_MODE_TLE                     = 6, // TLEモード（TLE製エンコーダ用）
    SPI_ENCODER_MODE_BISSC                   = 7, // BISSCモード（BISSC製エンコーダ用）
    SPI_ENCODER_MODE_NOVOHALL                = 8, // NOVOHALLモード（NOVOHALL製エンコーダ用）
};

// RS485エンコーダの動作モード
// （RS485接続のエンコーダに対する通信プロトコルの設定）
enum ODriveRs485EncoderMode {
    RS485_ENCODER_MODE_DISABLED              = 0, // RS485エンコーダ無効
    RS485_ENCODER_MODE_AMT21_POLLING         = 1, // AMT21モード（ポーリング方式）
    RS485_ENCODER_MODE_AMT21_EVENT_DRIVEN    = 2, // AMT21モード（イベント駆動方式）
    RS485_ENCODER_MODE_MBS                   = 3, // MBSプロトコルモード
    RS485_ENCODER_MODE_ODRIVE_OA1            = 4, // ODrive専用プロトコルモード OA1
};

// コントローラ入力モード
// （ODriveが入力信号をどのように解釈するかの設定）
enum ODriveInputMode {
    INPUT_MODE_INACTIVE                      = 0, // 入力無効
    INPUT_MODE_PASSTHROUGH                   = 1, // 入力信号をそのまま反映（パススルー）
    INPUT_MODE_VEL_RAMP                      = 2, // 速度ランプ（滑らかな加減速制御）
    INPUT_MODE_POS_FILTER                    = 3, // 位置フィルタリング（平滑化）
    INPUT_MODE_MIX_CHANNELS                  = 4, // 複数チャネルのミックス（複合入力）※プログラム作成時未実装
    INPUT_MODE_TRAP_TRAJ                     = 5, // 台形軌道（トラペゾイド）制御
    INPUT_MODE_TORQUE_RAMP                   = 6, // トルクリンプ（滑らかなトルク変化）
    INPUT_MODE_MIRROR                        = 7, // 入力のミラーリング（反転コピー）※Odrive S1・Proは使用不可
    INPUT_MODE_TUNING                        = 8, // チューニング用（実験的・調整用）
};

// モータタイプ
// （接続するモータの種類に合わせた設定） 
enum ODriveMotorType {
    MOTOR_TYPE_HIGH_CURRENT                  = 0, // 高電流モータ（一般的なブラシレスモータ）
    MOTOR_TYPE_GIMBAL                        = 2, // ジンバル用モータ（低速高精度回転）
    MOTOR_TYPE_ACIM                          = 3, // AC誘導モータ用（インダクションモータ）
};

// サーミスタ（温度センサ）のモード
// （使用する温度センサの特性に合わせた補正モデル）
enum ODriveThermistorMode {
    THERMISTOR_MODE_NTC                      = 1, // NTCサーミスタ（負の温度係数）
    THERMISTOR_MODE_QUADRATIC                = 2, // 二次関数近似モデル
    THERMISTOR_MODE_PT1000                   = 3, // PT1000（プラチナ抵抗温度センサ）
    THERMISTOR_MODE_KTY84                    = 4, // KTY84温度センサ
    THERMISTOR_MODE_KTY83_122                = 5, // KTY83-122温度センサ
};

// CAN通信に関するエラーコード
// （CANバス上で発生する各種エラー状態を示す）
enum ODriveCanError {
    CAN_ERROR_NONE                           = 0x00000000,  // エラーなし
    CAN_ERROR_DUPLICATE_CAN_IDS              = 0x00000001,  // 重複するCAN IDが存在
    CAN_ERROR_BUS_OFF                        = 0x00000002,  // CANバスがオフライン（バスオフ状態）
    CAN_ERROR_LOW_LEVEL                      = 0x00000004,  // 低レベルのCAN通信エラー
    CAN_ERROR_PROTOCOL_INIT                  = 0x00000008,  // CANプロトコル初期化エラー
};