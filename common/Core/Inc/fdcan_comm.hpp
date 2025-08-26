#ifndef FDCANCOMM_HPP
#define FDCANCOMM_HPP

#include "fdcan.h"
#include <cstdint>
#include <cstring>
#include <cstdio>

/**
 * @brief FdCanComm クラス
 *
 * このクラスは、CAN通信において以下の機能を提供します：
 * - 16ビット／32ビット整数、32ビット float を半精度 (float16) に変換した値、int8 のパッキング・アンパッキング
 * - 3つの float16 と 2つの int8 をまとめた8バイトメッセージの送受信
 * - 受信メッセージはリングバッファに保存し、指定CAN IDのメッセージを検索・デコードできます。
 *
 * 【送信可能な値の範囲】
 * - 16ビット整数: -32768 ～ 32767  
 * - 32ビット整数: -2147483648 ～ 2147483647
 */
class FdCanComm {
public:
    /**
     * @brief 内部で保持する受信メッセージの型
     */
    struct ReceivedMessage {
        FDCAN_RxHeaderTypeDef header;
        uint8_t data[8];
    };

    /**
     * @brief コンストラクタ
     * @param hcan 使用する CAN ハンドル
     */
    explicit FdCanComm(FDCAN_HandleTypeDef* hfdcan);

    // 送信関数i
    bool Transmit(uint32_t identfier, const uint8_t* data, uint8_t dlc);
    bool TransmitInt16(uint32_t identfier, int16_t value);
    bool TransmitInt32(uint32_t identfier, int32_t value);
    bool TransmitDouble(uint32_t identfier, double value);

    /**
     * @brief 32ビットのfloatから16ビットの半精度浮動小数点（float16）に変換する（簡易実装）
     * @param f 変換対象の32ビットfloat
     * @return 変換後の16ビット値
     */
    static uint16_t floatToHalf(float f);

    /**
     * @brief 16ビットの半精度浮動小数点から32ビットのfloatに変換する
     * @param h 変換対象の16ビット値
     * @return 変換後の32ビットfloat
     */
    static float halfToFloat(uint16_t h);

    /**
     * @brief 16ビット整数を2バイトにパックする
     * @param value 16ビット整数
     * @param buffer 出力バッファ（サイズ >=2）
     */
    static void packUint16(uint16_t value, uint8_t* buffer);

    /**
     * @brief 32ビット整数を4バイトにパックする
     * @param value 32ビット整数
     * @param buffer 出力バッファ（サイズ >=4）
     */
    static void packUint32(uint32_t value, uint8_t* buffer);

    /**
     * @brief 半精度浮動小数点（float16）を2バイトにパックする
     * @param f 32ビットfloat（送信前にfloat16に変換）
     * @param buffer 出力バッファ（サイズ >=2）
     */
    static void packFloat16(float f, uint8_t* buffer);

    /**
     * @brief 2バイトから半精度浮動小数点をアンパックし、32ビットfloatに変換する
     * @param buffer 入力バッファ（2バイト）
     * @return アンパックされた32ビットfloat
     */
    static float unpackFloat16(const uint8_t* buffer);

    /**
     * @brief int8 を1バイトにパックする
     * @param value int8_t 値
     * @param buffer 出力バッファ（サイズ >=1）
     */
    static void packInt8(int8_t value, uint8_t* buffer);

    /**
     * @brief 1バイトから int8 をアンパックする
     * @param buffer 入力バッファ（1バイト）
     * @return アンパックされた int8_t
     */
    static int8_t unpackInt8(const uint8_t* buffer);

    /**
     * @brief 3つの float16 と 2つの int8 をパックして、8バイトのメッセージを作成する
     *
     * 順番は以下の通り：
     * - バイト0-1: 1つ目の float16
     * - バイト2-3: 2つ目の float16
     * - バイト4-5: 3つ目の float16
     * - バイト6: 1つ目の int8
     * - バイト7: 2つ目の int8
     *
     * @param f1 1つ目の float（32ビットfloat）
     * @param f2 2つ目の float
     * @param f3 3つ目の float
     * @param i1 1つ目の int8
     * @param i2 2つ目の int8
     * @param buffer 出力バッファ（サイズ >=8）
     */
    static void packThreeFloat16TwoInt8Message(float f1, float f2, float f3, int8_t i1, int8_t i2, uint8_t* buffer);

    /**
     * @brief 8バイトのメッセージから、3つの float16 と 2つの int8 をアンパックする
     * @param buffer 入力バッファ（サイズ =8）
     * @param f1 出力：1つ目の float（32ビットfloatに変換済み）
     * @param f2 出力：2つ目の float
     * @param f3 出力：3つ目の float
     * @param i1 出力：1つ目の int8
     * @param i2 出力：2つ目の int8
     */
    static void unpackThreeFloat16TwoInt8Message(const uint8_t* buffer, float &f1, float &f2, float &f3, int8_t &i1, int8_t &i2);

    /**
     * @brief 3つの float16 と 2つの int8 を内部でパックしてCANメッセージとして送信する
     * @param stdId 送信先CAN標準ID
     * @param f1 1つ目の float
     * @param f2 2つ目の float
     * @param f3 3つ目の float
     * @param i1 1つ目の int8
     * @param i2 2つ目の int8
     * @return true: 送信成功, false: 送信失敗
     */
    bool TransmitThreeFloat16TwoInt8Message(uint32_t identifier, float f1, float f2, float f3, int8_t i1, int8_t i2);

    // 受信デコード関数（リングバッファ内から検索）
    bool GetDecodedInt16MessageById(uint32_t targetId, int16_t &value);
    bool GetDecodedInt32MessageById(uint32_t targetId, int32_t &value);
    bool GetDecodedInt64MessageById(uint32_t targetId, int64_t &value);
    bool GetDecodedDoubleMessageById(uint32_t targetId, double &value);
    bool GetDecodedThreeFloat16TwoInt8MessageById(uint32_t targetId, float &f1, float &f2, float &f3, int8_t &i1, int8_t &i2);

    /**
     * @brief CAN 受信割り込み等で取得したメッセージをリングバッファに保存する
     * @param header 受信したCANメッセージのヘッダー
     * @param data 受信した8バイトのデータ
     */
    void EnqueueMessage(const FDCAN_RxHeaderTypeDef& header, const uint8_t data[8]);

    /**
     * @brief リングバッファから1件のメッセージを取り出す
     * @param msg 出力：取り出したメッセージ（ReceivedMessage型）
     * @return true: メッセージ取得成功, false: バッファが空
     */
    bool DequeueMessage(ReceivedMessage &msg);

    /**
     * @brief リングバッファ内の全メッセージを処理する（デバッグ例）
     */
    void ProcessReceivedMessage();

    FDCAN_HandleTypeDef* getHandle() const { return hfdcan_; }

private:
    static constexpr uint8_t RX_BUFFER_SIZE = 16;
    FDCAN_HandleTypeDef* hfdcan_;
    volatile uint8_t rxHead_;
    volatile uint8_t rxTail_;
    ReceivedMessage rxBuffer_[RX_BUFFER_SIZE];
};

#endif // FDCANCOMM_HPP