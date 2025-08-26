#ifndef AS5047D_H
#define AS5047D_H

#include "spi.h"
#include <stdint.h>

class AS5047D {
public:
    /**
     * コンストラクタ
     * @param hspi   SPIハンドル
     * @param csPort チップセレクト用GPIOポート
     * @param csPin  チップセレクト用GPIOピン
     * @param invert 取得向き反転フラグ（true: 角度取得を反転する）
     */
    AS5047D(SPI_HandleTypeDef *hspi, GPIO_TypeDef *csPort, uint16_t csPin, bool invert = false);

    // 角度（度）の取得（ソフトウェア補正＋反転処理適用後）
    float getCompensatedAngle();

    // エンコーダの生カウント（14ビット値: 0～16383）を取得
    uint16_t getRawCount();

    // 現在の生カウント値をゼロ点として内部に保持（ソフトウェア補正用）
    void setSoftwareZero();

    // 以下の設定レジスタ操作用関数はそのまま公開
    typedef union {
        uint8_t raw;
        struct {
            uint8_t factorySetting : 1; // 工場出荷時設定ビット（既定は1；通常は変更しない）
            uint8_t reserved       : 1; // 予約領域（工場設定により0に固定）
            uint8_t dir            : 1; // 回転方向の極性設定（0：標準、1：反転）
            uint8_t uvw_abi        : 1; // PWM出力モード選択：0 = ABI動作（Wピン使用）、1 = UVW動作（Iピン使用）
            uint8_t daecdis        : 1; // Dynamic Angle Error Compensation無効化（0：有効、1：無効）
            uint8_t abibin         : 1; // ABIカウント方式選択：0 = 十進数方式、1 = 2進数方式
            uint8_t dataselect     : 1; // SPI読み出し角度選択：0 = DAEC補正済み角度、1 = CORDIC生角度
            uint8_t pwmon          : 1; // PWM出力有効化（1：PWM出力有効）
        } values;
    } Settings1_t;

    typedef union {
        uint8_t raw;
        struct {
            uint8_t uvwpp  : 3; // UVW出力用極対数設定（000:1極対, 001:2極対, …, 111:7極対）
            uint8_t hys    : 2; // ABI出力用ヒステリシス設定（ABI分解能に依存）
            uint8_t abires : 3; // ABI分解能設定（ステップ／パルス数を選択）
        } values;
    } Settings2_t;

    typedef union {
        uint8_t raw;
        struct {
            uint8_t zposm; // ゼロ位置 MSB（角度の上位8ビット）
        } values;
    } Zposm_t;

    typedef union {
        uint8_t raw;
        struct {
            uint8_t zposl         : 6; // ゼロ位置 LSB（角度の下位6ビット）
            uint8_t compLerrorEn  : 1; // MAGL（磁界低）エラー寄与有効化（通常は0）
            uint8_t compHerrorEn  : 1; // MAGH（磁界高）エラー寄与有効化（通常は0）
        } values;
    } Zposl_t;

    // 設定レジスタへの書き込み関数
    void writeSettings1(Settings1_t settings);
    void writeSettings2(Settings2_t settings);
    void writeZeroPosition(Zposm_t zposm, Zposl_t zposl);

private:
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef *csPort;
    uint16_t csPin;
    bool _invert;         // 角度取得の反転フラグ
    uint16_t _zeroOffset; // ソフトウェア補正用ゼロ点（0～16383）

    // SPIチップセレクトの制御
    void CS_Select();
    void CS_Deselect();

    // 16ビットデータの下位15ビットのパリティ計算
    bool isEven(uint16_t data);

    // 内部で利用するレジスタアドレス定数（外部から参照されない）
    static constexpr uint16_t _NOP_REG       = 0x0000;
    static constexpr uint16_t _ERRFL_REG     = 0x0001;
    static constexpr uint16_t _PROG_REG      = 0x0003;
    static constexpr uint16_t _DIAGAGC_REG   = 0x3FFC;
    static constexpr uint16_t _MAG_REG       = 0x3FFD;
    static constexpr uint16_t _ANGLE_REG     = 0x3FFE;
    static constexpr uint16_t _ANGLECOM_REG  = 0x3FFF;
    static constexpr uint16_t _ZPOSM_REG     = 0x0016;
    static constexpr uint16_t _ZPOSL_REG     = 0x0017;
    static constexpr uint16_t _SETTINGS1_REG = 0x0018;
    static constexpr uint16_t _SETTINGS2_REG = 0x0019;

    // SPI送受信・レジスタアクセス関数（外部から呼び出されない）
    uint16_t readData(uint16_t command, uint16_t nopCommand);
    void writeData(uint16_t command, uint16_t value);
    uint16_t readRegister(uint16_t regAddress);
    void writeRegister(uint16_t regAddress, uint16_t regValue);
};

#endif // AS5047D_H
