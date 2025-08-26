#include "as5047d.hpp"

AS5047D::AS5047D(SPI_HandleTypeDef *hspi, GPIO_TypeDef *csPort, uint16_t csPin, bool invert)
    : hspi(hspi), csPort(csPort), csPin(csPin), _invert(invert), _zeroOffset(0)
{
    // 初期状態はCSをHIGH（非選択状態）
    HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_SET);
}

void AS5047D::CS_Select() {
    HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_RESET);
}

void AS5047D::CS_Deselect() {
    HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_SET);
}

bool AS5047D::isEven(uint16_t data) {
    uint8_t count = 0;
    for(uint8_t i = 0; i < 15; i++) {
        if(data & (1 << i))
            count++;
    }
    // 下位15ビット中「1」の数が奇数ならtrue（パリティビットに1を設定）
    return (count % 2 != 0);
}

uint16_t AS5047D::readData(uint16_t command, uint16_t nopCommand) {
    uint16_t receivedData = 0;
    // 1回目：コマンド送信
    CS_Select();
    HAL_SPI_Transmit(hspi, (uint8_t*)&command, 1, HAL_MAX_DELAY);
    CS_Deselect();

    // 短いウェイト（適宜調整してください）
    for(volatile int i = 0; i < 10; i++);

    // 2回目：NOP送信中にデータ受信
    CS_Select();
    HAL_SPI_TransmitReceive(hspi, (uint8_t*)&nopCommand, (uint8_t*)&receivedData, 1, HAL_MAX_DELAY);
    CS_Deselect();

    for(volatile int i = 0; i < 10; i++);
    return receivedData;
}

void AS5047D::writeData(uint16_t command, uint16_t value) {
    // 1回目：コマンド送信
    CS_Select();
    HAL_SPI_Transmit(hspi, (uint8_t*)&command, 1, HAL_MAX_DELAY);
    CS_Deselect();

    for(volatile int i = 0; i < 10; i++);

    // 2回目：データ送信
    CS_Select();
    HAL_SPI_Transmit(hspi, (uint8_t*)&value, 1, HAL_MAX_DELAY);
    CS_Deselect();

    for(volatile int i = 0; i < 10; i++);
}

uint16_t AS5047D::readRegister(uint16_t regAddress) {
    // コマンドフレームの生成（下位14ビットにアドレス、ビット14に_READフラグ）
    uint16_t cmd = (regAddress & 0x3FFF) | (static_cast<uint16_t>(1) << 14);
    if(isEven(cmd))
        cmd |= 0x8000;
    else
        cmd &= ~0x8000;

    // NOPコマンドの生成
    uint16_t nop = (_NOP_REG & 0x3FFF) | (static_cast<uint16_t>(1) << 14);
    if(isEven(nop))
        nop |= 0x8000;
    else
        nop &= ~0x8000;

    return readData(cmd, nop);
}

void AS5047D::writeRegister(uint16_t regAddress, uint16_t regValue) {
    // 書き込みコマンドフレーム生成（WRITE操作：0）
    uint16_t cmd = (regAddress & 0x3FFF) | (static_cast<uint16_t>(0) << 14);
    if(isEven(cmd))
        cmd |= 0x8000;
    else
        cmd &= ~0x8000;

    // 書き込みデータフレーム生成（下位14ビットにデータ）
    uint16_t dataFrame = (regValue & 0x3FFF);
    if(isEven(dataFrame))
        dataFrame |= 0x8000;
    else
        dataFrame &= ~0x8000;

    writeData(cmd, dataFrame);
}

uint16_t AS5047D::getRawCount() {
    // ANGLEレジスタから14ビットの生カウントを取得
    uint16_t raw = readRegister(_ANGLE_REG) & 0x3FFF;
    if (_invert) {
        // rawが0の場合は0、そうでなければ 16384 - raw を返す
        return (raw == 0) ? 0 : (16384 - raw);
    }
    return raw;
}

float AS5047D::getCompensatedAngle() {
    uint16_t raw = getRawCount();
    // 補正：生カウントからゼロ点オフセットを引く（負の場合はラップアラウンド）
    int16_t delta = static_cast<int16_t>(raw) - static_cast<int16_t>(_zeroOffset);
    // 補正後の角度（度）に変換（16383ではなく16384の分解能を用いる）
    return (static_cast<float>(delta) / 16384.0f) * 360.0f;
}

void AS5047D::setSoftwareZero() {
    // 現在の生カウント値をゼロ点として内部に保持する
    _zeroOffset = getRawCount();
}

// 設定レジスタへの書き込み
void AS5047D::writeSettings1(Settings1_t settings) {
    writeRegister(_SETTINGS1_REG, settings.raw);
}

void AS5047D::writeSettings2(Settings2_t settings) {
    writeRegister(_SETTINGS2_REG, settings.raw);
}

void AS5047D::writeZeroPosition(Zposm_t zposm, Zposl_t zposl) {
    writeRegister(_ZPOSM_REG, zposm.raw);
    writeRegister(_ZPOSL_REG, zposl.raw);
}
