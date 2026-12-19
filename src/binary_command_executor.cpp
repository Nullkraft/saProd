#include "command_interface.h"

#include "binary_command_executor.h"
#include "board_devices.h"
#include "board_control.h"
#include "console_state.h"
#include "command_Codes.h"

#include <SPI.h>

namespace {

constexpr uint8_t RECEIVED_WORD_BYTES = 4U;
ConsoleState& state = consoleState();
MAX2871* LO;

constexpr uint16_t instructionWord(uint8_t commandBits, uint8_t chipAddress)
{
    return (static_cast<uint16_t>(commandBits) << 12) |
           (static_cast<uint16_t>(chipAddress) << 8) |
           InstructionCommandFlag;
}

constexpr uint32_t SerialAsciiWord = 0x000106FFUL;
constexpr uint32_t SerialBinaryWord = 0x000206FFUL;
constexpr uint8_t FlashReadStatusRegisterCommand = 0x0FU;
constexpr uint32_t AdcSpiHz = 2000000UL;

// A command word has 0xFF in the least significant byte. FMN and direct-register data never do.
enum class SerialPayloadMode {
    Command,
    FMNData,
    DirectRegisterData,
    FrequencyKHz,
};

struct SerialReceiveState {
    SerialPayloadMode payloadMode;
    uint8_t wordBytes[RECEIVED_WORD_BYTES];
    uint8_t wordLength;
};

SerialReceiveState serialRxState = {
    SerialPayloadMode::Command,
    {0U, 0U, 0U, 0U},
    0U,
};

void setSerialPayloadMode(SerialPayloadMode mode)
{
    serialRxState.payloadMode = mode;
    serialRxState.wordLength = 0U;
}

bool beginLoFrequencyCommand(uint16_t commandCode)
{
    if ((commandCode & InstructionCommandFlag) != InstructionCommandFlag) {
        return false;
    }
    const uint8_t commandByte = static_cast<uint8_t>((commandCode >> 8) & 0xFFU);
    const uint8_t chipAddress = commandByte & 0x0FU;
    const uint8_t commandBits = commandByte >> 4;
    if (commandBits != CmdSetFrequency) {
        return false;
    }

    ChipTarget target = ChipTarget::None;
    if (chipAddress == AddrLo1) {
        LO = &lo1;
        target = ChipTarget::LO1;
    } else if (chipAddress == AddrLo2) {
        LO = &lo2;
        target = ChipTarget::LO2;
    } else if (chipAddress == AddrLo3) {
        LO = &lo3;
        target = ChipTarget::LO3;
    } else {
        return false;
    }

    selectChip(target);
    setSerialPayloadMode(SerialPayloadMode::FMNData);
    return true;
}

uint8_t readFlashStatusRegister(uint8_t registerAddress)
{
    SPI.beginTransaction(SPISettings(W25N_SPI_CLOCK_HZ, MSBFIRST, SPI_MODE0));
    selectChip(ChipTarget::Flash);
    SPI.transfer(FlashReadStatusRegisterCommand);
    SPI.transfer(registerAddress);
    const uint8_t value = SPI.transfer(0U);
    selectChip(ChipTarget::Off);
    SPI.endTransaction();
    return value;
}

void reportFlashPageLoadTime(uint16_t pageAddress)
{
    SPI.beginTransaction(SPISettings(W25N_SPI_CLOCK_HZ, MSBFIRST, SPI_MODE0));
    selectChip(ChipTarget::Flash);
    flash.pageDataRead(pageAddress);
    selectChip(ChipTarget::Off);

    const uint32_t t0 = micros();
    for (;;) {
        selectChip(ChipTarget::Flash);
        const bool busy = flash.isBusy();
        selectChip(ChipTarget::Off);
        if (!busy) {
            break;
        }
    }
    const uint32_t elapsedUs = micros() - t0;
    SPI.endTransaction();

    Serial.print(F("PAGELOAD page="));
    Serial.print(pageAddress);
    Serial.print(F(" us="));
    Serial.println(elapsedUs);
}

uint16_t readAdc1Raw()
{
    SPI.beginTransaction(SPISettings(AdcSpiHz, MSBFIRST, SPI_MODE1));
    selectChip(ChipTarget::ADC_1);
    const uint16_t raw = SPI.transfer16(0U);
    selectChip(ChipTarget::Off);
    SPI.endTransaction();
    return raw;
}

void reportCoarseMeasurement()
{
    Serial.println(readAdc1Raw());
}

void handleControlWord(uint32_t word)
{
    const uint16_t commandCode = static_cast<uint16_t>(word & 0xFFFFU);
    if (serialRxState.payloadMode == SerialPayloadMode::Command) {
        if (word == SerialAsciiWord) {
            setSerialEncoding(SerialEncoding::Ascii);
            return;
        }
        if (word == SerialBinaryWord) {
            setSerialEncoding(SerialEncoding::Binary);
            return;
        }
    }
    if (commandCode == instructionWord(CmdMessageRequest, AddrMessages)) {
        Serial.print(F("saTech WN2A ready"));
        return;
    }
    // Unimplemented - Begin/End Macro, Begin/End Sweep, and Squelch Level
    if (commandCode == instructionWord(CmdBeginSweep, AddrMessages) ||
        commandCode == instructionWord(CmdEndSweep, AddrMessages) ||
        commandCode == instructionWord(CmdBeginMacro, AddrMessages) ||
        commandCode == instructionWord(CmdEndMacro, AddrMessages) ||
        commandCode == instructionWord(CmdSquelchLevel, AddrMessages)) {
        return;
    }
    if (commandCode == instructionWord(CmdTuneRf, AddrMessages)) {
        setSerialPayloadMode(SerialPayloadMode::FrequencyKHz);
        return;
    }
    if (commandCode == instructionWord(CmdResetHardwareReportPllStatus, AddrMessages)) {
        initializeLo(lo1);
        initializeLo(lo2);
        initializeLo(lo3);
        tuneTo(currentRfInputKHz);
        return;
    }
    if (commandCode == instructionWord(CmdCommandMode, AddrCommsState)) {
        setSerialPayloadMode(SerialPayloadMode::Command);
        return;
    }
    if (commandCode == instructionWord(CmdDirectMode, AddrCommsState)) {
        setSerialPayloadMode(SerialPayloadMode::DirectRegisterData);
        return;
    }
    if (commandCode == instructionWord(CmdRefOff, AddrRefClocks)) {
        selectRef(ReferenceTarget::Off);
        return;
    }
    if (commandCode == instructionWord(CmdRef1, AddrRefClocks)) {
        selectRef(ReferenceTarget::Ref1);
        return;
    }
    if (commandCode == instructionWord(CmdRef2, AddrRefClocks)) {
        selectRef(ReferenceTarget::Ref2);
        return;
    }
    if (commandCode == instructionWord(CmdDigitalAttenuator, AddrAttenuator)) {
        programAttenuatorRaw(static_cast<uint8_t>((word >> 16) & 0x7FU));
        selectChip(ChipTarget::Off);
        return;
    }
    if (beginLoFrequencyCommand(commandCode)) {
        return;
    }
    if (commandCode == instructionWord(CmdGeneral, AddrAdc1)) {
        reportCoarseMeasurement();
        return;
    }
    if (commandCode == instructionWord(CmdGeneral, AddrAdc2)) {
        selectChip(ChipTarget::ADC_2);
        return;
    }
    if (commandCode == instructionWord(CmdGeneral, AddrRam)) {
        selectChip(ChipTarget::RAM);
        return;
    }
    if (commandCode == instructionWord(CmdGeneral, AddrFlash)) {
        selectChip(ChipTarget::Flash);
        return;
    }
    if (commandCode == instructionWord(CmdFlashId, AddrFlash)) {
        Serial.print(F("Flash ID: 0x"));
        Serial.println(flashManufacturerId, HEX);
        Serial.print(F("Device ID: 0x"));
        Serial.println(flashDeviceId, HEX);
        return;
    }
    if (commandCode == instructionWord(CmdFlashRegisterReport, AddrFlash)) {
        const uint8_t protection = readFlashStatusRegister(RegAddrProtect);
        const uint8_t configuration = readFlashStatusRegister(RegAddrConfigure);
        const uint8_t status = readFlashStatusRegister(RegAddrStatus);

        Serial.print(F("Protection register report: 0x"));
        Serial.println(protection, HEX);
        Serial.println();

        Serial.print(F("Configuration register report: 0x"));
        Serial.println(configuration, HEX);
        Serial.println();

        Serial.print(F("Status register report: 0x"));
        Serial.println(status, HEX);
        Serial.println();
        return;
    }
    if (commandCode == instructionWord(CmdFlashPageLoadTime, AddrFlash)) {
        reportFlashPageLoadTime(static_cast<uint16_t>((word >> 16) & 0xFFFFU));
        return;
    }
    Serial.print(F("[WN2A] binary word 0x"));
    static const char hexDigits[] = "0123456789ABCDEF";
    for (int shift = 28; shift >= 0; shift -= 4) {
        const uint8_t nibble = static_cast<uint8_t>((word >> shift) & 0x0FU);
        Serial.print(hexDigits[nibble]);
    }
    Serial.println(F(" ignored."));
}

void handleFmnDataWord(uint32_t packedFMN)
{
    if (LO == nullptr) {
        return;
    }

    uint32_t* reportedFreq = nullptr;
    switch (state.chipTarget) {
        case ChipTarget::LO1:
            reportedFreq = &freqCalc.FreqLO1;
            break;
        case ChipTarget::LO2:
            reportedFreq = &freqCalc.FreqLO2;
            break;
        case ChipTarget::LO3:
            reportedFreq = &freqCalc.FreqLO3;
            break;
        default:
            return;
    }

    const uint16_t frac = static_cast<uint16_t>((packedFMN >> 20) & 0x0FFFU);
    const uint16_t modulus = static_cast<uint16_t>((packedFMN >> 8) & 0x0FFFU);
    const uint16_t n = static_cast<uint16_t>(packedFMN & 0x00FFU);
    if (!LO->setFrequency(frac, modulus, n, LO->DIVA)) {
        return;
    }
    *reportedFreq = LO->fmn2freq();
}

void handleDirectRegisterDataWord(uint32_t dataWord)
{
    bool wroteTarget = true;
    switch (state.chipTarget) {
        case ChipTarget::Attenuator:
            programAttenuatorRaw(static_cast<uint8_t>(dataWord & 0x7FU));
            break;
        case ChipTarget::ADC_1:
            spiWrite32(ChipTarget::ADC_1, dataWord);
            break;
        case ChipTarget::ADC_2:
            spiWrite32(ChipTarget::ADC_2, dataWord);
            break;
        case ChipTarget::RAM:
            spiWrite32(ChipTarget::RAM, dataWord);
            break;
        case ChipTarget::Flash:
            spiWrite32(ChipTarget::Flash, dataWord);
            break;
        case ChipTarget::Off:
        case ChipTarget::None:
        default:
            wroteTarget = false;
            break;
    }
    if (wroteTarget) {
        selectChip(ChipTarget::Off);
    }
}

} // namespace

void processBinarySerialByte(uint8_t incomingByte)
{
    serialRxState.wordBytes[serialRxState.wordLength++] = incomingByte;
    if (serialRxState.wordLength < RECEIVED_WORD_BYTES) {
        return;
    }

    const uint32_t word =
        static_cast<uint32_t>(serialRxState.wordBytes[0]) |
        (static_cast<uint32_t>(serialRxState.wordBytes[1]) << 8) |
        (static_cast<uint32_t>(serialRxState.wordBytes[2]) << 16) |
        (static_cast<uint32_t>(serialRxState.wordBytes[3]) << 24);
    serialRxState.wordLength = 0U;
    processReceivedWord(word);
}

void processReceivedWord(uint32_t mode)
{
    if (serialRxState.payloadMode == SerialPayloadMode::FrequencyKHz) {
        tuneTo(mode);
        setSerialPayloadMode(SerialPayloadMode::Command);
        return;
    }
    // A command word has 0xFF in its least-significant byte.
    const SerialPayloadMode modeType =
        ((mode & 0xFFU) == 0xFFU) ? SerialPayloadMode::Command : serialRxState.payloadMode;
    if (modeType == SerialPayloadMode::Command) {
        handleControlWord(mode);
    } else if (modeType == SerialPayloadMode::FMNData) {
        handleFmnDataWord(mode);
    } else {
        handleDirectRegisterDataWord(mode);
    }
}

// cppcheck-suppress unusedFunction
void processDirectRegisterData(uint32_t value)
{
    handleDirectRegisterDataWord(value);
}
