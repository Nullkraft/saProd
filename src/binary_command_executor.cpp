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
MAX2871* LO;    // Global object for currently selected LO

constexpr uint16_t instructionWord(uint8_t commandBits, uint8_t chipAddress)
{
    return (static_cast<uint16_t>(commandBits) << 12) |
           (static_cast<uint16_t>(chipAddress) << 8) |
           InstructionCommandFlag;
}

constexpr uint32_t SerialAsciiWord = 0x000106FFUL;
constexpr uint32_t SerialBinaryWord = 0x000206FFUL;
constexpr uint8_t FlashReadStatusRegisterCommand = 0x0FU;
constexpr uint32_t Max2871SpiHz = 8000000UL;
constexpr uint32_t AdcSpiHz = 2000000UL;
constexpr uint8_t PllMuxPin = A2;
constexpr uint32_t PllLockTimeoutUs = 500UL;
constexpr uint32_t MuxoutTriStateMask = 0xE3FFFFFFUL;
constexpr uint32_t MuxoutDigitalLockDetect = 0x18000000UL;
// shortcut: fixed 10 MHz smoke test, replace when the measurement command accepts a frequency.
constexpr uint32_t CoarseTestRfKHz = 10000UL;
constexpr uint32_t PointRateStartRfKHz = 10000UL;
constexpr uint32_t PointRateStepRfKHz = 7500UL;
constexpr uint16_t PointRateDefaultCount = 100U;

// Only Command mode supports 0xFF, FMNData and DirectRegisterData are guaranteed to never have 0xFF in their LSB's
enum class SerialPayloadMode {
    Command,                // A command is recognized when the 8 LSB's are 0xFF
    FMNData,                // F, M, and N divider values for programming MAX2871 LO's
    DirectRegisterData,     // Directly program MAX2871 registers when this mode is set
};

struct SerialReceiveState {
    SerialPayloadMode payloadMode;
    uint8_t wordBytes[RECEIVED_WORD_BYTES];
    uint8_t wordLength;
};

enum class LoCommand {
    None,
    DisableOutput,
    RfBPowerMinus4,
    RfBPowerMinus1,
    RfBPowerPlus2,
    RfBPowerPlus5,
    FmnData,
    Ignored,
};

SerialReceiveState serialRxState = {
    SerialPayloadMode::Command,
    {0U, 0U, 0U, 0U},
    0U,
};

bool setChipTarget(uint16_t commandCode, ChipTarget* target)
{
    if (commandCode == instructionWord(CmdGeneral, AddrLo1)) {
        *target = ChipTarget::LO1;
        return true;
    }
    if (commandCode == instructionWord(CmdGeneral, AddrLo2)) {
        *target = ChipTarget::LO2;
        return true;
    }
    if (commandCode == instructionWord(CmdGeneral, AddrLo3)) {
        *target = ChipTarget::LO3;
        return true;
    }
    return false;   // Handles command codes that are not LO control codes
}

ChipTarget getChipTarget(uint8_t chipAddress)
{
    if (chipAddress == AddrLo1) {
        LO = &lo1;
        return ChipTarget::LO1;
    }
    if (chipAddress == AddrLo2) {
        LO = &lo2;
        return ChipTarget::LO2;
    }
    if (chipAddress == AddrLo3) {
        LO = &lo3;
        return ChipTarget::LO3;
    }
    return ChipTarget::None;
}

LoCommand getLoCommand(uint8_t commandBits)
{
    if (commandBits == CmdRfOff) return LoCommand::DisableOutput;
    if (commandBits == CmdRfPowerMinus4) return LoCommand::RfBPowerMinus4;
    if (commandBits == CmdRfPowerMinus1) return LoCommand::RfBPowerMinus1;
    if (commandBits == CmdRfPowerPlus2) return LoCommand::RfBPowerPlus2;
    if (commandBits == CmdRfPowerPlus5) return LoCommand::RfBPowerPlus5;
    if (commandBits == CmdSetFrequency) return LoCommand::FmnData;
    if (commandBits == CmdMuxTriState || commandBits == CmdMuxDigitalLockDetect ||
        commandBits == CmdDivaMode) return LoCommand::Ignored;
    return LoCommand::None;
}

bool decodeLoCommand(uint16_t commandCode, LoCommand* loCommand)
{
    if ((commandCode & InstructionCommandFlag) != InstructionCommandFlag) {
        return false;
    }
    const uint8_t commandByte = static_cast<uint8_t>((commandCode >> 8) & 0xFFU);
    const uint8_t chipAddress = commandByte & 0x0FU;
    const uint8_t commandBits = commandByte >> 4;

    const ChipTarget target = getChipTarget(chipAddress);
    if (target == ChipTarget::None) {
        return false;
    }

    const LoCommand command = getLoCommand(commandBits);
    if (command == LoCommand::None) {
        return false;
    }

    selectChip(target);
    *loCommand = command;
    return true;
}

void setSerialPayloadMode(SerialPayloadMode mode)
{
    serialRxState.payloadMode = mode;
    serialRxState.wordLength = 0U;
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

void writeLoRegister(ArduinoHAL& hal, ChipTarget target, uint32_t dataWord)
{
    SPI.beginTransaction(SPISettings(Max2871SpiHz, MSBFIRST, SPI_MODE0));
    selectChip(target);
    hal.spiWriteRegister(dataWord);
    selectChip(ChipTarget::Off);
    SPI.endTransaction();
}

void selectLockDetect(MAX2871& selectedLo, ArduinoHAL& selectedHal, ChipTarget selectedTarget,
                      MAX2871& otherLo, ArduinoHAL& otherHal, ChipTarget otherTarget)
{
    otherLo.Curr.Reg[2] &= MuxoutTriStateMask;
    writeLoRegister(otherHal, otherTarget, otherLo.Curr.Reg[2]);
    selectedLo.Curr.Reg[2] |= MuxoutDigitalLockDetect;
    writeLoRegister(selectedHal, selectedTarget, selectedLo.Curr.Reg[2]);
}

bool waitForPllLock()
{
    const uint32_t start = micros();
    while ((micros() - start) <= PllLockTimeoutUs) {
        if (digitalRead(PllMuxPin) == HIGH) return true;
    }
    return false;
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
    currentRfInputKHz = CoarseTestRfKHz;
    freqCalc.compute_LO_frequencies(currentRfInputKHz, REF_KHZ, 1,
                                    LOInjectionMode::High, LOInjectionMode::High);
    lo1.setFrequency(freqCalc.FreqLO1);
    lo2.setFrequency(freqCalc.FreqLO2);
    programAttenuatorDb(getCurrentAttenuatorDb());

    pinMode(PllMuxPin, INPUT);
    selectLockDetect(lo1, halLo1, ChipTarget::LO1, lo2, halLo2, ChipTarget::LO2);
    const bool lo1Locked = waitForPllLock();
    selectLockDetect(lo2, halLo2, ChipTarget::LO2, lo1, halLo1, ChipTarget::LO1);
    const bool lo2Locked = waitForPllLock();
    const uint16_t raw = readAdc1Raw();

    Serial.print(F("COARSE rfin_khz="));
    Serial.print(currentRfInputKHz);
    Serial.print(F(" lo1_lock="));
    Serial.print(lo1Locked);
    Serial.print(F(" lo2_lock="));
    Serial.print(lo2Locked);
    Serial.print(F(" raw="));
    Serial.println(raw);
}

void reportPointRate(bool fast, uint16_t pointCount)
{
    if (pointCount == 0U) {
        pointCount = PointRateDefaultCount;
    }

    pinMode(PllMuxPin, INPUT);
    programAttenuatorDb(getCurrentAttenuatorDb());

    uint32_t prevLo1KHz = 0U;
    bool havePrevLo1 = false;

    const uint32_t t0 = micros();
    for (uint16_t i = 0U; i < pointCount; ++i) {
        const uint32_t rfKHz = PointRateStartRfKHz + (static_cast<uint32_t>(i) * PointRateStepRfKHz);
        freqCalc.compute_LO_frequencies(rfKHz, REF_KHZ, 1,
                                        LOInjectionMode::High, LOInjectionMode::High);
        if (!havePrevLo1 || freqCalc.FreqLO1 != prevLo1KHz) {
            lo1.setFrequency(freqCalc.FreqLO1);
            prevLo1KHz = freqCalc.FreqLO1;
            havePrevLo1 = true;
        }
        lo2.setFrequency(freqCalc.FreqLO2);

        if (!fast) {
            selectLockDetect(lo1, halLo1, ChipTarget::LO1, lo2, halLo2, ChipTarget::LO2);
            waitForPllLock();
            selectLockDetect(lo2, halLo2, ChipTarget::LO2, lo1, halLo1, ChipTarget::LO1);
            waitForPllLock();
        }
        readAdc1Raw();
    }
    const uint32_t elapsedUs = micros() - t0;
    const uint32_t rate = (elapsedUs == 0U)
                              ? 0U
                              : (static_cast<uint32_t>(pointCount) * 1000000UL) / elapsedUs;

    Serial.print(F("POINTRATE "));
    Serial.print(fast ? F("fast") : F("norm"));
    Serial.print(F(" n="));
    Serial.print(pointCount);
    Serial.print(F(" us="));
    Serial.print(elapsedUs);
    Serial.print(F(" rate="));
    Serial.println(rate);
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
    if (commandCode == instructionWord(CmdPointRate, AddrMessages)) {
        const uint16_t payload = static_cast<uint16_t>((word >> 16) & 0xFFFFU);
        const bool fast = (payload & 0x8000U) != 0U;
        const uint16_t count = static_cast<uint16_t>(payload & 0x7FFFU);
        reportPointRate(fast, count);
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
    if (commandCode == instructionWord(CmdFmnMode, AddrCommsState)) {
        setSerialPayloadMode(SerialPayloadMode::FMNData);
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
    ChipTarget loTarget;
    if (setChipTarget(commandCode, &loTarget)) {
        selectChip(loTarget);
        return;
    }
    if (commandCode == instructionWord(CmdDigitalAttenuator, AddrAttenuator)) {
        programAttenuatorRaw(static_cast<uint8_t>((word >> 16) & 0x7FU));
        selectChip(ChipTarget::Off);
        return;
    }
    LoCommand loCommand;
    if (decodeLoCommand(commandCode, &loCommand)) {
        if (loCommand == LoCommand::DisableOutput) {
            LO->outputSelect(RFNONE);
            selectChip(ChipTarget::Off);
        } else if (loCommand == LoCommand::RfBPowerMinus4) {
            LO->outputPower(-4, RF_B);
            selectChip(ChipTarget::Off);
        } else if (loCommand == LoCommand::RfBPowerMinus1) {
            LO->outputPower(-1, RF_B);
            selectChip(ChipTarget::Off);
        } else if (loCommand == LoCommand::RfBPowerPlus2) {
            LO->outputPower(2, RF_B);
            selectChip(ChipTarget::Off);
        } else if (loCommand == LoCommand::RfBPowerPlus5) {
            LO->outputPower(5, RF_B);
            selectChip(ChipTarget::Off);
        } else if (loCommand == LoCommand::FmnData) {
            setSerialPayloadMode(SerialPayloadMode::FMNData);
        }
        return;
    }
    if (commandCode == instructionWord(CmdDivaMode, AddrLo2) ||
        commandCode == instructionWord(CmdDivaMode, AddrLo3)) {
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
    uint32_t* reportedFreq;
    const ChipTarget target = state.chipTarget;

    if (LO == nullptr) {
        return;
    }

    switch (target) {
        case ChipTarget::LO1:
            reportedFreq = &freqCalc.FreqLO1;
        case ChipTarget::LO2:
            reportedFreq = &freqCalc.FreqLO2;
        case ChipTarget::LO3:
            reportedFreq = &freqCalc.FreqLO3;
        default:
            break;
    }

    const uint16_t frac = (packedFMN >> 20) & 0x0FFFU;
    const uint16_t modulus = (packedFMN >> 8) & 0x0FFFU;
    const uint16_t n = packedFMN & 0x00FFU;
    if (!LO->setFrequency(frac, modulus, n, LO->DIVA)) {
        return;
    }
    *reportedFreq = LO->fmn2freq();               // Okay for testing only
}

void handleDirectRegisterDataWord(uint32_t dataWord)
{
    bool wroteTarget = true;
    switch (state.chipTarget) {
        case ChipTarget::LO1:
            writeLoRegister(halLo1, ChipTarget::LO1, dataWord);
            wroteTarget = false;
            break;
        case ChipTarget::LO2:
            writeLoRegister(halLo2, ChipTarget::LO2, dataWord);
            wroteTarget = false;
            break;
        case ChipTarget::LO3:
            writeLoRegister(halLo3, ChipTarget::LO3, dataWord);
            wroteTarget = false;
            break;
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
    // Check if the parsed 32-bit word has 0xFF (command flag) in its least-significant byte?
    const SerialPayloadMode modeType =
        ((mode & 0xFFU) == 0xFFU) ? SerialPayloadMode::Command : serialRxState.payloadMode;
    if (modeType == SerialPayloadMode::Command) {
        handleControlWord(mode);
    } else if (modeType == SerialPayloadMode::FMNData) {
        handleFmnDataWord(mode);
    } else {  // SerialPayloadMode::DirectRegisterData
        handleDirectRegisterDataWord(mode);
    }
}

// cppcheck-suppress unusedFunction
void processDirectRegisterData(uint32_t value)
{
    handleDirectRegisterDataWord(value);
}
