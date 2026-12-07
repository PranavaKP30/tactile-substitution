#include "EXGModule.hpp"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "hal/gpio_ll.h"
#include "soc/periph_defs.h"
#include "soc/spi_struct.h"

#if !defined(CONFIG_IDF_TARGET_ESP32C3)
#error "EXGModule reads frames through ESP32-C3 SPI registers; port onDrdy()/onSpiDone() for other chips."
#endif

namespace exg {

namespace {

// SPI opcodes.
constexpr uint8_t kCmdWakeup = 0x02;
constexpr uint8_t kCmdStandby = 0x04;
constexpr uint8_t kCmdReset = 0x06;
constexpr uint8_t kCmdStart = 0x08;
constexpr uint8_t kCmdStop = 0x0A;
constexpr uint8_t kCmdRdatac = 0x10;
constexpr uint8_t kCmdSdatac = 0x11;
constexpr uint8_t kCmdRreg = 0x20;
constexpr uint8_t kCmdWreg = 0x40;

// Registers.
constexpr uint8_t kRegId = 0x00;
constexpr uint8_t kRegConfig1 = 0x01;
constexpr uint8_t kRegConfig2 = 0x02;
constexpr uint8_t kRegConfig3 = 0x03;
constexpr uint8_t kRegLoff = 0x04;
constexpr uint8_t kRegCh1Set = 0x05;
constexpr uint8_t kRegBiasSensP = 0x0D;
constexpr uint8_t kRegBiasSensN = 0x0E;
constexpr uint8_t kRegLoffSensP = 0x0F;
constexpr uint8_t kRegLoffSensN = 0x10;
constexpr uint8_t kRegLoffFlip = 0x11;
constexpr uint8_t kRegLoffStatP = 0x12;
constexpr uint8_t kRegLoffStatN = 0x13;
constexpr uint8_t kRegGpio = 0x14;
constexpr uint8_t kRegMisc1 = 0x15;
constexpr uint8_t kRegMisc2 = 0x16;
constexpr uint8_t kRegConfig4 = 0x17;

// Register bits. The *Base values are the reserved bits that must stay 1.
constexpr uint8_t kConfig1Base = 0x90;
constexpr uint8_t kConfig2Base = 0xC0;
constexpr uint8_t kConfig3Base = 0x60;
constexpr uint8_t kConfig3RefOn = 0x80;
constexpr uint8_t kConfig3BiasMeas = 0x10;
constexpr uint8_t kConfig3BiasRefInt = 0x08;
constexpr uint8_t kConfig3BiasOn = 0x04;
constexpr uint8_t kConfig3BiasLoffSens = 0x02;
constexpr uint8_t kConfig3BiasStat = 0x01;
constexpr uint8_t kConfig4SingleShot = 0x08;
constexpr uint8_t kConfig4LoffComp = 0x02;
constexpr uint8_t kMisc1Srb1 = 0x20;
constexpr uint8_t kChannelOff = 0x81;  // Powered down, inputs shorted.

constexpr uint32_t kFrameBytes = 27;
constexpr uint32_t kFrameWords = 7;
constexpr uint8_t kGainValue[] = {1, 2, 4, 6, 8, 12, 24};

// Anti-alias filter in front of the decimator.
constexpr uint8_t kAaOrder = 6;
constexpr float kAaCutoff = 0.4f;  // x output rate

// Windows needed before a running z-score is reported.
constexpr uint32_t kZWarmupWindows = 10;

// The C3 has one core, so ordering against the ISRs only needs the compiler to behave.
inline void compilerBarrier() { __asm__ __volatile__("" ::: "memory"); }

bool isPowerOf2(uint32_t v) { return v != 0 && (v & (v - 1)) == 0; }

bool isFilterOrder(uint8_t order) { return order == 2 || order == 4; }

}  // namespace

// ---------------------------------------------------------------------------
// Config presets
// ---------------------------------------------------------------------------

ChannelConfig_t ChannelConfig_t::eeg(Gain_e gain) {
    ChannelConfig_t c;
    c.type = ChannelType_e::EEG;
    c.gain = gain;
    c.srb2 = true;
    // Only the N input is a real electrode; P is the shared reference.
    c.biasN = true;
    c.loffN = true;
    return c;
}

ChannelConfig_t ChannelConfig_t::emg(Gain_e gain) {
    ChannelConfig_t c;
    c.type = ChannelType_e::EMG;
    c.gain = gain;
    c.biasP = c.biasN = true;
    c.loffP = c.loffN = true;
    return c;
}

DspConfig_t DspConfig_t::eegDefaults() {
    DspConfig_t d = {};
    d.decim = 8;  // 2 kSPS -> 250 Hz
    d.hpHz = 0.5f;
    d.hpOrder = 2;
    d.lpHz = 40.0f;
    d.lpOrder = 4;
    d.notchHz = 60.0f;
    d.notchQ = 30.0f;
    d.notchHarmonics = 1;
    d.flatStdUv = 0.2f;
    d.maxStdUv = 200.0f;
    d.maxLineUv = 0.0f;
    d.maxClipFrac = 0.05f;
    d.useLoffBits = true;
    d.reref = Reref_e::None;
    memset(d.bipPairs, kNoPair, sizeof(d.bipPairs));
    d.rejectAbsUv = 150.0f;
    d.rejectP2pUv = 250.0f;
    d.winS = 1.0f;
    d.hopS = 0.25f;
    d.hann = true;
    d.envelopeLpHz = 8.0f;
    d.zMode = ZScore_e::None;
    d.zTauS = 60.0f;
    d.bufferSamples = 512;
    return d;
}

DspConfig_t DspConfig_t::emgDefaults() {
    DspConfig_t d = eegDefaults();
    d.decim = 1;
    d.hpHz = 20.0f;
    d.lpHz = 450.0f;
    d.notchHarmonics = 3;
    d.flatStdUv = 0.2f;
    d.maxStdUv = 5000.0f;
    d.rejectAbsUv = 5000.0f;
    d.rejectP2pUv = 10000.0f;
    d.winS = 0.2f;
    d.hopS = 0.05f;
    d.hann = false;
    d.envelopeEnable = true;
    return d;
}

// ---------------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------------

EXGModule::EXGModule(const Pins_t& pins, SPIClass& spi) : pins_(pins), spi_(spi) {
    eeg_.type = ChannelType_e::EEG;
    eeg_.cfg = DspConfig_t::eegDefaults();
    emg_.type = ChannelType_e::EMG;
    emg_.cfg = DspConfig_t::emgDefaults();
}

EXGModule::~EXGModule() { exitModule(); }

// ---------------------------------------------------------------------------
// SPI commands and registers (never used while streaming)
// ---------------------------------------------------------------------------

void EXGModule::waitClocks(uint32_t tclk) const {
    delayMicroseconds(static_cast<uint32_t>(tclk * 1.0e6f / cfg_.fclkHz) + 1U);
}

void EXGModule::sendCommand(uint8_t opcode) {
    spi_.beginTransaction(SPISettings(cfg_.sclkConfigHz, MSBFIRST, SPI_MODE1));
    digitalWrite(pins_.cs, LOW);
    spi_.transfer(opcode);
    waitClocks(4);
    digitalWrite(pins_.cs, HIGH);
    spi_.endTransaction();
    waitClocks(4);
}

void EXGModule::readRegisters(uint8_t addr, uint8_t* dst, uint8_t n) {
    spi_.beginTransaction(SPISettings(cfg_.sclkConfigHz, MSBFIRST, SPI_MODE1));
    digitalWrite(pins_.cs, LOW);
    spi_.transfer(kCmdRreg | addr);
    spi_.transfer(n - 1);
    for (uint8_t i = 0; i < n; ++i) {
        dst[i] = spi_.transfer(0x00);
    }
    waitClocks(4);
    digitalWrite(pins_.cs, HIGH);
    spi_.endTransaction();
    waitClocks(2);
}

uint8_t EXGModule::readRegister(uint8_t addr) {
    uint8_t value = 0;
    readRegisters(addr, &value, 1);
    return value;
}

void EXGModule::writeRegister(uint8_t addr, uint8_t value) {
    spi_.beginTransaction(SPISettings(cfg_.sclkConfigHz, MSBFIRST, SPI_MODE1));
    digitalWrite(pins_.cs, LOW);
    spi_.transfer(kCmdWreg | addr);
    spi_.transfer(0x00);  // One register.
    spi_.transfer(value);
    waitClocks(4);
    digitalWrite(pins_.cs, HIGH);
    spi_.endTransaction();
    waitClocks(2);
    shadow_[addr] = value;
}

bool EXGModule::verifyRegisters() {
    uint8_t regs[kNumRegisters];
    readRegisters(0, regs, kNumRegisters);
    for (uint8_t addr = kRegConfig1; addr < kNumRegisters; ++addr) {
        uint8_t mask = 0xFF;
        if (addr == kRegLoffStatP || addr == kRegLoffStatN) {
            continue;  // Read-only.
        } else if (addr == kRegConfig3) {
            mask = static_cast<uint8_t>(~kConfig3BiasStat);
        } else if (addr == kRegGpio) {
            // Data bits of input pins show the pin level, not what was written.
            mask = static_cast<uint8_t>(0x0F | ((~cfg_.gpioDir & 0x0F) << 4));
        }
        if ((regs[addr] ^ shadow_[addr]) & mask) {
            return false;
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// Config validation
// ---------------------------------------------------------------------------

float EXGModule::sampleRateHz(const ExgConfig_t& c) {
    // The nominal rates assume fCLK = 2.048 MHz and scale with the real clock.
    return (16000.0f / static_cast<float>(1U << static_cast<uint8_t>(c.dataRate))) *
           (c.fclkHz / 2048000.0f);
}

uint8_t EXGModule::channelMask(const ExgConfig_t& c, ChannelType_e type) {
    uint8_t mask = 0;
    for (uint8_t n = 0; n < kNumChannels; ++n) {
        if (c.ch[n].type == type) {
            mask |= 1U << n;
        }
    }
    return mask;
}

bool EXGModule::isValid(const ExgConfig_t& c) {
    if (c.dataRate > DataRate_e::Sps250 || !(c.fclkHz >= 1.5e6f && c.fclkHz <= 2.25e6f) ||
        !(c.vref > 0.0f) || c.testFreq > 3 || c.testFreq == 2 || c.loffThreshold > 7 ||
        c.loffCurrent > 3 || c.loffFreq > 3 || c.gpioDir > 0x0F || c.gpioOut > 0x0F) {
        return false;
    }
    // Reading a frame may take at most 60 % of the sample period.
    if (c.sclkConfigHz == 0 || c.sclkConfigHz > 4000000U || c.sclkDataHz > 20000000U ||
        c.sclkDataHz * 0.6f < kFrameBytes * 8U * sampleRateHz(c)) {
        return false;
    }
    if (!isPowerOf2(c.rawFrames) || !isPowerOf2(c.bufferSamples)) {
        return false;
    }

    uint8_t referenceLoffSources = 0;
    for (const ChannelConfig_t& ch : c.ch) {
        if (ch.type > ChannelType_e::Supply || ch.gain > Gain_e::X24 || ch.mux > 7) {
            return false;
        }
        const bool electrode = ch.type == ChannelType_e::EEG || ch.type == ChannelType_e::EMG;
        if (electrode && ch.srb2 && ch.loffP) {
            ++referenceLoffSources;
        }
        // SRB1 ties all N inputs together, so nothing bipolar (or on SRB2) can run with it.
        if (c.srb1 && electrode && (ch.type == ChannelType_e::EMG || ch.srb2)) {
            return false;
        }
    }
    // The shared reference electrode may get only one lead-off current source.
    return !c.loffEnable || referenceLoffSources <= 1;
}

bool EXGModule::isValid(const DspConfig_t& d, const ExgConfig_t& c, ChannelType_e type) {
    const uint8_t channels = channelMask(c, type);
    if (channels == 0) {
        return true;  // Pipeline unused.
    }
    if (d.decim == 0 || !isPowerOf2(d.bufferSamples)) {
        return false;
    }
    const float fsIn = sampleRateHz(c);
    const float fsOut = fsIn / d.decim;

    if (d.hpHz != 0.0f && !(d.hpHz > 0.0f && d.hpHz < 0.45f * fsIn && isFilterOrder(d.hpOrder))) {
        return false;
    }
    if (d.lpHz != 0.0f &&
        !(d.lpHz > d.hpHz && d.lpHz < 0.45f * fsOut && isFilterOrder(d.lpOrder))) {
        return false;
    }
    if (d.notchHz != 0.0f &&
        !(d.notchHz > 0.0f && d.notchQ > 0.0f && d.notchHarmonics >= 1 &&
          d.notchHarmonics <= kMaxSections && d.notchHz * d.notchHarmonics < 0.45f * fsIn)) {
        return false;
    }
    if (d.maxLineUv > 0.0f && d.notchHz == 0.0f) {
        return false;  // The line level is measured by the notch.
    }
    if (d.envelopeEnable && !(d.envelopeLpHz > 0.0f && d.envelopeLpHz < 0.45f * fsOut)) {
        return false;
    }
    if (d.tensEnable) {
        return false;  // Not implemented yet, see removeTensArtifact().
    }

    if (!(d.winS > 0.0f && d.hopS > 0.0f && d.hopS <= d.winS && d.hopS * fsOut >= 2.0f &&
          d.winS * fsOut <= d.bufferSamples && d.baselineS >= 0.0f && d.baselineS <= d.winS)) {
        return false;
    }
    if (d.zMode == ZScore_e::Running && !(d.zTauS > 0.0f)) {
        return false;
    }

    if (d.reref == Reref_e::ChannelAverage &&
        (d.rerefMask == 0 || (d.rerefMask & ~channels) != 0)) {
        return false;
    }
    if (d.reref == Reref_e::BipolarPairs) {
        for (const auto& pair : d.bipPairs) {
            if (pair[0] == kNoPair && pair[1] == kNoPair) {
                continue;
            }
            if (pair[0] >= kNumChannels || pair[1] >= kNumChannels || pair[0] == pair[1] ||
                !((channels >> pair[0]) & 1U) || !((channels >> pair[1]) & 1U)) {
                return false;
            }
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// Init sequence
// ---------------------------------------------------------------------------

void EXGModule::powerUp() {
    pinMode(pins_.cs, OUTPUT);
    digitalWrite(pins_.cs, HIGH);
    pinMode(pins_.drdy, INPUT);

    // Keep the optional control pins low until the chip is released from power-down.
    for (int8_t pin : {pins_.start, pins_.reset, pins_.pwdn}) {
        if (pin >= 0) {
            pinMode(pin, OUTPUT);
            digitalWrite(pin, LOW);
        }
    }
    if (pins_.clksel >= 0) {
        pinMode(pins_.clksel, OUTPUT);
        digitalWrite(pins_.clksel, cfg_.internalClock ? HIGH : LOW);
    }
    spi_.begin(pins_.sck, pins_.miso, pins_.mosi, -1);
    delay(1);

    if (pins_.pwdn >= 0) {
        digitalWrite(pins_.pwdn, HIGH);
    }
    if (pins_.reset >= 0) {
        digitalWrite(pins_.reset, HIGH);
    }
    delay(200);  // tPOR (2^18 tCLK) and VCAP1 charge-up.

    if (pins_.reset >= 0) {
        digitalWrite(pins_.reset, LOW);
        delayMicroseconds(10);
        digitalWrite(pins_.reset, HIGH);
    } else {
        // The chip may still be in standby or streaming from before an MCU reset.
        sendCommand(kCmdWakeup);
        sendCommand(kCmdSdatac);
        sendCommand(kCmdReset);
    }
    waitClocks(40);  // >= 18 tCLK

    // The chip wakes up in RDATAC mode, where it ignores register access.
    sendCommand(kCmdSdatac);
}

Error_e EXGModule::initModule() {
    if (ready_) {
        exitModule();
    }
    if (pins_.sck < 0 || pins_.miso < 0 || pins_.mosi < 0 || pins_.cs < 0 || pins_.drdy < 0 ||
        !isValid(cfg_) || !isValid(eeg_.cfg, cfg_, ChannelType_e::EEG) ||
        !isValid(emg_.cfg, cfg_, ChannelType_e::EMG)) {
        return Error_e::BadConfig;
    }

    powerUp();
    ready_ = true;  // From here on exitModule() has to clean up.

    // Ignore the revision bits; check for "ADS1299, 8 channels".
    if ((readRegister(kRegId) & 0x1F) != 0x1E) {
        exitModule();
        return Error_e::WrongId;
    }
    const Error_e err = reconfigure();
    if (err != Error_e::Ok) {
        exitModule();
    }
    return err;
}

// Allocates the buffers and writes the registers for the current config.
Error_e EXGModule::reconfigure() {
    if (!allocateBuffers()) {
        return Error_e::NoMemory;
    }
    return applyConfig();
}

Error_e EXGModule::applyConfig() {
    const ExgConfig_t& c = cfg_;
    const uint8_t config3 = kConfig3Base | (c.internalRef ? kConfig3RefOn : 0);
    const uint8_t loff = (c.loffThreshold << 5) | (c.loffCurrent << 2) | c.loffFreq;
    const bool refWasOn = (shadow_[kRegConfig3] & kConfig3RefOn) != 0;

    // Lead-off currents and bias drive stay off while the channels are being switched.
    writeRegister(kRegLoffSensP, 0x00);
    writeRegister(kRegLoffSensN, 0x00);
    writeRegister(kRegConfig4, 0x00);
    writeRegister(kRegConfig3, config3);
    if (c.internalRef && !refWasOn) {
        delay(150);  // Reference start-up.
    }

    // The bias electrode can only be checked while the bias amplifier is off.
    if (c.biasLoffCheck) {
        writeRegister(kRegLoff, loff);
        writeRegister(kRegConfig4, kConfig4LoffComp);
        writeRegister(kRegConfig3, config3 | kConfig3BiasRefInt | kConfig3BiasLoffSens);
        delay(10);
        biasConnected_ = (readRegister(kRegConfig3) & kConfig3BiasStat) == 0;
        writeRegister(kRegConfig3, config3);
        writeRegister(kRegConfig4, 0x00);
    }

    writeRegister(kRegConfig1, kConfig1Base | (c.multipleReadback ? 0x40 : 0) |
                                   (c.clkOut ? 0x20 : 0) | static_cast<uint8_t>(c.dataRate));
    writeRegister(kRegConfig2, kConfig2Base | (c.testSignal ? 0x10 : 0) |
                                   (c.testDoubleAmplitude ? 0x04 : 0) | c.testFreq);
    writeRegister(kRegMisc1, c.srb1 ? kMisc1Srb1 : 0x00);
    writeRegister(kRegMisc2, 0x00);
    writeRegister(kRegLoff, loff);

    uint8_t biasP = 0, biasN = 0, loffP = 0, loffN = 0, loffFlip = 0;
    for (uint8_t n = 0; n < kNumChannels; ++n) {
        const ChannelConfig_t& ch = c.ch[n];
        const uint8_t bit = 1U << n;
        uint8_t mux = 0;
        bool electrode = false;
        Gain_e gain = ch.gain;

        switch (ch.type) {
            case ChannelType_e::EEG:
            case ChannelType_e::EMG:
                electrode = true;
                mux = ch.mux;
                break;
            case ChannelType_e::Shorted:
                mux = 1;
                break;
            case ChannelType_e::Supply:
                mux = 3;
                gain = Gain_e::X1;  // Anything higher would saturate.
                break;
            case ChannelType_e::Temperature:
                mux = 4;
                break;
            case ChannelType_e::Test:
                mux = 5;
                break;
            case ChannelType_e::Off:
                break;
        }

        if (ch.type == ChannelType_e::Off) {
            writeRegister(kRegCh1Set + n, kChannelOff);
            scaleUv_[n] = 0.0f;
            continue;
        }

        const bool srb2 = electrode && ch.srb2;
        writeRegister(kRegCh1Set + n,
                      (static_cast<uint8_t>(gain) << 4) | (srb2 ? 0x08 : 0) | mux);

        // With SRB2 the channel measures reference - electrode, so flip the sign.
        const float lsbUv =
            2.0f * c.vref / kGainValue[static_cast<uint8_t>(gain)] / 16777216.0f * 1.0e6f;
        scaleUv_[n] = srb2 ? -lsbUv : lsbUv;

        // Only real electrode inputs may feed the bias amp or get a lead-off current.
        if (electrode) {
            biasP |= ch.biasP ? bit : 0;
            biasN |= ch.biasN ? bit : 0;
            loffP |= ch.loffP ? bit : 0;
            loffN |= ch.loffN ? bit : 0;
            loffFlip |= ch.loffFlip ? bit : 0;
        }
    }

    writeRegister(kRegLoffFlip, loffFlip);
    writeRegister(kRegBiasSensP, biasP);
    writeRegister(kRegBiasSensN, biasN);
    writeRegister(kRegConfig3, config3 | (c.biasMeasure ? kConfig3BiasMeas : 0) |
                                   (c.biasRefInternal ? kConfig3BiasRefInt : 0) |
                                   (c.biasEnable ? kConfig3BiasOn : 0));
    if (c.loffEnable) {
        writeRegister(kRegLoffSensP, loffP);
        writeRegister(kRegLoffSensN, loffN);
    }
    writeRegister(kRegConfig4, (c.singleShot ? kConfig4SingleShot : 0) |
                                   (c.loffEnable ? kConfig4LoffComp : 0));
    writeRegister(kRegGpio, (c.gpioOut << 4) | c.gpioDir);

    return verifyRegisters() ? Error_e::Ok : Error_e::VerifyFailed;
}

// ---------------------------------------------------------------------------
// Exit sequence
// ---------------------------------------------------------------------------

void EXGModule::exitModule(bool fullPowerDown) {
    if (!ready_) {
        return;
    }
    stopAcquisition();

    // Stop driving current into the person first.
    sendCommand(kCmdSdatac);
    sendCommand(kCmdStop);
    writeRegister(kRegLoffSensP, 0x00);
    writeRegister(kRegLoffSensN, 0x00);
    writeRegister(kRegConfig4, 0x00);
    writeRegister(kRegConfig3, kConfig3Base);  // Bias drive and reference off.

    // Registers to defaults. Writing zeros instead would break the reserved bits.
    sendCommand(kCmdReset);
    waitClocks(40);
    sendCommand(kCmdSdatac);
    memset(shadow_, 0, sizeof(shadow_));

    if (fullPowerDown && pins_.pwdn >= 0) {
        digitalWrite(pins_.pwdn, LOW);
    } else {
        sendCommand(kCmdStandby);
    }

    freeBuffers();
    ready_ = false;
}

// ---------------------------------------------------------------------------
// Setters
// ---------------------------------------------------------------------------

Error_e EXGModule::setConfig(const ExgConfig_t& config) {
    // Before init the two kinds of config may be set in any order; initModule() checks that they
    // fit together.
    if (!isValid(config) || (ready_ && (!isValid(eeg_.cfg, config, ChannelType_e::EEG) ||
                                        !isValid(emg_.cfg, config, ChannelType_e::EMG)))) {
        return Error_e::BadConfig;
    }
    const bool wasAcquiring = acquiring_;
    stopAcquisition();
    cfg_ = config;
    if (!ready_) {
        return Error_e::Ok;
    }
    const Error_e err = reconfigure();
    if (err != Error_e::Ok) {
        exitModule();  // Never leave a half-configured chip connected to a person.
        return err;
    }
    return wasAcquiring ? startAcquisition() : Error_e::Ok;
}

Error_e EXGModule::setChannel(uint8_t channel, const ChannelConfig_t& config) {
    if (channel >= kNumChannels) {
        return Error_e::BadConfig;
    }
    ExgConfig_t c = cfg_;
    c.ch[channel] = config;
    return setConfig(c);
}

Error_e EXGModule::setDspConfig(const DspConfig_t& eeg, const DspConfig_t& emg) {
    if (ready_ &&
        (!isValid(eeg, cfg_, ChannelType_e::EEG) || !isValid(emg, cfg_, ChannelType_e::EMG))) {
        return Error_e::BadConfig;
    }
    const bool wasAcquiring = acquiring_;
    stopAcquisition();
    eeg_.cfg = eeg;
    emg_.cfg = emg;
    if (!ready_) {
        return Error_e::Ok;
    }
    if (!allocateBuffers()) {
        exitModule();
        return Error_e::NoMemory;
    }
    return wasAcquiring ? startAcquisition() : Error_e::Ok;
}

// ---------------------------------------------------------------------------
// Buffers
// ---------------------------------------------------------------------------

bool EXGModule::allocateBuffers() {
    freeBuffers();

    // The ISR reads/writes this one, so it has to be internal RAM (always true on the C3).
    rawFrames_ = static_cast<RawFrame_t*>(calloc(cfg_.rawFrames, sizeof(RawFrame_t)));
    raw_.status =
        static_cast<SampleStatus_t*>(calloc(cfg_.bufferSamples, sizeof(SampleStatus_t)));
    bool ok = rawFrames_ != nullptr && raw_.status != nullptr;
    for (uint8_t n = 0; n < kNumChannels; ++n) {
        if (cfg_.ch[n].type != ChannelType_e::Off) {
            raw_.ch[n] = static_cast<float*>(calloc(cfg_.bufferSamples, sizeof(float)));
            ok = ok && raw_.ch[n] != nullptr;
        }
    }
    rawMask_ = cfg_.rawFrames - 1U;
    raw_.mask = cfg_.bufferSamples - 1U;

    ok = allocateGroup(eeg_) && allocateGroup(emg_) && ok;
    if (!ok) {
        freeBuffers();
    }
    return ok;
}

bool EXGModule::allocateGroup(DspGroup_t& g) {
    g.channels = channelMask(cfg_, g.type);
    if (g.channels == 0) {
        return true;
    }
    bool ok = true;
    for (uint8_t n = 0; n < kNumChannels; ++n) {
        if (!((g.channels >> n) & 1U)) {
            continue;
        }
        g.out.ch[n] = static_cast<float*>(calloc(g.cfg.bufferSamples, sizeof(float)));
        ok = ok && g.out.ch[n] != nullptr;
        if (g.cfg.envelopeEnable) {
            g.out.envelope[n] = static_cast<float*>(calloc(g.cfg.bufferSamples, sizeof(float)));
            ok = ok && g.out.envelope[n] != nullptr;
        }
    }
    designFilters(g);
    resetGroup(g);
    return ok;
}

void EXGModule::freeBuffers() {
    free(rawFrames_);
    rawFrames_ = nullptr;
    free(raw_.status);
    for (float* buf : raw_.ch) {
        free(buf);
    }
    raw_ = RawData_t();
    freeGroup(eeg_);
    freeGroup(emg_);
}

void EXGModule::freeGroup(DspGroup_t& g) {
    for (uint8_t n = 0; n < kNumChannels; ++n) {
        free(g.out.ch[n]);
        free(g.out.envelope[n]);
    }
    g.out = ProcessedData_t();
    g.channels = 0;
}

// ---------------------------------------------------------------------------
// Data acquisition
//
// DRDY falls -> onDrdy() starts a 27-byte SPI transfer -> the SPI hardware shifts the frame in
// by itself (27 us at 8 MHz) -> onSpiDone() stores it. Both ISRs are only a few us long.
// readData() later converts the stored frames in task context.
//
// The frame fits in the SPI peripheral's own 64-byte buffer, so no DMA is needed.
// ---------------------------------------------------------------------------

void IRAM_ATTR EXGModule::onDrdy(void* arg) {
    EXGModule* self = static_cast<EXGModule*>(arg);
    const uint32_t seq = self->drdyCount_;
    self->drdyCount_ = seq + 1U;

    // No room or still reading: skip this frame. readData() sees the gap in seq.
    if (self->spiBusy_ || self->rawHead_ - self->rawTail_ > self->rawMask_) {
        return;
    }
    self->spiBusy_ = true;
    self->pendingSeq_ = seq;

    gpio_ll_set_level(&GPIO, static_cast<gpio_num_t>(self->pins_.cs), 0);
    // DIN must stay 0: the chip would execute any command byte sent during the read.
    for (uint32_t i = 0; i < kFrameWords; ++i) {
        GPSPI2.data_buf[i] = 0;
    }
    GPSPI2.cmd.update = 1;
    while (GPSPI2.cmd.update) {
    }
    GPSPI2.cmd.usr = 1;
}

void IRAM_ATTR EXGModule::onSpiDone(void* arg) {
    EXGModule* self = static_cast<EXGModule*>(arg);
    GPSPI2.dma_int_clr.trans_done = 1;
    if (!self->spiBusy_) {
        return;
    }

    // DRDY went high on the first SCLK. If it is low again, a new conversion landed during the
    // read and the frame may be a mix of two samples: drop it.
    const bool intact = gpio_ll_get_level(&GPIO, static_cast<gpio_num_t>(self->pins_.drdy)) != 0;
    if (intact) {
        RawFrame_t& frame = self->rawFrames_[self->rawHead_ & self->rawMask_];
        frame.seq = self->pendingSeq_;
        for (uint32_t i = 0; i < kFrameWords; ++i) {
            frame.words[i] = GPSPI2.data_buf[i];
        }
        compilerBarrier();
        self->rawHead_ = self->rawHead_ + 1U;
    }

    esp_rom_delay_us(2);  // >= 4 tCLK between the last SCLK and CS high.
    gpio_ll_set_level(&GPIO, static_cast<gpio_num_t>(self->pins_.cs), 1);
    self->spiBusy_ = false;
}

Error_e EXGModule::startAcquisition() {
    if (!ready_) {
        return Error_e::NotReady;
    }
    if (acquiring_) {
        return Error_e::Ok;
    }

    rawHead_ = rawTail_ = 0;
    drdyCount_ = 0;
    spiBusy_ = false;
    nextSeq_ = cfg_.settleFrames;
    raw_.count = raw_.missing = raw_.badHeaders = 0;
    resetGroup(eeg_);
    resetGroup(emg_);

    GPSPI2.dma_int_ena.trans_done = 0;
    if (esp_intr_alloc(ETS_SPI2_INTR_SOURCE, ESP_INTR_FLAG_IRAM, onSpiDone, this, &spiIntr_) !=
        ESP_OK) {
        spiIntr_ = nullptr;
        return Error_e::NoMemory;
    }

    sendCommand(kCmdStart);
    sendCommand(kCmdRdatac);

    // Hold the bus, set up for frame reads, until stopAcquisition().
    spi_.beginTransaction(SPISettings(cfg_.sclkDataHz, MSBFIRST, SPI_MODE1));
    GPSPI2.ms_dlen.ms_data_bitlen = kFrameBytes * 8U - 1U;
    GPSPI2.dma_int_clr.trans_done = 1;  // Left over from the register traffic.
    GPSPI2.dma_int_ena.trans_done = 1;

    acquiring_ = true;
    attachInterruptArg(pins_.drdy, onDrdy, this, FALLING);
    return Error_e::Ok;
}

void EXGModule::stopAcquisition() {
    if (!acquiring_) {
        return;
    }
    detachInterrupt(pins_.drdy);
    // Let a transfer in progress finish.
    const uint32_t t0 = micros();
    while (spiBusy_ && micros() - t0 < 2000U) {
    }
    GPSPI2.dma_int_ena.trans_done = 0;
    esp_intr_free(spiIntr_);
    spiIntr_ = nullptr;
    digitalWrite(pins_.cs, HIGH);
    spiBusy_ = false;
    spi_.endTransaction();
    acquiring_ = false;

    sendCommand(kCmdSdatac);
    sendCommand(kCmdStop);
}

uint32_t EXGModule::readData() {
    if (rawFrames_ == nullptr) {
        return 0;
    }
    const uint32_t before = raw_.count;
    const uint32_t head = rawHead_;
    compilerBarrier();

    while (rawTail_ != head) {
        const RawFrame_t& frame = rawFrames_[rawTail_ & rawMask_];
        // Frames from before the filter settled have seq < nextSeq_ and are skipped.
        if (static_cast<int32_t>(frame.seq - nextSeq_) >= 0) {
            // Fill gaps so that sample index always equals time.
            while (nextSeq_ != frame.seq) {
                pushMissing();
                ++nextSeq_;
            }
            parseFrame(reinterpret_cast<const uint8_t*>(frame.words));
            ++nextSeq_;
        }
        compilerBarrier();
        rawTail_ = rawTail_ + 1U;
    }
    return raw_.count - before;
}

void EXGModule::pushMissing() {
    const uint32_t i = raw_.count & raw_.mask;
    const uint32_t prev = (raw_.count - 1U) & raw_.mask;
    const bool havePrev = raw_.count > 0;
    for (float* buf : raw_.ch) {
        if (buf != nullptr) {
            buf[i] = havePrev ? buf[prev] : 0.0f;
        }
    }
    SampleStatus_t st = havePrev ? raw_.status[prev] : SampleStatus_t();
    st.missing = true;
    raw_.status[i] = st;
    ++raw_.missing;
    ++raw_.count;
}

void EXGModule::parseFrame(const uint8_t* f) {
    if ((f[0] & 0xF0) != 0xC0) {
        ++raw_.badHeaders;
        pushMissing();
        return;
    }
    const uint32_t i = raw_.count & raw_.mask;
    SampleStatus_t st = {};
    // The lead-off bits only mean something for inputs that are being checked.
    st.loffP = static_cast<uint8_t>((f[0] << 4) | (f[1] >> 4)) & shadow_[kRegLoffSensP];
    st.loffN = static_cast<uint8_t>((f[1] << 4) | (f[2] >> 4)) & shadow_[kRegLoffSensN];
    st.gpio = f[2] & 0x0F;

    for (uint8_t n = 0; n < kNumChannels; ++n) {
        if (raw_.ch[n] == nullptr) {
            continue;
        }
        const uint8_t* b = &f[3 + 3 * n];
        const uint32_t u = (static_cast<uint32_t>(b[0]) << 24) |
                           (static_cast<uint32_t>(b[1]) << 16) |
                           (static_cast<uint32_t>(b[2]) << 8);
        const int32_t code = static_cast<int32_t>(u) >> 8;  // Sign-extend 24 -> 32 bits.
        if (code == 0x7FFFFF || code == -0x800000) {
            st.clipMask |= 1U << n;
        }
        raw_.ch[n][i] = static_cast<float>(code) * scaleUv_[n];
    }
    raw_.status[i] = st;
    ++raw_.count;
}

// ---------------------------------------------------------------------------
// DSP: filters
//
// Second-order sections in state-variable (trapezoidal) form. The response is the same as a
// bilinear-transform biquad, but a 0.5 Hz high-pass at 2 kSPS stays accurate in float32, where a
// direct-form biquad adds noise on the order of the EEG itself.
// ---------------------------------------------------------------------------

namespace {

template <typename Section>
Section designSection(float fc, float fs, float q) {
    Section s;
    const float g = tanf(static_cast<float>(M_PI) * fc / fs);
    s.k = 1.0f / q;
    s.a1 = 1.0f / (1.0f + g * (g + s.k));
    s.a2 = g * s.a1;
    s.a3 = g * s.a2;
    return s;
}

// Fills order/2 sections of a Butterworth filter and returns their number.
template <typename Section>
uint8_t designButterworth(Section* out, uint8_t order, float fc, float fs) {
    const uint8_t n = order / 2;
    for (uint8_t i = 0; i < n; ++i) {
        const float theta = static_cast<float>(M_PI) * (2 * i + 1) / (2.0f * order);
        out[i] = designSection<Section>(fc, fs, 1.0f / (2.0f * sinf(theta)));
    }
    return n;
}

// Advances one section. Afterwards: low-pass = low, high-pass = x - band - low,
// notch = x - band.
template <typename Section, typename State>
inline void runSection(const Section& c, State& s, float x, float& band, float& low) {
    const float v3 = x - s.s2;
    const float v1 = c.a1 * s.s1 + c.a2 * v3;
    const float v2 = s.s2 + c.a2 * s.s1 + c.a3 * v3;
    s.s1 = v1 + v1 - s.s1;
    s.s2 = v2 + v2 - s.s2;
    band = c.k * v1;
    low = v2;
}

template <typename Section, typename State>
inline float lowPass(const Section* c, State* s, uint8_t n, float x) {
    float band, low;
    for (uint8_t i = 0; i < n; ++i) {
        runSection(c[i], s[i], x, band, low);
        x = low;
    }
    return x;
}

// TODO TENS: placeholder, passes the sample through.
// Wire the stimulator trigger into an ADS1299 GPIO input; it then shows up in
// SampleStatus_t::gpio, giving the stimulation onset to the exact sample. Plan: blank or
// interpolate from -tensBlankPreMs to +tensBlankPostMs around each onset, or subtract a
// template, and treat clipped samples near an onset as artifact.
// Has to stay in front of every filter: an IIR filter smears the pulse over many samples.
inline float removeTensArtifact(float x, const SampleStatus_t& /*status*/) { return x; }

}  // namespace

void EXGModule::designFilters(DspGroup_t& g) {
    const DspConfig_t& d = g.cfg;
    const float fsIn = sampleRateHz();
    const float fsOut = fsIn / d.decim;

    g.nHp = d.hpHz > 0.0f ? designButterworth(g.hp, d.hpOrder, d.hpHz, fsIn) : 0;
    g.nNotch = d.notchHz > 0.0f ? d.notchHarmonics : 0;
    for (uint8_t i = 0; i < g.nNotch; ++i) {
        g.notch[i] = designSection<Section_t>(d.notchHz * (i + 1), fsIn, d.notchQ);
    }
    g.nAa = d.decim > 1 ? designButterworth(g.aa, kAaOrder, kAaCutoff * fsOut, fsIn) : 0;
    g.nLp = d.lpHz > 0.0f ? designButterworth(g.lp, d.lpOrder, d.lpHz, fsOut) : 0;
    if (d.envelopeEnable) {
        designButterworth(&g.env, 2, d.envelopeLpHz, fsOut);
    }

    g.winLen = static_cast<uint32_t>(d.winS * fsOut + 0.5f);
    if (g.winLen > d.bufferSamples) {
        g.winLen = d.bufferSamples;
    }
    g.hopLen = static_cast<uint32_t>(d.hopS * fsOut + 0.5f);
    g.out.fsOut = fsOut;
    g.out.decim = d.decim;
    g.out.mask = d.bufferSamples - 1U;
}

void EXGModule::resetGroup(DspGroup_t& g) {
    memset(g.state, 0, sizeof(g.state));
    g.cursor = 0;
    g.decimPhase = g.hopPhase = g.hopRaw = 0;
    g.seeded = false;
    g.out.count = 0;
    g.out.firstIdx = g.cfg.decim - 1U;
    g.out.badMask = 0;
    g.out.windowCount = 0;
    g.out.windowReject = g.out.zValid = 0;
    g.out.overruns = 0;
}

// ---------------------------------------------------------------------------
// DSP: pipeline
// ---------------------------------------------------------------------------

bool EXGModule::processEEG() { return processGroup(eeg_); }

bool EXGModule::processEMG() { return processGroup(emg_); }

// Both pipelines run the same steps; everything that differs is in their DspConfig_t.
bool EXGModule::processGroup(DspGroup_t& g) {
    if (g.channels == 0) {
        return false;
    }
    bool newWindow = false;

    // Unprocessed samples were overwritten: restart from the oldest one still available.
    if (raw_.count - g.cursor > raw_.mask + 1U) {
        const uint32_t overruns = g.out.overruns + 1U;
        resetGroup(g);
        g.out.overruns = overruns;
        g.cursor = raw_.count - (raw_.mask + 1U);
        g.out.firstIdx = g.cursor + g.cfg.decim - 1U;
    }

    for (; g.cursor != raw_.count; ++g.cursor) {
        const SampleStatus_t& st = raw_.statusAt(g.cursor);
        const bool emit = ++g.decimPhase >= g.cfg.decim;
        float x[kNumChannels] = {};
        float band, low;

        for (uint8_t n = 0; n < kNumChannels; ++n) {
            if (!((g.channels >> n) & 1U)) {
                continue;
            }
            ChannelState_t& s = g.state[n];
            const uint8_t bit = 1U << n;
            s.invalid += (st.missing || (st.clipMask & bit)) ? 1U : 0U;
            s.loff += ((st.loffP | st.loffN) & bit) ? 1U : 0U;

            // 1. TENS artifact removal.
            float v = removeTensArtifact(raw_.sample(n, g.cursor), st);

            // 2. High-pass. Subtracting the first sample takes the electrode offset out up
            //    front, which avoids a long start-up transient and keeps float precision.
            if (g.nHp > 0) {
                if (!g.seeded) {
                    s.dcSeed = v;
                }
                v -= s.dcSeed;
                for (uint8_t i = 0; i < g.nHp; ++i) {
                    runSection(g.hp[i], s.hp[i], v, band, low);
                    v -= band + low;
                }
            }

            // 3. Notch. What the first one removes is the line noise level.
            for (uint8_t i = 0; i < g.nNotch; ++i) {
                runSection(g.notch[i], s.notch[i], v, band, low);
                v -= band;
                if (i == 0 && g.cfg.maxLineUv > 0.0f) {
                    s.lineSumSq += band * band;
                }
            }

            // 4. Anti-alias low-pass, then keep every decim-th sample.
            v = lowPass(g.aa, s.aa, g.nAa, v);
            if (!emit) {
                continue;
            }

            // 5. Low-pass at the output rate.
            v = lowPass(g.lp, s.lp, g.nLp, v);

            s.sum += v;
            s.sumSq += v * v;
            x[n] = v;
        }
        g.seeded = true;
        ++g.hopRaw;
        if (!emit) {
            continue;
        }
        g.decimPhase = 0;

        // 6. Bad channels: updated once per hop, before re-referencing uses the result.
        const bool hopDone = ++g.hopPhase >= g.hopLen;
        if (hopDone) {
            updateBadChannels(g);
            g.hopPhase = 0;
        }

        // 7. Re-referencing.
        rereference(g, x);

        const uint32_t k = g.out.count & g.out.mask;
        for (uint8_t n = 0; n < kNumChannels; ++n) {
            if (!((g.channels >> n) & 1U)) {
                continue;
            }
            g.out.ch[n][k] = x[n];
            if (g.out.envelope[n] != nullptr) {
                g.out.envelope[n][k] = lowPass(&g.env, &g.state[n].env, 1, fabsf(x[n]));
            }
        }
        ++g.out.count;

        // 8-10. Window rejection, features and z-score.
        if (hopDone && g.out.count >= g.winLen) {
            evaluateWindow(g);
            newWindow = true;
        }
    }
    return newWindow;
}

// Judges every channel on the samples since the previous call (one hop).
void EXGModule::updateBadChannels(DspGroup_t& g) {
    const DspConfig_t& d = g.cfg;
    uint8_t bad = 0;
    for (uint8_t n = 0; n < kNumChannels; ++n) {
        if (!((g.channels >> n) & 1U)) {
            continue;
        }
        ChannelState_t& s = g.state[n];
        const float mean = s.sum / g.hopLen;
        const float var = s.sumSq / g.hopLen - mean * mean;
        const float std = var > 0.0f ? sqrtf(var) : 0.0f;

        const bool isBad =
            (d.flatStdUv > 0.0f && std < d.flatStdUv) || (d.maxStdUv > 0.0f && std > d.maxStdUv) ||
            (d.maxLineUv > 0.0f && s.lineSumSq > d.maxLineUv * d.maxLineUv * g.hopRaw) ||
            (d.maxClipFrac > 0.0f && s.invalid > d.maxClipFrac * g.hopRaw) ||
            (d.useLoffBits && s.loff * 2U > g.hopRaw);
        if (isBad) {
            bad |= 1U << n;
        }
        s.sum = s.sumSq = s.lineSumSq = 0.0f;
        s.invalid = s.loff = 0;
    }
    g.hopRaw = 0;

    // A bipolar derivation is only as good as its second channel.
    if (d.reref == Reref_e::BipolarPairs) {
        const uint8_t single = bad;
        for (const auto& pair : d.bipPairs) {
            if (pair[0] != kNoPair && ((single >> pair[1]) & 1U)) {
                bad |= 1U << pair[0];
            }
        }
    }
    g.out.badMask = bad;
}

void EXGModule::rereference(DspGroup_t& g, float* x) {
    const DspConfig_t& d = g.cfg;
    if (d.reref == Reref_e::None) {
        return;
    }
    if (d.reref == Reref_e::BipolarPairs) {
        float in[kNumChannels];
        memcpy(in, x, sizeof(in));
        for (const auto& pair : d.bipPairs) {
            if (pair[0] != kNoPair) {
                x[pair[0]] = in[pair[0]] - in[pair[1]];
            }
        }
        return;
    }

    const bool car = d.reref == Reref_e::CommonAverage;
    const uint8_t sources = (car ? g.channels : d.rerefMask) & ~g.out.badMask;
    float sum = 0.0f;
    uint8_t count = 0;
    for (uint8_t n = 0; n < kNumChannels; ++n) {
        if ((sources >> n) & 1U) {
            sum += x[n];
            ++count;
        }
    }
    // Without enough good channels keep the hardware reference; the average of a single
    // channel would just zero that channel.
    if (count < (car ? 2 : 1)) {
        return;
    }
    const float ref = sum / count;
    for (uint8_t n = 0; n < kNumChannels; ++n) {
        if ((g.channels >> n) & 1U) {
            x[n] -= ref;
        }
    }
}

float EXGModule::windowBaseline(const DspGroup_t& g, uint8_t channel) const {
    uint32_t len = static_cast<uint32_t>(g.cfg.baselineS * g.out.fsOut + 0.5f);
    if (len == 0) {
        return 0.0f;
    }
    if (len > g.winLen) {
        len = g.winLen;
    }
    const uint32_t first = g.out.count - g.winLen;
    float sum = 0.0f;
    for (uint32_t i = 0; i < len; ++i) {
        sum += g.out.sample(channel, first + i);
    }
    return sum / len;
}

void EXGModule::evaluateWindow(DspGroup_t& g) {
    const DspConfig_t& d = g.cfg;
    ProcessedData_t& o = g.out;
    const uint32_t first = o.count - g.winLen;
    o.windowReject = 0;
    o.zValid = 0;

    for (uint8_t n = 0; n < kNumChannels; ++n) {
        if (!((g.channels >> n) & 1U)) {
            continue;
        }
        const uint8_t bit = 1U << n;
        const float baseline = windowBaseline(g, n);
        float lo = INFINITY, hi = -INFINITY, sumSq = 0.0f, sumAbs = 0.0f;
        for (uint32_t i = 0; i < g.winLen; ++i) {
            const float v = o.sample(n, first + i) - baseline;
            lo = v < lo ? v : lo;
            hi = v > hi ? v : hi;
            sumSq += v * v;
            sumAbs += fabsf(v);
        }
        o.rmsUv[n] = sqrtf(sumSq / g.winLen);
        o.mavUv[n] = sumAbs / g.winLen;

        // Rejected windows are only marked; the samples stay untouched.
        const float peak = hi > -lo ? hi : -lo;
        if ((d.rejectAbsUv > 0.0f && peak > d.rejectAbsUv) ||
            (d.rejectP2pUv > 0.0f && hi - lo > d.rejectP2pUv)) {
            o.windowReject |= bit;
        }

        // Z-score of the RMS against calibration or long-term statistics. (Normalizing a window
        // by its own statistics would remove the changes we are looking for.)
        o.zRms[n] = 0.0f;
        if (d.zMode == ZScore_e::None || ((o.windowReject | o.badMask) & bit)) {
            continue;
        }
        if (d.zMode == ZScore_e::Calibration) {
            if (d.zStd[n] > 0.0f) {
                o.zRms[n] = (o.rmsUv[n] - d.zMean[n]) / d.zStd[n];
                o.zValid |= bit;
            }
            continue;
        }
        ChannelState_t& s = g.state[n];
        const float delta = o.rmsUv[n] - s.zMean;
        if (s.zCount >= kZWarmupWindows && s.zVar > 0.0f) {
            o.zRms[n] = delta / sqrtf(s.zVar);
            o.zValid |= bit;
        }
        // Plain average at first, exponential with time constant zTauS later on.
        ++s.zCount;
        float alpha = d.hopS / d.zTauS;
        if (alpha * s.zCount < 1.0f || alpha > 1.0f) {
            alpha = 1.0f / s.zCount;
        }
        s.zMean += alpha * delta;
        s.zVar = (1.0f - alpha) * (s.zVar + alpha * delta * delta);
    }
    ++o.windowCount;
}

uint32_t EXGModule::copyWindow(uint8_t channel, float* dst, uint32_t dstLen) const {
    if (channel >= kNumChannels || dst == nullptr) {
        return 0;
    }
    const DspGroup_t& g = ((emg_.channels >> channel) & 1U) ? emg_ : eeg_;
    if (!((g.channels >> channel) & 1U) || g.out.count < g.winLen || dstLen < g.winLen) {
        return 0;
    }
    const uint32_t first = g.out.count - g.winLen;
    const float baseline = windowBaseline(g, channel);
    const float step = 2.0f * static_cast<float>(M_PI) / g.winLen;
    for (uint32_t i = 0; i < g.winLen; ++i) {
        dst[i] = g.out.sample(channel, first + i) - baseline;
        if (g.cfg.hann) {
            dst[i] *= 0.5f - 0.5f * cosf(step * i);
        }
    }
    return g.winLen;
}

}  // namespace exg
