#pragma once

#include <Arduino.h>
#include <SPI.h>
#include <esp_intr_alloc.h>
#include <stdint.h>

// Driver + streaming DSP for the 8-channel ADS1299 (EEG and EMG) on the ESP32-C3.
// Background for every register value and delay: ADS1299_firmware_notes.md.
//
// Typical use (call everything from ONE task; only the internal ISRs run elsewhere):
//   module.setConfig(cfg);          // choose EEG/EMG/off per channel
//   module.initModule();            // power up, write + verify registers
//   module.startAcquisition();
//   loop: module.readData(); module.processEEG(); module.processEMG();
//   module.exitModule();

namespace exg {

constexpr uint8_t kNumChannels = 8;
constexpr uint8_t kNumRegisters = 0x18;
constexpr uint8_t kNoPair = 0xFF;

enum class Error_e : uint8_t {
    Ok = 0,
    BadConfig,     // A config value is out of range or a combination is not allowed.
    NoMemory,      // Buffers (or the SPI interrupt) could not be allocated.
    WrongId,       // ID register mismatch: wiring/SPI problem or not an 8-channel ADS1299.
    VerifyFailed,  // Registers did not read back as written.
    NotReady,      // initModule() has not succeeded yet.
};

// What a channel is used for. The DSP picks its channels from this, never from SRB2.
enum class ChannelType_e : uint8_t { Off = 0, EEG, EMG, Test, Shorted, Temperature, Supply };

// Values match DR[2:0] in CONFIG1.
enum class DataRate_e : uint8_t { Sps16k = 0, Sps8k, Sps4k, Sps2k, Sps1k, Sps500, Sps250 };

// Values match GAIN[2:0] in CHnSET.
enum class Gain_e : uint8_t { X1 = 0, X2, X4, X6, X8, X12, X24 };

enum class Reref_e : uint8_t {
    None = 0,
    CommonAverage,   // Subtract the mean of all good channels in the group.
    ChannelAverage,  // Subtract the mean of the good channels in rerefMask.
    BipolarPairs,    // For each pair {a, b}: channel a becomes a - b.
};

enum class ZScore_e : uint8_t {
    None = 0,
    Calibration,  // Fixed zMean/zStd from a resting recording.
    Running,      // Slow running estimate with time constant zTauS.
};

//struct for the pins used in the EXG module
struct Pins_t {
    // SPI bus and chip select.
    int8_t sck;
    int8_t miso;
    int8_t mosi;
    int8_t cs;
    // Data ready, active low.
    int8_t drdy;
    // Optional control pins; -1 = not connected to the MCU.
    int8_t start = -1;   // Tie low if not connected (the START command is used).
    int8_t reset = -1;   // Tie high if not connected (the RESET command is used).
    int8_t pwdn = -1;    // Tie high if not connected (exit then uses standby).
    int8_t clksel = -1;  // Tie high for the internal clock.

    Pins_t(int8_t sckPin, int8_t misoPin, int8_t mosiPin, int8_t csPin, int8_t drdyPin)
        : sck(sckPin), miso(misoPin), mosi(mosiPin), cs(csPin), drdy(drdyPin) {}
};

// Settings of one channel (CHnSET plus its bits in the BIAS and LOFF registers).
struct ChannelConfig_t {
    ChannelType_e type = ChannelType_e::Off;
    Gain_e gain = Gain_e::X24;
    // Connect INxP to the SRB2 reference pin. The sign is corrected in firmware.
    bool srb2 = false;
    // MUX[2:0]; used by EEG/EMG channels only, other types pick their own.
    uint8_t mux = 0;
    // Inputs that feed the bias amplifier.
    bool biasP = false;
    bool biasN = false;
    // Inputs with lead-off detection (only active when ExgConfig_t::loffEnable is set).
    bool loffP = false;
    bool loffN = false;
    bool loffFlip = false;

    // Referential EEG: electrode on INxN, shared reference on SRB2.
    // To monitor the reference too, set loffP on ONE of these channels.
    static ChannelConfig_t eeg(Gain_e gain = Gain_e::X24);
    // Bipolar EMG: electrodes on INxP and INxN.
    static ChannelConfig_t emg(Gain_e gain = Gain_e::X12);
};

//struct for storing configuration parameters for the EXG module
struct ExgConfig_t {
    // SPI clocks: registers <= 4 MHz (byte decode time), data <= 20 MHz.
    uint32_t sclkConfigHz = 4000000;
    uint32_t sclkDataHz = 8000000;

    // Clocking. 2 kSPS is the lowest rate whose bandwidth (0.262 x rate) covers EMG.
    DataRate_e dataRate = DataRate_e::Sps2k;
    bool internalClock = true;  // Level for the CLKSEL pin, if connected.
    float fclkHz = 2048000.0f;
    bool clkOut = false;            // CLK_EN
    bool multipleReadback = false;  // DAISY_EN

    // Internal test signal (measured by ChannelType_e::Test channels).
    bool testSignal = false;
    bool testDoubleAmplitude = false;
    uint8_t testFreq = 0;  // 0 = ~1 Hz, 1 = ~2 Hz, 3 = DC

    // Reference and bias.
    bool internalRef = true;
    float vref = 4.5f;  // Volts. Change only with an external reference.
    bool biasEnable = true;
    bool biasRefInternal = true;
    bool biasMeasure = false;
    bool biasLoffCheck = false;  // Check the bias electrode once during init.

    // Lead-off detection. Off by default: it drives a current into the electrodes.
    // Keep loffFreq = 0 (DC) and loffCurrent <= 1 (nA range) while recording.
    bool loffEnable = false;
    uint8_t loffThreshold = 0;  // COMP_TH:   0 = 95/5 % ... 7 = 70/30 %
    uint8_t loffCurrent = 0;    // ILEAD_OFF: 0 = 6 nA, 1 = 24 nA, 2 = 6 uA, 3 = 24 uA
    uint8_t loffFreq = 0;       // FLEAD_OFF: 0 = DC, 1 = 7.8 Hz, 2 = 31.2 Hz, 3 = fDR/4

    bool singleShot = false;
    bool srb1 = false;  // SRB1 to every N input. Not allowed with EMG channels.

    // ADS1299 GPIO1..4 in bits 0..3. Direction 1 = input; inputs must not float.
    uint8_t gpioDir = 0x0F;
    uint8_t gpioOut = 0x00;

    ChannelConfig_t ch[kNumChannels];

    // Frames thrown away after every start.
    uint8_t settleFrames = 4;
    // Buffer lengths, powers of 2.
    uint16_t rawFrames = 256;       // ISR queue: 128 ms at 2 kSPS, 32 bytes each.
    uint16_t bufferSamples = 1024;  // Per-channel uV ring: 512 ms at 2 kSPS.
};

//struct for storing configuration parameters for DSP processing (common for EEG and EMG)
struct DspConfig_t {
    // Output rate = ADC rate / decim.
    uint16_t decim;

    // Filters. Orders are 2 or 4 (Butterworth). 0 Hz disables a filter.
    float hpHz;
    uint8_t hpOrder;
    float lpHz;
    uint8_t lpOrder;
    float notchHz;  // 60 or 50
    float notchQ;
    uint8_t notchHarmonics;  // 1 = fundamental only, up to 4

    // Bad channels, re-evaluated every hop. 0 disables a limit.
    float flatStdUv;    // Below = dead.
    float maxStdUv;     // Above = noisy.
    float maxLineUv;    // RMS the fundamental notch removes; above = bad contact.
    float maxClipFrac;  // Allowed fraction of clipped or missing samples.
    bool useLoffBits;

    // Re-referencing.
    Reref_e reref;
    uint8_t rerefMask;       // Bit n = channel n; for ChannelAverage.
    uint8_t bipPairs[4][2];  // 0-based channels; kNoPair = unused.

    // TENS artifact removal is a placeholder: enabling it is rejected as BadConfig.
    bool tensEnable;
    uint8_t tensGpioBit;
    float tensBlankPreMs;
    float tensBlankPostMs;

    // Gross window rejection. 0 disables a limit.
    float rejectAbsUv;
    float rejectP2pUv;

    // Sliding window.
    float winS;
    float hopS;
    bool hann;        // Apply a Hann window in copyWindow().
    float baselineS;  // Subtract the mean of the first baselineS of a window; 0 = off.

    // Rectified + low-passed envelope.
    bool envelopeEnable;
    float envelopeLpHz;

    // Z-score of the window RMS.
    ZScore_e zMode;
    float zTauS;
    float zMean[kNumChannels];
    float zStd[kNumChannels];

    // Output ring length per channel, power of 2, at least one window.
    uint16_t bufferSamples;

    static DspConfig_t eegDefaults();
    static DspConfig_t emgDefaults();
};

// Status of one sample; lives in a ring parallel to the channel data.
struct SampleStatus_t {
    uint8_t loffP;     // 1 = electrode off; masked to the inputs being checked.
    uint8_t loffN;
    uint8_t gpio;      // ADS1299 GPIO1..4 levels in bits 0..3.
    uint8_t clipMask;  // Bit n = channel n saturated.
    bool missing;      // Frame was lost; the channel values repeat the previous sample.
};

//struct for storing the output data from the EXG module
struct RawData_t {
    // uV, polarity corrected. nullptr for channels that are off.
    float* ch[kNumChannels] = {};
    SampleStatus_t* status = nullptr;
    uint32_t mask = 0;  // Ring length - 1.
    // Samples since start. Sample i (count - length <= i < count) is at [i & mask].
    uint32_t count = 0;
    uint32_t missing = 0;     // Samples filled in because their frame was lost.
    uint32_t badHeaders = 0;  // Frames dropped because of a wrong header (also in missing).

    float sample(uint8_t channel, uint32_t i) const { return ch[channel][i & mask]; }
    const SampleStatus_t& statusAt(uint32_t i) const { return status[i & mask]; }
};

//struct for storing the processed data from DSP (common for EEG and EMG)
struct ProcessedData_t {
    // Filtered uV and (if enabled) envelope. nullptr for channels not in this group.
    float* ch[kNumChannels] = {};
    float* envelope[kNumChannels] = {};
    uint32_t mask = 0;
    uint32_t count = 0;
    float fsOut = 0.0f;
    // Output sample k was produced at raw sample firstIdx + k * decim.
    uint32_t firstIdx = 0;
    uint16_t decim = 1;

    uint8_t badMask = 0;  // Channels currently marked bad.

    // Results of the latest window; windowCount goes up by one each time they change.
    uint32_t windowCount = 0;
    uint8_t windowReject = 0;  // Channels whose window failed gross rejection.
    uint8_t zValid = 0;        // Channels whose zRms is usable.
    float rmsUv[kNumChannels] = {};
    float mavUv[kNumChannels] = {};
    float zRms[kNumChannels] = {};

    // Times processing fell behind the raw ring and restarted (count goes back to 0).
    uint32_t overruns = 0;

    float sample(uint8_t channel, uint32_t k) const { return ch[channel][k & mask]; }
};

class EXGModule {
   public:
    //constructor: only stores the pins, no hardware access
    explicit EXGModule(const Pins_t& pins, SPIClass& spi = SPI);
    ~EXGModule();
    EXGModule(const EXGModule&) = delete;
    EXGModule& operator=(const EXGModule&) = delete;

    //init sequence -- power up, write all registers from the stored config, verify them (~0.4 s)
    Error_e initModule();

    //exit sequence -- stop, remove all currents, registers to defaults, power down.
    //fullPowerDown = false (or no PWDN pin) leaves the chip in standby instead.
    //Frees every buffer; initModule() is needed to use the module again.
    void exitModule(bool fullPowerDown = true);

    //start/stop streaming. Starting clears all buffers, counters and filter states.
    //The SPI bus is reserved for this module while streaming.
    Error_e startAcquisition();
    void stopAcquisition();

    //data acquisition sequence -- move frames captured by the ISR into the output data struct.
    //Returns the number of new samples. Call at least every rawFrames / sample rate seconds.
    uint32_t readData();

    //data processing sequence (EEG) -- returns true if a new window was evaluated
    bool processEEG();
    //data processing sequence (EMG) -- returns true if a new window was evaluated
    bool processEMG();

    //copy the latest full window of an EEG/EMG channel (baseline-corrected, Hann if enabled).
    //Returns the number of samples, 0 if no full window exists or dst is too small.
    uint32_t copyWindow(uint8_t channel, float* dst, uint32_t dstLen) const;

    //getters for the output data and processed data structs
    const RawData_t& rawData() const { return raw_; }
    const ProcessedData_t& eegData() const { return eeg_.out; }
    const ProcessedData_t& emgData() const { return emg_.out; }
    const ExgConfig_t& config() const { return cfg_; }
    const DspConfig_t& eegDspConfig() const { return eeg_.cfg; }
    const DspConfig_t& emgDspConfig() const { return emg_.cfg; }
    float sampleRateHz() const { return sampleRateHz(cfg_); }
    bool isAcquiring() const { return acquiring_; }
    //result of the init-time check; only meaningful with biasLoffCheck enabled
    bool biasElectrodeConnected() const { return biasConnected_; }
    //converts a reading of a ChannelType_e::Temperature channel
    static float temperatureC(float uv) { return (uv - 145300.0f) / 490.0f + 25.0f; }

    //setters for the configuration parameters structs.
    //A rejected config changes nothing. If the module is initialized the new config is applied
    //immediately, and streaming restarts if it was running. Before init, DSP settings are only
    //checked by initModule(). To change settings that depend on each other (e.g. data rate and
    //decim), call exitModule(), set both, then initModule().
    Error_e setConfig(const ExgConfig_t& config);
    Error_e setChannel(uint8_t channel, const ChannelConfig_t& config);
    Error_e setDspConfig(const DspConfig_t& eeg, const DspConfig_t& emg);

   private:
    static constexpr uint8_t kMaxSections = 4;

    // Second-order filter section (state-variable form, see EXGModule.cpp).
    struct Section_t {
        float k, a1, a2, a3;
    };
    struct SectionState_t {
        float s1, s2;
    };

    // Filter memory and per-hop statistics of one channel.
    struct ChannelState_t {
        SectionState_t hp[2], notch[kMaxSections], aa[3], lp[2], env;
        float dcSeed;
        float sum, sumSq, lineSumSq;
        uint32_t invalid, loff;
        float zMean, zVar;
        uint32_t zCount;
    };

    // Everything that belongs to one DSP pipeline (EEG or EMG).
    struct DspGroup_t {
        ChannelType_e type;
        DspConfig_t cfg;
        ProcessedData_t out;
        uint8_t channels = 0;
        Section_t hp[2], notch[kMaxSections], aa[3], lp[2], env;
        uint8_t nHp = 0, nNotch = 0, nAa = 0, nLp = 0;
        uint32_t winLen = 0, hopLen = 0;
        ChannelState_t state[kNumChannels];
        uint32_t cursor = 0;  // Next raw sample to process.
        uint32_t decimPhase = 0, hopPhase = 0, hopRaw = 0;
        bool seeded = false;
    };

    // One frame as captured by the ISR: 27 data bytes + 1 padding byte.
    struct RawFrame_t {
        uint32_t seq;
        uint32_t words[7];
    };

    // SPI commands and registers.
    void sendCommand(uint8_t opcode);
    void readRegisters(uint8_t addr, uint8_t* dst, uint8_t n);
    uint8_t readRegister(uint8_t addr);
    void writeRegister(uint8_t addr, uint8_t value);
    bool verifyRegisters();
    void waitClocks(uint32_t tclk) const;

    // Lifecycle helpers.
    void powerUp();
    Error_e applyConfig();
    Error_e reconfigure();
    static float sampleRateHz(const ExgConfig_t& c);
    static bool isValid(const ExgConfig_t& c);
    static bool isValid(const DspConfig_t& d, const ExgConfig_t& c, ChannelType_e type);
    static uint8_t channelMask(const ExgConfig_t& c, ChannelType_e type);

    // Buffers.
    bool allocateBuffers();
    bool allocateGroup(DspGroup_t& g);
    void freeBuffers();
    void freeGroup(DspGroup_t& g);

    // Acquisition.
    static void onDrdy(void* arg);
    static void onSpiDone(void* arg);
    void parseFrame(const uint8_t* f);
    void pushMissing();

    // DSP.
    void designFilters(DspGroup_t& g);
    void resetGroup(DspGroup_t& g);
    bool processGroup(DspGroup_t& g);
    void updateBadChannels(DspGroup_t& g);
    void rereference(DspGroup_t& g, float* x);
    void evaluateWindow(DspGroup_t& g);
    float windowBaseline(const DspGroup_t& g, uint8_t channel) const;

    Pins_t pins_;
    SPIClass& spi_;
    ExgConfig_t cfg_;
    bool ready_ = false;
    bool acquiring_ = false;
    bool biasConnected_ = false;

    // Last value written to each register, for verification.
    uint8_t shadow_[kNumRegisters] = {};
    // uV per code including the polarity correction.
    float scaleUv_[kNumChannels] = {};

    RawData_t raw_;
    DspGroup_t eeg_;
    DspGroup_t emg_;

    // Shared with the ISRs: they write rawHead_, readData() writes rawTail_.
    intr_handle_t spiIntr_ = nullptr;
    RawFrame_t* rawFrames_ = nullptr;
    uint32_t rawMask_ = 0;
    volatile uint32_t rawHead_ = 0;
    volatile uint32_t rawTail_ = 0;
    volatile uint32_t drdyCount_ = 0;
    volatile uint32_t pendingSeq_ = 0;
    volatile bool spiBusy_ = false;
    uint32_t nextSeq_ = 0;  // Sequence number the next sample should have.
};

}  // namespace exg
