#pragma once

#include <Arduino.h>
#include <stdint.h>

namespace emg {

struct MainPins_t {
    uint8_t voltagePin;
    uint8_t groundPin;
    uint8_t emgPin;
};

struct SPIPins_t {
    uint8_t sdiPin;
    uint8_t sdoPin;
    uint8_t sckPin;
    uint8_t csPin;
};

enum class GainMode { MANUAL, AUTO };

class EMGModule {
    public:
        //constructor
        explicit EMGModule(MainPins_t mainPins, SPIPins_t spiPins);
        ~EMGModule();

        //init and setup
        void initModule();
        void setupSPI();

        //setters --- add more processing setters later
        void setSamplingRate(uint32_t rateHz);
        void setGain(uint8_t gain);
        void setGainMode(GainMode mode);
        void setBaselineWindow(uint16_t windowSeconds);
        void setCalibrationMode(bool mode);
        void setMovingAverageWindow(uint16_t windowSeconds);

        //aquisition getters
        uint16_t getRawEMG() const;
        uint16_t getProcessedEMG() const;
        uint16_t getBaselineEMG() const;

        //execution convenience functions
        void gainControl();
        void samplingControl();
        void emgProcessing(); //moving average, re-referencing, gain normalization, etc... add more later
        void emgCalibration();

        //main execution function
        void emgExec();

    private:
        //buffer helpers
        static void resizeBuffer(uint16_t*& buffer, size_t& currentCount, size_t newCount);

        //pins
        MainPins_t mainPins_;
        SPIPins_t spiPins_;

        //gain
        uint8_t gain_ = 1;
        GainMode gainMode_ = GainMode::MANUAL;

        //sampling
        uint32_t samplingRateHz_ = 1000;
        uint32_t sampleIntervalMs_ = 1;
        unsigned long lastSampleTime_ = 0;

        //calibration
        bool calibrationMode_ = false;
        uint16_t baselineWindowSeconds_ = 5;
        size_t baselineSampleCount_; // computed from window * rate
        uint16_t* baselineSamples_ = nullptr;

        //processing --- add more later
        uint16_t movingAverageWindowSeconds_ = 1;
        size_t movingAverageSampleCount_; // computed from window * rate
        uint16_t* movingAverageSamples_ = nullptr;

        // acquisition
        uint16_t rawEMG_ = 0;
        uint16_t processedEMG_ = 0;
        uint16_t baselineEMG_ = 0;
};

}