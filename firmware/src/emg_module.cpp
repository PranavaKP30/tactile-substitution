#include "emg_module.hpp"

#if defined(ARDUINO_ARCH_ESP32)
#include "esp32-hal-ledc.h"
#endif

namespace emg {

//constructor
EMGModule::EMGModule(MainPins_t mainPins, SPIPins_t spiPins) :
    mainPins_(mainPins),
    spiPins_(spiPins) {
}

//destructor
EMGModule::~EMGModule() {
    delete[] baselineSamples_;
    delete[] movingAverageSamples_;
}

//init and setup
void EMGModule::initModule() {
}

void EMGModule::setupSPI() {
}

//buffer helpers
void EMGModule::resizeBuffer(uint16_t*& buffer, size_t& currentCount, size_t newCount) {
}

//setters --- add more processing setters later
void EMGModule::setSamplingRate(uint32_t rateHz) {
}

void EMGModule::setGain(uint8_t gain) {
}

void EMGModule::setGainMode(GainMode mode) {
}

void EMGModule::setBaselineWindow(uint16_t windowSeconds) {
}

void EMGModule::setCalibrationMode(bool mode) {
}

void EMGModule::setMovingAverageWindow(uint16_t windowSeconds) {
}

//aquisition getters
uint16_t EMGModule::getRawEMG() const {
    return rawEMG_;
}

uint16_t EMGModule::getProcessedEMG() const {
    return processedEMG_;
}

uint16_t EMGModule::getBaselineEMG() const {
    return baselineEMG_;
}

//execution convenience functions
void EMGModule::gainControl() {
}

void EMGModule::samplingControl() {
}

void EMGModule::emgProcessing() {
}

void EMGModule::emgCalibration() {
}

//main execution function
void EMGModule::emgExec() {
}

}
