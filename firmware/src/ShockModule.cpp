#include "ShockModule.hpp"

#if defined(ARDUINO_ARCH_ESP32)
#include "esp32-hal-ledc.h"
#endif

namespace shock {

ShockModule::ShockModule(Pins_t pins, boostConfig_t boost)
    : pins_(pins), boost_(boost) {
  // Normalize the constructor arguments so later logic can assume valid ranges.
  setboostConfig(boost_);
  // Keep the default stimulation parameters, but still run them through normalization.
  setSenseParams(sense_);
}

void ShockModule::initModule() {
  // Configure the boost PWM output pin and both H-bridge trigger pins as outputs.
  pinMode(pins_.boostPin, OUTPUT);
  pinMode(pins_.electrodePosPin, OUTPUT);
  pinMode(pins_.electrodeNegPin, OUTPUT);

  // Force the H-bridge into the idle state before any stimulation output.
  setHBridgeOpen();

  // Configure the PWM backend, then keep boost output off.
  setBoostFrequency(boost_.boostFreqHz);
  setBoostDuty(0.0f);
}

void ShockModule::runSenseUnit() {
  // Within one sense unit, repeatedly run "boost -> H-bridge trigger -> trigger gap".
  for (uint16_t i = 0; i < sense_.triggerCount; ++i) {
    boostOnce();
    triggerOnce(sense_.triggerMode);
    delay(sense_.triggerGapMs);
  }
  delay(sense_.senseDelayMs);
}

void ShockModule::stopModule() {
  setBoostDuty(0.0f);
  setHBridgeOpen();
}

void ShockModule::unmountModule() {
  stopModule();
  releaseHBridgeResidualCharge(1000U);
}

void ShockModule::setBoostFrequency(uint32_t hz) {
  if (hz == 0U) {
    hz = 1U;
  }

  // Select the PWM backend based on the target board architecture.
#if defined(ARDUINO_ARCH_AVR)
  // Keep the default Arduino PWM timer configuration on AVR.
  // On AVR, analogWrite()'s PWM frequency is constrained by the timer configuration; we don't reconfigure the timer here.
#warning "Boost PWM frequency on AVR uses the default analogWrite timer configuration; requested boostFreqHz is not applied."
  uint32_t pwmPeriodCycles = 0U;
  switch (digitalPinToTimer(pins_.boostPin)) {
    case TIMER0A:
    case TIMER0B:
      // Timer0 is configured as 8-bit fast PWM by the Arduino AVR core.
      pwmPeriodCycles = 64UL * 256UL;
      break;
    case TIMER1A:
    case TIMER1B:
    case TIMER1C:
    case TIMER2:
    case TIMER2A:
    case TIMER2B:
    case TIMER3A:
    case TIMER3B:
    case TIMER3C:
    case TIMER4A:
    case TIMER4B:
    case TIMER4C:
    case TIMER4D:
    case TIMER5A:
    case TIMER5B:
    case TIMER5C:
      // Other standard AVR PWM timers use 8-bit phase-correct PWM.
      pwmPeriodCycles = 64UL * 510UL;
      break;
    default:
      // No hardware PWM on this pin; keep software timing tied to the request.
      boost_.boostFreqHz = hz;
      boost_.boostPeriodUs = 1000000UL / hz;
      if (boost_.boostPeriodUs == 0U) {
        boost_.boostPeriodUs = 1U;
      }
      break;
  }

  if (pwmPeriodCycles > 0U) {
    boost_.boostFreqHz = F_CPU / pwmPeriodCycles;
    boost_.boostPeriodUs = clockCyclesToMicroseconds(pwmPeriodCycles);
    if (boost_.boostPeriodUs == 0U) {
      boost_.boostPeriodUs = 1U;
    }
  }
  analogWrite(pins_.boostPin, 0);
#elif defined(ARDUINO_ARCH_ESP8266)
  boost_.boostFreqHz = hz;
  boost_.boostPeriodUs = 1000000UL / hz;
  if (boost_.boostPeriodUs == 0U) {
    boost_.boostPeriodUs = 1U;
  }
  analogWrite(pins_.boostPin, 0);
  analogWriteFreq(hz);
  analogWriteRange(100U);
#elif defined(ARDUINO_ARCH_ESP32)
  boost_.boostFreqHz = hz;
  boost_.boostPeriodUs = 1000000UL / hz;
  if (boost_.boostPeriodUs == 0U) {
    boost_.boostPeriodUs = 1U;
  }
  ledcDetachPin(pins_.boostPin);
  ledcSetup(pins_.ledcChannel, hz, 8);
  ledcAttachPin(pins_.boostPin, pins_.ledcChannel);
  ledcWrite(pins_.ledcChannel, 0);
#else
#error "Unsupported architecture! This library only supports AVR, ESP8266, and ESP32."
#endif
}

void ShockModule::setBoostDuty(float dutyPercent) {
  const float duty = clampPercent(dutyPercent);

  // Convert [0, 100]% into each platform's analogWrite/LEDC output range.
#if defined(ARDUINO_ARCH_AVR)
  analogWrite(pins_.boostPin, dutyFromPercent(duty, 255U));
#elif defined(ARDUINO_ARCH_ESP8266)
  analogWrite(pins_.boostPin, dutyFromPercent(duty, 100U));
#elif defined(ARDUINO_ARCH_ESP32)
  // The ESP32 LEDC duty range is determined by the bit depth set in setBoostFrequency, which is already configured as 8-bit (0-255).
  ledcWrite(pins_.ledcChannel, dutyFromPercent(duty, 255U));
#else
#error "Unsupported architecture! This library only supports AVR, ESP8266, and ESP32."
#endif
}

void ShockModule::boostOnce() {
    // Turn on boost PWM, wait for the configured number of cycles, then turn it off.
  setBoostDuty(boost_.boostDutyPercent);
  for (uint16_t i = 0; i < boostCount_; ++i) {
    delayMicroseconds(boost_.boostPeriodUs); // why did the original need + 1U microseconds? --- IGNORE ---
  }
  setBoostDuty(0.0f);
}

void ShockModule::setboostConfig(const boostConfig_t& config) {
  boost_ = config;

  // Prevent illegal 0 values from breaking later timing calculations.
  if (boost_.boostFreqHz == 0U) {
    boost_.boostFreqHz = 1U;
  }
  if (boost_.boostUnitsPerLevel == 0U) {
    boost_.boostUnitsPerLevel = 1U;
  }

  // Refresh the actual boost pulse count, scaling with intensity level.
  boostCount_ = static_cast<uint16_t>(boost_.boostUnitsPerLevel * sense_.level);

  // Actively re-apply the frequency setting so a runtime config change takes effect immediately.
  setBoostFrequency(boost_.boostFreqHz);
  boost_.boostDutyPercent = clampPercent(boost_.boostDutyPercent);
}

void ShockModule::setHBridgeTrigger(bool direction) {
  // Forward: positive terminal high, negative terminal low; reverse: positive low, negative high.
  digitalWrite(pins_.electrodePosPin, direction ? HIGH : LOW);
  digitalWrite(pins_.electrodeNegPin, direction ? LOW : HIGH);
}

void ShockModule::setHBridgeShort() {
  // H-bridge short: both terminals high at the same time.
  digitalWrite(pins_.electrodePosPin, HIGH);
  digitalWrite(pins_.electrodeNegPin, HIGH);
}

void ShockModule::setHBridgeOpen() {
  // H-bridge open: both terminals low at the same time.
  digitalWrite(pins_.electrodePosPin, LOW);
  digitalWrite(pins_.electrodeNegPin, LOW);
}

void ShockModule::releaseHBridgeResidualCharge(uint32_t durationUs) {
  setHBridgeShort();
  if (durationUs > 0U) {
    delayMicroseconds(durationUs);
  }
  setHBridgeOpen();
}

void ShockModule::triggerOnce(triggerMode_e triggerMode) {
  // Decide this trigger's H-bridge output polarity based on the trigger mode.
  bool positiveFirst = true;
  switch (triggerMode) {
    case triggerMode_e::AcBidirectional:
      // In bidirectional mode, alternate polarity on every trigger.
      nextPolarityHigh_ = !nextPolarityHigh_;
      positiveFirst = nextPolarityHigh_;
      break;
    case triggerMode_e::DcForward:
      positiveFirst = true;
      break;
    case triggerMode_e::DcReverse:
      positiveFirst = false;
      break;
    default:
      positiveFirst = true;
      break;
  }

  setHBridgeTrigger(positiveFirst);

  // Pulse width, i.e. how long the trigger is held.
  delayMicroseconds(sense_.triggerWidthUs);

  // Return to the idle state once the trigger ends.
  setHBridgeOpen();
}

void ShockModule::setSenseParams(const SenseParams_t& params) {
  sense_ = params;

  // // System safety limit, interface reserved for later.
  // if (sense_.level >= 0U) {
  //   sense_.level = MAX_LEVEL_LIMIT;
  // }

  // Refresh the actual boost pulse count, scaling with intensity level.
  boostCount_ = static_cast<uint16_t>(boost_.boostUnitsPerLevel * sense_.level);
}

void ShockModule::setSenseFromLegacyArray(const int values[5]) {
  if (values == nullptr) {
    return;
  }

  SenseParams_t p = sense_;
  // Legacy array field order:
  // [0] intensity level
  // [1] trigger pulse width
  // [2] trigger gap
  // [3] trigger count
  // [4] sense unit gap
  p.level = values[0] > 0 ? static_cast<uint8_t>(values[0]) : 0U;
  p.triggerWidthUs = values[1] > 0 ? static_cast<uint32_t>(values[1]) : 0U;
  p.triggerGapMs = values[2] > 0 ? static_cast<uint16_t>(values[2]) : 0U;
  p.triggerCount = values[3] > 0 ? static_cast<uint16_t>(values[3]) : 0U;
  p.senseDelayMs = values[4] > 0 ? static_cast<uint16_t>(values[4]) : 0U;
  setSenseParams(p);
}

float ShockModule::clampPercent(float value) {
  if (value < 0.0f) {
    return 0.0f;
  }
  if (value > 100.0f) {
    return 100.0f;
  }
  return value;
}

uint32_t ShockModule::dutyFromPercent(float percent, uint32_t outMax) {
  return static_cast<uint32_t>((percent * static_cast<float>(outMax)) / 100.0f);
}

}  // namespace shock
