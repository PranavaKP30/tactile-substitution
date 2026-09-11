#pragma once

#include <Arduino.h>
#include <stdint.h>

namespace shock {

// Hardware pin mapping for a single stimulation channel.
struct Pins_t {
  // Boost PWM output pin.
  uint8_t boostPin;
  // H-bridge forward output control pin.
  uint8_t electrodePosPin;
  // H-bridge reverse output control pin.
  uint8_t electrodeNegPin;
#if defined(ARDUINO_ARCH_ESP32)
  // ESP32 LEDC PWM channel.
  uint8_t ledcChannel = 0;
#endif
};

// Fixed configuration used during the boost stage, usually set once at startup.
struct boostConfig_t {
  // Boost PWM frequency, in Hz; on AVR this is converted to an actual value based on the pin's timer mapping.
  uint32_t boostFreqHz = 25000;
  // Delay for a single boost cycle, in microseconds; auto-derived from boostFreqHz.
  uint32_t boostPeriodUs = 40;
  // Boost PWM duty cycle, range: [0, 100].
  float boostDutyPercent = 75.0f;
  // Number of boost cycles per intensity level.
  uint16_t boostUnitsPerLevel = 8;
};

// H-bridge trigger output mode.
enum class triggerMode_e : uint8_t {
  // Alternates polarity on every trigger.
  AcBidirectional = 0,
  // Always uses forward output on every trigger.
  DcForward = 1,
  // Always uses reverse output on every trigger.
  DcReverse = 2,
};

// Runtime stimulation parameters, can be changed dynamically per mode.
struct SenseParams_t {
  // Stimulation intensity level; affects the number of boost cycles.
  uint8_t level = 1;
  // H-bridge trigger pulse width, in microseconds.
  uint32_t triggerWidthUs = 70;
  // Gap between two trigger events, in milliseconds.
  uint16_t triggerGapMs = 1;
  // Number of triggers within one sense unit.
  uint16_t triggerCount = 10;
  // Wait time after a sense unit finishes, in milliseconds.
  uint16_t senseDelayMs = 1;
  // H-bridge trigger output mode.
  triggerMode_e triggerMode = triggerMode_e::AcBidirectional;
};

// Object-oriented stimulation module driver.
class ShockModule {
 public:
  // Constructor: stores the pin mapping and fixed boost configuration.
  explicit ShockModule(Pins_t pins, boostConfig_t boost = boostConfig_t());

  // Initializes IO and the PWM backend, keeping output off.
  void initModule();
  // Runs one complete sense unit: boost, trigger, gap loop.
  void runSenseUnit();
  // Turns off boost and H-bridge output.
  void stopModule();
  // Safely tears down the module; currently equivalent to stopModule().
  void unmountModule();

  // Sets the boost PWM frequency.
  void setBoostFrequency(uint32_t hz);
  // Sets the boost PWM duty cycle.
  void setBoostDuty(float dutyPercent);
  // Runs one boost stage.
  void boostOnce();

  // Updates the fixed boost parameters, with range clamping.
  void setboostConfig(const boostConfig_t& config);
  // Read-only access to the current boost configuration.
  const shock::boostConfig_t& getBoostConfig() const { return boost_; }

  // Runs one H-bridge trigger.
  void setHBridgeTrigger(bool direction);
  // H-bridge short: both terminals pulled high, used to release residual charge.
  void setHBridgeShort();
  // H-bridge open: both terminals pulled low, entering the idle state.
  void setHBridgeOpen();
  // Holds the H-bridge short for a duration, then returns to open.
  void releaseHBridgeResidualCharge(uint32_t durationUs);
  // Runs one H-bridge trigger according to the trigger mode.
  void triggerOnce(triggerMode_e triggerMode);

  // Updates the runtime stimulation parameters, with range clamping.
  void setSenseParams(const SenseParams_t& params);
  // Read-only access to the current stimulation parameters.
  const SenseParams_t& senseParams() const { return sense_; }
  // Compatible with the legacy array order: {level, pulse width, trigger gap, trigger count, unit gap}.
  void setSenseFromLegacyArray(const int values[5]);

 private:
  // Clamps a percentage to [0, 100].
  static float clampPercent(float value);
  // Converts a percentage into the output range used by analogWrite/LEDC.
  static uint32_t dutyFromPercent(float percent, uint32_t outMax);

  // Pin mapping passed in at construction.
  Pins_t pins_;
  // Fixed configuration used during the boost stage.
  boostConfig_t boost_;
  // Runtime configuration used during the trigger stage.
  SenseParams_t sense_;

  // Cached boost pulse count for the current run.
  uint16_t boostCount_ = 0;
  // Internal polarity toggle state for bidirectional AC output.
  bool nextPolarityHigh_ = false;
};

}  // namespace shock
