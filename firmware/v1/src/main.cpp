// Plays a TENS stimulation sequence streamed over USB serial from a PC
// (see tools/stream_stim.py).
//
// Source .txt file format (one stimulus per row, rows are 1 ms apart):
//   <+ electrode> <- electrode>
//   -40 40     -> reverse pulse, amplitude 40
//   33 -33     -> forward pulse, amplitude 33
//   -0 0       -> no pulse
// Column 1 is the value on the positive electrode and column 2 the value on
// the negative electrode. If + is above -, the H-bridge fires forward; if it is
// below, it fires reverse. The amplitude is half the difference, which is the
// same as |column 1| when the columns mirror each other.
//
// Serial protocol (binary, little-endian):
//   PC -> board
//     'H'                         hello: stop anything running, reset, reply READY
//     'R' <int16 pos><int16 neg>  one row
//     'E'                         end of stream: finish queued rows, then DONE
//     'X'                         abort: stop stimulation immediately
//   board -> PC
//     '#' ... '\n'                text line (READY / DONE / STOPPED / errors)
//     'A'                         ack: kAckEvery more rows have been played
//   Flow control: the PC keeps at most `window` rows (sent - acked) in flight,
//   so the board's row queue can never overflow.
//
// Architecture:
//   - stimTask (high priority) wakes every 1 ms RTOS tick, pops one row from
//     the queue and fires one pulse through ShockModule.
//   - loop() (low priority) reads serial, fills the queue and sends acks.

#include <Arduino.h>

#include "ShockModule.hpp"

namespace {

// ---------------------------------------------------------------------------
// User configuration
// ---------------------------------------------------------------------------

// Serial baud rate (ignored if the board uses native USB CDC).
constexpr uint32_t kBaud = 921600;

// Amplitude mapping: amplitude == kAmplitudeFullScale gives kMaxBoostCycles
// boost cycles; values in between scale linearly (rounded), larger values clamp.
// Each boost cycle is boostPeriodUs long (40 us at 25 kHz), and boost + pulse
// must fit in the 1 ms slot:
//   kMaxBoostCycles * 40 us + kPulseWidthUs + margin <= 1000 us.
constexpr int32_t kAmplitudeFullScale = 2000;
constexpr uint8_t kMaxBoostCycles = 20;  // 800 us of boost at full scale.

// H-bridge pulse width for every stimulus, in microseconds.
constexpr uint32_t kPulseWidthUs = 70;

// Rows buffered on the board (4 bytes each). This is the PC's send window.
constexpr size_t kQueueDepth = 1024;
// Stimulation starts once this many rows are buffered (or the stream ends).
constexpr size_t kStartThreshold = 512;
// Send one ack byte per this many rows played.
constexpr uint32_t kAckEvery = 64;

// Status LED.
constexpr uint8_t kLedPin = 13;

// ---- Stimulator pins ------------------------------------------------------
shock::Pins_t stimPins{
    6,  // boostPin
    7,  // electrodePosPin
    8,  // electrodeNegPin
#if defined(ARDUINO_ARCH_ESP32)
    0,  // ledcChannel
#endif
};

// ---------------------------------------------------------------------------

static_assert(configTICK_RATE_HZ == 1000,
              "stimTask relies on a 1 ms FreeRTOS tick for the 1 ms row period");
static_assert(kStartThreshold <= kQueueDepth, "start threshold exceeds queue");

struct Row {
  int16_t pos;  // Column 1: positive electrode.
  int16_t neg;  // Column 2: negative electrode.
};

// One boost unit per level, so SenseParams_t::level == number of boost cycles.
shock::boostConfig_t makeBoostConfig() {
  shock::boostConfig_t cfg;
  cfg.boostUnitsPerLevel = 1;
  return cfg;
}

shock::ShockModule stim(stimPins, makeBoostConfig());

QueueHandle_t rowQueue = nullptr;
TaskHandle_t stimTaskHandle = nullptr;

// Shared between loop() and stimTask.
volatile bool endReceived = false;
volatile bool abortRequested = false;
volatile bool stimRunning = false;
volatile uint32_t rowsFired = 0;
volatile uint32_t underruns = 0;

// loop()-only session state.
bool sessionActive = false;
uint32_t rowsAcked = 0;
uint32_t overflows = 0;
uint32_t unknownBytes = 0;

// ---------------------------------------------------------------------------
// Stimulation
// ---------------------------------------------------------------------------

uint8_t amplitudeToBoostCycles(int32_t mag) {
  if (mag > kAmplitudeFullScale) {
    mag = kAmplitudeFullScale;
  }
  return static_cast<uint8_t>(
      (mag * kMaxBoostCycles + kAmplitudeFullScale / 2) / kAmplitudeFullScale);
}

// Fires one stimulus: boost for the row's amplitude, then one H-bridge pulse
// in the row's polarity.
void fireRow(const Row& row) {
  const int32_t diff = static_cast<int32_t>(row.pos) - row.neg;
  const uint8_t cycles = amplitudeToBoostCycles((diff < 0 ? -diff : diff) / 2);
  if (cycles == 0) {
    return;
  }

  shock::SenseParams_t p = stim.senseParams();
  p.level = cycles;
  p.triggerWidthUs = kPulseWidthUs;
  p.triggerMode = diff > 0 ? shock::triggerMode_e::DcForward
                           : shock::triggerMode_e::DcReverse;
  stim.setSenseParams(p);

  stim.boostOnce();
  stim.triggerOnce(p.triggerMode);
}

void stimTask(void*) {
  TickType_t lastWake = xTaskGetTickCount();
  while (!abortRequested) {
    vTaskDelayUntil(&lastWake, 1);  // 1 tick == 1 ms.
    Row row;
    if (xQueueReceive(rowQueue, &row, 0) == pdTRUE) {
      fireRow(row);
      rowsFired = rowsFired + 1;
    } else if (endReceived) {
      break;
    } else {
      underruns = underruns + 1;  // PC fell behind; this slot is skipped.
    }
  }

  stim.stopModule();
  stimTaskHandle = nullptr;
  stimRunning = false;
  vTaskDelete(nullptr);
}

void startStim() {
  if (stimRunning) {
    return;
  }
  stimRunning = true;
  digitalWrite(kLedPin, HIGH);
  xTaskCreate(stimTask, "stim", 4096, nullptr, configMAX_PRIORITIES - 1,
              &stimTaskHandle);
}

// Stops stimulation immediately and waits for the task to exit.
void stopStim() {
  if (stimRunning) {
    abortRequested = true;
    while (stimRunning) {
      delay(1);
    }
  }
  stim.stopModule();
  digitalWrite(kLedPin, LOW);
}

// ---------------------------------------------------------------------------
// Serial protocol
// ---------------------------------------------------------------------------

void resetSession() {
  stopStim();
  xQueueReset(rowQueue);
  endReceived = false;
  abortRequested = false;
  rowsFired = 0;
  underruns = 0;
  rowsAcked = 0;
  overflows = 0;
  unknownBytes = 0;
}

void printStats(const char* tag) {
  Serial.printf("#%s fired=%u underruns=%u overflows=%u unknown=%u\n", tag,
                static_cast<unsigned>(rowsFired),
                static_cast<unsigned>(underruns),
                static_cast<unsigned>(overflows),
                static_cast<unsigned>(unknownBytes));
}

enum class RxState : uint8_t { Command, RowBytes };
RxState rxState = RxState::Command;
uint8_t rowBuf[4];
uint8_t rowIdx = 0;

void handleRow() {
  if (!sessionActive || endReceived) {
    return;
  }
  Row row;
  row.pos = static_cast<int16_t>(rowBuf[0] | (rowBuf[1] << 8));
  row.neg = static_cast<int16_t>(rowBuf[2] | (rowBuf[3] << 8));
  if (xQueueSend(rowQueue, &row, 0) != pdTRUE) {
    ++overflows;  // PC ignored the window; row dropped.
  }
  if (uxQueueMessagesWaiting(rowQueue) >= kStartThreshold) {
    startStim();
  }
}

void handleCommand(uint8_t b) {
  switch (b) {
    case 'H':
      resetSession();
      sessionActive = true;
      Serial.printf("#READY window=%u ack=%u\n",
                    static_cast<unsigned>(kQueueDepth),
                    static_cast<unsigned>(kAckEvery));
      break;
    case 'R':
      rxState = RxState::RowBytes;
      rowIdx = 0;
      break;
    case 'E':
      if (sessionActive) {
        endReceived = true;
        if (uxQueueMessagesWaiting(rowQueue) > 0) {
          startStim();  // Short stream that never reached the threshold.
        }
      }
      break;
    case 'X':
      stopStim();
      xQueueReset(rowQueue);
      if (sessionActive) {
        printStats("STOPPED");
      }
      sessionActive = false;
      break;
    default:
      ++unknownBytes;
      break;
  }
}

void pollSerial() {
  while (Serial.available() > 0) {
    const uint8_t b = static_cast<uint8_t>(Serial.read());
    if (rxState == RxState::RowBytes) {
      rowBuf[rowIdx++] = b;
      if (rowIdx == sizeof(rowBuf)) {
        rxState = RxState::Command;
        handleRow();
      }
    } else {
      handleCommand(b);
    }
  }
}

void sendAcks() {
  const uint32_t fired = rowsFired;
  while (fired - rowsAcked >= kAckEvery) {
    Serial.write('A');
    rowsAcked += kAckEvery;
  }
}

}  // namespace

void setup() {
  Serial.setRxBufferSize(8192);
  Serial.begin(kBaud);

  pinMode(kLedPin, OUTPUT);
  digitalWrite(kLedPin, LOW);

  stim.initModule();

  rowQueue = xQueueCreate(kQueueDepth, sizeof(Row));
  if (rowQueue == nullptr) {
    for (;;) {
      Serial.println("#ERROR could not allocate row queue");
      delay(1000);
    }
  }
}

void loop() {
  pollSerial();

  if (sessionActive) {
    sendAcks();
  }

  // Stream finished and every queued row has been played.
  if (sessionActive && endReceived && !stimRunning &&
      uxQueueMessagesWaiting(rowQueue) == 0) {
    stim.stopModule();
    digitalWrite(kLedPin, LOW);
    printStats("DONE");
    sessionActive = false;
  }

  // Yield so the idle task runs (watchdog). The 8 KB RX buffer holds far more
  // than the ~5 bytes/ms the PC sends during playback.
  delay(1);
}
