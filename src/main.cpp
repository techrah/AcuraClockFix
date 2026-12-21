#include <Arduino.h>

#include "gps_rollover.h"

namespace {

void serialWriteByte(uint8_t byte, void* /*ctx*/) {
  Serial.write(byte);
}

GpsStreamPatcher patcher(serialWriteByte);

} // namespace

// ============================================================================
// Arduino Entry Points
// ============================================================================
void setup() {
  // GN-80 uses 9600 baud, 8 data bits, Odd parity, 1 stop bit
  Serial.begin(GPS_BAUD_RATE, SERIAL_8O1);
}

void loop() {
  while (Serial.available() > 0) {
    patcher.handleIncomingByte(static_cast<uint8_t>(Serial.read()));
  }
}
