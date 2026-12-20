#include <Arduino.h>
#include <stdint.h>

// ============================================================================
// Protocol & Hardware Constants
// ============================================================================
constexpr uint32_t GPS_BAUD_RATE      = 9600;
constexpr uint8_t  BYTE_DLE           = 0x10; // Data Link Escape (frame start/end/escape)
constexpr uint8_t  BYTE_EOF           = 0x03; // End of Frame (frame terminator)
constexpr uint8_t  CMD_POS_DT         = 0x75; // GN-80 position/date/time packet ID
constexpr uint8_t  PACKET_LENGTH      = 49;   // Full unstuffed 0x75 packet size (indices 0..48)
constexpr uint8_t  PAYLOAD_END_LEN    = 47;   // Expected buffer length right before DLE+EOF
constexpr uint8_t  CURR_DATE_IDX      = 21;   // Current fix date:  [21]=YY, [22]=MM, [23]=DD
constexpr uint8_t  PREV_DATE_IDX      = 27;   // Previous fix date: [27]=YY, [28]=MM, [29]=DD
constexpr uint8_t  CHECKSUM_START_IDX = 2;
constexpr uint8_t  CHECKSUM_END_IDX   = 45;
constexpr uint8_t  CHECKSUM_IDX       = 46;
constexpr uint16_t GPS_ROLLOVER_DAYS  = 7168; // 1,024 weeks * 7 days

// ============================================================================
// Parser State Machine
// ============================================================================
enum class RxState : uint8_t {
  WAIT_DLE,       // Idle or passing through non-CMD_POS_DT traffic
  WAIT_CMD,       // Saw BYTE_DLE; checking if next byte is CMD_POS_DT
  READ_PAYLOAD,   // Buffering unstuffed CMD_POS_DT payload bytes
  READ_DLE_ESCAPE // Saw BYTE_DLE inside CMD_POS_DT payload; expecting BYTE_DLE or BYTE_EOF
};

RxState rxState = RxState::WAIT_DLE;
uint8_t packetBuf[PACKET_LENGTH];
uint8_t bufIdx = 0;

// ============================================================================
// BCD & Calendar Helpers (8-bit AVR Safe — No 16-bit Overflows)
// ============================================================================
inline uint8_t bcdToDec(uint8_t bcd) {
  return static_cast<uint8_t>(((bcd >> 4) * 10) + (bcd & 0x0F));
}

inline uint8_t decToBcd(uint8_t dec) {
  return static_cast<uint8_t>(((dec / 10) << 4) | (dec % 10));
}

inline bool isLeapYear(uint8_t year) {
  // For leap yer calculations, we only care about the last two digits of the year (2000-2099),
  // so we can therefore use just a simple 8-bit modulo check instead of the full Gregorian leap year rules.

  // This will be optimized to year & 3 == 0 by the compiler, but we write it explicitly for clarity.
  return (year % 4 == 0);
}

uint8_t daysInMonth(uint8_t year, uint8_t month) {
  static constexpr uint8_t DAYS_TABLE[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  if (month == 2 && isLeapYear(year)) {
    return 29;
  }
  return DAYS_TABLE[month - 1];
}

// Adds `daysToAdd` to a 3-byte BCD date [YY, MM, DD] in place.
void addDaysToBcdDate(uint8_t* dateField, uint16_t daysToAdd) {
  uint8_t month = bcdToDec(dateField[1]);
  uint8_t day   = bcdToDec(dateField[2]);

  // Skip empty/uninitialized dates (e.g., previous fix before first lock)
  if (month < 1 || month > 12 || day == 0) {
    return;
  }

  // The GN-80 only suppoorts 2000-2099.
  // No need to add 2000 to the year only to remove it later; just keep it as a 2-digit year.
  uint8_t  year      = bcdToDec(dateField[0]);
  uint16_t remaining = daysToAdd;

  while (remaining > 0) {
    uint8_t daysLeftInMonth = daysInMonth(year, month) - day;
    if (remaining <= daysLeftInMonth) {
      day += remaining;
      remaining = 0;
    } else {
      remaining -= (daysLeftInMonth + 1);
      day = 1;
      month++;
      if (month > 12) {
        month = 1;
        year++;
      }
    }
  }

  dateField[0] = decToBcd(year % 100);
  dateField[1] = decToBcd(month);
  dateField[2] = decToBcd(day);
}

// ============================================================================
// Packet Processing & Stuffed Transmission
// ============================================================================
uint8_t calculateXorChecksum(const uint8_t* buf) {
  uint8_t checksum = 0;
  for (uint8_t i = CHECKSUM_START_IDX; i <= CHECKSUM_END_IDX; i++) {
    checksum ^= buf[i];
  }
  return checksum;
}

void patchPositionPacket(uint8_t* buf) {
  addDaysToBcdDate(&buf[CURR_DATE_IDX], GPS_ROLLOVER_DAYS);
  addDaysToBcdDate(&buf[PREV_DATE_IDX], GPS_ROLLOVER_DAYS);
  buf[CHECKSUM_IDX] = calculateXorChecksum(buf);
}

// Transmits an unstuffed packet buffer, re-stuffing any BYTE_DLE inside the payload/checksum.
void transmitStuffedPacket(const uint8_t* buf, uint8_t len) {
  // 1. Send unstuffed header (DLE + CMD)
  Serial.write(buf[0]);
  Serial.write(buf[1]);

  // 2. Send payload + checksum with DLE byte-stuffing
  for (uint8_t i = 2; i < len - 2; i++) {
    Serial.write(buf[i]);
    if (buf[i] == BYTE_DLE) {
      Serial.write(BYTE_DLE);
    }
  }

  // 3. Send unstuffed trailer (DLE + EOF)
  Serial.write(buf[len - 2]);
  Serial.write(buf[len - 1]);
}

// Flushes a partial/malformed buffer unmodified if framing is lost
void flushRawBuffer() {
  for (uint8_t i = 0; i < bufIdx; i++) {
    Serial.write(packetBuf[i]);
  }
  bufIdx = 0;
}

// ============================================================================
// Byte-by-Byte Stream Handler
// ============================================================================
void handleIncomingByte(uint8_t b) {
  switch (rxState) {
    case RxState::WAIT_DLE:
      if (b == BYTE_DLE) {
        rxState = RxState::WAIT_CMD;
      } else {
        Serial.write(b);
      }
      break;

    case RxState::WAIT_CMD:
      if (b == CMD_POS_DT) {
        packetBuf[0] = BYTE_DLE;
        packetBuf[1] = CMD_POS_DT;
        bufIdx       = 2;
        rxState      = RxState::READ_PAYLOAD;
      } else {
        // Not a CMD_POS_DT packet: forward the held BYTE_DLE and this byte immediately
        Serial.write(BYTE_DLE);
        Serial.write(b);
        rxState = RxState::WAIT_DLE;
      }
      break;

    case RxState::READ_PAYLOAD:
      if (b == BYTE_DLE) {
        rxState = RxState::READ_DLE_ESCAPE;
      } else if (bufIdx < PAYLOAD_END_LEN) {
        packetBuf[bufIdx++] = b;
      } else {
        // Buffer overflow protection: flush and resync
        flushRawBuffer();
        Serial.write(b);
        rxState = RxState::WAIT_DLE;
      }
      break;

    case RxState::READ_DLE_ESCAPE:
      if (b == BYTE_DLE) {
        // Stuffed BYTE_DLE: store a single BYTE_DLE and keep reading payload
        if (bufIdx < PAYLOAD_END_LEN) {
          packetBuf[bufIdx++] = BYTE_DLE;
          rxState             = RxState::READ_PAYLOAD;
        } else {
          flushRawBuffer();
          Serial.write(BYTE_DLE);
          Serial.write(BYTE_DLE);
          rxState = RxState::WAIT_DLE;
        }
      } else if (b == BYTE_EOF) {
        // Frame terminator reached
        if (bufIdx == PAYLOAD_END_LEN) {
          packetBuf[PACKET_LENGTH - 2] = BYTE_DLE;
          packetBuf[PACKET_LENGTH - 1] = BYTE_EOF;
          patchPositionPacket(packetBuf);
          transmitStuffedPacket(packetBuf, PACKET_LENGTH);
        } else {
          // Unexpected length: pass through unmodified
          flushRawBuffer();
          Serial.write(BYTE_DLE);
          Serial.write(BYTE_EOF);
        }
        bufIdx  = 0;
        rxState = RxState::WAIT_DLE;
      } else {
        // Unexpected byte after DLE: flush and resync
        flushRawBuffer();
        Serial.write(BYTE_DLE);
        Serial.write(b);
        rxState = RxState::WAIT_DLE;
      }
      break;
  }
}

// ============================================================================
// Arduino Entry Points
// ============================================================================
void setup() {
  // GN-80 uses 9600 baud, 8 data bits, Odd parity, 1 stop bit
  Serial.begin(GPS_BAUD_RATE, SERIAL_8O1);
}

void loop() {
  while (Serial.available() > 0) {
    handleIncomingByte(static_cast<uint8_t>(Serial.read()));
  }
}
