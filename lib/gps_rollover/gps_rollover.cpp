#include "gps_rollover.h"

// ============================================================================
// BCD & Calendar Helpers (8-bit AVR Safe — No 16-bit Overflows)
// ============================================================================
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
// Packet Processing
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

// ============================================================================
// Byte-by-Byte Stream Handler
// ============================================================================
GpsStreamPatcher::GpsStreamPatcher(WriteByteFn writeByte, void* ctx)
    : writeByte_(writeByte), ctx_(ctx), rxState_(RxState::WAIT_DLE), bufIdx_(0) {
}

void GpsStreamPatcher::reset() {
  rxState_ = RxState::WAIT_DLE;
  bufIdx_  = 0;
}

void GpsStreamPatcher::emitByte(uint8_t b) {
  writeByte_(b, ctx_);
}

// Transmits an unstuffed packet buffer, re-stuffing any BYTE_DLE inside the payload/checksum.
void GpsStreamPatcher::transmitStuffedPacket(const uint8_t* buf, uint8_t len) {
  // 1. Send unstuffed header (DLE + CMD)
  emitByte(buf[0]);
  emitByte(buf[1]);

  // 2. Send payload + checksum with DLE byte-stuffing
  for (uint8_t i = 2; i < len - 2; i++) {
    emitByte(buf[i]);
    if (buf[i] == BYTE_DLE) {
      emitByte(BYTE_DLE);
    }
  }

  // 3. Send unstuffed trailer (DLE + EOF)
  emitByte(buf[len - 2]);
  emitByte(buf[len - 1]);
}

// Flushes a partial/malformed buffer unmodified if framing is lost
void GpsStreamPatcher::flushRawBuffer() {
  for (uint8_t i = 0; i < bufIdx_; i++) {
    emitByte(packetBuf_[i]);
  }
  bufIdx_ = 0;
}

void GpsStreamPatcher::handleIncomingByte(uint8_t b) {
  switch (rxState_) {
    case RxState::WAIT_DLE:
      if (b == BYTE_DLE) {
        rxState_ = RxState::WAIT_CMD;
      } else {
        emitByte(b);
      }
      break;

    case RxState::WAIT_CMD:
      if (b == CMD_POS_DT) {
        packetBuf_[0] = BYTE_DLE;
        packetBuf_[1] = CMD_POS_DT;
        bufIdx_       = 2;
        rxState_      = RxState::READ_PAYLOAD;
      } else {
        // Not a CMD_POS_DT packet: forward the held BYTE_DLE and this byte immediately
        emitByte(BYTE_DLE);
        emitByte(b);
        rxState_ = RxState::WAIT_DLE;
      }
      break;

    case RxState::READ_PAYLOAD:
      if (b == BYTE_DLE) {
        rxState_ = RxState::READ_DLE_ESCAPE;
      } else if (bufIdx_ < PAYLOAD_END_LEN) {
        packetBuf_[bufIdx_++] = b;
      } else {
        // Buffer overflow protection: flush and resync
        flushRawBuffer();
        emitByte(b);
        rxState_ = RxState::WAIT_DLE;
      }
      break;

    case RxState::READ_DLE_ESCAPE:
      if (b == BYTE_DLE) {
        // Stuffed BYTE_DLE: store a single BYTE_DLE and keep reading payload
        if (bufIdx_ < PAYLOAD_END_LEN) {
          packetBuf_[bufIdx_++] = BYTE_DLE;
          rxState_              = RxState::READ_PAYLOAD;
        } else {
          flushRawBuffer();
          emitByte(BYTE_DLE);
          emitByte(BYTE_DLE);
          rxState_ = RxState::WAIT_DLE;
        }
      } else if (b == BYTE_EOF) {
        // Frame terminator reached
        if (bufIdx_ == PAYLOAD_END_LEN) {
          packetBuf_[PACKET_LENGTH - 2] = BYTE_DLE;
          packetBuf_[PACKET_LENGTH - 1] = BYTE_EOF;
          patchPositionPacket(packetBuf_);
          transmitStuffedPacket(packetBuf_, PACKET_LENGTH);
        } else {
          // Unexpected length: pass through unmodified
          flushRawBuffer();
          emitByte(BYTE_DLE);
          emitByte(BYTE_EOF);
        }
        bufIdx_  = 0;
        rxState_ = RxState::WAIT_DLE;
      } else {
        // Unexpected byte after DLE: flush and resync
        flushRawBuffer();
        emitByte(BYTE_DLE);
        emitByte(b);
        rxState_ = RxState::WAIT_DLE;
      }
      break;
  }
}
