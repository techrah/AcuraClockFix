#pragma once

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
// BCD & Calendar Helpers (8-bit AVR Safe — No 16-bit Overflows)
// ============================================================================
/**
 * @brief Converts a packed 2-digit BCD byte to its decimal value.
 * @param bcd Packed BCD value (high nibble = tens, low nibble = ones).
 * @return Decimal equivalent in the range 0–99.
 */
inline uint8_t bcdToDec(uint8_t bcd) {
  return static_cast<uint8_t>(((bcd >> 4) * 10) + (bcd & 0x0F));
}

/**
 * @brief Converts a 2-digit decimal value to packed BCD format.
 * @param dec Decimal value in the range 0–99.
 * @return Packed BCD representation (high nibble = tens, low nibble = ones).
 */
inline uint8_t decToBcd(uint8_t dec) {
  return static_cast<uint8_t>(((dec / 10) << 4) | (dec % 10));
}

/**
 * @brief Checks whether a 2-digit year (2000–2099) is a leap year.
 * @param year Two-digit year in the range 0–99.
 * @return true if @p year is divisible by 4, false otherwise.
 * @note Uses a simple 8-bit modulo check because 2000 is divisible by 400 and
 *       the GN-80 only supports 2000–2099.
 */
inline bool isLeapYear(uint8_t year) {
  // For leap yer calculations, we only care about the last two digits of the year (2000-2099),
  // so we can therefore use just a simple 8-bit modulo check instead of the full Gregorian leap year rules.

  // This will be optimized to year & 3 == 0 by the compiler, but we write it explicitly for clarity.
  return (year % 4 == 0);
}

/**
 * @brief Returns the number of days in the given month and 2-digit year.
 * @param year Two-digit year in the range 0–99 (representing 2000–2099).
 * @param month Month number in the range 1–12.
 * @return Number of days in @p month (28, 29, 30, or 31).
 */
uint8_t daysInMonth(uint8_t year, uint8_t month);

/**
 * @brief Advances a 3-byte BCD date [YY, MM, DD] in place by @p daysToAdd days.
 * @param dateField Pointer to a 3-byte array containing [YY, MM, DD] in BCD.
 * @param daysToAdd Number of days to add.
 * @note Empty or invalid dates (month outside 1–12 or day equal to 0) are left unmodified.
 *       Year wraps modulo 100 to stay within the 2-digit BCD format.
 */
void addDaysToBcdDate(uint8_t* dateField, uint16_t daysToAdd);

// ============================================================================
// Packet Processing
// ============================================================================
/**
 * @brief Computes the XOR checksum over an unstuffed 0x75 packet buffer.
 * @param buf Pointer to the unstuffed packet buffer (at least PACKET_LENGTH bytes).
 * @return XOR of bytes [CHECKSUM_START_IDX..CHECKSUM_END_IDX].
 */
uint8_t calculateXorChecksum(const uint8_t* buf);

/**
 * @brief Patches both fix dates in an unstuffed 0x75 packet and updates its checksum.
 * @param buf Pointer to the unstuffed packet buffer (at least PACKET_LENGTH bytes).
 * @note Adds GPS_ROLLOVER_DAYS to both CURR_DATE_IDX and PREV_DATE_IDX, then writes
 *       the recomputed checksum to CHECKSUM_IDX.
 */
void patchPositionPacket(uint8_t* buf);

// ============================================================================
// Parser State Machine
// ============================================================================
enum class RxState : uint8_t {
  WAIT_DLE,       // Idle or passing through non-CMD_POS_DT traffic
  WAIT_CMD,       // Saw BYTE_DLE; checking if next byte is CMD_POS_DT
  READ_PAYLOAD,   // Buffering unstuffed CMD_POS_DT payload bytes
  READ_DLE_ESCAPE // Saw BYTE_DLE inside CMD_POS_DT payload; expecting BYTE_DLE or BYTE_EOF
};

/**
 * @brief Callback invoked for each output byte emitted by GpsStreamPatcher.
 * @param byte Output byte to transmit or capture.
 * @param ctx  Opaque caller-supplied pointer forwarded unchanged from the constructor.
 * @note Uses a plain C function pointer + opaque context pointer (instead of std::function)
 *       to avoid heap allocation and runtime overhead on AVR:
 *       - Firmware passes nullptr and calls Serial.write(byte).
 *       - Unit tests pass &outputVector and append byte inside the callback.
 */
using WriteByteFn = void (*)(uint8_t byte, void* ctx);

class GpsStreamPatcher {
 public:
  /**
   * @brief Constructs a stream patcher that emits bytes via @p writeByte.
   * @param writeByte Callback invoked for every outgoing byte.
   * @param ctx Optional opaque pointer forwarded to @p writeByte on each call.
   */
  explicit GpsStreamPatcher(WriteByteFn writeByte, void* ctx = nullptr);

  /**
   * @brief Processes a single incoming byte from the GPS serial stream.
   * @param b Next raw byte received from the GN-80.
   * @note Non-0x75 traffic is forwarded immediately. Valid 0x75 packets are unstuffed,
   *       date-patched, checksum-updated, and re-stuffed on emission. Malformed or
   *       overflowing frames are flushed unmodified and the parser resyncs.
   */
  void handleIncomingByte(uint8_t b);

  /**
   * @brief Discards any partially buffered packet and returns to RxState::WAIT_DLE.
   */
  void reset();

 private:
  /**
   * @brief Emits an unstuffed packet buffer, re-stuffing any BYTE_DLE in payload or checksum.
   * @param buf Pointer to the unstuffed packet buffer.
   * @param len Total unstuffed packet length including header and trailer.
   */
  void transmitStuffedPacket(const uint8_t* buf, uint8_t len);

  /**
   * @brief Flushes the partially buffered raw bytes unmodified and clears bufIdx_.
   */
  void flushRawBuffer();

  /**
   * @brief Forwards a single output byte through writeByte_ with ctx_.
   * @param b Byte to emit.
   */
  void emitByte(uint8_t b);

  WriteByteFn writeByte_;
  void*       ctx_;
  RxState     rxState_;
  uint8_t     packetBuf_[PACKET_LENGTH];
  uint8_t     bufIdx_;
};
