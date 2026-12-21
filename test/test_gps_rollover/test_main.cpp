#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <vector>

#include "gps_rollover.h"

namespace {

using PacketArray = std::array<uint8_t, PACKET_LENGTH>;

/**
 * @brief Builds a zero-initialized, valid unstuffed 0x75 packet with the given dates.
 * @param currDate 3-byte BCD current fix date [YY, MM, DD].
 * @param prevDate 3-byte BCD previous fix date [YY, MM, DD].
 * @return Unstuffed PACKET_LENGTH-byte packet with header, checksum, and trailer populated.
 */
PacketArray makeValidPacket(const std::array<uint8_t, 3>& currDate,
                            const std::array<uint8_t, 3>& prevDate) {
  PacketArray pkt{};
  pkt[0] = BYTE_DLE;
  pkt[1] = CMD_POS_DT;

  for (size_t i = 0; i < 3; i++) {
    pkt[CURR_DATE_IDX + i] = currDate[i];
    pkt[PREV_DATE_IDX + i] = prevDate[i];
  }

  pkt[CHECKSUM_IDX]      = calculateXorChecksum(pkt.data());
  pkt[PACKET_LENGTH - 2] = BYTE_DLE;
  pkt[PACKET_LENGTH - 1] = BYTE_EOF;
  return pkt;
}

/**
 * @brief Encodes an unstuffed packet into wire format with DLE byte-stuffing.
 * @param pkt Unstuffed packet buffer including header (DLE+CMD) and trailer (DLE+EOF).
 * @return Byte vector with any BYTE_DLE inside the payload or checksum doubled.
 */
std::vector<uint8_t> stuffPacket(const PacketArray& pkt) {
  std::vector<uint8_t> wire;
  wire.push_back(pkt[0]);
  wire.push_back(pkt[1]);
  for (size_t i = 2; i < pkt.size() - 2; i++) {
    wire.push_back(pkt[i]);
    if (pkt[i] == BYTE_DLE) {
      wire.push_back(BYTE_DLE);
    }
  }
  wire.push_back(pkt[pkt.size() - 2]);
  wire.push_back(pkt[pkt.size() - 1]);
  return wire;
}

/**
 * @brief WriteByteFn test callback that appends emitted bytes to a std::vector<uint8_t>.
 * @param byte Output byte emitted by GpsStreamPatcher.
 * @param ctx Pointer to the destination std::vector<uint8_t>.
 */
void collectByte(uint8_t byte, void* ctx) {
  static_cast<std::vector<uint8_t>*>(ctx)->push_back(byte);
}

/**
 * @brief Feeds a sequence of raw bytes into a GpsStreamPatcher one byte at a time.
 * @param patcher Stream patcher instance under test.
 * @param bytes Sequence of raw input bytes to process.
 */
void feedBytes(GpsStreamPatcher& patcher, const std::vector<uint8_t>& bytes) {
  for (uint8_t b : bytes) {
    patcher.handleIncomingByte(b);
  }
}

} // namespace

// ============================================================================
// BCD & Calendar Helper Tests
// ============================================================================
TEST(BcdHelpersTest, RoundTripAllValidValues) {
  for (uint8_t v = 0; v < 100; v++) {
    EXPECT_EQ(bcdToDec(decToBcd(v)), v);
  }
}

TEST(IsLeapYearTest, TwoDigitYears) {
  EXPECT_TRUE(
      isLeapYear(0)); // 2000: lower bound of supported range (century year divisible by 400)
  EXPECT_TRUE(isLeapYear(4));   // 2004: first non-century leap year in range
  EXPECT_TRUE(isLeapYear(24));  // 2024: representative recent leap year
  EXPECT_FALSE(isLeapYear(1));  // 2001: year immediately after a leap year
  EXPECT_FALSE(isLeapYear(23)); // 2023: representative non-leap year (year before leap year)
  EXPECT_FALSE(isLeapYear(99)); // 2099: upper bound of supported two-digit year range
}

TEST(DaysInMonthTest, ReturnsExpectedDays) {
  // 31-day month
  EXPECT_EQ(daysInMonth(23, 1), 31);

  // 30-day months: September, April, June, November
  EXPECT_EQ(daysInMonth(23, 9), 30);
  EXPECT_EQ(daysInMonth(23, 4), 30);
  EXPECT_EQ(daysInMonth(23, 6), 30);
  EXPECT_EQ(daysInMonth(23, 11), 30);

  // February (non-leap year)
  EXPECT_EQ(daysInMonth(23, 2), 28);

  // February (leap year)
  EXPECT_EQ(daysInMonth(24, 2), 29);
}

// ============================================================================
// addDaysToBcdDate Tests
// ============================================================================
TEST(AddDaysToBcdDateTest, ZeroDaysLeavesDateUnchanged) {
  uint8_t date[3] = {decToBcd(23), decToBcd(5), decToBcd(14)};
  addDaysToBcdDate(date, 0);
  EXPECT_EQ(date[0], decToBcd(23));
  EXPECT_EQ(date[1], decToBcd(5));
  EXPECT_EQ(date[2], decToBcd(14));
}

TEST(AddDaysToBcdDateTest, CrossesMonthAndYearBoundaries) {
  // Non-leap February -> March
  uint8_t febNonLeap[3] = {decToBcd(23), decToBcd(2), decToBcd(28)};
  addDaysToBcdDate(febNonLeap, 1);
  EXPECT_EQ(febNonLeap[0], decToBcd(23));
  EXPECT_EQ(febNonLeap[1], decToBcd(3));
  EXPECT_EQ(febNonLeap[2], decToBcd(1));

  // Leap February -> Feb 29 -> March 1
  uint8_t febLeap[3] = {decToBcd(24), decToBcd(2), decToBcd(28)};
  addDaysToBcdDate(febLeap, 1);
  EXPECT_EQ(febLeap[0], decToBcd(24));
  EXPECT_EQ(febLeap[1], decToBcd(2));
  EXPECT_EQ(febLeap[2], decToBcd(29));
  addDaysToBcdDate(febLeap, 1);
  EXPECT_EQ(febLeap[0], decToBcd(24));
  EXPECT_EQ(febLeap[1], decToBcd(3));
  EXPECT_EQ(febLeap[2], decToBcd(1));

  // Year wrap 2099-12-31 + 1 -> 00-01-01
  uint8_t endOfCentury[3] = {decToBcd(99), decToBcd(12), decToBcd(31)};
  addDaysToBcdDate(endOfCentury, 1);
  EXPECT_EQ(endOfCentury[0], decToBcd(0));
  EXPECT_EQ(endOfCentury[1], decToBcd(1));
  EXPECT_EQ(endOfCentury[2], decToBcd(1));
}

TEST(AddDaysToBcdDateTest, AppliesGpsRolloverDays) {
  // 2006-08-15 + 7168 days = 2026-03-31
  // Mid-year date spanning multiple leap years and landing on a 31-day month end
  uint8_t d1[3] = {decToBcd(6), decToBcd(8), decToBcd(15)};
  addDaysToBcdDate(d1, GPS_ROLLOVER_DAYS);
  EXPECT_EQ(d1[0], decToBcd(26));
  EXPECT_EQ(d1[1], decToBcd(3));
  EXPECT_EQ(d1[2], decToBcd(31));

  // 2000-02-29 + 7168 days = 2019-10-15
  // Leap-day start date at the lower bound of the 2000-2099 range
  uint8_t d2[3] = {decToBcd(0), decToBcd(2), decToBcd(29)};
  addDaysToBcdDate(d2, GPS_ROLLOVER_DAYS);
  EXPECT_EQ(d2[0], decToBcd(19));
  EXPECT_EQ(d2[1], decToBcd(10));
  EXPECT_EQ(d2[2], decToBcd(15));

  // 2007-01-01 + 7168 days = 2026-08-17
  // New Year's Day start date confirming the full-year rollover lands cleanly in 2026
  uint8_t d3[3] = {decToBcd(7), decToBcd(1), decToBcd(1)};
  addDaysToBcdDate(d3, GPS_ROLLOVER_DAYS);
  EXPECT_EQ(d3[0], decToBcd(26));
  EXPECT_EQ(d3[1], decToBcd(8));
  EXPECT_EQ(d3[2], decToBcd(17));
}

TEST(AddDaysToBcdDateTest, SkipsInvalidOrEmptyDates) {
  uint8_t zeroMonth[3] = {decToBcd(6), 0x00, decToBcd(15)};
  addDaysToBcdDate(zeroMonth, GPS_ROLLOVER_DAYS);
  EXPECT_EQ(zeroMonth[0], decToBcd(6));
  EXPECT_EQ(zeroMonth[1], 0x00);
  EXPECT_EQ(zeroMonth[2], decToBcd(15));

  uint8_t highMonth[3] = {decToBcd(6), decToBcd(13), decToBcd(15)};
  addDaysToBcdDate(highMonth, GPS_ROLLOVER_DAYS);
  EXPECT_EQ(highMonth[0], decToBcd(6));
  EXPECT_EQ(highMonth[1], decToBcd(13));
  EXPECT_EQ(highMonth[2], decToBcd(15));

  uint8_t zeroDay[3] = {decToBcd(6), decToBcd(8), 0x00};
  addDaysToBcdDate(zeroDay, GPS_ROLLOVER_DAYS);
  EXPECT_EQ(zeroDay[0], decToBcd(6));
  EXPECT_EQ(zeroDay[1], decToBcd(8));
  EXPECT_EQ(zeroDay[2], 0x00);
}

// ============================================================================
// Checksum & Packet Patching Tests
// ============================================================================
TEST(CalculateXorChecksumTest, XorsOnlyPayloadRange) {
  PacketArray pkt{};
  EXPECT_EQ(calculateXorChecksum(pkt.data()), 0x00);

  // Bytes outside [CHECKSUM_START_IDX..CHECKSUM_END_IDX] must be ignored
  pkt[0]                 = 0xFF;
  pkt[1]                 = 0xAA;
  pkt[CHECKSUM_IDX]      = 0x55;
  pkt[PACKET_LENGTH - 2] = 0x10;
  pkt[PACKET_LENGTH - 1] = 0x03;
  EXPECT_EQ(calculateXorChecksum(pkt.data()), 0x00);

  pkt[CHECKSUM_START_IDX]     = 0x12;
  pkt[CHECKSUM_START_IDX + 1] = 0x34;
  pkt[CHECKSUM_END_IDX]       = 0x0F;
  EXPECT_EQ(calculateXorChecksum(pkt.data()), static_cast<uint8_t>(0x12 ^ 0x34 ^ 0x0F));
}

TEST(PatchPositionPacketTest, PatchesBothDatesAndUpdatesChecksum) {
  PacketArray pkt   = makeValidPacket({decToBcd(6), decToBcd(8), decToBcd(15)},
                                      {decToBcd(7), decToBcd(1), decToBcd(1)});
  pkt[10]           = 0xAB; // Arbitrary non-date payload byte
  pkt[CHECKSUM_IDX] = calculateXorChecksum(pkt.data());

  patchPositionPacket(pkt.data());

  EXPECT_EQ(pkt[10], 0xAB);
  EXPECT_EQ(pkt[CURR_DATE_IDX + 0], decToBcd(26));
  EXPECT_EQ(pkt[CURR_DATE_IDX + 1], decToBcd(3));
  EXPECT_EQ(pkt[CURR_DATE_IDX + 2], decToBcd(31));
  EXPECT_EQ(pkt[PREV_DATE_IDX + 0], decToBcd(26));
  EXPECT_EQ(pkt[PREV_DATE_IDX + 1], decToBcd(8));
  EXPECT_EQ(pkt[PREV_DATE_IDX + 2], decToBcd(17));
  EXPECT_EQ(pkt[CHECKSUM_IDX], calculateXorChecksum(pkt.data()));
}

TEST(PatchPositionPacketTest, LeavesEmptyPreviousDateUntouched) {
  PacketArray pkt = makeValidPacket({decToBcd(0), decToBcd(1), decToBcd(1)}, {0, 0, 0});

  patchPositionPacket(pkt.data());

  EXPECT_EQ(pkt[CURR_DATE_IDX + 0], decToBcd(19));
  EXPECT_EQ(pkt[CURR_DATE_IDX + 1], decToBcd(8));
  EXPECT_EQ(pkt[CURR_DATE_IDX + 2], decToBcd(17));
  EXPECT_EQ(pkt[PREV_DATE_IDX + 0], 0);
  EXPECT_EQ(pkt[PREV_DATE_IDX + 1], 0);
  EXPECT_EQ(pkt[PREV_DATE_IDX + 2], 0);
  EXPECT_EQ(pkt[CHECKSUM_IDX], calculateXorChecksum(pkt.data()));
}

// ============================================================================
// GpsStreamPatcher Tests
// ============================================================================
// Verifies non-CMD_POS_DT bytes (including other DLE-framed commands) pass through unmodified.
TEST(GpsStreamPatcherTest, PassesThroughNonPositionTraffic) {
  std::vector<uint8_t> out;
  GpsStreamPatcher     patcher(collectByte, &out);

  const std::vector<uint8_t> input = {0x01, 0x02, BYTE_DLE, 0x42, 0x99, BYTE_DLE, BYTE_EOF};
  feedBytes(patcher, input);

  EXPECT_EQ(out, input);
}

// Verifies a valid 0x75 packet is unstuffed, date-patched, checksum-updated, and re-stuffed on output.
TEST(GpsStreamPatcherTest, PatchesValidPacketAndHandlesDleStuffing) {
  std::vector<uint8_t> out;
  GpsStreamPatcher     patcher(collectByte, &out);

  PacketArray pkt = makeValidPacket({decToBcd(6), decToBcd(8), decToBcd(15)},
                                    {decToBcd(7), decToBcd(1), decToBcd(1)});
  // Include a literal BYTE_DLE in the payload to exercise input unstuffing and output re-stuffing
  pkt[5]            = BYTE_DLE;
  pkt[CHECKSUM_IDX] = calculateXorChecksum(pkt.data());

  PacketArray expected = pkt;

  // Feed the DLE-stuffed packet into the patcher (unstuff -> patch -> re-stuff)
  feedBytes(patcher, stuffPacket(pkt));

  // Patch the unstuffed expected copy, then re-stuff it to match wire output
  // patchPositionPacket expects unstuffed input,
  // so we call it on the unstuffed expected copy before stuffing it for comparison
  patchPositionPacket(expected.data());

  EXPECT_EQ(out, stuffPacket(expected));
}

// Verifies the recomputed checksum byte itself is DLE-stuffed when its patched value equals BYTE_DLE.
TEST(GpsStreamPatcherTest, RestuffsChecksumWhenEqualToDle) {
  std::vector<uint8_t> out;
  GpsStreamPatcher     patcher(collectByte, &out);

  PacketArray pkt = makeValidPacket({decToBcd(6), decToBcd(8), decToBcd(15)}, {0, 0, 0});

  PacketArray patchedPreview = pkt;
  patchPositionPacket(patchedPreview.data());

  // Adjust an unused payload byte so the post-patch checksum equals BYTE_DLE
  pkt[10]           = static_cast<uint8_t>(patchedPreview[CHECKSUM_IDX] ^ BYTE_DLE);
  pkt[CHECKSUM_IDX] = calculateXorChecksum(pkt.data());

  PacketArray expected = pkt;
  patchPositionPacket(expected.data());
  ASSERT_EQ(expected[CHECKSUM_IDX], BYTE_DLE);

  feedBytes(patcher, stuffPacket(pkt));

  EXPECT_EQ(out, stuffPacket(expected));
}

// Verifies a truncated 0x75 packet ending with DLE+EOF before PAYLOAD_END_LEN is flushed unmodified.
TEST(GpsStreamPatcherTest, FlushesShortMalformedPacketUnmodified) {
  std::vector<uint8_t> out;
  GpsStreamPatcher     patcher(collectByte, &out);

  const std::vector<uint8_t> shortPkt = {BYTE_DLE, CMD_POS_DT, 0x01, 0x02, BYTE_DLE, BYTE_EOF};
  feedBytes(patcher, shortPkt);

  EXPECT_EQ(out, shortPkt);
}

// Verifies a packet exceeding PAYLOAD_END_LEN is flushed raw and the parser resyncs for the next valid packet.
TEST(GpsStreamPatcherTest, FlushesOverflowingPacketAndResyncs) {
  std::vector<uint8_t> out;
  GpsStreamPatcher     patcher(collectByte, &out);

  // Start a CMD_POS_DT packet and exceed PAYLOAD_END_LEN without DLE+EOF
  std::vector<uint8_t> overflow = {BYTE_DLE, CMD_POS_DT};
  for (uint8_t i = 2; i < PAYLOAD_END_LEN + 1; i++) {
    overflow.push_back(0xAA);
  }
  feedBytes(patcher, overflow);
  EXPECT_EQ(out, overflow);

  // Verify the parser resynced and patches a following valid packet
  out.clear();
  PacketArray pkt      = makeValidPacket({decToBcd(6), decToBcd(8), decToBcd(15)}, {0, 0, 0});
  PacketArray expected = pkt;
  patchPositionPacket(expected.data());
  feedBytes(patcher, stuffPacket(pkt));
  EXPECT_EQ(out, stuffPacket(expected));
}

// Verifies an unexpected byte after DLE inside a payload flushes the buffer raw and resyncs for the next packet.
TEST(GpsStreamPatcherTest, FlushesUnexpectedDleSequenceAndResyncs) {
  std::vector<uint8_t> out;
  GpsStreamPatcher     patcher(collectByte, &out);

  const std::vector<uint8_t> malformed = {BYTE_DLE, CMD_POS_DT, 0x11, 0x22, BYTE_DLE, 0x99};
  feedBytes(patcher, malformed);
  EXPECT_EQ(out, malformed);

  out.clear();
  PacketArray pkt      = makeValidPacket({decToBcd(7), decToBcd(1), decToBcd(1)}, {0, 0, 0});
  PacketArray expected = pkt;
  patchPositionPacket(expected.data());
  feedBytes(patcher, stuffPacket(pkt));
  EXPECT_EQ(out, stuffPacket(expected));
}

// Verifies a stuffed DLE+DLE arriving when the buffer is already full flushes the buffer unmodified and resyncs.
TEST(GpsStreamPatcherTest, FlushesOverflowOnStuffedDle) {
  std::vector<uint8_t> out;
  GpsStreamPatcher     patcher(collectByte, &out);

  std::vector<uint8_t> input = {BYTE_DLE, CMD_POS_DT};
  for (uint8_t i = 2; i < PAYLOAD_END_LEN; i++) {
    input.push_back(0x55);
  }
  // Buffer is now exactly at PAYLOAD_END_LEN; receiving DLE+DLE overflows it
  input.push_back(BYTE_DLE);
  input.push_back(BYTE_DLE);

  feedBytes(patcher, input);
  EXPECT_EQ(out, input);
}

// Verifies reset() discards a partially buffered frame so subsequent bytes pass through from WAIT_DLE.
TEST(GpsStreamPatcherTest, ResetClearsPartialFrameState) {
  std::vector<uint8_t> out;
  GpsStreamPatcher     patcher(collectByte, &out);

  // Feed an incomplete packet header + a few bytes, then reset
  patcher.handleIncomingByte(BYTE_DLE);
  patcher.handleIncomingByte(CMD_POS_DT);
  patcher.handleIncomingByte(0x11);
  patcher.reset();

  // Subsequent normal byte should pass straight through instead of being buffered
  patcher.handleIncomingByte(0x77);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0], 0x77);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
