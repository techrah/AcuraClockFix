#include <gtest/gtest.h>

#include "gps_rollover.h"

TEST(GpsRolloverDummyTest, BcdRoundTrip) {
  EXPECT_EQ(bcdToDec(decToBcd(42)), 42);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
