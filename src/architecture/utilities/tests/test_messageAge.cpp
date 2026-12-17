/*
 * Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
 * Distributed under the ISC license; see LICENSE.
 */

#include "architecture/utilities/macroDefinitions.h"
#include "architecture/utilities/messageAge.h"
#include <gtest/gtest.h>

TEST(MessageAge, InclusiveFreshnessAndTimeoutBoundaries)
{
    const uint64_t limits[] = { 1, 1001000000, (1ULL << 23) * 1000000000, (1ULL << 34) * 1000000000 + 1953125 }; // [ns]
    for (const uint64_t limit : limits) {
        const uint64_t now = UINT64_MAX - 1;                     // [ns]
        const uint64_t written = now - limit;                    // [ns]
        const double seconds = static_cast<double>(limit) / 1e9; // [s]
        SCOPED_TRACE(limit);
        EXPECT_TRUE(isMessageFresh(now - 1, written, seconds));
        EXPECT_TRUE(isMessageFresh(now, written, seconds));
        EXPECT_FALSE(isMessageFresh(now + 1, written, seconds));
        EXPECT_FALSE(isMessageExpired(now - 1, written, seconds));
        EXPECT_TRUE(isMessageExpired(now, written, seconds));
        EXPECT_TRUE(isMessageExpired(now + 1, written, seconds));
    }
}

TEST(MessageAge, TimeoutConversions)
{
    const uint64_t limits[] = { 3, 300000000, 1001000000 }; // [ns]
    for (const uint64_t limit : limits) {
        const double timeout = static_cast<double>(limit) * NANO2SEC; // [s]
        SCOPED_TRACE(limit);
        EXPECT_FALSE(isMessageExpired(limit - 1, 0, timeout));
        EXPECT_TRUE(isMessageExpired(limit, 0, timeout));
        EXPECT_TRUE(isMessageExpired(limit + 1, 0, timeout));
    }

    // The previous tick multiplied by NANO2SEC rounds to this same value.
    constexpr uint64_t boundary = 5000000000000004;                      // [ns]
    constexpr double seconds = static_cast<double>(boundary) / SEC2NANO; // [s]
    EXPECT_FALSE(isMessageExpired(boundary - 1, 0, seconds));
    EXPECT_TRUE(isMessageExpired(boundary, 0, seconds));
    EXPECT_FALSE(isMessageExpired(1, 0, 1.5e-9)); // [s] A fractional limit remains between ticks.
    EXPECT_TRUE(isMessageExpired(2, 0, 1.5e-9));  // [s]
}

TEST(MessageAge, FutureAndZeroTimes)
{
    constexpr double zero = 0.0; // [s]
    EXPECT_TRUE(isMessageFresh(0, 0, zero));
    EXPECT_TRUE(isMessageExpired(0, 0, zero));
    EXPECT_FALSE(isMessageFresh(0, UINT64_MAX, 1.0)); // [s]
    EXPECT_FALSE(isMessageExpired(0, UINT64_MAX, zero));
    EXPECT_TRUE(isMessageExpired(UINT64_MAX, 0, 2.0)); // [s]
}

TEST(MessageAge, IndependentConsumerHistory)
{
    constexpr uint64_t epoch = 1ULL << 53; // [ns]
    EXPECT_TRUE(isMessageNew(0, 0, false));
    EXPECT_FALSE(isMessageNew(0, 0, true));
    EXPECT_TRUE(isMessageNew(epoch + 1, epoch, true));
    EXPECT_FALSE(isMessageNew(epoch, epoch + 1, true));
    EXPECT_TRUE(hasMessageTimeChanged(UINT64_MAX, UINT64_MAX, false));
    EXPECT_FALSE(hasMessageTimeChanged(epoch, epoch, true));
    EXPECT_TRUE(hasMessageTimeChanged(epoch, epoch + 1, true));
    EXPECT_TRUE(hasMessageTimeChanged(epoch + 1, epoch, true));
}

TEST(MessageAge, ExactEpoch)
{
    constexpr uint64_t now = UINT64_MAX - 1; // [ns]
    EXPECT_TRUE(isMessageTimeMatched(now, now));
    EXPECT_FALSE(isMessageTimeMatched(now, now - 1));
    EXPECT_FALSE(isMessageTimeMatched(now, now + 1));
}
