/*
 * Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
 * Distributed under the ISC license; see LICENSE.
 */

#ifndef BASILISK_MESSAGE_AGE_H
#define BASILISK_MESSAGE_AGE_H

#include "architecture/utilities/macroDefinitions.h"
#include <stdbool.h>
#include <stdint.h>

/*! @brief Compare an elapsed interval with a limit while preserving nanosecond boundaries.
 *  @param age [ns] Elapsed time after checking the order of the timestamps.
 *  @param limit [s] Age limit.
 *  @return Signed difference in seconds, negative below the limit and positive above it.
 */
static inline double messageAgeMinusLimit(uint64_t age, double limit)
{
    const uint64_t nanosPerSecond = 1000000000; // [ns/s]
    // At 2^23 s the spacing of consecutive double values increases from 0.93 ns to 1.86 ns.
    const uint64_t nanosecondResolutionLimit = (1ULL << 23) * nanosPerSecond; // [ns]
    if (age < nanosecondResolutionLimit) {
        const double seconds = (double)age / nanosPerSecond; // [s]
        // Multiplication by NANO2SEC can round one ULP above the decimal limit.
        // Preserve the next tick if the two conversions become indistinguishable.
        if (limit > seconds && limit == (double)age * NANO2SEC && limit < (double)(age + 1) / nanosPerSecond) {
            return 0.0;
        }
        return seconds - limit;
    }

    // Whole seconds fit exactly even at UINT64_MAX. Remove them before comparing the fraction.
    const double wholeSeconds = (double)(age / nanosPerSecond);              // [s]
    const double fraction = (double)(age % nanosPerSecond) / nanosPerSecond; // [s]
    return fraction - (limit - wholeSeconds);
}

/*! @brief Check a message timestamp against an inclusive age limit.
 *  @param now [ns] Current simulation time.
 *  @param written [ns] Time at which the message was written.
 *  @param maxAge [s] Maximum allowed age.
 *  @return True if the timestamp is neither in the future nor older than the limit.
 */
static inline bool isMessageFresh(uint64_t now, uint64_t written, double maxAge)
{
    return written <= now && messageAgeMinusLimit(now - written, maxAge) <= 0.0;
}

/*! @brief Check whether a timeout has elapsed since a message was written.
 *  @param now [ns] Current simulation time.
 *  @param written [ns] Time at which the message was written.
 *  @param timeout [s] Time until expiration.
 *  @return True at or after the timeout. Future timestamps return false.
 */
static inline bool isMessageExpired(uint64_t now, uint64_t written, double timeout)
{
    return written <= now && messageAgeMinusLimit(now - written, timeout) >= 0.0;
}

/*! @brief Check for the first write or a strictly increasing write time.
 *  @param written [ns] Current write time.
 *  @param previous [ns] Write time last processed by this consumer.
 *  @param hasRead True if this consumer has processed a write on this input.
 *  @return True on the first write, including at time zero, or on a later write.
 *  @note Check isWritten() first. The caller maintains the history for each input.
 */
static inline bool isMessageNew(uint64_t written, uint64_t previous, bool hasRead)
{
    return !hasRead || written > previous;
}

/*! @brief Check for the first write or a change in either direction.
 *  @param written [ns] Current write time.
 *  @param previous [ns] Write time last processed by this consumer.
 *  @param hasRead True if this consumer has processed a write on this input.
 *  @return True on the first write or when the write time differs from the previous one.
 */
static inline bool hasMessageTimeChanged(uint64_t written, uint64_t previous, bool hasRead)
{
    return !hasRead || written != previous;
}

/*! @brief Check a single message against an expected epoch.
 *  @param expected [ns] Required write time.
 *  @param written [ns] Current write time.
 *  @return True if the two timestamps match exactly.
 */
static inline bool isMessageTimeMatched(uint64_t expected, uint64_t written)
{
    return written == expected;
}

#endif
