/*
 * Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
 * Distributed under the ISC license; see LICENSE.
 */

#ifndef BASILISK_MESSAGE_AGE_H
#define BASILISK_MESSAGE_AGE_H

#include <stdint.h>

/*! @brief Check a message timestamp against an inclusive age limit.
 *  @param now [ns] Current simulation time.
 *  @param written [ns] Time at which the message was written.
 *  @param maxAge [s] Maximum allowed age.
 *  @return True if the timestamp is neither in the future nor older than the limit.
 */
inline bool isMessageFresh(uint64_t now, uint64_t written, double maxAge)
{
    if (written > now) {
        return false;
    }

    constexpr uint64_t nanosPerSecond = 1'000'000'000; // [ns/s]
    // At 2^23 s the spacing of consecutive double values increases from 0.93 ns to 1.86 ns.
    constexpr uint64_t nanosecondResolutionLimit = (1ULL << 23) * nanosPerSecond; // [ns]
    const uint64_t age = now - written;                                           // [ns]
    if (age < nanosecondResolutionLimit) {
        // Direct comparison preserves inclusive decimal limits such as 1.001 s.
        return static_cast<double>(age) / nanosPerSecond <= maxAge;
    }

    // Whole seconds fit exactly even at UINT64_MAX. Remove them before comparing the fraction.
    const double wholeSeconds = static_cast<double>(age / nanosPerSecond);              // [s]
    const double fraction = static_cast<double>(age % nanosPerSecond) / nanosPerSecond; // [s]
    return fraction <= maxAge - wholeSeconds;
}

#endif
