/*
 * Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
 * Distributed under the ISC license; see LICENSE.
 */

#ifndef BASILISK_CAMERA_IMAGE_H
#define BASILISK_CAMERA_IMAGE_H

#include "architecture/messaging/messaging.h"
#include "architecture/msgPayloadDefC/CameraImageMsgPayload.h"
#include "architecture/utilities/messageAge.h"
#include <stdint.h>

/*! @brief An image and its timing status for a single camera or detector update. */
struct CameraImageSample
{
    CameraImageMsgPayload payload{}; //!< Image metadata and borrowed image buffer.
    uint64_t written{};              //!< [ns] Header time of the available image.
    bool pending{};                  //!< The write or capture time is in the future.

    /*! @brief Check whether this image may be decoded at the current update.
     *  @param now [ns] Current simulation time.
     *  @return True for a valid image captured at the current time.
     */
    bool isCurrent(uint64_t now) const { return payload.valid == 1 && isMessageTimeMatched(now, payload.timeTag); }
};

/*! @brief Read camera metadata without accessing image bytes before they are due.
 *  @param input Camera image subscription.
 *  @param now [ns] Current simulation time.
 *  @return An empty sample for a missing input, a pending sample for a future
 *          timestamp or the available image with its original write time.
 *  @note Use the returned buffer only during this update. Its owner may replace it.
 */
inline CameraImageSample readCameraImage(ReadFunctor<CameraImageMsgPayload>& input, uint64_t now)
{
    CameraImageSample sample;
    if (input.isLinked() && input.isWritten()) {
        const uint64_t written = input.timeWritten(); // [ns]
        sample.pending = written > now || input().timeTag > now;
        if (!sample.pending) {
            sample.payload = input();
            sample.written = written;
        }
    }
    return sample;
}

#endif
