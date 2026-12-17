/*
 ISC License

 Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

 Permission to use, copy, modify, and/or distribute this software for any
 purpose with or without fee is hereby granted, provided that the above
 copyright notice and this permission notice appear in all copies.

 THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.

 */

#ifndef THRUSTER_COMMAND_H
#define THRUSTER_COMMAND_H

#include "architecture/messaging/messaging.h"
#include "architecture/msgPayloadDefC/THRArrayOnTimeCmdMsgPayload.h"
#include "architecture/utilities/messageAge.h"
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace thrusterCommand {
/** @brief Track publisher writes separately from the zero requests supplied by a disconnected input. */
struct Input
{
    std::optional<uint64_t> lastWrite; //!< [ns] Most recent publisher write consumed.
    uint64_t earliest = 0;             //!< [ns] Earliest write accepted after a disconnect or reset.

    /** @brief Discard old requests while allowing a new write at this tick.
     * @param epoch [ns] Reset or disconnect time.
     */
    void reset(uint64_t epoch)
    {
        this->lastWrite.reset();
        this->earliest = epoch;
    }

    /** @brief Sample one command for the validated nozzle count.
     * @param input On-time request subscriber.
     * @param count Number of configured nozzles, checked against the payload capacity for a linked input.
     * @param[out] requests [s] Requested on-time for each nozzle when a sample is available.
     * @param currentSimNanos [ns] Latest eligible write time at this actuator update.
     * @return True for a new publisher write or a zero request from an unlinked input.
     */
    bool read(ReadFunctor<THRArrayOnTimeCmdMsgPayload>& input,
              std::size_t count,
              std::vector<double>& requests,
              uint64_t currentSimNanos)
    {
        requests.resize(count, 0.0); // [s]
        if (!input.isLinked()) {
            this->lastWrite.reset();
            std::fill(requests.begin(), requests.end(), 0.0); // [s]
            return true;
        }
        if (!input.isWritten()) {
            return false;
        }
        const uint64_t epoch = input.timeWritten(); // [ns]
        if (epoch > currentSimNanos || epoch < this->earliest ||
            !isMessageNew(epoch, this->lastWrite.value_or(0), this->lastWrite.has_value())) {
            return false;
        }
        this->lastWrite = epoch;
        std::copy_n(input().OnTimeRequest, count, requests.begin());
        return true;
    }
};
}

#endif
