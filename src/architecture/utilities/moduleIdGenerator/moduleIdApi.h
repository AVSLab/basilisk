/*
 ISC License

 Copyright (c) 2027, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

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

#ifndef BSK_MODULE_ID_API_H
#define BSK_MODULE_ID_API_H

#include <stdint.h>

/**
 * @brief Native allocation API shared with independently linked Python extensions.
 * @note The capsule and its callback refer to static storage. A different layout
 *       or calling convention requires a new capsule name and API version.
 */
struct BskModuleIdApiV1
{
    static constexpr const char* capsuleName =
        "Basilisk.architecture.moduleIdGenerator._C_API_v1"; //!< Python capsule name.

    using Checkout = int64_t (*)() noexcept; //!< Native allocator signature.
    Checkout checkout;                       //!< Allocate a positive ID without the Python interpreter lock.
};

#endif
