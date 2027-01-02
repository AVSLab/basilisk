/*
 ISC License

 Copyright (c) 2016, Autonomous Vehicle Systems Lab, University of Colorado at Boulder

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

#ifndef BSK_MODULE_ID_GENERATOR_H
#define BSK_MODULE_ID_GENERATOR_H

#include <stdint.h>

/** @brief Allocate positive module IDs across native models in one process. */
#ifdef _WIN32
class __declspec(dllexport) ModuleIdGenerator
#else
class ModuleIdGenerator
#endif
{
  public:
    /**
     * @brief Allocate an ID atomically across threads.
     * @return A positive ID.
     */
    int64_t checkoutModuleID() noexcept;

    /**
     * @brief Access the shared generator.
     * @return A non-owning pointer valid for the process lifetime.
     */
    static ModuleIdGenerator* GetInstance() noexcept;

  private:
    ModuleIdGenerator() = default;
    ~ModuleIdGenerator() = default;
    ModuleIdGenerator(const ModuleIdGenerator&) = delete;
    ModuleIdGenerator& operator=(const ModuleIdGenerator&) = delete;
};

#endif
