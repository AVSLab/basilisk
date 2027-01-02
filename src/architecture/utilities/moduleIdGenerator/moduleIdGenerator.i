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
%module moduleIdGenerator

%include "architecture/utilities/bskException.swg"
%default_bsk_exception();

%{
#include "moduleIdApi.h"
#include "moduleIdGenerator.h"

static BskModuleIdApiV1 allocator{[]() noexcept -> int64_t {
    return ModuleIdGenerator::GetInstance()->checkoutModuleID();
}};

#ifdef _WIN32
// CPython releases the GIL around LoadLibraryExW. A static model in a
// loading extension needs the same table before it can inspect the capsule.
extern "C" __declspec(dllexport) const BskModuleIdApiV1* BskGetModuleIdApiV1() noexcept
{
    return &allocator;
}
#endif
%}
%include "stdint.i"

%pythoncode %{
from Basilisk.architecture.swig_common_model import *
%}

%include "moduleIdGenerator.h"

%init %{
{
    PyObject* api = PyCapsule_New(&allocator, BskModuleIdApiV1::capsuleName, nullptr);
    if (!api || PyModule_AddObject(m, "_C_API_v1", api) < 0) {
        Py_XDECREF(api);
#if SWIG_VERSION >= 0x040500
        return -1;
#else
        return nullptr;
#endif
    }
}
%}

%pythoncode %{
_C_API_v1 = _moduleIdGenerator._C_API_v1

import sys
protectAllClasses(sys.modules[__name__])
%}
