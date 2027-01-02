#
#  ISC License
#
#  Copyright (c) 2027, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
#
#  Permission to use, copy, modify, and/or distribute this software for any
#  purpose with or without fee is hereby granted, provided that the above
#  copyright notice and this permission notice appear in all copies.
#
#  THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
#  WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
#  MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
#  ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
#  WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
#  ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
#  OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
#

"""Verify the native module ID API exported to Basilisk extension wheels."""

from concurrent.futures import ThreadPoolExecutor
import ctypes
import subprocess
import sys

import pytest

from Basilisk.architecture import cSysModel, moduleIdGenerator


def test_module_id_import():
    """Load the allocator in a fresh interpreter with lazy imports where supported."""
    options = ["-X", "lazy_imports=all"] if sys.version_info >= (3, 15) else []
    script = (
        "from importlib import import_module\n"
        "import_module('Basilisk.architecture.moduleIdGenerator')"
    )
    subprocess.run([sys.executable, *options, "-c", script], check=True, timeout=60)  # [s]


def test_module_id_capsule():
    """The versioned capsule, core models and the public generator share one sequence."""
    get_pointer = ctypes.PYFUNCTYPE(ctypes.c_void_p, ctypes.py_object, ctypes.c_char_p)(
        ("PyCapsule_GetPointer", ctypes.pythonapi)
    )
    api = moduleIdGenerator._C_API_v1
    with pytest.raises(ValueError):
        get_pointer(api, b"Basilisk.architecture.moduleIdGenerator._C_API_v2")
    address = get_pointer(api, b"Basilisk.architecture.moduleIdGenerator._C_API_v1")
    if sys.platform == "win32":
        # Static constructors run before Python reacquires the interpreter lock.
        native = ctypes.CDLL(moduleIdGenerator._moduleIdGenerator.__file__)
        native.BskGetModuleIdApiV1.restype = ctypes.c_void_p
        assert native.BskGetModuleIdApiV1() == address

    # The first v1 field is a function pointer. CFUNCTYPE releases the GIL.
    checkout = ctypes.CFUNCTYPE(ctypes.c_int64).from_address(address)
    generator = moduleIdGenerator.ModuleIdGenerator.GetInstance()
    before = generator.checkoutModuleID()
    model = cSysModel.SysModel()
    assert 0 < before < model.moduleID < checkout() < generator.checkoutModuleID()

    def allocate(_):
        return [checkout() for _ in range(2000)]

    with ThreadPoolExecutor(max_workers=4) as pool:
        batches = list(pool.map(allocate, range(4)))
    ids = [value for batch in batches for value in batch]
    assert len(set(ids)) == len(ids)
    assert model.moduleID < min(ids) <= max(ids) < cSysModel.SysModel().moduleID
