# Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
# Distributed under the ISC license; see LICENSE.

"""Check shared SWIG iterator bindings under different module import orders."""

import os
from pathlib import Path
import subprocess
import sys

import Basilisk
import pytest


@pytest.mark.parametrize("simulation_first", [False, True])
def test_swig_iterator_holds_gil_across_import_orders(simulation_first, tmp_path):
    """Allocation and boundary errors remain safe regardless of the active wrapper."""
    script = r'''
import importlib
import sys

if sys.argv[1] == "True":
    from Basilisk.utilities import SimulationBaseClass
from Basilisk.architecture import messaging
from Basilisk.simulation import dualHingedRigidBodyStateEffector
if sys.argv[1] == "False":
    from Basilisk.utilities import SimulationBaseClass

source = dualHingedRigidBodyStateEffector.DualHingedRigidBodyStateEffector()
vector = source.dualHingedRigidBodyConfigLogOutMsgs
iterator = vector.iterator()
assert iterator.value().getPayloadAddress() == vector[0].getPayloadAddress()
assert (iterator + 1).value().getPayloadAddress() == vector[1].getPayloadAddress()
assert iterator.copy().value().getPayloadAddress() == vector[0].getPayloadAddress()

def expect_stop(operation):
    try:
        operation()
    except StopIteration:
        return
    raise AssertionError("Expected StopIteration")

exhausted = vector.iterator()
exhausted.incr(len(vector))
expect_stop(exhausted.value)
expect_stop(exhausted.incr)
expect_stop(lambda: exhausted.advance(1))
expect_stop(lambda: exhausted.__iadd__(1))
expect_stop(lambda: exhausted + 1)
start = vector.iterator()
expect_stop(start.decr)
expect_stop(lambda: start.advance(-1))
expect_stop(lambda: start.__isub__(1))
expect_stop(lambda: start - 1)

# Also exercise the threaded entry points directly, independent of which
# Python SwigPyIterator class was registered last in the shared SWIG runtime.
for name in ("Basilisk.architecture._py_sys_model",
             "Basilisk.architecture.messaging._SCStatesMsgPayload",
             "Basilisk.architecture.messaging._messagingSupport"):
    native = importlib.import_module(name)
    assert native.SwigPyIterator_value(iterator).getPayloadAddress() == vector[0].getPayloadAddress()
    expect_stop(lambda: native.SwigPyIterator_value(exhausted))
    expect_stop(lambda: native.SwigPyIterator_incr(exhausted))
    expect_stop(lambda: native.SwigPyIterator_decr(start))

numbers = messaging.DoubleVector([1.0, 2.0])  # [-]
assert numbers.begin().value() == 1.0
print("Iterator checks passed")
'''
    _check_iterators(script, tmp_path, simulation_first)


@pytest.mark.parametrize("simulation_first", [False, True])
@pytest.mark.parametrize("module", [
    "planetEphemeris",
    pytest.param("vizInterface", marks=pytest.mark.skipif(
        not Basilisk.hasBuildFeature("vizInterface"), reason="Requires vizInterface")),
])
def test_temporary_vector_iterator_lifetime(module, simulation_first, tmp_path):
    """Exercise iterator cleanup when it owns the last reference to a vector proxy."""
    script = r'''
import gc
import sys
import weakref

if sys.argv[1] == "True":
    from Basilisk.utilities import SimulationBaseClass

if sys.argv[2] == "vizInterface":
    from Basilisk.simulation import vizInterface
    owner = vizInterface.VizInterface()
    item = vizInterface.VizSpacecraftData()
    item.spacecraftName = "observer"
    field, attribute = "scData", "spacecraftName"
else:
    from Basilisk.simulation import planetEphemeris
    owner = planetEphemeris.PlanetEphemeris()
    item = planetEphemeris.ClassicElements()
    item.e = 0.125  # [-]
    field, attribute = "planetElements", "e"

if sys.argv[1] == "False":
    from Basilisk.utilities import SimulationBaseClass

# Each attribute access creates a fresh proxy. Saving it in a local variable
# would keep it alive past iterator destruction and mask the original crash.
assert [entry for entry in getattr(owner, field)] == []
getattr(owner, field).push_back(item)
expected = getattr(item, attribute)
assert [getattr(entry, attribute) for entry in getattr(owner, field)] == [expected]

# The owner keeps the native vector alive. Check the Python proxy separately.
vector = getattr(owner, field)
proxy = weakref.ref(vector)
original = iter(vector)
copied = original.copy()
del vector, original
gc.collect()
assert proxy() is not None
assert getattr(next(copied), attribute) == expected
del copied
gc.collect()
assert proxy() is None
print("Iterator checks passed")
'''
    _check_iterators(script, tmp_path, simulation_first, module)


def _check_iterators(script, tmp_path, *args):
    """Run each case with a fresh SWIG type registry and isolate native crashes."""
    environment = os.environ.copy()
    package_parent = str(Path(Basilisk.__file__).resolve().parent.parent)
    environment["PYTHONPATH"] = os.pathsep.join(filter(None, [package_parent, environment.get("PYTHONPATH")]))
    environment["PYTHONMALLOC"] = "debug"
    environment["MPLCONFIGDIR"] = str(tmp_path / "matplotlib")
    result = subprocess.run(
        [sys.executable, "-X", "faulthandler", "-c", script, *map(str, args)],
        env=environment, capture_output=True, text=True, timeout=120,  # [s]
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert "Iterator checks passed" in result.stdout
