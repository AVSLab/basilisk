# ISC License
#
# Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
#
# Permission to use, copy, modify, and/or distribute this software for any
# purpose with or without fee is hereby granted, provided that the above
# copyright notice and this permission notice appear in all copies.
#
# THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
# WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
# MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
# ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
# WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
# ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
# OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.

"""Check gravity body subscriptions and ephemerides against independent CSPICE queries."""

import subprocess
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from Basilisk.architecture import astroConstants, bskLogging, messaging
from Basilisk.simulation import albedo, eclipse, simpleAntenna, spiceInterface
from Basilisk.topLevelModules import pyswice
from Basilisk.utilities import SimulationBaseClass, macros, orbitalMotion, planetStates, simHelpers, simIncludeGravBody
from Basilisk.utilities.deprecated import BSKDeprecationWarning
from Basilisk.utilities.supportDataTools import spiceKernels
from Basilisk.utilities.supportDataTools.dataFetcher import DataFile, get_path
from Basilisk.utilities.supportDataTools.spiceKernels import DEFAULT_KERNELS


EPOCH = "2025 June 27, 10:23:0.0 (UTC)"
J2000 = "2000 JAN 01 12:00:00 TDB"
PLANETS = [
    ("Mars", 4, DataFile.EphemerisData.mars_center),
    ("Jupiter", 5, DataFile.EphemerisData.jupiter_center),
    ("Saturn", 6, DataFile.EphemerisData.saturn_center),
    ("Uranus", 7, DataFile.EphemerisData.uranus_center),
    ("Neptune", 8, DataFile.EphemerisData.neptune_center),
]


@pytest.fixture
def factory():
    """Release the interface's kernels even when a check fails."""
    factory = simIncludeGravBody.gravBodyFactory()
    yield factory
    factory.unloadSpiceKernels()


@pytest.fixture(scope="module")
def reference_kernels():
    """Load DE442 and the body orientations for direct pyswice queries."""
    entries = (DataFile.EphemerisData.de442, DataFile.EphemerisData.pck00010)
    kernels = [str(get_path(entry)) for entry in entries]
    for kernel in kernels:
        pyswice.furnsh_c(kernel)
    yield
    for kernel in kernels:
        pyswice.unload_c(kernel)


def _run_spice(spice):
    """Run a scheduled SPICE update after initialization."""
    sim = SimulationBaseClass.SimBaseClass()
    process = sim.CreateNewProcess("process")
    step = macros.sec2nano(1.0)  # [ns]
    process.addTask(sim.CreateNewTask("task", step))
    sim.AddModelToTask("task", spice)
    sim.InitializeSimulation()
    sim.ConfigureStopTime(step)
    sim.ExecuteSimulation()


def _check_state(output, target_id, frame):
    """Compare the geometric state, rotation and rotation rate at the message epoch."""
    msg = output.read()
    state = pyswice.new_doubleArray(6)
    light_time = pyswice.new_doubleArray(1)
    transform = pyswice.new_doubleArray(36)
    try:
        pyswice.spkgeo_c(target_id, msg.J2000Current, "J2000", 0, state, light_time)
        pyswice.sxform_c("J2000", frame, msg.J2000Current, transform)
        expected = np.array([pyswice.doubleArray_getitem(state, i) for i in range(6)]) * 1e3  # [m, m/s]
        xform = np.array([pyswice.doubleArray_getitem(transform, i) for i in range(36)]).reshape(6, 6)
    finally:
        pyswice.delete_doubleArray(state)
        pyswice.delete_doubleArray(light_time)
        pyswice.delete_doubleArray(transform)

    assert msg.computeOrient
    np.testing.assert_allclose(msg.PositionVector, expected[:3], rtol=1e-14)
    np.testing.assert_allclose(msg.VelocityVector, expected[3:], rtol=1e-14)
    np.testing.assert_allclose(msg.J20002Pfix, xform[:3, :3], atol=1e-14, rtol=0.0)  # [-]
    np.testing.assert_allclose(msg.J20002Pfix_dot, xform[3:, :3], atol=1e-16, rtol=0.0)  # [1/s]


def _write_center_spk(path, system_id, offset=120.0, start=-10.0):  # [km, s]
    """Write a moving planet center with known position and velocity."""
    handle = pyswice.new_spiceIntArray(1)
    pyswice.spkopn_c(str(path), "Test ephemeris", 0, handle)
    file_id = pyswice.spiceIntArray_getitem(handle, 0)
    pyswice.delete_spiceIntArray(handle)
    coefficients = pyswice.new_doubleArray(6)
    try:
        # One linear Chebyshev polynomial per axis.
        for i, value in enumerate((offset, 2.0, 0.0, 0.0, 0.0, 0.0)):  # [km]
            pyswice.doubleArray_setitem(coefficients, i, value)
        span = 20.0  # [s]
        pyswice.spkw02_c(
            file_id, system_id * 100 + 99, system_id, "J2000", start, start + span,
            "Test segment", span, 1, 1, coefficients, start,
        )
    finally:
        pyswice.spkcls_c(file_id)
        pyswice.delete_doubleArray(coefficients)


@pytest.fixture
def center_requests(monkeypatch, tmp_path):
    """Replace only center downloads so the normal regression suite works offline."""
    requests = []

    def resolve(entry):
        if entry in DEFAULT_KERNELS:
            return get_path(entry)
        requests.append(entry)
        filename = tmp_path / entry.value
        if not filename.exists():
            system_id = next(system for _, system, kernel in PLANETS if kernel == entry)
            _write_center_spk(filename, system_id)
        return filename

    monkeypatch.setattr(spiceKernels, "get_path", resolve)
    return requests


def _pyswice_kernel_count():
    """Count entries in the Python pool, including repeated loads."""
    count = pyswice.new_spiceIntArray(1)
    try:
        pyswice.ktotal_c("ALL", count)
        return pyswice.spiceIntArray_getitem(count, 0)
    finally:
        pyswice.delete_spiceIntArray(count)


def test_gravitational_parameters():
    """Compare the public constants with NAIF body and system GMs in km³/s²."""
    data = DataFile.EphemerisData
    assert data.gm_de440 in DEFAULT_KERNELS
    assert data.de_403_masses not in DEFAULT_KERNELS
    kernel = str(get_path(data.gm_de440))
    targets = {"SUN": 10, "MERCURY": 199, "VENUS": 299, "MOON": 301}
    systems = ("EARTH", "MARS", "JUPITER", "SATURN", "URANUS", "NEPTUNE", "PLUTO")
    for system_id, planet in enumerate(systems, start=3):
        targets[planet] = system_id * 100 + 99
        targets[planet + "_SYSTEM"] = system_id

    count = pyswice.new_spiceIntArray(1)
    value = pyswice.new_doubleArray(1)
    pyswice.furnsh_c(kernel)
    try:
        for name, target in targets.items():
            pyswice.bodvcd_c(target, "GM", 1, count, value)
            expected = pyswice.doubleArray_getitem(value, 0)
            constant = "MU_" + name
            actual = getattr(astroConstants, constant)
            assert actual == getattr(orbitalMotion, constant)
            # CSPICE and the compiler can round the text kernel's decimals differently.
            assert actual == pytest.approx(expected, rel=2e-15, abs=0.0), constant
    finally:
        pyswice.unload_c(kernel)
        pyswice.delete_spiceIntArray(count)
        pyswice.delete_doubleArray(value)


@pytest.mark.parametrize("name", ["earth", "mars", "jupiter", "saturn", "uranus", "neptune"])
def test_body_and_system_mu(factory, name):
    """Select the mass model at body creation, independently of SPICE setup."""
    planet = factory.createBody(name)
    system = factory.createBody(name + " barycenter")
    constant = "MU_" + name.upper()
    assert planet.mu == getattr(astroConstants, constant) * 1e9  # [m^3/s^2]
    assert system.mu == getattr(astroConstants, constant + "_SYSTEM") * 1e9  # [m^3/s^2]
    assert system.mu > planet.mu


def test_mu_overrides(factory, reference_kernels):
    """Keep explicit and default GMs when the user changes SPICE targets and kernels."""
    earth_system = factory.createBody("earth barycenter")
    jupiter = factory.createJupiter()
    jupiter.mu = 1.25e17  # [m^3/s^2]
    data = DataFile.EphemerisData
    kernels = [data.naif0012, data.pck00010, data.de_403_masses, data.de442]
    spice = factory.createSpiceInterface(
        time=EPOCH, spiceKernelFileNames=kernels, spicePlanetNames=["earth barycenter", "jupiter barycenter"]
    )
    _run_spice(spice)
    _check_state(spice.planetStateOutMsgs[0], 3, "IAU_EARTH")
    _check_state(spice.planetStateOutMsgs[1], 5, "IAU_JUPITER")
    assert factory.spiceKernelFileNames == kernels
    assert spiceInterface.isKernelLoaded(str(get_path(data.de_403_masses).resolve()))
    assert earth_system.mu == astroConstants.MU_EARTH_SYSTEM * 1e9  # [m^3/s^2]
    assert jupiter.mu == 1.25e17  # [m^3/s^2]


@pytest.mark.parametrize("frame", ["J2000", "IAU_EARTH"])
def test_planetary_kernel_override(factory, monkeypatch, tmp_path, frame):
    """The helper and an active factory must use the same explicit solution offline."""
    data = DataFile.EphemerisData
    assert data.de442 in DEFAULT_KERNELS
    assert data.de430 not in DEFAULT_KERNELS
    legacy = tmp_path / data.de430.value
    _write_center_spk(legacy, 3)

    def resolve(entry):
        assert entry not in (data.de442, data.gm_de440)
        return legacy if entry == data.de430 else get_path(entry)

    monkeypatch.setattr(spiceKernels, "get_path", resolve)
    entries = [data.naif0012, data.pck00010, data.de_403_masses, data.de430]
    factory.createEarth()
    spice = factory.createSpiceInterface(time=J2000, spiceKernelFileNames=entries)
    spice.zeroBase = "earth barycenter"
    spice.referenceBase = frame
    spice.Reset(0)
    expected = spice.planetStateOutMsgs[0].read()
    assert spiceInterface.isKernelLoaded(str(legacy.resolve()))
    for override in ({"ephemerisPath": legacy}, {"spiceKernelFileNames": entries}):
        position, velocity = planetStates.planetPositionVelocity(
            "earth", J2000, observer=spice.zeroBase, frame=frame, **override
        )
        np.testing.assert_array_equal(position, expected.PositionVector)
        np.testing.assert_array_equal(velocity, expected.VelocityVector)
    if frame == "J2000":
        np.testing.assert_allclose(expected.PositionVector, [120000.0, 0.0, 0.0])  # [m]
        np.testing.assert_allclose(expected.VelocityVector, [200.0, 0.0, 0.0])  # [m/s]
    factory.unloadSpiceKernels()
    assert not spiceInterface.isKernelLoaded(str(legacy.resolve()))


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("api", ["factory", "helper"])
def test_mixed_planetary_kernels(factory, tmp_path, monkeypatch, reverse, api):
    """Reject both DE solutions before downloading files or modifying either pool."""
    data = DataFile.EphemerisData

    def unexpected_fetch(entry):
        pytest.fail(f"Unexpected support-data request for {entry}")

    monkeypatch.setattr(spiceKernels, "get_path", unexpected_fetch)
    native_count = spiceInterface.countKernelsLoaded()
    python_count = _pyswice_kernel_count()
    for entries in ([data.de430, tmp_path / "DE442.BSP"], [data.de430, data.de442], ["./de430.bsp", "de442.bsp"]):
        if reverse:
            entries.reverse()
        with pytest.raises(ValueError, match="Choose one planetary ephemeris"):
            if api == "factory":
                factory.createSpiceInterface(time=J2000, spiceKernelFileNames=iter(entries))
            else:
                planetStates.planetPositionVelocity("earth", J2000, spiceKernelFileNames=iter(entries))
    assert spiceInterface.countKernelsLoaded() == native_count
    assert _pyswice_kernel_count() == python_count


def test_native_mixed_planetary_kernels(tmp_path):
    """Give direct SPICE callers a single-interface diagnostic and roll back the load."""
    paths = [tmp_path / name for name in ("de430.bsp", "de442.bsp")]
    for path in paths:
        _write_center_spk(path, 3)
    initial_count = spiceInterface.countKernelsLoaded()
    spice = spiceInterface.SpiceInterface(auto_configure_kernels=False)
    spice.addKernelPaths([str(path) for path in paths])
    with pytest.raises(bskLogging.BasiliskError, match="Choose one planetary ephemeris"):
        spice.Reset(0)
    assert spiceInterface.countKernelsLoaded() == initial_count


@pytest.mark.parametrize("first, second", [("de430.bsp", "de442.bsp"), ("de442.bsp", "de430.bsp")])
def test_conflicting_planetary_kernels(factory, tmp_path, first, second):
    """Reject a conflicting live factory without perturbing the active simulation."""
    _write_center_spk(tmp_path / first, 3)
    _write_center_spk(tmp_path / second, 3, 300.0)  # [km]
    files = [DataFile.EphemerisData.naif0012, DataFile.EphemerisData.pck00010]
    factory.createEarth()
    spice = factory.createSpiceInterface(time=J2000, spiceKernelFileNames=[*files, tmp_path / first])
    spice.zeroBase = "earth barycenter"
    other = simIncludeGravBody.gravBodyFactory(["earth"])
    try:
        with pytest.raises(bskLogging.BasiliskError, match="separate processes"):
            other.createSpiceInterface(time=J2000, spiceKernelFileNames=[*files, tmp_path / second])
        spice.Reset(0)
        np.testing.assert_allclose(spice.planetStateOutMsgs[0].read().PositionVector, [120000.0, 0.0, 0.0])  # [m]
        factory.unloadSpiceKernels()
        alternate = other.createSpiceInterface(time=J2000, spiceKernelFileNames=[*files, tmp_path / second])
        alternate.zeroBase = "earth barycenter"
        alternate.Reset(0)
        np.testing.assert_allclose(alternate.planetStateOutMsgs[0].read().PositionVector, [300000.0, 0.0, 0.0])  # [m]
    finally:
        other.unloadSpiceKernels()


@pytest.mark.parametrize("nested", [False, True])
@pytest.mark.parametrize("shared_first", [False, True])
def test_overlapping_mission_spk(factory, tmp_path, monkeypatch, nested, shared_first):
    """Reject overlapping loads in either order without perturbing a running interface."""
    monkeypatch.chdir(tmp_path)
    shared = tmp_path / "planetary.bsp"
    mission = tmp_path / "mission.bsp"
    _write_center_spk(shared, 3)
    _write_center_spk(mission, 3, 340.0)  # [km]
    if nested:
        mission = tmp_path / "mission.tm"
        mission.write_text("KPL/MK\n\\begindata\nKERNELS_TO_LOAD = ( 'mission.bsp' )\n", encoding="ascii")
    files = [DataFile.EphemerisData.naif0012, DataFile.EphemerisData.pck00010]
    factory.createEarth()
    first = factory.createSpiceInterface(time=J2000, spiceKernelFileNames=[*files, shared])
    first.zeroBase = "earth barycenter"
    first.Reset(0)
    initial_count = spiceInterface.countKernelsLoaded()
    other = simIncludeGravBody.gravBodyFactory(["earth"])
    order = [shared, mission] if shared_first else [mission, shared]
    with pytest.raises(bskLogging.BasiliskError, match="target 399"):
        other.createSpiceInterface(time=J2000, spiceKernelFileNames=[*files, *order])
    assert spiceInterface.countKernelsLoaded() == initial_count
    first.UpdateState(macros.sec2nano(1.0))  # [ns]
    np.testing.assert_array_equal(first.planetStateOutMsgs[0].read().PositionVector, [120200.0, 0, 0])  # [m]

    # In isolation both orders are valid. A new interface must also check
    # conflicts when its requested path is already cached.
    factory.unloadSpiceKernels()
    try:
        second = other.createSpiceInterface(time=J2000, spiceKernelFileNames=[*files, *order])
        second.zeroBase = "earth barycenter"
        second.Reset(0)
        expected = 340000.0 if shared_first else 120000.0  # [m]
        np.testing.assert_array_equal(second.planetStateOutMsgs[0].read().PositionVector, [expected, 0, 0])
        with pytest.raises(bskLogging.BasiliskError, match="target 399"):
            factory.createSpiceInterface(time=J2000, spiceKernelFileNames=[*files, shared])
    finally:
        other.unloadSpiceKernels()


def test_disjoint_spk_intervals(factory, tmp_path):
    """Independent SPKs may cover the same body during distinct mission phases."""
    first, later = tmp_path / "first.bsp", tmp_path / "later.bsp"
    _write_center_spk(first, 42)
    _write_center_spk(later, 42, start=11.0)  # [s]
    factory.createSpiceInterface(time=J2000, spiceKernelFileNames=[first])
    other = simIncludeGravBody.gravBodyFactory()
    try:
        other.createSpiceInterface(time=J2000, spiceKernelFileNames=[later])
        assert spiceInterface.isKernelLoaded(str(later.resolve()))
    finally:
        other.unloadSpiceKernels()


def test_native_conflict_rollback(factory, tmp_path):
    """Roll back a failed native load while retaining manual and other interface kernels."""
    active, manual, new, conflict = [tmp_path / f"{name}.bsp" for name in ("active", "manual", "new", "conflict")]
    for filename, system in ((active, 42), (manual, 43), (new, 44), (conflict, 42)):
        _write_center_spk(filename, system)
    factory.createSpiceInterface(time=J2000, spiceKernelFileNames=[active])
    other = spiceInterface.SpiceInterface(auto_configure_kernels=False)
    assert other.loadSpiceKernel(manual.name, str(tmp_path.resolve())) == 0
    count = spiceInterface.countKernelsLoaded()
    other.addKernelPaths([str(path.resolve()) for path in (manual, new, conflict)])
    with pytest.raises(bskLogging.BasiliskError, match="target 4299"):
        other.Reset(0)
    assert spiceInterface.countKernelsLoaded() == count
    assert spiceInterface.isKernelLoaded(str(manual.resolve()))
    assert spiceInterface.isKernelLoaded(str(active.resolve()))
    assert not spiceInterface.isKernelLoaded(str(new.resolve()))


def test_supplemental_spk(monkeypatch, tmp_path):
    """Resolve a legacy single-SPK query without changing an explicit kernel list."""
    base, satellite = tmp_path / "base.bsp", tmp_path / "satellite.bsp"
    _write_center_spk(base, 42)
    _write_center_spk(satellite, 4299, 340.0)  # [km]
    requests = []

    def resolve(entry):
        if entry == spiceKernels.DEFAULT_PLANETARY_KERNEL:
            requests.append(entry)
            return base
        return get_path(entry)

    monkeypatch.setattr(spiceKernels, "get_path", resolve)
    count = _pyswice_kernel_count()
    position, _ = planetStates.planetPositionVelocity("429999", J2000, satellite, observer="4299")
    np.testing.assert_array_equal(position, [340000.0, 0, 0])  # [m]
    assert not requests
    with pytest.raises(bskLogging.BasiliskError, match="SPKINSUFFDATA"):
        planetStates.planetPositionVelocity(
            "429999", J2000, observer="42", spiceKernelFileNames=[DataFile.EphemerisData.naif0012, satellite]
        )
    assert not requests
    position, velocity = planetStates.planetPositionVelocity("429999", J2000, satellite, observer="42")
    np.testing.assert_array_equal(position, [460000.0, 0, 0])  # [m]
    np.testing.assert_array_equal(velocity, [400.0, 0, 0])  # [m/s]
    assert requests == [spiceKernels.DEFAULT_PLANETARY_KERNEL]
    assert _pyswice_kernel_count() == count


def test_planet_state_kernel_priority(monkeypatch, tmp_path):
    """Honor custom order and restore a previously furnished mission SPK after each query."""
    first, second = tmp_path / "first.bsp", tmp_path / "second.bsp"
    _write_center_spk(first, 42)
    _write_center_spk(second, 42, 300.0)  # [km]
    leap_seconds = get_path(DataFile.EphemerisData.naif0012)
    initial_count = _pyswice_kernel_count()
    pyswice.furnsh_c(str(first))
    try:
        def unexpected_fetch(entry):
            pytest.fail(f"Unexpected support-data request for {entry}")

        monkeypatch.setattr(spiceKernels, "get_path", unexpected_fetch)
        cases = [([first, second], 300000.0), ([first, second, first], 120000.0), ([], 120000.0)]  # [m]
        for files, expected in cases:
            position, _ = planetStates.planetPositionVelocity(
                "4299", J2000, observer="42", spiceKernelFileNames=[leap_seconds, *files]
            )
            np.testing.assert_allclose(position, [expected, 0.0, 0.0])
            assert _pyswice_kernel_count() == initial_count + 1
        with pytest.raises(ValueError, match="either"):
            planetStates.planetPositionVelocity("4299", J2000, first, spiceKernelFileNames=[leap_seconds])
        with pytest.raises(bskLogging.BasiliskError, match="NOSUCHFILE"):
            planetStates.planetPositionVelocity(
                "4299", J2000, spiceKernelFileNames=[leap_seconds, second, tmp_path / "missing.bsp"]
            )
        assert _pyswice_kernel_count() == initial_count + 1
    finally:
        pyswice.unload_c(str(first))
    assert _pyswice_kernel_count() == initial_count


def test_planet_state_legacy_path(tmp_path):
    """A PCK or its directory must still work with a caller-furnished mission kernel."""
    kernel = tmp_path / "mission.bsp"
    _write_center_spk(kernel, 42)
    pck = get_path(DataFile.EphemerisData.pck00010)
    pyswice.furnsh_c(str(kernel))
    try:
        for path in (pck, pck.parent):
            position, velocity = planetStates.planetPositionVelocity("4299", J2000, path, observer="42")
            np.testing.assert_allclose(position, [120000.0, 0.0, 0.0])  # [m]
            np.testing.assert_allclose(velocity, [200.0, 0.0, 0.0])  # [m/s]
    finally:
        pyswice.unload_c(str(kernel))


def test_native_planetary_kernel(tmp_path):
    """The native directory loader must select DE442 and the same GM kernel as Python."""
    for entry in DEFAULT_KERNELS:
        if entry != DataFile.EphemerisData.de442:
            (tmp_path / entry.value).write_bytes(get_path(entry).read_bytes())
    kernel = tmp_path / "de442.bsp"
    _write_center_spk(kernel, 6)
    spice = spiceInterface.SpiceInterface(auto_configure_kernels=False)
    spice.SPICEDataPath = str(tmp_path.resolve())
    spice.UTCCalInit = J2000
    spice.addPlanetNames(["saturn"])
    spice.zeroBase = "saturn barycenter"
    spice.Reset(0)
    assert spiceInterface.isKernelLoaded(str(kernel.resolve()))
    assert spiceInterface.isKernelLoaded(str((tmp_path / "gm_de440.tpc").resolve()))
    np.testing.assert_allclose(spice.planetStateOutMsgs[0].read().PositionVector, [120000.0, 0.0, 0.0])  # [m]


def test_planet_state_helper(factory, center_requests):
    """Initial conditions and dynamics must agree when the observer also needs a center SPK."""
    factory.createMars()
    spice = factory.createSpiceInterface(time=J2000, spicePlanetNames=["mars", "saturn"])
    spice.zeroBase = "saturn"
    spice.Reset(0)
    state = spice.planetStateOutMsgs[0].read()
    center_requests.clear()
    position, velocity = planetStates.planetPositionVelocity("MARS", J2000, observer="SATURN")
    assert center_requests == [DataFile.EphemerisData.mars_center, DataFile.EphemerisData.saturn_center]
    np.testing.assert_array_equal(position, state.PositionVector)
    np.testing.assert_array_equal(velocity, state.VelocityVector)


def test_planet_state_helper_coverage(center_requests):
    """A missing epoch must leave the process and the Python kernel pool usable."""
    initial_count = _pyswice_kernel_count()
    with pytest.raises(bskLogging.BasiliskError, match="SPKINSUFFDATA") as error:
        planetStates.planetPositionVelocity("mars", EPOCH)
    assert "mars" in str(error.value)
    assert _pyswice_kernel_count() == initial_count
    position, velocity = planetStates.planetPositionVelocity("mars", J2000, observer="mars barycenter")
    np.testing.assert_allclose(position, [120000.0, 0.0, 0.0])  # [m]
    np.testing.assert_allclose(velocity, [200.0, 0.0, 0.0])  # [m/s]
    assert _pyswice_kernel_count() == initial_count


@pytest.mark.parametrize("planet, system_id, entry", PLANETS)
def test_planet_center(factory, center_requests, planet, system_id, entry):
    """Select only the requested planet, including its velocity relative to the barycenter."""
    body = getattr(factory, "create" + planet)()
    assert not center_requests
    name = planet.lower()
    spice = factory.createSpiceInterface(time=J2000)
    assert center_requests == [entry]
    assert factory.gravBodies[name] is body
    assert body.planetName == name + "_planet_data"
    assert factory.spicePlanetNames == [name]
    assert list(spice.planetFrames) == ["IAU_" + name]
    assert body.planetBodyInMsg.isSubscribedTo(spice.planetStateOutMsgs[0])
    spice.zeroBase = str(system_id)
    _run_spice(spice)
    msg = spice.planetStateOutMsgs[0].read()
    assert msg.PlanetName == name
    assert msg.computeOrient
    np.testing.assert_allclose(msg.PositionVector, [120200.0, 0.0, 0.0])  # [m]
    np.testing.assert_allclose(msg.VelocityVector, [200.0, 0.0, 0.0])  # [m/s]


@pytest.mark.parametrize("planet, system_id, entry", PLANETS)
def test_explicit_barycenter(factory, center_requests, reference_kernels, planet, system_id, entry):
    """An explicit target override keeps the IAU frame and needs only DE442 for translation."""
    body = getattr(factory, "create" + planet)()
    target = planet.lower() + " barycenter"
    spice = factory.createSpiceInterface(time=EPOCH, spicePlanetNames=[target])
    assert factory.gravBodies[planet.lower()] is body
    assert body.mu == getattr(astroConstants, "MU_" + planet.upper()) * 1e9  # [m^3/s^2]
    assert entry not in factory.spiceKernelFileNames
    assert not center_requests
    assert body.planetBodyInMsg.isSubscribedTo(spice.planetStateOutMsgs[0])
    _run_spice(spice)
    assert spice.planetStateOutMsgs[0].read().PlanetName == target
    _check_state(spice.planetStateOutMsgs[0], system_id, "IAU_" + planet.upper())


def test_legacy_mars_barycenter(factory, center_requests):
    """Preserve legacy Mars scripts while guiding callers to the simpler API."""
    with pytest.warns(BSKDeprecationWarning, match="createMars"):
        mars = factory.createMarsBarycenter()
    assert factory.gravBodies["mars barycenter"] is mars
    factory.createSpiceInterface(time=EPOCH)
    assert not center_requests


def test_mixed_body_order(factory, reference_kernels, center_requests):
    """Keep custom, repeated and filtered bodies aligned with their frames and outputs."""
    factory.createSun()
    factory.createBody("neptune barycenter")
    factory.createCustomGravObject("moon", mu=4.9e12)  # [m^3/s^2]
    factory.createBodies("earth", "neptune barycenter", "saturn_barycenter", "jupiter barycenter")
    del factory.gravBodies["sun"]
    spice = factory.createSpiceInterface(time=EPOCH)
    expected = [
        ("neptune barycenter", 8, "IAU_NEPTUNE"),
        ("moon", 301, "IAU_MOON"),
        ("earth", 399, "IAU_EARTH"),
        ("saturn barycenter", 6, "IAU_SATURN"),
        ("jupiter barycenter", 5, "IAU_JUPITER"),
    ]
    assert not center_requests
    assert factory.spicePlanetNames == [row[0] for row in expected]
    assert len(spice.planetStateOutMsgs) == len(expected)
    _run_spice(spice)
    for index, (target, target_id, frame) in enumerate(expected):
        output = spice.planetStateOutMsgs[index]
        assert factory.gravBodies[target].planetBodyInMsg.isSubscribedTo(output)
        assert output.read().PlanetName == target
        _check_state(output, target_id, frame)


def test_target_override_and_reuse(factory, center_requests, reference_kernels):
    """Resolve the final names once per planet and keep overrides local to this interface."""
    factory.createUranus()
    factory.spicePlanetFrames[0] = "J2000"
    first = factory.createSpiceInterface(
        time=J2000, spicePlanetNames=["Saturn", "699", "sun"],
        spicePlanetFrames=["IAU_MARS", "J2000", "IAU_SUN"],
    )
    assert center_requests == [DataFile.EphemerisData.saturn_center]
    _run_spice(first)
    one, two, sun = first.planetStateOutMsgs
    np.testing.assert_array_equal(one.read().PositionVector, two.read().PositionVector)
    _check_state(sun, 10, "IAU_SUN")

    second = factory.createSpiceInterface(time=EPOCH, spicePlanetNames=["uranus barycenter"])
    assert center_requests == [DataFile.EphemerisData.saturn_center]
    assert factory.spiceKernelFileNames == list(DEFAULT_KERNELS)
    _run_spice(second)
    _check_state(second.planetStateOutMsgs[0], 7, "J2000")


@pytest.mark.parametrize("frames", [None, ["J2000"]])
def test_extra_target_frames(factory, center_requests, reference_kernels, frames):
    """Supply the planet's IAU frame for numeric and barycenter outputs without a frame."""
    factory.createEarth()
    factory.createJupiter()
    spice = factory.createSpiceInterface(
        time=J2000,
        spicePlanetNames=["earth", "jupiter barycenter", "699", "saturn barycenter", "7", "earth barycenter", "399"],
        spicePlanetFrames=frames,
    )
    assert center_requests == [DataFile.EphemerisData.saturn_center]
    _run_spice(spice)
    earth, jupiter, saturn, system, uranus, earth_system, earth_center = spice.planetStateOutMsgs
    _check_state(earth, 399, "J2000" if frames else "IAU_EARTH")
    _check_state(jupiter, 5, "IAU_JUPITER")
    _check_state(system, 6, "IAU_SATURN")
    _check_state(uranus, 7, "IAU_URANUS")
    _check_state(earth_system, 3, "IAU_EARTH")
    _check_state(earth_center, 399, "IAU_EARTH")
    assert saturn.read().computeOrient
    np.testing.assert_array_equal(saturn.read().J20002Pfix, system.read().J20002Pfix)
    np.testing.assert_array_equal(saturn.read().J20002Pfix_dot, system.read().J20002Pfix_dot)


def test_translation_only_targets(factory):
    """An explicit SPK and leap seconds suffice for translation without a PCK."""
    data = DataFile.EphemerisData
    factory.createEarth()
    targets = ["earth", "earth barycenter", "3", "399"]
    spice = factory.createSpiceInterface(
        time=J2000, spicePlanetNames=targets, spiceKernelFileNames=[data.naif0012, data.de442]
    )
    spice.setPlanetOrientationDisabled("earth")
    _run_spice(spice)
    earth, system, numeric_system, numeric_earth = [msg.read() for msg in spice.planetStateOutMsgs]
    for name in targets:
        positions, orientations = spice.getPlanetSpiceQueryCount(name)
        assert positions > 0 and orientations == 0
    for named, numeric in [(earth, numeric_earth), (system, numeric_system)]:
        np.testing.assert_array_equal(named.PositionVector, numeric.PositionVector)
        np.testing.assert_array_equal(named.VelocityVector, numeric.VelocityVector)
        assert not numeric.computeOrient
    assert not np.array_equal(earth.PositionVector, system.PositionVector)


def test_custom_mass_kernel_and_frames(factory, tmp_path, reference_kernels):
    """Explicit paths and extra target frames take precedence over the registered defaults."""
    data = DataFile.EphemerisData
    custom = tmp_path / data.gm_de440.value
    custom.write_bytes(get_path(data.de_403_masses).read_bytes())
    earth = factory.createEarth()
    earth.mu = 3.98e14  # [m^3/s^2]
    spice = factory.createSpiceInterface(
        time=J2000,
        spiceKernelFileNames=[data.naif0012, data.pck00010, custom, data.de442],
        spicePlanetNames=["earth", "3"],
        spicePlanetFrames=["J2000", "IAU_EARTH"],
    )
    _run_spice(spice)
    assert spiceInterface.isKernelLoaded(str(custom.resolve()))
    assert earth.mu == 3.98e14  # [m^3/s^2]
    _check_state(spice.planetStateOutMsgs[0], 399, "J2000")
    _check_state(spice.planetStateOutMsgs[1], 3, "IAU_EARTH")


def test_preconfigured_mission_kernel(factory, tmp_path):
    """Preserve files added before the first call without reusing stale entries."""
    kernel = tmp_path / "mission.bsp"
    _write_center_spk(kernel, 42)
    factory.spiceKernelFileNames.append(kernel)
    factory.createSpiceInterface(time=J2000)
    assert spiceInterface.isKernelLoaded(str(kernel.resolve()))
    factory.unloadSpiceKernels()
    factory.createSpiceInterface(time=J2000)
    assert not spiceInterface.isKernelLoaded(str(kernel.resolve()))


@pytest.mark.parametrize("filename", ["custom.bsp", DataFile.EphemerisData.saturn_center.value])
def test_explicit_kernel_list(factory, center_requests, tmp_path, monkeypatch, filename):
    """Honor custom kernels, preserve load order and unload by the actual file path."""
    kernel = tmp_path / filename
    _write_center_spk(kernel, 6)
    other = tmp_path / "other"
    other.mkdir()
    _write_center_spk(other / kernel.name, 6, 340.0)  # [km]
    monkeypatch.chdir(other)
    factory.createSaturn()
    spice = factory.createSpiceInterface(
        path=tmp_path, time=J2000, spiceKernelFileNames=(*DEFAULT_KERNELS, kernel.name),
    )
    assert not center_requests
    spice.zeroBase = "saturn barycenter"
    _run_spice(spice)
    msg = spice.planetStateOutMsgs[0].read()
    np.testing.assert_allclose(msg.PositionVector, [120200.0, 0.0, 0.0])  # [m]
    position, _ = planetStates.planetPositionVelocity(
        "saturn", J2000, observer=spice.zeroBase, spiceKernelFileNames=factory.spiceKernelFileNames
    )
    np.testing.assert_array_equal(position, [120000.0, 0, 0])  # [m]
    assert kernel.resolve() in factory.spiceKernelFileNames
    assert spiceInterface.isKernelLoaded(str(kernel.resolve()))
    factory.unloadSpiceKernels()
    assert not spiceInterface.isKernelLoaded(str(kernel.resolve()))


@pytest.fixture
def kernel_cache(tmp_path, monkeypatch):
    """Isolate the cache used for unregistered kernel filenames."""
    cache = tmp_path / "cache"
    monkeypatch.setattr(spiceKernels, "POOCH", SimpleNamespace(abspath=cache))
    return cache / "supportData" / "EphemerisData"


def test_bare_kernel_name(kernel_cache, tmp_path, monkeypatch):
    """A bare filename may use the cache, with a local file taking precedence."""
    monkeypatch.chdir(tmp_path)
    kernel_cache.mkdir(parents=True)
    name = "custom.bsp"
    for directory, expected in ((kernel_cache, 120.0), (tmp_path, 340.0)):  # [km]
        _write_center_spk(directory / name, 3, expected)
        position, _ = planetStates.planetPositionVelocity("earth", J2000, name, observer="earth barycenter")
        np.testing.assert_array_equal(position, [expected * 1e3, 0.0, 0.0])  # [m]


@pytest.mark.parametrize("filename", ["solution/custom.bsp", "./custom.bsp"])
@pytest.mark.parametrize("api", ["factory", "helper", "legacy"])
def test_missing_relative_kernel(factory, kernel_cache, tmp_path, monkeypatch, filename, api):
    """A missing relative path must not select another solution from the cache."""
    cached = kernel_cache / filename
    cached.parent.mkdir(parents=True)
    _write_center_spk(cached, 3)

    files = [DataFile.EphemerisData.naif0012, filename]
    if api == "factory":
        factory.createEarth()
        with pytest.raises(RuntimeError, match=r"custom\.bsp"):
            factory.createSpiceInterface(path=tmp_path, time=J2000, spiceKernelFileNames=files)
    else:
        monkeypatch.chdir(tmp_path)
        override = {"ephemerisPath": filename} if api == "legacy" else {"spiceKernelFileNames": files}
        with pytest.raises(bskLogging.BasiliskError, match="NOSUCHFILE"):
            planetStates.planetPositionVelocity("earth", J2000, observer="earth barycenter", **override)


def test_local_epoch_kernel(factory, monkeypatch, tmp_path):
    """Use the caller's leap-second file for the epoch without a separate download."""
    leap_seconds = DataFile.EphemerisData.naif0012
    local = tmp_path / "mission.tls"
    local.write_bytes(get_path(leap_seconds).read_bytes())
    kernels = [local if entry == leap_seconds else get_path(entry) for entry in DEFAULT_KERNELS]

    def unexpected_fetch(entry):
        pytest.fail(f"Unexpected support-data request for {entry}")

    monkeypatch.setattr(spiceKernels, "get_path", unexpected_fetch)
    monkeypatch.setattr(simHelpers, "get_path", unexpected_fetch)
    factory.createEarth()
    spice = factory.createSpiceInterface(time=EPOCH, spiceKernelFileNames=kernels, epochInMsg=True)
    spice.Reset(0)
    epoch = factory.epochMsg.read()
    assert (epoch.year, epoch.month, epoch.day, epoch.hours, epoch.minutes) == (2025, 6, 27, 10, 23)  # [UTC]
    assert spice.planetStateOutMsgs[0].read().computeOrient


def test_meta_kernel_epoch(factory, tmp_path, monkeypatch):
    """A leap-second table inside a meta-kernel must govern both time conversions."""
    monkeypatch.chdir(tmp_path)
    data = DataFile.EphemerisData
    text = get_path(data.naif0012).read_text(encoding="ascii")
    # Add one synthetic leap second after the last entry in NAIF0012.
    previous = "37,   @2017-JAN-1"
    assert previous in text
    (tmp_path / "custom.tls").write_text(text.replace(previous, previous + "\n 38, @2024-JAN-1"), encoding="ascii")
    meta = tmp_path / "time.tm"
    meta.write_text("KPL/MK\n\\begindata\nKERNELS_TO_LOAD = ( 'custom.tls' )\n", encoding="ascii")
    files = [meta, get_path(data.pck00010), get_path(data.de442)]

    def unexpected_fetch(entry):
        pytest.fail(f"Unexpected support-data request for {entry}")

    monkeypatch.setattr(simHelpers, "get_path", unexpected_fetch)
    monkeypatch.setattr(spiceKernels, "get_path", unexpected_fetch)
    factory.createEarth()
    epochs = []
    for use_msg in (False, True):
        spice = factory.createSpiceInterface(
            time="2025 JUN 27 10:23:00 TDB", spiceKernelFileNames=files, epochInMsg=use_msg
        )
        spice.Reset(0)
        epochs.append(spice.J2000Current)
        factory.unloadSpiceKernels()
    assert abs(epochs[0] - epochs[1]) < 1e-6  # [s] UTC message precision


def test_invalid_epoch_recovery(tmp_path):
    """Check process survival and kernel cleanup in initially empty SPICE pools."""
    bad = tmp_path / "incomplete.tls"
    bad.write_text("KPL/LSK\n\\begindata\nTEST = 123\n\\begintext\n", encoding="ascii")
    script = """
import sys
from Basilisk.architecture.bskLogging import BasiliskError
from Basilisk.simulation import spiceInterface
from Basilisk.utilities import simHelpers, simIncludeGravBody

factory = simIncludeGravBody.gravBodyFactory()
bad, good = sys.argv[1:]
valid = "2025 JUN 27 10:23:00 UTC"
for time, kernel, expected in [(valid, bad, "NOLEAPSECONDS"), ("bad date", good, "UNPARSEDTIME")]:
    for create in (
        lambda: simHelpers.timeStringToGregorianUTCMsg(time, leapSecondKernel=kernel),
        lambda: factory.createSpiceInterface(time=time, spiceKernelFileNames=[kernel], epochInMsg=True),
    ):
        try:
            create()
        except BasiliskError as error:
            assert expected in str(error), error
        else:
            raise AssertionError("Invalid epoch accepted")
        assert spiceInterface.countKernelsLoaded() == 0
assert simHelpers.timeStringToGregorianUTCMsg(valid, leapSecondKernel=good).read().year == 2025
factory.createSpiceInterface(time=valid, spiceKernelFileNames=[good], epochInMsg=True)
assert factory.epochMsg.read().year == 2025
factory.unloadSpiceKernels()
print("recovered")
"""
    good = get_path(DataFile.EphemerisData.naif0012)
    result = subprocess.run([sys.executable, "-c", script, bad, good], capture_output=True, text=True)
    assert result.returncode == 0 and "recovered" in result.stdout, result.stdout + result.stderr


def test_shared_ephemerides(factory, center_requests, reference_kernels):
    """The center SPKs must leave an already running simulation's Sun state untouched."""
    factory.createSun()
    first = factory.createSpiceInterface(time=J2000)
    first.Reset(0)
    other = simIncludeGravBody.gravBodyFactory(["mars", "jupiter"])
    try:
        second = other.createSpiceInterface(time=J2000)
        second.Reset(0)
        assert center_requests == [DataFile.EphemerisData.mars_center, DataFile.EphemerisData.jupiter_center]
        first.UpdateState(macros.sec2nano(1.0))  # [ns]
        _check_state(first.planetStateOutMsgs[0], 10, "IAU_SUN")
    finally:
        other.unloadSpiceKernels()


def test_replay_kernels_and_frames(factory, center_requests):
    """A second interface retains the center and extra attitude after the first unloads."""
    factory.createJupiter()
    first = factory.createSpiceInterface(time=J2000, spicePlanetNames=["jupiter", "3"])
    first.Reset(0)
    expected = [msg.read() for msg in first.planetStateOutMsgs]
    other = simIncludeGravBody.gravBodyFactory(["jupiter"])
    try:
        replay = other.createSpiceInterface(
            time=J2000,
            spicePlanetNames=factory.spicePlanetNames,
            spiceKernelFileNames=factory.spiceKernelFileNames,
            spicePlanetFrames=list(first.planetFrames),
        )
        factory.unloadSpiceKernels()
        replay.Reset(0)
        for output, original in zip(replay.planetStateOutMsgs, expected):
            actual = output.read()
            assert actual.computeOrient
            np.testing.assert_array_equal(actual.PositionVector, original.PositionVector)
            np.testing.assert_array_equal(actual.VelocityVector, original.VelocityVector)
            np.testing.assert_array_equal(actual.J20002Pfix, original.J20002Pfix)
            np.testing.assert_array_equal(actual.J20002Pfix_dot, original.J20002Pfix_dot)
    finally:
        other.unloadSpiceKernels()


def test_missing_coverage(factory, center_requests):
    """Exhausting an SPK must raise a recoverable error without substituting a barycenter."""
    factory.createNeptune()
    spice = factory.createSpiceInterface(time=J2000)
    spice.Reset(0)
    with pytest.raises(bskLogging.BasiliskError, match="neptune.*SPKINSUFFDATA"):
        spice.UpdateState(macros.sec2nano(11.0))  # [ns]
    spice.Reset(0)
    assert spice.planetStateOutMsgs[0].read().PlanetName == "neptune"


def test_center_download_failure(factory, monkeypatch):
    """An unavailable center must not silently substitute a system barycenter."""
    def unavailable(entry):
        if entry == DataFile.EphemerisData.saturn_center:
            raise FileNotFoundError(entry.value)
        return get_path(entry)

    monkeypatch.setattr(spiceKernels, "get_path", unavailable)
    factory.createSaturn()
    with pytest.raises(FileNotFoundError, match="bsk-sat480-699"):
        factory.createSpiceInterface(time=J2000)
    assert factory.spiceObject is None


def test_kernel_load_failure(factory, tmp_path):
    """A failed custom load releases earlier files even while the exception is retained."""
    custom = tmp_path / "custom.bsp"
    _write_center_spk(custom, 6)
    factory.createSaturn()
    with pytest.raises(RuntimeError, match="missing.bsp") as error:
        factory.createSpiceInterface(
            time=J2000, spiceKernelFileNames=[custom, tmp_path / "missing.bsp"]
        )
    assert str(tmp_path.resolve()) in str(error.value)
    assert not spiceInterface.isKernelLoaded(str(custom.resolve()))


def test_partial_meta_kernel_failure(factory, monkeypatch, tmp_path):
    """Undo partial loads in both pools without removing a caller's existing kernel."""
    monkeypatch.chdir(tmp_path)
    mission = tmp_path / "mission.bsp"
    _write_center_spk(mission, 42)
    meta = tmp_path / "broken.tm"
    meta.write_text(
        "KPL/MK\n\\begindata\nKERNELS_TO_LOAD = ( 'mission.bsp', 'missing.bsp' )\n\\begintext\n",
        encoding="ascii",
    )
    factory.createSpiceInterface(time=J2000, spiceKernelFileNames=[mission])
    pyswice.furnsh_c(str(mission))
    try:
        native_count = spiceInterface.countKernelsLoaded()
        python_count = _pyswice_kernel_count()
        with pytest.raises(bskLogging.BasiliskError, match="NOSUCHFILE"):
            planetStates.planetPositionVelocity("4299", J2000, spiceKernelFileNames=[meta])
        assert _pyswice_kernel_count() == python_count
        with pytest.raises(RuntimeError, match="broken.tm"):
            factory.createSpiceInterface(time=J2000, spiceKernelFileNames=[meta])
        assert spiceInterface.countKernelsLoaded() == native_count
        assert spiceInterface.isKernelLoaded(str(mission.resolve()))
        position, _ = planetStates.planetPositionVelocity(
            "4299", J2000, observer="42", spiceKernelFileNames=[DataFile.EphemerisData.naif0012]
        )
        np.testing.assert_allclose(position, [120000.0, 0.0, 0.0])  # [m]
    finally:
        pyswice.unload_c(str(mission))


def _environment_models(planet, sun):
    """Connect the three physical models to the same SPICE output and spacecraft."""
    position = np.array(planet.read().PositionVector)
    direction = position - sun.read().PositionVector
    direction /= np.linalg.norm(direction)
    state = messaging.SCStatesMsgPayload()
    distance = 2.0e8  # [m]
    state.r_BN_N = position + distance * direction
    sc_msg = messaging.SCStatesMsg().write(state)
    shadow = eclipse.Eclipse()
    shadow.sunInMsg.subscribeTo(sun)
    shadow.addPlanetToModel(planet)
    shadow.addSpacecraftToModel(sc_msg)

    reflected = albedo.Albedo()
    reflected.sunPositionInMsg.subscribeTo(sun)
    reflected.spacecraftStateInMsg.subscribeTo(sc_msg)
    fov = 1.0  # [rad]
    reflected.addInstrumentConfig(fov, -direction, np.zeros(3))
    reflected.addPlanetandAlbedoAverageModel(planet)

    antenna = simpleAntenna.SimpleAntenna()
    antenna.setAntennaName("test")
    antenna.setAntennaFrequency(2.2e9)  # [Hz]
    antenna.setAntennaBandwidth(5.0e6)  # [Hz]
    antenna.setAntennaDirectivity_dB(20.0)  # [dB]
    antenna.setAntennaHpbwRatio(1.0)  # [-]
    antenna.setAntennaP_Tx(100.0)  # [W]
    antenna.setAntennaP_Rx(10.0)  # [W]
    antenna.setAntennaEquivalentNoiseTemp(50.0)  # [K]
    antenna.setAntennaRadEfficiency(0.6)  # [-]
    antenna.scStateInMsg.subscribeTo(sc_msg)
    antenna.sunInMsg.subscribeTo(sun)
    antenna.addPlanetToModel(planet)
    return shadow, reflected, antenna, sc_msg


def _check_environment_models(planet, sun, name):
    """Verify the physical models and keep the input message alive through the updates."""
    shadow, reflected, antenna, sc_msg = _environment_models(planet, sun)
    recorder = shadow.eclipseOutMsgs[0].recorder()
    for model in (shadow, reflected, antenna):
        model.Reset(0)
        model.UpdateState(0)
    recorder.UpdateState(0)
    assert recorder.illuminationFactor[0] == 0.0  # [-]
    assert reflected.getAlbedoAverage(planet.read().PlanetName) == reflected.getAlbedoAverage(name)
    assert antenna.antennaOutMsg.read().P_N > 0.0  # [W]


@pytest.mark.parametrize("name", ["jupiter", "saturn", "uranus", "neptune"])
@pytest.mark.parametrize("suffix", ["", " barycenter"])
def test_environment_models(factory, center_requests, name, suffix):
    """Preserve both forms of the giant-planet names for existing simulations."""
    factory.createBodies(name + suffix, "sun")
    spice = factory.createSpiceInterface(time=J2000)
    spice.Reset(0)
    planet, sun = spice.planetStateOutMsgs
    _check_environment_models(planet, sun, name)


@pytest.mark.parametrize("target", ["earth barycenter", "3"])
def test_earth_system_environment_models(factory, target):
    """Use a separate Earth center for physical models without duplicating gravity."""
    system = factory.createBody("earth barycenter")
    factory.createSun()
    spice = factory.createSpiceInterface(time=J2000, spicePlanetNames=[target, "sun", "earth"])
    spice.Reset(0)
    barycenter, sun, earth = spice.planetStateOutMsgs
    assert system.planetBodyInMsg.isSubscribedTo(barycenter)
    assert system.mu == astroConstants.MU_EARTH_SYSTEM * 1e9  # [m^3/s^2]
    assert "earth" not in factory.gravBodies
    _check_environment_models(earth, sun, "earth")

    shadow, reflected, antenna, sc_msg = _environment_models(barycenter, sun)
    for model in (shadow, reflected, antenna):
        with pytest.raises(bskLogging.BasiliskError, match="Use 'earth'"):
            model.Reset(0)
            model.UpdateState(0)
    with pytest.raises(bskLogging.BasiliskError, match="Use 'earth'"):
        reflected.getAlbedoAverage(target)
