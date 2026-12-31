# ISC License
#
# Copyright (c) 2023, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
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

"""Create gravity-body descriptors and connect them to Basilisk dynamics.

The usual workflow is to create the bodies first, mark one body as central when
appropriate, and then attach the factory bodies to a dynamics object:

.. code-block:: python

    from Basilisk.utilities import simIncludeGravBody

    gravFactory = simIncludeGravBody.gravBodyFactory()
    earth = gravFactory.createEarth()
    earth.isCentralBody = True
    gravFactory.addBodiesTo(spacecraftObject)

The same ``addBodiesTo()`` call accepts a MuJoCo ``MJScene``. In that case the
factory creates the intermediate ``NBodyGravity`` model and connects every
MuJoCo body as a gravity target.

Call ``createSpiceInterface()`` after creating the gravity bodies. The factory
then connects each body's ephemeris input to the corresponding SPICE output.

.. _planetCenterOrBarycenter:

Choosing a planet center or a system barycenter
-----------------------------------------------

Use the **planet center** for a spacecraft orbiting or flying past a planet.
The named helpers such as ``createSaturn()`` select the planet's position,
velocity and IAU body-fixed frame by default. Use this state for local gravity,
spherical harmonics, eclipse, albedo, magnetic fields and optical navigation.
For example, on 2025 June 27 at 10:23 UTC, Saturn's center was about 291 km
from its system barycenter according to ``sat480.bsp``. Using the barycenter
would shift Saturn's apparent limb and the location of its gravity field.

A **system barycenter** is useful when a distant planet and its moons are
represented by a single point mass at their combined center of mass.
This approximation works best at distances much greater than the orbital
radii of the massive moons. Use ``createBody("saturn barycenter")`` to select
both the system state and its combined gravitational parameter. Adding
Saturn's moons separately in this case would count their mass twice.

For example, a Jupiter orbiter can select Saturn's system barycenter for a
distant perturbation.

.. code-block:: python

    factory = simIncludeGravBody.gravBodyFactory()
    jupiter = factory.createJupiter()
    jupiter.isCentralBody = True
    saturnSystem = factory.createBody("saturn barycenter")
    spice = factory.createSpiceInterface(time="2025 JUN 27 10:23:00 UTC")
    spice.zeroBase = "jupiter"

The factory sets ``body.mu`` in m³/s² at creation. In this example, Jupiter
uses ``MU_JUPITER * 1e9`` and the Saturn system uses ``MU_SATURN_SYSTEM * 1e9``.
``astroConstants`` and ``orbitalMotion`` expose the same constants in km³/s²
from `NAIF's GM kernel <https://naif.jpl.nasa.gov/pub/naif/generic_kernels/pck/gm_de440.tpc>`__.
The factory supports system barycenters for Earth, Mars, Jupiter, Saturn,
Uranus and Neptune. Pluto also has both constants for use with custom bodies.

Set ``body.mu`` before simulation initialization to use a mission-specific
value. To use the GM from a spherical harmonic coefficient file, set
``body.mu = body.spherHarm.muBody`` after loading the coefficients.
Overriding ``spicePlanetNames`` changes the translation only. Neither the
target list nor a custom SPICE kernel list changes ``body.mu``.

Use ``spicePlanetFrames`` for independent frame overrides. For eclipse,
albedo and antenna models, use lowercase planet names such as ``"saturn"``.
These models need Earth's physical center and reject ``"earth barycenter"``.
To model the Earth-Moon system as one distant mass while using Earth for
these models, append ``"earth"`` to ``spicePlanetNames`` and connect that
extra output to the environment models. This adds no gravity source.

The observer (``zeroBase``) sets the common origin of the output states.
If the observer needs a center kernel and is absent from the gravity bodies,
append its name to ``spicePlanetNames`` when creating the interface. Setting
``zeroBase`` later does not load kernels. An explicit ``spiceKernelFileNames``
list replaces the automatic selection and must cover the targets, observer,
frames and simulation interval.

With default kernels, extra numeric targets and barycenters for Earth, Mars
and the giant planets receive the planet's IAU orientation. With an explicit
kernel list, extra outputs use SPICE frame lookup unless you specify
``spicePlanetFrames``. Set the frame explicitly for a numeric ID or barycenter
if its orientation is required. Gravity bodies retain their configured frames.

To reproduce the attitudes of extra outputs when reusing a kernel list,
save ``list(spice.planetFrames)`` from the original interface and pass it
as ``spicePlanetFrames`` with the same ordered ``spicePlanetNames``.
For example, an extra ``"599"`` output can retain Jupiter's position but
return an identity rotation if you replay only the kernels and targets.

For translation alone, call ``spice.setPlanetOrientationDisabled("earth")``
before initialization, using the exact target name. This skips orientation
queries for that target and supplies an identity matrix and zero rate.

Planet-center kernels
---------------------

DE442 supplies system barycenters for the five planets below. With default
kernels, ``createSpiceInterface()`` downloads and caches one small SPK per
requested center. Each file adds only the planet's state relative to its
system barycenter. Creating gravity bodies alone requires no download.

The small SPKs preserve the original center offsets exactly. The full NAIF
satellite files also contain DE440 or DE442 segments for the Sun, Earth and
system barycenters. Using only the center offsets keeps all planets on the
same planetary ephemeris, regardless of which centers are requested.

When reproducing a mission trajectory, use the same planetary ephemeris as
the trajectory. At 2025 June 27 10:23 UTC the Earth-relative position of
Uranus differs by about 943 km between DE430 and DE442. To switch to DE430,
replace ``de442.bsp`` with ``de430.bsp``. A list containing both is invalid.
To reproduce earlier Earth and Moon states with DE430, pass the same
kernel list to the initial state query and the simulation. When using a
custom directory, pass ``factory.spiceKernelFileNames`` to the query after
creating the interface. It contains absolute paths for custom files.

.. code-block:: python

    from Basilisk.utilities import planetStates, simIncludeGravBody
    from Basilisk.utilities.supportDataTools.dataFetcher import DataFile

    data = DataFile.EphemerisData
    kernels = [data.naif0012, data.pck00010, data.de_403_masses, data.de430]
    epoch = "2025 JUN 27 10:23:00 UTC"
    factory = simIncludeGravBody.gravBodyFactory(["earth", "moon"])
    spice = factory.createSpiceInterface(time=epoch, spiceKernelFileNames=kernels)
    position, velocity = planetStates.planetPositionVelocity(
        "earth", epoch, spiceKernelFileNames=kernels
    )

For a planet center in the table below, add the corresponding entry, such
as ``data.saturn_center``. The helper temporarily loads the listed files in
the ``pyswice`` pool and restores the caller's kernels after the query.
To reproduce a previous gravity model, also set each body's ``mu`` explicitly.

Within one interface, list mission files before the planetary ephemeris
if the planetary ephemeris should take precedence. For example,
``hst_edited.bsp`` also contains Earth and Sun data. Loading DE442 last
keeps Hubble's trajectory and uses DE442 for Earth and the Sun.

Simulation interfaces in one process share a SPICE pool. Give each interface
its complete kernel list, even when another interface already has the files
loaded. For example, a Jupiter query that omits ``data.jupiter_center`` can
succeed until the interface that loaded it calls ``factory.unloadSpiceKernels()``.
Listing the same file on both interfaces keeps it loaded until both release it.

Basilisk rejects distinct SPKs with overlapping coverage of the same target
across interfaces, including SPKs loaded through meta-kernels. Time and
orientation kernels can still change another simulation's epochs or attitudes.
Use consistent kernels or run conflicting solutions in separate processes.

.. list-table:: Approximate first-download sizes and coverage in TDB
   :header-rows: 1

   * - Planet
     - Basilisk SPK
     - Size
     - Start
     - End
   * - Mars
     - ``bsk-mar099s-499.bsp``
     - 15.9 MiB
     - 1995-01-01
     - 2050-01-01
   * - Jupiter
     - ``bsk-jup348-599.bsp``
     - 24.8 MiB
     - 1799-01-16
     - 2199-12-15
   * - Saturn
     - ``bsk-sat480-699.bsp``
     - 7.6 MiB
     - 1950-01-01
     - 2050-01-01
   * - Uranus
     - ``bsk-ura184_part-3-799.bsp``
     - 27.9 MiB
     - 1600-01-04
     - 2399-12-17
   * - Neptune
     - ``bsk-nep097-899.bsp``
     - 9.8 MiB
     - 1600-01-10
     - 2399-12-31

All endpoints are at 00:00 TDB. See the
`NAIF satellite SPK summaries <https://naif.jpl.nasa.gov/pub/naif/generic_kernels/spk/satellites/aa_summaries.txt>`__
for the source solutions. Missing coverage raises an error. The factory
never substitutes a barycenter for a missing center.

**Migration.** ``createJupiter()`` now uses the key ``"jupiter"``. For the
previous key and state use ``createBody("jupiter barycenter")``. The four
giant planets now use center property names such as ``saturn_planet_data``.
The legacy ``createMarsBarycenter()`` helper is deprecated. Use
``createMars()`` for the center or ``createBody("mars barycenter")``
to retain the system state.
"""

import os
from dataclasses import dataclass, replace
from pathlib import Path
from typing import (
    Any,
    Dict,
    Iterable,
    List,
    Optional,
    Protocol,
    Sequence,
    Union,
    overload,
    runtime_checkable,
)

from Basilisk import __path__, hasBuildFeature
from Basilisk.architecture import astroConstants
from Basilisk.architecture import messaging
from Basilisk.simulation import gravityEffector
from Basilisk.simulation import spiceInterface
from Basilisk.simulation.gravityEffector import (
    loadGravFromFile as loadGravFromFile_python,
)
from Basilisk.simulation.gravityEffector import (
    loadPolyFromFile as loadPolyFromFile_python,
)
from Basilisk.utilities import simHelpers

from Basilisk.utilities.deprecated import deprecated, deprecationWarn
from Basilisk.utilities.supportDataTools.dataFetcher import DataFile, POOCH
from Basilisk.utilities.supportDataTools.planetCenterKernels import PLANET_CENTERS
from Basilisk.utilities.supportDataTools.spiceKernels import DEFAULT_KERNELS, planet_center_kernels, resolve_kernels

# Enable ANSI color codes in the Windows terminal.
os.system("")


@dataclass
class BodyData:
    """A class that contains information about a body in the simulation.

    Args:
        identifier (str): The lookup key in the factory's ``gravBodies`` dictionary.
        planetName (str): The name that identifies the body within the simulation.
        displayName (str): The name for the body in the Vizard display.
        modelDictionaryKey (str): Vizard model key name.
        mu (float): Gravitational parameter in m^3/s^2.
        radEquator (float): Equatorial radius of the body in meters.
        spicePlanetFrame (str): The name of the SPICE frame (attitude provider).
        radiusRatio (float, optional): Used to compute ellipticity. It is
            provided for bodies in the basic Vizard body dictionary. Defaults to 1.
    """

    identifier: str
    planetName: str
    displayName: str
    modelDictionaryKey: str
    mu: float
    radEquator: float
    spicePlanetFrame: str
    radiusRatio: float = 1


# ``astroConstants`` stores gravitational parameters in km^3/s^2 and radii in
# km. The multipliers below convert them to the SI units used by the dynamics.
BODY_DATA = {
    "sun": BodyData(
        identifier="sun",
        planetName="sun_planet_data",
        displayName="sun",
        modelDictionaryKey="",
        mu=astroConstants.MU_SUN * 1e9,
        radEquator=astroConstants.REQ_SUN * 1e3,
        spicePlanetFrame="IAU_sun",
    ),
    "mercury": BodyData(
        identifier="mercury",
        planetName="mercury_planet_data",
        displayName="mercury",
        modelDictionaryKey="",
        mu=astroConstants.MU_MERCURY * 1e9,
        radEquator=astroConstants.REQ_MERCURY * 1e3,
        spicePlanetFrame="IAU_mercury",
    ),
    "venus": BodyData(
        identifier="venus",
        planetName="venus_planet_data",
        displayName="venus",
        modelDictionaryKey="",
        mu=astroConstants.MU_VENUS * 1e9,
        radEquator=astroConstants.REQ_VENUS * 1e3,
        spicePlanetFrame="IAU_venus",
    ),
    "earth": BodyData(
        identifier="earth",
        planetName="earth_planet_data",
        displayName="earth",
        modelDictionaryKey="",
        mu=astroConstants.MU_EARTH * 1e9,
        radEquator=astroConstants.REQ_EARTH * 1e3,
        spicePlanetFrame="IAU_earth",
    ),
    "moon": BodyData(
        identifier="moon",
        planetName="moon_planet_data",
        displayName="moon",
        modelDictionaryKey="",
        mu=astroConstants.MU_MOON * 1e9,
        radEquator=astroConstants.REQ_MOON * 1e3,
        spicePlanetFrame="IAU_moon",
    ),
    "mars": BodyData(
        identifier="mars",
        planetName="mars_planet_data",
        displayName="mars",
        modelDictionaryKey="",
        mu=astroConstants.MU_MARS * 1e9,
        radEquator=astroConstants.REQ_MARS * 1e3,
        spicePlanetFrame="IAU_mars",
    ),
    "jupiter": BodyData(
        identifier="jupiter",
        planetName="jupiter_planet_data",
        displayName="jupiter",
        modelDictionaryKey="",
        mu=astroConstants.MU_JUPITER * 1e9,
        radEquator=astroConstants.REQ_JUPITER * 1e3,
        spicePlanetFrame="IAU_jupiter",
    ),
    "saturn": BodyData(
        identifier="saturn",
        planetName="saturn_planet_data",
        displayName="saturn",
        modelDictionaryKey="",
        mu=astroConstants.MU_SATURN * 1e9,
        radEquator=astroConstants.REQ_SATURN * 1e3,
        spicePlanetFrame="IAU_saturn",
    ),
    "uranus": BodyData(
        identifier="uranus",
        planetName="uranus_planet_data",
        displayName="uranus",
        modelDictionaryKey="",
        mu=astroConstants.MU_URANUS * 1e9,
        radEquator=astroConstants.REQ_URANUS * 1e3,
        spicePlanetFrame="IAU_uranus",
    ),
    "neptune": BodyData(
        identifier="neptune",
        planetName="neptune_planet_data",
        displayName="neptune",
        modelDictionaryKey="",
        mu=astroConstants.MU_NEPTUNE * 1e9,
        radEquator=astroConstants.REQ_NEPTUNE * 1e3,
        spicePlanetFrame="IAU_neptune",
    ),
}


# A barycenter represents the planet and its moons as a single point mass.
# Retain the planet's IAU frame and the existing Vizard display names.
_TARGET_FRAMES = {}
for _planet, _system_mu in {
    "earth": astroConstants.MU_EARTH_SYSTEM,
    "mars": astroConstants.MU_MARS_SYSTEM,
    "jupiter": astroConstants.MU_JUPITER_SYSTEM,
    "saturn": astroConstants.MU_SATURN_SYSTEM,
    "uranus": astroConstants.MU_URANUS_SYSTEM,
    "neptune": astroConstants.MU_NEPTUNE_SYSTEM,
}.items():
    _key = f"{_planet} barycenter"
    BODY_DATA[_key] = replace(
        BODY_DATA[_planet],
        identifier=_key,
        planetName=f"{_key}_planet_data",
        displayName=_key if _planet == "mars" else _planet,
        mu=_system_mu * 1e9,  # [m^3/s^2]
    )

    # Extra SPICE outputs have no gravity descriptor to supply the IAU frame.
    # Earth is already in DE442 and has no separate planet-center kernel.
    _target = 399 if _planet == "earth" else PLANET_CENTERS[_planet].target
    for _name in (_planet, _key, str(_target), str(_target // 100)):
        _TARGET_FRAMES[_name] = BODY_DATA[_planet].spicePlanetFrame


@runtime_checkable
class WithGravField(Protocol):
    # SWIG classes do not expose enough static type information to name the
    # concrete gravity-effector type here. Runtime protocol checking lets the
    # factory recognize objects such as ``spacecraft.Spacecraft`` by interface.
    gravField: Any


@runtime_checkable
class WithSetGravBodies(Protocol):
    def setGravBodies(self, gravBodies: Any) -> None:
        ...


KernelFile = Union[DataFile.EphemerisData, str, Path]


class gravBodyFactory:
    """Create and retain the gravity bodies used by a simulation.

    ``gravBodies`` is the factory's canonical dictionary of
    ``GravBodyData`` descriptors. A descriptor can be shared by conventional
    spacecraft dynamics, MuJoCo dynamics, SPICE, and Vizard without copying its
    gravity model or configuration.
    """

    def __init__(self, bodyNames: Iterable[str] = []):
        self._frameIndices: Dict[str, int] = {}
        self.spicePlanetFrames: List[str] = []
        self.gravBodies: Dict[str, gravityEffector.GravBodyData] = {}
        self.spiceObject: Optional[spiceInterface.SpiceInterface] = None
        self.spiceKernelFileNames: List[KernelFile] = []
        self._loadedKernelPaths: List[Path] = []
        self.epochMsg: Optional[messaging.EpochMsg] = None
        if bodyNames:
            self.createBodies(bodyNames)

    def addBodiesTo(
        self,
        objectToAddTheBodies: Any,
    ) -> Optional[Any]:
        """Attach the factory's gravity bodies to a dynamics object.

        A conventional dynamics object may be a ``GravityEffector`` or expose a
        ``gravField`` attribute. When an ``MJScene`` is provided, this method
        creates one ``NBodyGravity`` model, adds every factory body as a gravity
        source, and adds every MuJoCo body as a gravity target.

        Args:
            objectToAddTheBodies (Any): Dynamics object that should receive the
                factory's gravity bodies.

        Returns:
            Optional[Any]: The created ``NBodyGravity`` model for an ``MJScene``;
                otherwise, ``None``.

        Raises:
            TypeError: If the supplied object is not a supported dynamics object.
            ValueError: If gravity was already attached to the ``MJScene``.

        .. note::

           When factory bodies use SPICE ephemerides, add the factory's
           ``spiceObject`` to the ``MJScene`` dynamics task before calling this
           method. This keeps planet states current at each MuJoCo integrator
           substep.
        """
        # Standard dynamics objects such as ``Spacecraft`` own a gravity
        # effector in ``gravField``. Accepting either the owner or the effector
        # keeps the long-standing ``addBodiesTo()`` calling convention.
        if isinstance(objectToAddTheBodies, WithGravField):
            objectToAddTheBodies = objectToAddTheBodies.gravField

        # GravityEffectors expose ``setGravBodies``. Checking for that protocol
        # first preserves the conventional path without importing MuJoCo.
        if isinstance(objectToAddTheBodies, WithSetGravBodies):
            bodies = gravityEffector.GravBodyVector(list(self.gravBodies.values()))
            objectToAddTheBodies.setGravBodies(bodies)
            return None

        return self._addBodiesToMJScene(objectToAddTheBodies)

    def _addBodiesToMJScene(self, scene: Any) -> Any:
        """Create and attach an ``NBodyGravity`` model for a MuJoCo scene."""
        # MuJoCo is optional. Check the recorded build configuration before
        # importing its modules so an enabled but broken build still fails.
        if not hasBuildFeature("mujoco"):
            raise TypeError(
                "The supplied object does not support gravity-body attachment, "
                "and this Basilisk build does not include MuJoCo."
            )

        from Basilisk.simulation import NBodyGravity
        from Basilisk.simulation import mujoco

        if not isinstance(scene, mujoco.MJScene):
            raise TypeError(
                "addBodiesTo() requires a GravityEffector, an object with a "
                "gravField attribute, or an MJScene."
            )

        # Attaching twice would duplicate every gravity force actuator. Keep a
        # scene-side marker so that the error is caught before modifying it.
        cacheAttribute = "_gravBodyFactoryNBodyGravity"
        if getattr(scene, cacheAttribute, None) is not None:
            raise ValueError(
                f"Gravity bodies have already been added to MJScene '{scene.ModelTag}'."
            )

        gravity = NBodyGravity.NBodyGravity()
        gravity.ModelTag = (
            f"{scene.ModelTag}_gravity" if scene.ModelTag else "mujocoScene_gravity"
        )

        # A factory body is a gravity *source*. The descriptor overload lets
        # NBodyGravity read its model, central-body flag, and SPICE input
        # directly from the same GravBodyData used by standard spacecraft.
        for name, gravBody in self.gravBodies.items():
            gravity.addGravitySourceFromBody(name, gravBody)

        # Gravity is applied independently at each MuJoCo body's center of
        # mass. This preserves gravity-gradient forces across articulated or
        # otherwise extended systems.
        for name in scene.getBodyNames():
            gravity.addGravityTarget(name, scene.getBody(name))

        scene.AddModelToDynamicsTask(gravity)

        # MJScene stores raw model pointers in its dynamics task, so retain the
        # Python model for at least as long as the scene.
        setattr(scene, cacheAttribute, gravity)

        # Match the standard spacecraft path, where Vizard discovers the
        # attached gravity bodies through the dynamics object.
        scene._vizGravBodies = self.gravBodies

        return gravity

    def _registerBody(
        self,
        identifier: str,
        body: gravityEffector.GravBodyData,
        frame: str,
    ) -> None:
        """Reserve one frame slot per body, including custom bodies with automatic frames."""
        index = self._frameIndices.setdefault(identifier, len(self._frameIndices))
        if index >= len(self.spicePlanetFrames):
            self.spicePlanetFrames.extend([""] * (index + 1 - len(self.spicePlanetFrames)))
        self.spicePlanetFrames[index] = frame
        self.gravBodies[identifier] = body

    # ``GravBodyData`` starts with a point-mass gravity model and is not a
    # central body. Users should set ``isCentralBody = True`` on the appropriate
    # body and may replace the point-mass model before simulation initialization.

    def createBody(
        self, bodyData: Union[str, BodyData]
    ) -> gravityEffector.GravBodyData:
        """Create a body using its gravitational parameter or the system value for a barycenter.

        Args:
            bodyData (Union[str, BodyData]):
                A key in ``BODY_DATA`` or a ``BodyData`` instance.

        Returns:
            gravityEffector.GravBodyData: The body object with corresponding data.
        """
        if not isinstance(bodyData, BodyData):
            # Accept both ``"mars barycenter"`` and ``"mars_barycenter"`` to
            # match common SPICE-name spelling in user scripts.
            key = bodyData.lower().replace("_", " ")
            if key not in BODY_DATA:
                raise ValueError(
                    f"Body {bodyData} is unknown. "
                    f"Valid options are: {', '.join(BODY_DATA)}"
                )

            bodyData = BODY_DATA[key]

        # The descriptor owns the gravity configuration; dynamics objects only
        # retain a shared reference to it when ``addBodiesTo()`` is called.
        body = gravityEffector.GravBodyData()
        body.planetName = bodyData.planetName
        body.displayName = bodyData.displayName
        body.modelDictionaryKey = bodyData.modelDictionaryKey
        body.mu = bodyData.mu
        body.radEquator = bodyData.radEquator
        body.radiusRatio = bodyData.radiusRatio

        self._registerBody(bodyData.identifier, body, bodyData.spicePlanetFrame)
        return body

    def createBodies(
        self, *bodyNames: Union[str, Iterable[str]]
    ) -> Dict[str, gravityEffector.GravBodyData]:
        """A convenience function to create multiple typical solar system bodies.

        Args:
            bodyNames (Union[str, Iterable[str]]):
                Body names from ``BODY_DATA``, individually or in an iterable.

        Returns:
            Dict[str, gravityEffector.GravBodyData]:
                A dictionary of gravity body objects held by the gravity factory.
        """
        # Support either ``createBodies("earth", "moon")`` or
        # ``createBodies(["earth", "moon"])`` without making users reshape
        # their existing collection.
        for nameOrIterableOfNames in bodyNames:
            if isinstance(nameOrIterableOfNames, str):
                self.createBody(nameOrIterableOfNames)
            else:
                for name in nameOrIterableOfNames:
                    self.createBody(name)
        return self.gravBodies

    # Named helpers below are intentionally thin wrappers. They provide
    # discoverable IDE completion while keeping all initialization in
    # ``createBody()``.
    def createSun(self):
        return self.createBody("sun")

    def createMercury(self):
        return self.createBody("mercury")

    def createVenus(self):
        return self.createBody("venus")

    def createEarth(self):
        return self.createBody("earth")

    def createMoon(self):
        return self.createBody("moon")

    def createMars(self):
        """Create Mars with its planet center as the default SPICE target."""
        return self.createBody("mars")

    @deprecated(
        "2027/12/31",
        "Use createMars() for the planet center or createBody('mars barycenter') for the system.",
    )
    def createMarsBarycenter(self):
        """Create the Mars system barycenter for compatibility with older scripts."""
        return self.createBody("mars barycenter")

    def createJupiter(self):
        """Create Jupiter with its planet center as the default SPICE target."""
        return self.createBody("jupiter")

    def createSaturn(self):
        """Create Saturn with its planet center as the default SPICE target."""
        return self.createBody("saturn")

    def createUranus(self):
        """Create Uranus with its planet center as the default SPICE target."""
        return self.createBody("uranus")

    def createNeptune(self):
        """Create Neptune with its planet center as the default SPICE target."""
        return self.createBody("neptune")

    def createCustomGravObject(
        self,
        label: str,
        mu: float,
        displayName: Optional[str] = None,
        modelDictionaryKey: Optional[str] = None,
        radEquator: Optional[float] = None,
        radiusRatio: Optional[float] = None,
        planetFrame: Optional[str] = None,
    ) -> gravityEffector.GravBodyData:
        """Create a custom gravity body object.

        Args:
            label (str): Gravity body name.
            mu (float): Gravitational parameter in m^3/s^2.
            displayName (Optional[str], optional): Vizard celestial-body name. If
                omitted, Vizard uses the gravity body's ``planetName``. Defaults
                to None.
            modelDictionaryKey (Optional[str], optional): Vizard model key name.
                If not set, then either the displayName or planetName is used to
                set the model. Defaults to None.
            radEquator (Optional[float], optional): Equatorial radius in meters.
                Defaults to None.
            radiusRatio (Optional[float], optional): Ratio of the polar radius to
                the equatorial radius. Defaults to None.
            planetFrame (Optional[str], optional): Name of the SPICE planet
                frame. Defaults to None.

        Returns:
            gravityEffector.GravBodyData: The body object with the given data.
        """
        # The GravBodyData constructor supplies the default point-mass gravity
        # model. This method fills in the independent parameters used to
        # initialize that model when the simulation starts.
        gravBody = gravityEffector.GravBodyData()
        gravBody.planetName = label
        gravBody.mu = mu
        if radEquator is not None:
            gravBody.radEquator = radEquator
        if radiusRatio is not None:
            gravBody.radiusRatio = radiusRatio
        if displayName is not None:
            gravBody.displayName = displayName
        if modelDictionaryKey is None:
            gravBody.modelDictionaryKey = ""
        else:
            gravBody.modelDictionaryKey = modelDictionaryKey

        # An empty frame lets SPICE select the frame for this slot.
        self._registerBody(label, gravBody, planetFrame or "")
        return gravBody

    # The two overloads document the supported positional and keyword-only
    # calling styles for type checkers. The third definition contains the
    # runtime implementation shared by both styles.
    @overload
    def createSpiceInterface(
        self,
        path: str,
        time: str,
        spiceKernelFileNames: Optional[Iterable[KernelFile]] = None,
        spicePlanetNames: Optional[Sequence[str]] = None,
        spicePlanetFrames: Optional[Sequence[str]] = None,
        epochInMsg: bool = False,
    ) -> spiceInterface.SpiceInterface:
        ...

    @overload
    def createSpiceInterface(
        self,
        *,
        path: str = "%BSK_PATH%/supportData/EphemerisData/",
        time: str,
        spiceKernelFileNames: Optional[Iterable[KernelFile]] = None,
        spicePlanetNames: Optional[Sequence[str]] = None,
        spicePlanetFrames: Optional[Sequence[str]] = None,
        epochInMsg: bool = False,
    ) -> spiceInterface.SpiceInterface:
        ...

    def createSpiceInterface(
        self,
        path: str = "%BSK_PATH%/supportData/EphemerisData/",
        time: str = "",
        spiceKernelFileNames: Optional[Iterable[KernelFile]] = None,
        spicePlanetNames: Optional[Sequence[str]] = None,
        spicePlanetFrames: Optional[Sequence[str]] = None,
        epochInMsg: bool = False,
        spiceKernalFileNames=None,
    ) -> spiceInterface.SpiceInterface:
        """Configure a NAIF SPICE module for the simulation.

        This method connects the factory's ``GravBodyData`` objects to the
        corresponding SPICE planet-state messages. It must therefore be called
        after the gravity bodies are created.

        After setup, ``self.spiceKernelFileNames`` records the ordered support
        data entries and absolute file paths for reuse with ``planetPositionVelocity()``.
        For compatibility, files appended to this attribute before the first
        call load before the defaults. An explicit argument takes precedence.

        The default kernel set includes the planet-center segments required
        by the selected targets. See :ref:`planetCenterOrBarycenter` for
        coverage, target overrides and gravity-model guidance.

        .. note::

           ``spicePlanetFrames`` specifies the output frames used to compute
           ``J20002Pfix`` for each planet state output message. If this argument is not
           set, the method uses the frames gathered when bodies were created (typically
           ``IAU_*`` frame names).

           Alternatives to ``IAU_*`` can be provided as long as SPICE can resolve the
           frame IDs from loaded kernels. For example, ``"ITRF93"`` can be used for
           Earth-fixed outputs when Earth high precision kernels are available, and
           ``"J2000"`` can be used to request an inertial-aligned output frame.

           Earth frame-association FK kernels (for example ``earth_assoc_itrf93.tf``)
           do not override ``spicePlanetFrames``.

        Args:
            path (str): Directory for relative kernel filenames. The default
                is ``%BSK_PATH%/supportData/EphemerisData/``. Only bare filenames
                may fall back to support data. Use a string such as
                ``"./custom.bsp"`` to require a file in this directory.
            time (str): The time string in a format that SPICE recognizes.
            spiceKernelFileNames (Iterable, optional):
                Supply a complete kernel list as support-data entries or file
                paths, in load order. Omitting this argument selects DE442,
                the standard time, mass and orientation kernels, and any
                required planet-center segments. An explicit list disables
                automatic kernel selection. Include all required files even
                when another interface has loaded them. Choose at most one
                of ``de430.bsp`` and ``de442.bsp``.
            spicePlanetNames (Optional[Sequence[str]], optional):
                SPICE targets in ``gravBodies`` insertion order. By default
                the factory uses the body keys. Extra targets may follow
                the factory bodies.
            spicePlanetFrames (Optional[Sequence[str]], optional):
                Override frames in output order. Remaining bodies keep their
                configured frames. With default kernels, extra targets for Earth,
                Mars and the giant planets use the corresponding IAU frame, including
                numeric IDs and system barycenters. An explicit kernel list leaves
                extra frames to SPICE lookup, as does an empty frame string.
            epochInMsg (bool, optional):
                If True, create and connect an epoch input message using the
                interface's loaded time data, including meta-kernels. An empty
                kernel list uses the standard leap seconds for the message only.
                Defaults to False.
            spiceKernalFileNames: Deprecated misspelling of
                ``spiceKernelFileNames``.

        Returns:
            spiceInterface.SpiceInterface: The generated ``SpiceInterface``.
                The same object is also available as ``self.spiceObject``.
        """
        if time == "":
            raise ValueError(
                "'time' must be provided as a valid SPICE time string"
            )

        # Keep the historical misspelling working while directing users to the
        # correctly spelled keyword.
        if spiceKernalFileNames is not None:
            spiceKernelFileNames = spiceKernalFileNames
            deprecationWarn(
                f"{gravBodyFactory.createSpiceInterface.__qualname__}.spiceKernalFileNames",
                "2024/11/24",
                "The argument 'spiceKernalFileNames' is deprecated. Use 'spiceKernelFileNames'",
            )

        # ``%BSK_PATH%`` is retained for compatibility with older scripts.
        if isinstance(path, str) and "%BSK_PATH%" in path:
            path = path.replace("%BSK_PATH%", list(__path__)[0])

        path = Path(path).expanduser().resolve()

        targets = list(spicePlanetNames or self.gravBodies)
        if len(targets) < len(self.gravBodies):
            raise ValueError("spicePlanetNames must include a target for each gravity body")

        # Keep caller edits to the public frame list and align it with the
        # remaining bodies if the dictionary was reordered or filtered.
        frames = list(self.spicePlanetFrames)
        if list(self._frameIndices) != list(self.gravBodies):
            by_name = dict(zip(self._frameIndices, frames))
            frames = [by_name.get(key, "") for key in self.gravBodies]
        # A caller-supplied kernel set may cover only translation. Keep SPICE
        # frame lookup for extra targets unless the caller supplies a frame.
        if spiceKernelFileNames is None:
            frames.extend(_TARGET_FRAMES.get(name.strip().lower(), "") for name in targets[len(frames):])
        if spicePlanetFrames is not None:
            frames[:len(spicePlanetFrames)] = spicePlanetFrames

        spice = spiceInterface.SpiceInterface(auto_configure_kernels=False)
        spice.ModelTag = "SpiceInterfaceData"
        spice.SPICEDataPath = str(Path(POOCH.abspath) / "supportData" / "EphemerisData") + os.sep
        spice.addPlanetNames(targets)
        spice.UTCCalInit = time
        spice.planetFrames = frames

        if spiceKernelFileNames is None:
            # Older scripts append mission files before creating their first
            # interface. Never carry an earlier interface's output list forward.
            supplemental = self.spiceKernelFileNames if self.spiceObject is None else ()
            entries = [*supplemental, *DEFAULT_KERNELS, *planet_center_kernels(targets)]
        else:
            entries = spiceKernelFileNames
        kernels = resolve_kernels(entries, path)

        # SPICE gives later kernels priority. Preserve the requested order
        # and unload by the same absolute path, including custom SPKs.
        paths = []
        epoch = None
        try:
            for kernel in kernels:
                if spice.loadSpiceKernel(kernel.name, str(kernel.parent)):
                    raise RuntimeError(f"Unable to load SPICE kernel {kernel}")
                paths.append(kernel)
            if epochInMsg:
                if paths:
                    epoch = simHelpers._epochMessage(spiceInterface._epochUTC(time, ""))
                else:
                    epoch = simHelpers.timeStringToGregorianUTCMsg(time)
                spice.epochInMsg.subscribeTo(epoch)
        except Exception:
            for kernel in reversed(paths):
                spice.unloadSpiceKernel(kernel.name, str(kernel.parent))
            raise

        spice.SPICELoaded = True
        self.epochMsg = epoch
        self.spiceObject = spice
        self.spicePlanetNames = targets
        self.spiceKernelFileNames = [
            entry if isinstance(entry, DataFile.EphemerisData) else filename
            for filename, entry in kernels.items()
        ]
        self._loadedKernelPaths = paths

        # Connect each shared descriptor to the matching SPICE output. Both
        # conventional GravityEffector and MuJoCo NBodyGravity later read this
        # same ``planetBodyInMsg`` connection.
        for c, gravBodyDataItem in enumerate(self.gravBodies.values()):
            gravBodyDataItem.planetBodyInMsg.subscribeTo(
                self.spiceObject.planetStateOutMsgs[c]
            )

        return self.spiceObject

    def unloadSpiceKernels(self):
        """Unload this factory's SPICE kernels at the end of a simulation."""
        if self.spiceObject is None:
            return
        for kernel in reversed(self._loadedKernelPaths):
            self.spiceObject.unloadSpiceKernel(kernel.name, str(kernel.parent))
        self._loadedKernelPaths.clear()


def loadGravFromFile(
    fileName: str,
    spherHarm: gravityEffector.SphericalHarmonicsGravityModel,
    maxDeg: int = 2,
):
    """Load the gravitational body spherical harmonics coefficients from a file.

    This wrapper delegates to ``gravityEffector.loadGravFromFile()``.

    Args:
        fileName (str): The full path to the specified data file.
        spherHarm (gravityEffector.SphericalHarmonicsGravityModel):
            The spherical harmonics container of the gravity body.
        maxDeg (int, optional): Maximum degree of spherical harmonics to load.
            Defaults to 2.
    """
    loadGravFromFile_python(fileName, spherHarm, maxDeg)


def loadPolyFromFile(fileName: str, poly: gravityEffector.PolyhedralGravityModel):
    """Load the gravitational body polyhedral coefficients from a file.

    Args:
        fileName (str): The full path to the specified data file.
        poly (gravityEffector.PolyhedralGravityModel):
            The polyhedral gravity model container of the body.
    """
    loadPolyFromFile_python(fileName, poly)
