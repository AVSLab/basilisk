# Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
# Distributed under the ISC license; see LICENSE.

"""Check the ``illuminationFactor`` alias on every Python ``EclipseMsgPayload``.

Each module that wraps the payload creates its own proxy class, and SWIG uses the
most recently imported one for payloads returned by messaging.
"""

import importlib
import warnings

import pytest

from Basilisk.architecture import messaging
from Basilisk.utilities import deprecated


# Modules whose SWIG interface includes EclipseMsgPayload.h.
MODULE_NAMES = [
    "architecture.messaging",
    "simulation.coarseSunSensor",
    "simulation.eclipse",
    "simulation.facetSRPDynamicEffector",
    "simulation.facetedSRPEffector",
    "simulation.groundOpticalVisibility",
    "simulation.radiationPressure",
    "simulation.sensorThermal",
    "simulation.simpleAntenna",
    "simulation.simpleSolarPanel",
    "simulation.solarFlux",
    "simulation.spacecraftLocation",
]


@pytest.mark.parametrize("moduleName", MODULE_NAMES)
def test_illuminationFactorAlias(moduleName):
    """The alias works on a module's payload class and through messaging."""
    module = importlib.import_module("Basilisk." + moduleName)

    with warnings.catch_warnings():
        warnings.simplefilter("error")  # the new name must not warn
        payload = module.EclipseMsgPayload(illuminationFactor=0.25)  # [-]
        assert payload.illuminationFactor == 0.25  # [-]
        payload.illuminationFactor = 0.5  # [-]

        message = messaging.EclipseMsg().write(payload)
        assert message.read().illuminationFactor == 0.5  # [-]

        recorder = message.recorder()
        recorder.UpdateState(0)
        assert recorder.illuminationFactor[0] == 0.5  # [-]

    # Either category applies, depending on the removal date.
    categories = (
        deprecated.BSKDeprecationWarning,
        deprecated.BSKUrgentDeprecationWarning,
    )
    with pytest.warns(categories, match="illuminationFactor"):
        assert payload.shadowFactor == 0.5  # [-]
    with pytest.warns(categories, match="illuminationFactor"):
        payload.shadowFactor = 0.75  # [-]
    assert payload.illuminationFactor == 0.75  # [-]
    with pytest.warns(categories, match="illuminationFactor"):
        payload = module.EclipseMsgPayload(shadowFactor=0.125)  # [-]
    assert payload.illuminationFactor == 0.125  # [-]

    with pytest.raises(ValueError):
        payload.notAField = 1.0  # [-]
