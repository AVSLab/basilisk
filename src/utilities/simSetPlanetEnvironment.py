#
#  ISC License
#
#  Copyright (c) 2016, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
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

import numpy as np
from Basilisk.utilities import macros


def exponentialAtmosphere(atmosModule, name):
    """
    Sets the exponential atmosphere model parameters for a particular planet.

    :param atmosModule: atmospheric environment module
    :param name: planet name string

    """
    if name == "earth":
        atmosModule.planetRadius = 6378136.6   # meters
        atmosModule.baseDensity = 1.217  # kg/m^3
        atmosModule.scaleHeight = 8500.0 # meters
        atmosModule.localTemp = 293.0

    else:
        print("ERROR: " + name + " not setup for exponential atmosphere model\n")

    return


# Reference radius [km] and degree-one Gauss coefficients (g10, g11, h11) [nT]
# in each model's published frame. Keep the radius paired with its coefficients.
_DIPOLE_MODELS = {
    "mercury": (2440.0, -190.0, 0.0, 0.0),              # MESSENGER, doi:10.1029/2012JE004159
    "earth": (6371.2, -29350.0, -1410.3, 4545.5),       # IGRF-14, epoch 2025.0
    "jupiter": (71492.0, 410993.4, -71305.9, 20958.4),  # JRM33, doi:10.1029/2021JE007055
    "saturn": (60268.0, 21140.2, 0.0, 0.0),             # Cassini 11, doi:10.1126/science.aat5434
    "uranus": (25600.0, 11893.0, 11579.0, -15684.0),    # Q3, doi:10.1029/JA092iA13p15329
    "neptune": (24765.0, 9732.0, 3220.0, -9889.0),      # O8, doi:10.1029/91JA01165
}


def centeredDipoleMagField(magFieldModule, name):
    """
    Set a planet's centered dipole in its default SPICE IAU body-fixed frame.

    The coefficients remain fixed in that frame. Earth's values use IGRF-14
    at epoch 2025.0 without secular variation. See :ref:`magneticFieldCenteredDipole`
    for the model sources, reference radii and Voyager frame conversions.

    :param magFieldModule: Magnetic field module whose ``planetRadius`` (m) and
        ``g10``, ``g11``, ``h11`` (T) are set.
    :param name: Lowercase planet name, one of ``mercury``, ``earth``, ``jupiter``,
        ``saturn``, ``uranus`` or ``neptune``.
    """
    if name not in _DIPOLE_MODELS:
        print(f"ERROR: No centered dipole model for {name}. Options include {', '.join(_DIPOLE_MODELS)}.")
        return

    radius, g10, g11, h11 = _DIPOLE_MODELS[name]
    if name in ("uranus", "neptune"):
        # The dipole's Cartesian components are (g11, h11, g10). PlanetMag's
        # custom_frames_v01.tf defines the Voyager +X axes by IAU east longitude.
        if name == "uranus":
            longitude = 225.3113 * macros.D2R  # [rad] ULS +X in IAU_URANUS
            # ULS +Z is opposite IAU +Z. Reverse Y as well to preserve handedness.
            h11, g10 = -h11, -g10
        else:
            longitude = 12.0140 * macros.D2R  # [rad] NLS +X in IAU_NEPTUNE

        cosLon, sinLon = np.cos(longitude), np.sin(longitude)
        g11, h11 = cosLon * g11 - sinLon * h11, sinLon * g11 + cosLon * h11

    magFieldModule.planetRadius = radius * 1000.0  # [m]
    magFieldModule.g10 = g10 / 1e9  # [T]
    magFieldModule.g11 = g11 / 1e9  # [T]
    magFieldModule.h11 = h11 / 1e9  # [T]


def convertToIgrfDipoleCoefficients(nominalField, tilt, longitudeOfTilt, magFieldModule):
    """
    Convert a signed field strength and tilt in a planet-fixed frame to dipole coefficients.

    :param nominalField: Equatorial field strength in tesla, positive for Earth-like
        polarity (inward radial field at the north pole) and negative for the opposite polarity.
    :param tilt: Angle in radians between the dipole axis and the frame's positive Z axis.
    :param longitudeOfTilt: West longitude of the tilt in radians from the frame's positive X axis.
    :param magFieldModule: Magnetic field module whose ``g10``, ``g11`` and ``h11`` are set in tesla.
    """

    # the following conversion is taken from Appendix D of doi:10.1007/978-1-4939-0802-8
    theta_m = np.pi - tilt
    alpha_m = np.pi - longitudeOfTilt
    magFieldModule.g11 = nominalField*np.sin(theta_m)*np.cos(alpha_m)
    magFieldModule.h11 = nominalField*np.sin(theta_m)*np.sin(alpha_m)
    magFieldModule.g10 = nominalField*np.cos(theta_m)

    return
