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


from pathlib import Path

import numpy as np

from Basilisk.topLevelModules import pyswice
from Basilisk.utilities.supportDataTools.dataFetcher import DataFile
from Basilisk.utilities.supportDataTools.spiceKernels import (
    DEFAULT_PLANETARY_KERNEL,
    planet_center_kernels,
    resolve_kernels,
)


def planetPositionVelocity(
    planetName,
    time,
    ephemerisPath=None,
    observer="SSB",
    frame="J2000",
    *,
    spiceKernelFileNames=None,
):
    """Return geometric position [m] and velocity [m/s] relative to the observer.

    By default, use DE442 and the center kernels needed by the target and
    observer. For a custom solution, pass the same ordered list of support
    data entries or file paths as for ``gravBodyFactory.createSpiceInterface``
    in ``spiceKernelFileNames``. This replaces all automatic kernel selection.
    Include the leap-second kernel and any required orientation kernels.
    Choose at most one of ``de430.bsp`` and ``de442.bsp``.
    Relative paths are resolved from the working directory. Only bare
    filenames may fall back to support data. Use a string such as
    ``"./custom.bsp"`` to require a file in the working directory.

    Alternatively, ``ephemerisPath`` accepts a single SPK, a custom orientation
    kernel or a directory containing ``pck00010.tpc``. A single SPK uses the
    standard leap seconds and, for a non-J2000 frame, the standard orientation
    kernel. If a supplemental SPK needs planetary data, the helper retries
    with DE442 at lower priority. An explicit list or a single ``de430.bsp``
    or ``de442.bsp`` file disables this fallback.

    The query temporarily loads its files in the ``pyswice`` pool. They take
    priority over previously furnished kernels, which remain available for
    other targets. Missing coverage raises a Basilisk error.
    """
    allow_supplement = False
    if spiceKernelFileNames is not None:
        if ephemerisPath is not None:
            raise ValueError("Specify either ephemerisPath or spiceKernelFileNames, not both")
        entries = spiceKernelFileNames
    else:
        data = DataFile.EphemerisData
        # Inspect the path without losing a caller's "./" prefix during resolution.
        eph = Path(ephemerisPath).expanduser() if ephemerisPath is not None else None
        if eph is not None and eph.is_dir():
            eph = eph / "pck00010.tpc"
            if not eph.is_file():
                raise RuntimeError(f"Directory {eph.parent} does not contain pck00010.tpc")
            ephemerisPath = eph

        entries = [data.naif0012]
        if eph is not None and eph.suffix.lower() == ".bsp":
            # A named planetary ephemeris is already the base solution.
            allow_supplement = eph.name.lower() not in {data.de430.value, data.de442.value}
            entries.append(ephemerisPath)
            if frame.upper() != "J2000":
                entries.append(data.pck00010)
        else:
            entries.extend([DEFAULT_PLANETARY_KERNEL, *planet_center_kernels((planetName, observer))])
            entries.append(ephemerisPath if ephemerisPath is not None else data.pck00010)

    def query(kernels, try_single=False):
        paths = [str(path) for path in resolve_kernels(kernels)]
        return pyswice._planetState(planetName, time, frame, observer, paths, try_single)

    result = query(entries, allow_supplement)
    if allow_supplement and not result:
        # Older scripts supply only a spacecraft or satellite SPK. Keep
        # complete standalone solutions usable without a DE442 download.
        result = query([DEFAULT_PLANETARY_KERNEL, *entries])
    state = np.asarray(result) * 1e3  # [m, m/s]
    return state[:3], state[3:]
