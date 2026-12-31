#
#  ISC License
#
#  Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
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

import os
from pathlib import Path

from Basilisk.utilities.supportDataTools.dataFetcher import DataFile, POOCH, get_path
from Basilisk.utilities.supportDataTools.planetCenterKernels import PLANET_CENTERS

DEFAULT_PLANETARY_KERNEL = DataFile.EphemerisData.de442
DEFAULT_GM_KERNEL = DataFile.EphemerisData.gm_de440

DEFAULT_KERNELS = (
    DataFile.EphemerisData.naif0012,
    DataFile.EphemerisData.pck00010,
    DEFAULT_GM_KERNEL,
    DEFAULT_PLANETARY_KERNEL,
)


def _kernel_path(kernel, path) -> Path:
    """Resolve a registered kernel or a filename relative to the supplied directory."""
    if isinstance(kernel, DataFile.EphemerisData):
        return get_path(kernel)
    filename = Path(kernel).expanduser()
    # Only bare names may fall back to the cache. Check the original input
    # because Path removes an explicit leading "./".
    if os.path.dirname(kernel) or (path / filename).is_file():
        return path / filename
    # A script may request the standard kernels by filename on a cold cache.
    for entry in DataFile.EphemerisData:
        if filename == Path(entry.value):
            return get_path(entry)
    # Preserve the cache lookup for other bare filenames.
    return Path(POOCH.abspath) / "supportData" / "EphemerisData" / filename


def _check_planetary_kernels(entries):
    """Reject a list combining the DE430 and DE442 planetary SPKs."""
    names = {
        entry.value if isinstance(entry, DataFile.EphemerisData) else Path(entry).name.lower()
        for entry in entries
    }
    if {"de430.bsp", "de442.bsp"} <= names:
        raise ValueError("Choose one planetary ephemeris per kernel list, either de430.bsp or de442.bsp.")


def resolve_kernels(entries, path=Path(".")):
    """Map absolute paths to the last entry requesting each file, in load order."""
    if isinstance(entries, (str, Path, DataFile.EphemerisData)):
        raise TypeError("spiceKernelFileNames must be an iterable of kernel entries or paths")
    # Check the requested names before fetching files, then check resolved
    # paths as well because links can hide the standard filenames.
    entries = tuple(entries)
    _check_planetary_kernels(entries)
    kernels = {}
    for entry in entries:
        filename = _kernel_path(entry, path).resolve()
        kernels.pop(filename, None)
        kernels[filename] = entry
    _check_planetary_kernels(kernels)
    return kernels


def planet_center_kernels(targets):
    """Select center SPKs for targets that the planetary ephemeris supplies only as barycenters."""
    names = {name.strip().lower() for name in targets}
    return [
        DataFile.EphemerisData(spec.filename)
        for planet, spec in PLANET_CENTERS.items()
        if planet in names or str(spec.target) in names
    ]


def configure_spiceinterface_default_kernels(spice_obj):
    # Trigger pooch fetch
    paths = [str(get_path(entry)) for entry in DEFAULT_KERNELS]

    # Feed explicit kernel paths into SpiceInterface
    spice_obj.clearKernelPaths()
    spice_obj.addKernelPaths(paths)
