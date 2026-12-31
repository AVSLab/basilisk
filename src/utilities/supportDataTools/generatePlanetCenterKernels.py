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

"""Generate the five Basilisk planet-center SPKs for the support-data server.

Run this file from a checkout with Pooch and SpiceyPy installed. Use
``--source-dir`` for an offline build from local NAIF files. The default
output directory contains ``supportData/EphemerisData/`` and ``SHA256SUMS``.
"""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

import pooch
from requests import HTTPError

if __package__:
    from .planetCenterKernels import PLANET_CENTERS
else:
    from planetCenterKernels import PLANET_CENTERS


NAIF_URL = "https://naif.jpl.nasa.gov/pub/naif/generic_kernels/spk/satellites/"


def _source_path(spec, source_dir):
    """Check local inputs or retrieve the pinned solution from NAIF or its archive."""
    if source_dir is not None:
        path = source_dir / spec.source
        if pooch.file_hash(path) != spec.source_sha256:
            raise ValueError(f"Incorrect SHA-256 for NAIF source {path}")
        return path

    def download(url):
        downloaded = pooch.retrieve(
            url + spec.source,
            known_hash="sha256:" + spec.source_sha256,
            path=pooch.os_cache("bsk_naif_sources"),
            fname=spec.source,
        )
        return Path(downloaded)

    try:
        return download(NAIF_URL)
    except HTTPError as exc:
        if exc.response is None or exc.response.status_code != 404:
            raise
        return download(NAIF_URL + "a_old_versions/")


def _extract(spice, source, destination, target):
    """Copy every center segment in priority order and preserve the original polynomial data."""
    system = target // 100  # NAIF planet IDs are 100 * system ID + 99.
    handle = spice.dafopr(str(source))
    try:
        segments = []
        spice.dafbfs(handle)
        while spice.daffna():
            desc = spice.dafgs(5)
            body, origin, _, _, start, end, _, _ = spice.spkuds(desc)
            if (body, origin) == (target, system):
                segments.append((desc, spice.dafgn(), start, end))
        if not segments:
            raise ValueError(f"No SPK segments for {target} relative to {system} in {source}")

        output = spice.spkopn(str(destination), "Basilisk planet center", 0)
        try:
            for desc, name, start, end in segments:
                spice.spksub(handle, desc, name, start, end, output)
        finally:
            spice.dafcls(output)
    finally:
        spice.dafcls(handle)


def _verify(spice, source, destination, spec):
    """Check target isolation, coverage and the exact bytes used by the runtime registry."""
    if set(spice.spkobj(str(destination))) != {spec.target}:
        raise ValueError(f"Unexpected SPK targets in {destination}")
    if list(spice.spkcov(str(source), spec.target)) != list(spice.spkcov(str(destination), spec.target)):
        raise ValueError(f"SPK coverage changed for {spec.source}")
    digest = pooch.file_hash(destination)
    if digest != spec.sha256:
        raise ValueError(f"Unexpected SHA-256 for {spec.filename}. Generated {digest}, expected {spec.sha256}")


def main(argv=None):
    """Generate a verified set of SPKs and a checksum file for the upload directory."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-dir", type=Path, help="Read existing NAIF SPKs here without network access.")
    parser.add_argument(
        "--output-dir", type=Path, default=Path("build/planet-center-kernels"),
        help="Upload root (default: %(default)s).",
    )
    args = parser.parse_args(argv)
    try:
        import spiceypy as spice
    except ImportError:
        parser.error("Install the generator dependency with python -m pip install spiceypy")

    output = args.output_dir
    output.mkdir(parents=True, exist_ok=True)
    directory = Path("supportData/EphemerisData")
    with TemporaryDirectory(dir=output) as work:
        staging = Path(work)
        checksums = []
        for spec in PLANET_CENTERS.values():
            source = _source_path(spec, args.source_dir)
            kernel = staging / spec.filename
            _extract(spice, source, kernel, spec.target)
            _verify(spice, source, kernel, spec)
            checksums.append(f"{spec.sha256}  {(directory / kernel.name).as_posix()}\n")
            print(f"Verified {kernel.name} from {source.name} ({kernel.stat().st_size:,} bytes)")

        # Leave any previously generated set intact if validation fails.
        (staging / "SHA256SUMS").write_bytes("".join(checksums).encode("ascii"))
        (output / directory).mkdir(parents=True, exist_ok=True)
        for spec in PLANET_CENTERS.values():
            (staging / spec.filename).replace(output / directory / spec.filename)
        (staging / "SHA256SUMS").replace(output / "SHA256SUMS")
    print(f"Upload the five SPKs in {(output / directory).resolve()}")


if __name__ == "__main__":
    main()
