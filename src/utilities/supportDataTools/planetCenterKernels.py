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

"""Pinned NAIF solutions and checksums for Basilisk's planet-center SPKs."""

from typing import NamedTuple


class PlanetCenterKernel(NamedTuple):
    """Identify a planet and the SHA-256 digests of its original and reduced SPKs."""

    target: int
    source: str
    source_sha256: str
    sha256: str

    @property
    def filename(self):
        """Include the NAIF solution and body ID to keep different versions distinct."""
        return f"bsk-{self.source[:-4]}-{self.target}.bsp"


PLANET_CENTERS = {
    "mars": PlanetCenterKernel(
        499, "mar099s.bsp",
        "997dc93ba640e476da7a494d2237dcdeb145e528db37be8ccee588c615e4e1ff",
        "bae3edd4dd3e50213579723bb43152054c85ed75691c7ca9928b08be74ecdb3b",
    ),
    "jupiter": PlanetCenterKernel(
        599, "jup348.bsp",
        "9b04592fb6d5448eba480c347b60ed5f0629d049e59417c40039021b64662701",
        "e5aff708f21744646b2ed4822cd68bcc5cc0cb297c1aca9f5d33a797354b23f9",
    ),
    "saturn": PlanetCenterKernel(
        699, "sat480.bsp",
        "12d2cfd8da371883bd4edbd67c31fafa98ca7779a09da6819e29d53cdc6daf32",
        "caee84b632ed38a2c614e55cb23930eadf0700a1628b4020eea0e83d75982e99",
    ),
    "uranus": PlanetCenterKernel(
        799, "ura184_part-3.bsp",
        "273cd4ccc470d1098562cd4e94fa48fc2b4c6b1c2896308e473c949b87937c53",
        "24056f6e22a46076352a9f734c453cb2ff9e3b4c9406778ac5436b9b02042994",
    ),
    "neptune": PlanetCenterKernel(
        899, "nep097.bsp",
        "5c1132fdc48c54e5d2e4eb663e1ed1a876911eae9433c203f29a5a1b5e1fa9b1",
        "5dfb6af44ad91096c359cb431ba6e6d66c48f4d38823b8dcb51446517fe3feee",
    ),
}
