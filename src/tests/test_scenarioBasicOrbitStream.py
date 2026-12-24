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

# Author:   Hanspeter Schaub
# Creation Date:  Sept. 29, 2019

import sys
from pathlib import Path

import pytest

path = Path(__file__).resolve().parent
sys.path.append(str(path.parents[1] / "examples"))
import scenarioBasicOrbitStream


@pytest.mark.parametrize("orbitCase, useSphericalHarmonics, planetCase", [
    ('LEO', False, 'Earth'),
    ('GTO', False, 'Earth'),
    ('GEO', False, 'Earth'),
    ('LEO', True, 'Earth'),
    ('LEO', False, 'Mars')
])
@pytest.mark.scenarioTest
def test_scenarioBasicOrbitStream(show_plots, orbitCase, useSphericalHarmonics, planetCase):
    """Run the orbit example without connecting to a live Vizard session."""
    scenarioBasicOrbitStream.run(
        show_plots, liveStream=False, broadcastStream=False,
        timeStep=10.0,  # [s]
        orbitCase=orbitCase, useSphericalHarmonics=useSphericalHarmonics, planetCase=planetCase,
    )
