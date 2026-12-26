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

import os

import numpy as np
from Basilisk import __path__, hasBuildFeature
from Basilisk.architecture import messaging
from Basilisk.simulation import spacecraft
from Basilisk.utilities import deprecated
from Basilisk.utilities import quadMapSupport as qms
from Basilisk.utilities import simHelpers
from matplotlib import colors
from matplotlib.colors import is_color_like
from typing import Optional, Sequence

vizFound = hasBuildFeature("vizInterface")
if vizFound:
    from Basilisk.simulation import vizInterface

mujocoFound = hasBuildFeature("mujoco")
if mujocoFound:
    from Basilisk.simulation import mujoco

pauseFlag = False
endFlag = False

bskPath = __path__[0]

firstSpacecraftName = ""




def assert_option(value, low, high, default=None):
    """Check if the value is in [low, high] inclusive."""
    if value is None and default is not None:
        value = default
    if value < low or value > high:
        raise ValueError(f"Value must be between {low} and {high}, not {value}")
    return value


def assert_trinary(value, default=0):
    """Check if the value is in [-1, 0, 1] and map False to -1 or 0 depending on default."""
    if value is False:
        # Map false to which isn't the default
        value = {-1: 0, 0: -1}[default]
    if value is None:
        value = default
    if value not in [-1, 0, 1]:
        raise ValueError("Value must be -1, 0, or 1")
    return value


def toRGBA255(color, alpha=None):
    if isinstance(color, str):
        # convert color name to 4D array of values with 0-255
        if is_color_like(color):
            answer = np.array(colors.to_rgba(color, alpha=alpha)) * 255
            answer = [round(a) for a in answer]
        else:
            raise ValueError("toRGBA255() was provided unknown color name " + color)
    else:
        if not isinstance(color, list):
            raise ValueError("ERROR: vizSupport: color must be a 4D array of integers")
        if max(color) > 255 or min(color) < 0:
            raise ValueError("ERROR: vizSupport: color values must be between [0,255]")
        answer = color
    return answer


class _StyledSprite(str):
    """Keep the legacy wire string separate from the optional appearance."""

    spriteStyle: object


def _rgbaChannels(color, *, allowRgb=False):
    rgba = toRGBA255(color)
    if (len(rgba) != 4 and not (allowRgb and len(rgba) == 3)) or any(
        isinstance(v, bool) or not isinstance(v, (int, np.integer)) for v in rgba
    ):
        raise ValueError("Colors require four integer RGBA channels in [0, 255].")
    return [int(v) for v in rgba]


def spriteStyle(color="white", *, edgeColor=None, edgeWidth=2.0, fillBlinkHz=0.0, edgeBlinkHz=0.0, size=None):
    """Build a complete :ref:`VizSpriteStyleMsgPayload` for a geometric sprite.

    :param color: Fill color name or four RGBA integers in [0, 255].
    :param edgeColor: Outline color in the same format, or ``None`` for no outline.
    :param edgeWidth: Outer outline width in display-scaled pixels.
    :param size: Integer from 1 through 20, or ``None`` to follow the global spacecraft size.
    :param fillBlinkHz: Fill blink frequency in display Hz. Zero disables blinking.
    :param edgeBlinkHz: Outline blink frequency in display Hz. Zero disables blinking.
    :return: A payload suitable for ``messaging.VizSpriteStyleMsg().write(...)``.
    """
    if size is not None and (
        isinstance(size, bool) or not isinstance(size, (int, np.integer)) or not 1 <= size <= 20
    ):
        raise ValueError("Sprite size must be an integer from 1 through 20.")
    for value in (edgeWidth, fillBlinkHz, edgeBlinkHz):
        if not np.isfinite(value) or value < 0:
            raise ValueError("Sprite widths and blink rates must be finite and nonnegative.")
    return messaging.VizSpriteStyleMsgPayload(
        size=int(size) if size is not None else 0,  # [-] Zero inherits the global size.
        fillColor=_rgbaChannels(color),
        edgeColor=_rgbaChannels(edgeColor) if edgeColor is not None else [0, 0, 0, 0],
        edgeWidth=edgeWidth if edgeColor is not None else 0.0,  # [px]
        fillBlinkHz=fillBlinkHz,  # [Hz]
        edgeBlinkHz=edgeBlinkHz,  # [Hz]
    )


def modelOutline(color=None, *, width=2.0, blinkHz=0.0, useSpriteEdge=False):
    """Build a :ref:`VizModelOutlineMsgPayload` for the 3D spacecraft silhouette.

    :param color: Color name or four RGBA integers. Omit to clear the outline unless following a sprite.
    :param width: Outside width in display-scaled pixels from 0 to 8.
    :param blinkHz: Nonnegative blink frequency in display time. Zero gives a steady line.
    :param useSpriteEdge: Follow the sprite edge instead of specifying a separate outline.
    :return: Complete outline for ``modelOutlineList`` or ``messaging.VizModelOutlineMsg.write()``.
    """
    if not isinstance(useSpriteEdge, bool):
        raise ValueError("useSpriteEdge must be a Boolean.")
    if not np.isfinite(width) or not 0 <= width <= 8:
        raise ValueError("Outline width must be between 0 and 8 display pixels.")
    if not np.isfinite(blinkHz) or blinkHz < 0:
        raise ValueError("Outline blink rate must be finite and nonnegative.")
    if useSpriteEdge and (color is not None or width != 2.0 or blinkHz != 0.0):
        raise ValueError("Use the sprite edge or specify an independent outline.")
    return messaging.VizModelOutlineMsgPayload(
        color=_rgbaChannels(color) if color is not None else [0, 0, 0, 0],
        width=float(width) if color is not None else 0.0,  # [px]
        blinkHz=float(blinkHz) if color is not None else 0.0,  # [Hz]
        useSpriteEdge=int(useSpriteEdge),
    )


def setSprite(shape, color=None, *, edgeColor=None, edgeWidth=2.0, fillBlinkHz=0.0, edgeBlinkHz=0.0, size=None):
    """Set a sprite for ``spriteList`` or ``viz.settings.defaultSpacecraftSprite``.

    :param shape: ``CIRCLE``, ``SQUARE``, ``TRIANGLE``, ``STAR`` or the uncolored ``bskSat`` icon.
    :param color: Fill color name or four RGBA integers in [0, 255].
    :param edgeColor: Optional outline color in the same format.
    :param edgeWidth: Outer outline width in display-scaled pixels.
    :param size: Integer from 1 through 20, or ``None`` to follow the global spacecraft size.
    :param fillBlinkHz: Fill frequency in display Hz, zero for steady.
    :param edgeBlinkHz: Outline frequency in display Hz, zero for steady.
    :return: The legacy sprite string with optional style information for Vizard 2.5.
    """
    if shape not in ("CIRCLE", "SQUARE", "TRIANGLE", "STAR", "bskSat"):
        raise KeyError("Unknown sprite shape " + shape)

    styled = edgeColor is not None or fillBlinkHz != 0 or edgeBlinkHz != 0
    if not np.isfinite(edgeWidth) or edgeWidth < 0:
        raise ValueError("Sprite width must be finite and nonnegative.")
    if shape == "bskSat" and (color is not None or styled):
        raise ValueError("The bskSat icon does not support sprite colors or blinking.")

    legacy = shape
    needsStyle = styled or size is not None
    if color is not None:
        # Preserve the three-channel form accepted by legacy sprite strings.
        color = _rgbaChannels(color, allowRgb=not needsStyle)
        legacy += " " + " ".join(map(str, color))
    if not needsStyle:
        return legacy

    result = _StyledSprite(legacy)
    result.spriteStyle = spriteStyle(
        "white" if color is None else color,
        edgeColor=edgeColor,
        edgeWidth=edgeWidth,
        fillBlinkHz=fillBlinkHz,
        edgeBlinkHz=edgeBlinkHz,
        size=size,
    )
    return result


def lla2fixedframe(lla_GP, radEquator, radRatio):
    """
    This method receives a latitude/longitude/altitude point above a reference
    ellipsoid with equatorial radius and flattening ratio, then converts to
    body-fixed frame coordinates.

    Parameters
    ----------
    lla_GP:
        [rad,rad,m] position vector of the location G relative to the parent body
        in lat/lon/alt components
    radEquator:
        [m] equatorial radius of the parent body
    radRatio:
        ratio of polar radius to equatorial radius

    Returns
    -------
    3-element list
        [m] r_GP_P, position vector of the location G relative to parent body frame P in P frame components

    """
    if len(lla_GP) != 3:
        raise ValueError(f"lla_GP must be a list of three floats, not {lla_GP}")
    if lla_GP[0] > np.pi / 2 or lla_GP[0] < -np.pi / 2:
        raise ValueError(
            f"Latitude must be between -pi/2 and pi/2 radians, not {lla_GP[0]}"
        )

    lat = lla_GP[0]
    lon = lla_GP[1]
    alt = lla_GP[2]
    N = radEquator / np.sqrt(1 - (1 - radRatio**2) * np.sin(lat) ** 2)

    X = (N + alt) * np.cos(lat) * np.cos(lon)
    Y = (N + alt) * np.cos(lat) * np.sin(lon)
    Z = (N * (1 - (1 - radRatio**2)) + alt) * np.sin(lat)
    r_GP_P = [X, Y, Z]

    return r_GP_P


def fixedframe2lla(r_GP_P, radEquator, radRatio):
    """
    This method receives a cartesian point above a reference ellipsoid with
    equatorial radius and flattening ratio, then converts to lat/lon/alt.

    Parameters
    ----------
    r_GP_P:
        [m] position vector of the location G relative to the parent body
    radEquator:
        [m] equatorial radius of the parent body
    radRatio:
        ratio of polar radius to equatorial radius

    Returns
    -------
    3-element list
        [rad,rad,m] lla_GP, position vector of the location G relative to parent body frame P in lat/lon/alt

    """
    X = r_GP_P[0]
    Y = r_GP_P[1]
    Z = r_GP_P[2]

    a = radEquator
    b = radEquator * radRatio

    e2 = 1 - (b / a) ** 2  # First eccentricity squared
    ep2 = (a**2 - b**2) / b**2  # Second eccentricity squared

    r = np.sqrt(X**2 + Y**2)
    lon = np.arctan2(Y, X)

    theta = np.arctan2(Z * a, r * b)
    stheta = np.sin(theta)
    ctheta = np.cos(theta)

    lat = np.arctan2(Z + ep2 * b * stheta**3, r - e2 * a * ctheta**3)

    N = a / np.sqrt(1 - e2 * np.sin(lat) ** 2)
    h = r / np.cos(lat) - N

    lla_GP = [lat, lon, h]

    return lla_GP


def addLocationLink(viz, spacecraftIndex, stationName, dataNodeInMsg=None, *, state=0,
                    downlinkColor=None, uplinkColor=None, duplexColor=None):
    """Associate activity with one spacecraft and one previously added location.

    :param viz: Visualization interface returned by ``enableUnityVisualization``.
    :param spacecraftIndex: Zero-based index in ``viz.scData``.
    :param stationName: Exact name passed to ``addLocation``.
    :param dataNodeInMsg: A ``DataNodeUsageMsg``, ``DataNodeUsageMsg_C`` or list of
        these messages for this pair. Negative rates send data, positive rates receive data.
    :param state: Without messages, use 0 for idle, 1 for downlink, 2 for uplink
        or 3 for both. Change the returned object's ``state`` during a simulation.
    :param downlinkColor: Optional color name or list of four RGBA integers in [0, 255].
    :param uplinkColor: Optional receive color in the same format.
    :param duplexColor: Optional bidirectional color in the same format.
    :return: The spacecraft's ``VizLocationLink`` configuration.
    """
    if (not isinstance(spacecraftIndex, int) or isinstance(spacecraftIndex, bool)
            or not 0 <= spacecraftIndex < len(viz.scData)):
        raise ValueError("spacecraftIndex must identify an entry in viz.scData")
    if not stationName or getattr(viz, "_stationNameCounts", {}).get(stationName) != 1:
        raise ValueError("stationName must identify exactly one location added with addLocation")
    links = viz.scData[spacecraftIndex].locationLinks
    if any(link.stationName == stationName for link in links):
        raise ValueError("A link already exists for this spacecraft and station")
    if not isinstance(state, int) or isinstance(state, bool) or not 0 <= state <= 3:
        raise ValueError("Location link state must be an integer from 0 through 3")
    link = vizInterface.VizLocationLink()
    link.stationName = stationName
    link.state = state
    for attr, color in (("downlinkColor", downlinkColor), ("uplinkColor", uplinkColor),
                        ("duplexColor", duplexColor)):
        if color is not None:
            setattr(link, attr, vizInterface.IntVector(_rgbaChannels(color)))
    if dataNodeInMsg is not None:
        if state != 0:
            raise ValueError("Specify either manual state or dataNodeInMsg")
        sources = tuple(dataNodeInMsg) if isinstance(dataNodeInMsg, (tuple, list)) else (dataNodeInMsg,)
        if not sources:
            raise ValueError("dataNodeInMsg needs at least one message")
        for source in sources:
            if not isinstance(source, (messaging.DataNodeUsageMsg, messaging.DataNodeUsageMsg_C)):
                raise ValueError("Each link source must be a DataNodeUsageMsg or DataNodeUsageMsg_C")
            reader = messaging.DataNodeUsageMsgReader()
            reader.subscribeTo(source)
            link.dataNodeInMsgs.push_back(reader)

    # The native vector borrows the link. Each copied reader retains its own message source.
    if not hasattr(viz, "_locationLinks"):
        object.__setattr__(viz, "_locationLinks", [])
    viz._locationLinks.append(link)
    links.push_back(link)
    return link


def addLocation(
    viz,
    stationName: str,
    parentBodyName: str,
    r_GP_P=None,
    lla_GP=None,
    gHat_P=None,
    fieldOfView=None,
    color=None,
    range=None,
    markerScale=None,
    isHidden=None,
    label=None,
    showLabel: int = 0
):
    """
    This method creates a Location instance on a parent body.

    :param viz: copy of the vizInterface module
    :return: void

    Keyword Args
    ------------
    stationName: str
        Location text label
    parentBodyName: str
        Name of the parent body P (spacecraft or planet) on which the location G is positioned.
    r_GP_P: 3-element double-list
        Position of G relative to parent body frame P.
        Required, if lla_GP not provided
    lla_GP: 3-element double-list
        Position of G relative to parent body in lat/lon/alt coordinates.
        Required, if r_GP_P not provided
    gHat_P: 3-element double-list
        Location normal relative to parent body frame.
    fieldOfView: double
        [rad] FOV angle measured edge-to-edge.
    color: int-list
        Color of the Location.  Can be 4 RGBA integer value (0-255) or a color string.
    range: double
        [m] Range of the ground Location.
    markerScale: double
        Value will be multiplied by default marker scale, values less than 1.0 will decrease size, greater will increase.
    isHidden: bool
        True to hide Location, false to show (vizDefault)
    label: string
        Display text. An empty string uses the station name. Legacy ``NOLABEL`` suppresses text.
    showLabel: int
        Use 1 to show, -1 to hide, or 0 to follow the location label group.
    """
    vizElement = vizInterface.LocationPbMsg()
    vizElement.showLabel = assert_trinary(showLabel)

    # Set location
    if r_GP_P is None == lla_GP is None:  # xor
        raise ValueError("Either r_GP_P or lla_GP must be provided")
    if r_GP_P is not None:
        try:
            vizElement.r_GP_P = r_GP_P
        except TypeError:
            vizElement.r_GP_P = simHelpers.EigenVector3d2np(r_GP_P).tolist()
    if lla_GP is not None:
        # find gravity body
        gravBody = next(
            (s for s in viz.gravBodyInformation if s.bodyName == parentBodyName), None
        )
        if gravBody is None:
            raise ValueError(f"Cannot use LLA to set location for {parentBodyName}")

        # convert lat/lon/altitude to fixed frame
        r_GP_P = lla2fixedframe(lla_GP, gravBody.radEquator, gravBody.radiusRatio)
        vizElement.r_GP_P = r_GP_P

    if gHat_P is None:
        gHat_P = r_GP_P / np.linalg.norm(r_GP_P)

    vizElement.stationName = stationName
    vizElement.parentBodyName = parentBodyName
    vizElement.gHat_P = gHat_P

    if color is not None:
        vizElement.color = toRGBA255(color)
    if range is not None:
        vizElement.range = range
    if markerScale is not None:
        if markerScale < 0.0:
            raise ValueError("markerScale must be a positive float")
        vizElement.markerScale = markerScale
    if isHidden is not None:
        vizElement.isHidden = isHidden
    if fieldOfView is not None:
        if fieldOfView > np.pi or fieldOfView < 0.0:
            raise ValueError(
                f"fieldOfView must be a value between 0 and Pi, not {fieldOfView}"
            )
        vizElement.fieldOfView = fieldOfView
    if label is not None:
        vizElement.label = label

    # viz.locations is a transient queue that also includes changeLocation updates.
    # Track declarations separately for each simulation, including after the first frame.
    if not hasattr(viz, "_stationNameCounts"):
        object.__setattr__(viz, "_stationNameCounts", {})
        object.__setattr__(viz, "_locationDefinitions", {})
    names = viz._stationNameCounts
    names[stationName] = names.get(stationName, 0) + 1
    viz._locationDefinitions[stationName] = vizElement
    viz.locations.append(vizElement)

    return


def changeLocation(
        viz,
        stationName: str,
        parentBodyName: Optional[str] = None,
        r_GP_P: Optional[Sequence[float]] = None,
        lla_GP: Optional[Sequence[float]] = None,
        gHat_P: Optional[Sequence[float]] = None,
        fieldOfView: Optional[Sequence[float]] = None,
        color: Optional[Sequence[float]] = None,
        range: Optional[float] = None,
        markerScale: Optional[float] = None,
        isHidden: Optional[bool] = None,
        label: Optional[str] = None,
        showLabel: Optional[int] = None
):
    """
    Update an existing location before the next visualization frame.

    Omitted options retain their current values. Use an empty string to clear
    a custom label without changing the location's identity.

    :param viz: Visualization interface used to add the location.
    :return: void

    Keyword Args
    ------------
    stationName: str
        Exact name passed to ``addLocation``.
    parentBodyName: str
        Name of the parent body P (spacecraft or planet) on which the location G is positioned.
    r_GP_P: 3-element double-list
        Position of G relative to parent body frame P.
    lla_GP: 3-element double-list
        Position of G relative to parent body in lat/lon/alt coordinates.
    gHat_P: 3-element double-list
        Location normal relative to parent body frame.
    fieldOfView: double
        [rad] FOV angle measured edge-to-edge.
    color: int-list
        Color of the Location.  Can be 4 RGBA integer value (0-255) or a color string.
    range: double
        [m] Range of the ground Location.
    markerScale: double
        Value will be multiplied by default marker scale, values less than 1.0 will decrease size, greater will increase.
    isHidden: bool
        True to hide Location, false to show (vizDefault)
    label: string
        Display text. An empty string uses the station name. Legacy ``NOLABEL`` suppresses text.
    showLabel: int
        Use 1 to show, -1 to hide, or 0 to follow the location label group.
    """

    if showLabel is not None:
        showLabel = assert_trinary(showLabel)
    definitions = getattr(viz, "_locationDefinitions", {})
    vizElement = definitions[stationName]

    # Set location
    if r_GP_P is not None:
        try:
            vizElement.r_GP_P = r_GP_P
        except TypeError:
            vizElement.r_GP_P = simHelpers.EigenVector3d2np(r_GP_P).tolist()
    if lla_GP is not None:
        # find gravity body
        gravBody = next(
            (s for s in viz.gravBodyInformation if s.bodyName == parentBodyName), None
        )
        if gravBody is None:
            raise ValueError(f"Cannot use LLA to set location for {parentBodyName}")

        # convert lat/lon/altitude to fixed frame
        r_GP_P = lla2fixedframe(lla_GP, gravBody.radEquator, gravBody.radiusRatio)
        vizElement.r_GP_P = r_GP_P

    if parentBodyName is not None:
        vizElement.parentBodyName = parentBodyName
    if gHat_P is not None:
        vizElement.gHat_P = gHat_P

    if color is not None:
        vizElement.color = toRGBA255(color)
    if range is not None:
        vizElement.range = range
    if markerScale is not None:
        if markerScale < 0.0:
            raise ValueError("markerScale must be a positive float")
        vizElement.markerScale = markerScale
    if isHidden is not None:
        vizElement.isHidden = isHidden
    if fieldOfView is not None:
        if fieldOfView > np.pi or fieldOfView < 0.0:
            raise ValueError(
                f"fieldOfView must be a value between 0 and Pi, not {fieldOfView}"
            )
        vizElement.fieldOfView = fieldOfView

    if label is not None:
        vizElement.label = label
    if showLabel is not None:
        vizElement.showLabel = showLabel
    viz.locations.append(vizElement)


quadMapList = []


def addQuadMap(viz, ID, parentBodyName, vertices, color, isHidden=None, label=None):
    """
    This method creates a QuadMap element for displaying shaded regions in Vizard.

    :param viz: copy of the vizInterface module
    :return: void

    Keyword Args
    ------------
    ID: int
        The reference ID of the QuadMap instance. Once instantiated, can be used to change the QuadMap settings.
    parentBodyName: str
        Name of the parent body to draw the QuadMap in reference to.
    vertices: single or double-list
        Specifies the internal mesh coordinates of the QuadMap, in body-fixed frame.
    color: int list
        Color of the QuadMap.  Can be 4 RGBA integer value (0-255) or a color string.
    isHidden: bool
        Flag if the QuadMap should be hidden (1) or shown (-1).
        Optional. Default: 0 - if not provided, then the Vizard default settings are used.
    label: str
        Label to display in the center of QuadMap region.
        Optional. Send "NOLABEL" to delete label.
    """
    vizElement = vizInterface.QuadMap()

    vizElement.ID = ID
    vizElement.parentBodyName = parentBodyName
    vizElement.vertices = vizInterface.DoubleVector(vertices)
    vizElement.color = vizInterface.IntVector(toRGBA255(color))

    if isHidden is not None:
        vizElement.isHidden = isHidden
    if label is not None:
        vizElement.label = label

    quadMapList.append(vizElement)
    del viz.quadMaps[:]  # clear settings list to replace it with updated list
    viz.quadMaps = vizInterface.QuadMapVector(quadMapList)

    return


pointLineList = []


def createPointLine(viz, toBodyName, lineColor, fromBodyName=None):
    """
    This method creates a PointLine between two bodies.

    :param viz: copy of the vizInterface module
    :return: void

    Keyword Args
    ------------
    toBodyName: str
        Body which the PointLine points to.
    lineColor: int list
        Color of the PointLine.  Can be 4 RGBA integer value (0-255) or a color string.
    fromBodyName: str
        Body from which PointLine originates.
        Optional, default selects ``firstSpacecraftName``
    """
    global firstSpacecraftName
    vizElement = vizInterface.PointLine()

    if fromBodyName is None:
        fromBodyName = firstSpacecraftName

    vizElement.fromBodyName = fromBodyName
    vizElement.toBodyName = toBodyName
    vizElement.lineColor = toRGBA255(lineColor)

    pointLineList.append(vizElement)
    # clear settings list to replace it with updated list
    del viz.settings.pointLineList[:]
    viz.settings.pointLineList = vizInterface.PointLineConfig(pointLineList)
    return


targetLineList = []


def createTargetLine(viz, toBodyName, lineColor, fromBodyName=None):
    """
    This method creates a TargetLine between two bodies.

    :param viz: copy of the vizInterface module
    :return: void

    Keyword Args
    ------------
    toBodyName: str
        Body which the PointLine points to.
    lineColor: int list
        Color of the PointLine.  Can be 4 RGBA integer value (0-255) or a color string.
    fromBodyName: str
        Body from which PointLine originates.
        Optional, default selects ``firstSpacecraftName``
    """
    global firstSpacecraftName
    vizElement = vizInterface.PointLine()

    if fromBodyName is None:
        fromBodyName = firstSpacecraftName

    vizElement.fromBodyName = fromBodyName
    vizElement.toBodyName = toBodyName
    vizElement.lineColor = toRGBA255(lineColor)

    targetLineList.append(vizElement)
    updateTargetLineList(viz)
    return


def updateTargetLineList(viz):
    # clear settings list to replace it with updated list
    del viz.liveSettings.targetLineList[:]
    viz.liveSettings.targetLineList = vizInterface.PointLineConfig(targetLineList)
    return


def _getMJSceneGeomVizInfos(scene):
    """Return Vizard primitive data grouped by MuJoCo body name."""
    from Basilisk.utilities import RigidBodyKinematics as RBK

    # MuJoCo geom type constants (from mjtGeom enum) - only types with Vizard primitives.
    _MJGEOM_SPHERE = 2
    _MJGEOM_CAPSULE = 3
    _MJGEOM_ELLIPSOID = 4
    _MJGEOM_CYLINDER = 5
    _MJGEOM_BOX = 6

    # Map MuJoCo geom types to Vizard primitive model paths
    _GEOM_TYPE_MAP = {
        _MJGEOM_BOX: "CUBE",
        _MJGEOM_SPHERE: "SPHERE",
        _MJGEOM_CYLINDER: "CYLINDER",
        _MJGEOM_CAPSULE: "CYLINDER",
        _MJGEOM_ELLIPSOID: "SPHERE",
    }

    def geomToVizInfo(geom):
        """Return Vizard primitive data for one supported MuJoCo geom."""
        modelPath = _GEOM_TYPE_MAP.get(geom.type)
        if modelPath is None:
            return None

        # Convert SWIG vector members to plain Python lists so indexing works
        # regardless of how the __getitem__ overload resolves across SWIG versions.
        sz = list(geom.size)
        pos_list = list(geom.pos)
        quat_list = list(geom.quat)
        rgba_list = list(geom.rgba)

        # Compute scale from MuJoCo size.
        if geom.type == _MJGEOM_BOX:
            # MuJoCo size = half-extents, Vizard CUBE default = 1x1x1.
            customScale = [2 * sz[0], 2 * sz[1], 2 * sz[2]]
            multiShapeDimensions = customScale
        elif geom.type == _MJGEOM_SPHERE:
            # MuJoCo size[0] = radius, Vizard SPHERE default diameter = 1.
            customScale = [2 * sz[0], 2 * sz[0], 2 * sz[0]]
            multiShapeDimensions = customScale
        elif geom.type == _MJGEOM_CYLINDER:
            # MuJoCo size[0] = radius, size[1] = half-height.
            # Vizard custom CYLINDER uses z for half-height.
            customScale = [2 * sz[0], 2 * sz[0], sz[1]]
            # Vizard MultiShape CYLINDER uses z for half-height.
            multiShapeDimensions = customScale
        elif geom.type == _MJGEOM_CAPSULE:
            # Approximate as cylinder.
            customScale = [2 * sz[0], 2 * sz[0], sz[1]]
            multiShapeDimensions = customScale
        elif geom.type == _MJGEOM_ELLIPSOID:
            # MuJoCo size = semi-axes.
            customScale = [2 * sz[0], 2 * sz[1], 2 * sz[2]]
            multiShapeDimensions = customScale
        else:
            customScale = [1.0, 1.0, 1.0]
            multiShapeDimensions = customScale

        return {
            "modelPath": modelPath,
            "customScale": customScale,
            "multiShapeDimensions": multiShapeDimensions,
            "offset": pos_list,
            "customRotation": list(RBK.EP2Euler321(quat_list)),
            "multiShapeRotation": list(RBK.EP2MRP(np.array(quat_list))),
            "color": [int(c * 255) for c in rgba_list],
        }

    bodyGeomVizInfos = {}
    geomInfos = scene.getGeomInfos()
    for geomIndex in range(len(geomInfos)):
        geom = geomInfos[geomIndex]
        vizInfo = geomToVizInfo(geom)
        if vizInfo is not None:
            bodyGeomVizInfos.setdefault(geom.bodyName, []).append(vizInfo)

    return bodyGeomVizInfos


def _makeMJSceneMultiShape(vizInfo):
    """Create one Vizard MultiShape primitive from geom visual data."""
    multiShape = vizInterface.MultiShape()
    multiShape.isOn = 1
    multiShape.position = vizInfo["offset"]
    multiShape.currentValue = 1.0  # [-]
    multiShape.maxValue = 1.0  # [-]
    multiShape.positiveColor = vizInterface.IntVector(vizInfo["color"])
    multiShape.negativeColor = vizInterface.IntVector(vizInfo["color"])
    multiShape.shape = vizInfo["modelPath"]
    multiShape.dimensions = vizInfo["multiShapeDimensions"]
    multiShape.rotation = vizInfo["multiShapeRotation"]
    return multiShape


def _appendMJSceneMultiShapes(viz, scData, vizInfos):
    """Attach extra geoms and retain their Python owners on the visualization.

    ``MultiShapeVector`` stores raw C++ pointers, and ``VizSpacecraftData`` is
    copied into the visualization's spacecraft vector. Retain the generated
    shapes on ``viz``, not on the temporary spacecraft proxy or a global list.
    """
    if not vizInfos:
        return

    msmInfo = getattr(scData, "msmInfo", vizInterface.MultiShapeInfo())
    msmList = list(getattr(msmInfo, "msmList", []))
    generatedShapes = [_makeMJSceneMultiShape(vizInfo) for vizInfo in vizInfos]
    # Keep owners alive before exposing their pointers to C++.
    viz._mjSceneMultiShapes.extend(generatedShapes)
    msmList.extend(generatedShapes)
    msmInfo.msmList = vizInterface.MultiShapeVector(msmList)
    scData.msmInfo = msmInfo


def _createCustomModelsFromMJScene(viz, scene, bodyGeomVizInfos=None):
    """Auto-create Vizard custom models from MuJoCo geom data.

    Maps MuJoCo geom types to Vizard primitive shapes and creates custom models
    with the correct size, position, orientation, and color.  If a MuJoCo body
    has multiple geoms, only the first supported geom is used as the replacement
    model.  The caller attaches the remaining geoms as MultiShape primitives
    before each spacecraft entry is pushed into the Vizard spacecraft vector.
    """
    if bodyGeomVizInfos is None:
        bodyGeomVizInfos = _getMJSceneGeomVizInfos(scene)

    for bodyName, vizInfos in bodyGeomVizInfos.items():
        if not vizInfos:
            continue

        baseVizInfo = vizInfos[0]
        createCustomModel(
            viz,
            modelPath=baseVizInfo["modelPath"],
            simBodiesToModify=[bodyName],
            scale=baseVizInfo["customScale"],
            offset=baseVizInfo["offset"],
            rotation=baseVizInfo["customRotation"],
            color=baseVizInfo["color"],
        )


customModelList = []


def createCustomModel(
    viz,
    modelPath,
    simBodiesToModify=None,
    offset=None,
    rotation=None,
    scale=None,
    customTexturePath="",
    normalMapPath="",
    shader=-1,
    color=None,
    *,
    outlineColor=None,
    outlineWidth=2.0,
    outlineBlinkHz=0.0,
):
    """Assign a GLB, OBJ or primitive model to one or more simulated bodies.

    Call this helper after ``enableUnityVisualization()`` and before simulation
    initialization. See :ref:`vizardCustomModels` for a sample model and
    :ref:`vizardCreateCustomModel` for examples of model assignment.

    :param viz: Visualization interface returned by ``enableUnityVisualization()``.
    :param modelPath: Path to a ``.glb`` or ``.obj`` file, or a primitive name such as
        ``CUBE``, ``CYLINDER``, ``CAPSULE`` or ``SPHERE``. For playback, paths starting
        with ``./`` are relative to the recording. Use absolute paths for live streaming.
    :param simBodiesToModify: Nonempty list of body names. Defaults to the first
        spacecraft. Use ``["ALL_SPACECRAFT"]`` to target every spacecraft.
    :param offset: Three body-axis offsets in meters. Defaults to ``[0, 0, 0]``.
    :param rotation: 3-2-1 Euler angles in radians. Defaults to ``[0, 0, 0]``.
    :param scale: Three body-axis scale factors. Defaults to ``[1, 1, 1]``.
    :param customTexturePath: Optional path to a texture that replaces imported
        materials. Omit it to keep embedded GLB or referenced OBJ materials.
    :param normalMapPath: Optional normal map used with ``customTexturePath``.
    :param shader: OBJ material shader. Use ``-1`` (default) or ``0`` for Unity
        Standard (Specular setup), or ``1`` for Unity Standard.
    :param color: Optional color name or list of four RGBA integers to override the material's base color.
    :param outlineColor: Optional color name or four RGBA integers for the spacecraft silhouette.
        Set this on the parent spacecraft to include its attached parts.
    :param outlineWidth: Outer width in display-scaled pixels from 0 to 8.
    :param outlineBlinkHz: Outline blink frequency in display time. Zero gives a steady line.
    :raises ValueError: If the body list is empty or the shader is outside the range
        from ``-1`` to ``1``.
    :return: ``None``. The model assignment is added to the visualization settings.
    """
    global firstSpacecraftName
    vizElement = vizInterface.CustomModel()

    if offset is None:
        offset = [0.0, 0.0, 0.0]
    if rotation is None:
        rotation = [0.0, 0.0, 0.0]
    if scale is None:
        scale = [1.0, 1.0, 1.0]
    if simBodiesToModify is None:
        simBodiesToModify = [firstSpacecraftName]

    vizElement.modelPath = modelPath
    vizElement.offset = offset
    vizElement.rotation = rotation
    vizElement.scale = scale
    vizElement.customTexturePath = customTexturePath
    vizElement.normalMapPath = normalMapPath
    vizElement.shader = assert_option(shader, low=-1, high=1)
    if len(simBodiesToModify) == 0:
        raise ValueError("simBodiesToModify must be a non-empty list of strings")
    vizElement.simBodiesToModify = vizInterface.StringVector(simBodiesToModify)

    if color is not None:
        vizElement.color = vizInterface.IntVector(toRGBA255(color) if isinstance(color, str) else color)

    if outlineColor is not None:
        outline = modelOutline(outlineColor, width=outlineWidth, blinkHz=outlineBlinkHz)
        # Set the spacecraft state, not the shared model asset. Indexing returns a native reference.
        for index in range(len(viz.scData)):
            craft = viz.scData[index]
            if not craft.parentSpacecraftName and (
                simBodiesToModify[0] == "ALL_SPACECRAFT" or craft.spacecraftName in simBodiesToModify
            ):
                craft.modelOutline = outline

    customModelList.append(vizElement)
    # clear settings list to replace it with updated list
    del viz.settings.customModelList[:]
    viz.settings.customModelList = vizInterface.CustomModelConfig(customModelList)
    return


actuatorGuiSettingList = []


def setActuatorGuiSetting(
    viz,
    spacecraftName=None,
    viewThrusterPanel=None,
    viewThrusterHUD=None,
    viewRWPanel=None,
    viewRWHUD=None,
    showThrusterLabels=None,
    showRWLabels=None,
):
    """
    This method sets the actuator GUI properties for a particular spacecraft.  If no ``spacecraftName`` is
    provided, then the name of the first spacecraft in the simulation is assumed.

    :param viz: copy of the vizInterface module
    :return: void

    Keyword Args
    ------------
    spacecraftName: str
        The name of the spacecraft for which the actuator GUI options are set.
        Default: If not provided, then the name of the first spacecraft in the simulation is used.
    viewThrusterPanel: bool
        flag if the GUI panel should be shown illustrating the thruster states
        Default: if not provided, then the Vizard default settings are used
    viewRWPanel: bool
        flag if the GUI panel should be shown illustrating the reaction wheel states
        Default: if not provided, then the Vizard default settings are used
    viewThrusterHUD: bool
        flag if the HUD visualization of the thruster states should be shown
        Default: if not provided, then the Vizard default settings are used
    viewRWHUD: bool
        flag if the HUD visualization of the reaction wheel states should be shown
        Default: if not provided, then the Vizard default settings are used
    showThrusterLabels: bool
        flag if the thruster labels should be shown
        Default: if not provided, then the Vizard default settings are used
    showRWLabels: bool
        flag if the reaction wheel labels should be shown
        Default: if not provided, then the Vizard default settings are used

    """
    global firstSpacecraftName
    vizElement = vizInterface.ActuatorGuiSettings()

    if spacecraftName is None:
        spacecraftName = firstSpacecraftName

    vizElement.spacecraftName = spacecraftName

    if viewThrusterPanel is not None:
        vizElement.viewThrusterPanel = viewThrusterPanel
    if viewThrusterHUD is not None:
        vizElement.viewThrusterHUD = viewThrusterHUD
    if viewRWPanel is not None:
        vizElement.viewRWPanel = viewRWPanel
    if viewRWHUD is not None:
        vizElement.viewRWHUD = viewRWHUD
    if showThrusterLabels is not None:
        vizElement.showThrusterLabels = showThrusterLabels
    if showRWLabels is not None:
        vizElement.showRWLabels = showRWLabels

    actuatorGuiSettingList.append(vizElement)
    # clear settings list to replace it with updated list
    del viz.settings.actuatorGuiSettingsList[:]
    viz.settings.actuatorGuiSettingsList = vizInterface.ActuatorGuiSettingsConfig(
        actuatorGuiSettingList
    )
    return


instrumentGuiSettingList = []


def setInstrumentGuiSetting(
    viz,
    spacecraftName=None,
    viewCSSPanel=0,
    viewCSSCoverage=0,
    viewCSSBoresight=0,
    showCSSLabels=0,
    showGenericSensorLabels=0,
    showTransceiverLabels=0,
    showTransceiverFrustum=0,
    showTransceiverFrustrum=0,
    showGenericStoragePanel=0,
    showMultiShapeLabels=0,
):
    """
    This method sets the instrument GUI properties for a particular spacecraft.  If no ``spacecraftName`` is
    provided, then the name of the first spacecraft in the simulation is assumed.

    :param viz: copy of the vizInterface module
    :return: void

    Keyword Args
    ------------
    spacecraftName: str
        The name of the spacecraft for which the actuator GUI options are set.
        Default: 0 - If not provided, then the name of the first spacecraft in the simulation is used.
    viewCSSPanel: int
        flag if the GUI panel should be shown (1) or hidden (-1) illustrating the CSS states
        Default: 0 - if not provided, then the Vizard default settings are used
    viewCSSCoverage: int
        flag if the HUD spherical coverage of the CSS states should be shown (1) or hidden (-1)
        Default: 0 - if not provided, then the Vizard default settings are used
    viewCSSBoresight: int
        flag if the HUD boresight axes of the CSS states should be shown (1) or hidden (-1)
        Default: 0 - if not provided, then the Vizard default settings are used
    showCSSLabels: int
        flag if the CSS labels should be shown (1) or hidden (-1)
        Default: 0 - if not provided, then the Vizard default settings are used
    showGenericSensorLabels: int
        flag if the generic sensor labels should be shown (1) or hidden (-1)
        Default: 0 - if not provided, then the Vizard default settings are used
    showTransceiverLabels: int
        flag if the generic sensor labels should be shown (1) or hidden (-1)
        Default: 0 - if not provided, then the Vizard default settings are used
    showTransceiverFrustum: int
        flag if the generic sensor labels should be shown (1) or hidden (-1)
        Default: 0 - if not provided, then the Vizard default settings are used
    showGenericStoragePanel: int
        flag if the generic sensor labels should be shown (1) or hidden (-1)
        Default: 0 - if not provided, then the Vizard default settings are used
    showMultiShapeLabels: int
        flag if the generic sensor labels should be shown (1) or hidden (-1)
        Default: 0 - if not provided, then the Vizard default settings are used
    """
    global firstSpacecraftName
    vizElement = vizInterface.InstrumentGuiSettings()

    if spacecraftName is None:
        spacecraftName = firstSpacecraftName

    vizElement.spacecraftName = spacecraftName
    vizElement.viewCSSPanel = assert_trinary(viewCSSPanel, default=0)
    vizElement.viewCSSCoverage = assert_trinary(viewCSSCoverage, default=0)
    vizElement.viewCSSBoresight = assert_trinary(viewCSSBoresight, default=0)
    vizElement.showCSSLabels = assert_trinary(showCSSLabels, default=0)
    vizElement.showGenericSensorLabels = assert_trinary(
        showGenericSensorLabels, default=0
    )
    vizElement.showTransceiverLabels = assert_trinary(showTransceiverLabels, default=0)
    vizElement.showTransceiverFrustum = assert_trinary(
        showTransceiverFrustum, default=0
    )
    if showTransceiverFrustrum:
        transceiverFrustrum(vizElement, showTransceiverFrustrum)
    vizElement.showGenericStoragePanel = assert_trinary(
        showGenericStoragePanel, default=0
    )
    vizElement.showMultiShapeLabels = assert_trinary(showMultiShapeLabels, default=0)

    instrumentGuiSettingList.append(vizElement)
    # clear settings list to replace it with updated list
    del viz.settings.instrumentGuiSettingsList[:]
    viz.settings.instrumentGuiSettingsList = vizInterface.InstrumentGuiSettingsConfig(
        instrumentGuiSettingList
    )
    return

@deprecated.deprecated("2026/10/11", "Use showTransceiverFrustum instead of showTransceiverFrustrum")
def transceiverFrustrum(vizElement, showTransceiverFrustrum):
    vizElement.showTransceiverFrustum = assert_trinary(
        showTransceiverFrustrum, default=0
    )

coneInOutList = []


def createConeInOut(
    viz,
    toBodyName,
    coneColor,
    isKeepIn,
    normalVector_B,
    incidenceAngle,
    coneHeight,
    fromBodyName=None,
    position_B=None,
    coneName="",
):
    """
    This method creates a ``KeepOutInCone``.

    :param viz: copy of the vizInterface module
    :return: void

    Keyword Args
    ------------
    fromBodyName: str
        Name of body to attach cone onto.
        Optional, default selects ``firstSpacecraftName``
    toBodyName: str
        Detect changes if this body has impingement on cone.
    coneColor: int list
        Color of the KeepOutInCone.  Can be 4 RGBA integer value (0-255) or a color string.
    isKeepIn: bool
        True -> keep-in cone created, False -> keep-out cone created
    position_B: 3-element double-list
        [m] Cone start relative to from-body coordinate frame.
        Optional, default [0.0, 0.0, 0.0]
    normalVector_B: 3-element double-list
        Cone normal direction vector
    incidenceAngle: double
        [rad] Cone incidence angle
    coneHeight: double
        [m] Sets height of visible cone (aesthetic only, does not impact function)
    coneName: str
        Cone name, if unspecified, viz will autogenerate name
    """
    global firstSpacecraftName
    vizElement = vizInterface.KeepOutInCone()

    if fromBodyName is None:
        fromBodyName = firstSpacecraftName
    if position_B is None:
        position_B = [0.0, 0.0, 0.0]

    vizElement.fromBodyName = fromBodyName
    vizElement.toBodyName = toBodyName
    vizElement.coneColor = toRGBA255(coneColor)
    vizElement.isKeepIn = isKeepIn
    vizElement.position_B = position_B
    vizElement.normalVector_B = normalVector_B
    vizElement.incidenceAngle = incidenceAngle
    vizElement.coneHeight = coneHeight
    vizElement.coneName = coneName

    coneInOutList.append(vizElement)
    del viz.settings.coneList[:]  # clear settings list to replace it with updated list
    viz.settings.coneList = vizInterface.KeepOutInConeConfig(coneInOutList)
    return


stdCameraList = []


def createStandardCamera(
    viz,
    spacecraftName=None,
    setMode=None,
    showHUDElementsInImage=None,
    setView=None,
    fieldOfView=-1,
    bodyTarget="",
    pointingVector_B=None,
    position_B=None,
    displayName=None,
):
    """
    This method creates a Standard Camera.

    :param viz: copy of the vizInterface module
    :return: camera instance

    Keyword Args
    ------------
    spacecraftName: str
        Name of spacecraft to attach camera onto.
        Optional, default selects ``firstSpacecraftName``
    setMode: int
        0 -> body targeting, 1 -> pointing vector (default).
    showHUDElementsInImage: int
        Value of 0 (protobuffer default) to use viz default, -1 for false, 1 for true
    setView: int
        0 -> nadir (default), 1 -> orbit normal, 2 -> along track. This is a setting for body targeting mode.
    fieldOfView: double
        [rad] FOV angle measured edge-to-edge, -1 to use viz default.
    bodyTarget: str
        Name of body camera should point to (default to first celestial body in messages). This is a setting for body targeting mode.
    pointingVector_B: 3-element double-list
        Camera pointing vector in the spacecraft body frame.
        Optional, default [1.0, 0.0, 0.0]
    position_B: 3-element double-list
        If a non-zero vector, this determines the location of the camera.  If a zero vector, then the camera is placed outside the spacecraft along the pointing vector direction.
        Optional, default [0.0, 0.0, 0.0]
    displayName: str
        Name of the standard camera panel.
        Optional
    """
    global firstSpacecraftName
    cam = vizInterface.StdCameraSettings()

    if spacecraftName is None:
        spacecraftName = firstSpacecraftName
    if pointingVector_B is None:
        pointingVector_B = [1.0, 0.0, 0.0]
    if position_B is None:
        position_B = [0.0, 0.0, 0.0]

    cam.spacecraftName = spacecraftName
    cam.showHUDElementsInImage = assert_trinary(showHUDElementsInImage, default=0)
    cam.fieldOfView = fieldOfView
    cam.bodyTarget = bodyTarget
    cam.pointingVector_B = pointingVector_B
    cam.position_B = position_B

    if setMode is not None:
        cam.setMode = assert_option(setMode, low=0, high=1)
    if setView is not None:
        cam.setView = assert_option(setView, low=0, high=2)
    if displayName is not None:
        cam.displayName = displayName

    stdCameraList.append(cam)
    # clear settings list to replace it with updated list
    del viz.settings.stdCameraList[:]
    viz.settings.stdCameraList = vizInterface.StdCameraConfig(stdCameraList)
    return cam


def createCameraConfigMsg(
    viz,
    cameraID,
    fieldOfView,
    resolution,
    cameraPos_B,
    sigma_CB,
    parentName=None,
    renderRate=None,
    skyBox="",
    postProcessingOn=0,
    ppFocusDistance=None,
    ppAperature=None,
    ppFocalLength=None,
    ppMaxBlurSize=None,
    updateCameraParameters=False,
    renderMode=False,
    depthMapClippingPlanes=None,
    showHUDElementsInImage=None,
):
    """
    This method configures camera settings.

    :param viz: copy of the vizInterface module
    :return: Tuple containing the camera configuration payload and its registered
        input message.

    Keyword Args
    ------------
    cameraID: int
        ID of the camera that took the snapshot.
    parentName: str
        Name of the parent body to which the camera should be attached
        Optional, default is ``firstSpacecraftName``
    fieldOfView: double
        [rad] Camera FOV, edge-to-edge along camera y-axis.
    resolution: 2-element int-list
        Camera resolution, width/height in pixels.
    renderRate: float
        [s] Interval between image requests, stored in nanoseconds in the payload.
        Set ``viz.saveCameraImagesInVizard = True`` to also request periodic
        screenshots at this interval. Zero (the default) disables both.
    cameraPos_B: 3-element double-list
        [m] Camera position in body frame.
    sigma_CB: 3-element double-list
        MRP defining the orientation of the camera frame relative to the body frame.
    skyBox: str
        String containing the star field preference.
    postProcessingOn: int
        Enable post-processing of camera image. Value of 0 (protobuffer default) to use viz default which is off, -1 for false, 1 for true.
    ppFocusDistance: double
        Distance to the point of focus, minimum value of 0.1, Value of 0 to turn off this parameter entirely.
    ppAperature: double
        Ratio of the aperture (known as f-stop or f-number). The smaller the value is, the shallower the depth of field is. Valid Setting Range: 0.05 to 32. Value of 0 to turn off this parameter entirely.
    ppFocalLength: double
        Valid setting range: 0.001m to 0.3m. Value of 0 to turn off this parameter entirely.
    ppMaxBlurSize: int
        Convolution kernel size of the bokeh filter, which determines the maximum radius of bokeh. It also affects the performance (the larger the kernel is, the longer the GPU time is required). Depth textures Value of 1 for Small, 2 for Medium, 3 for Large, 4 for Extra Large. Value of 0 to turn off this parameter entirely.
    updateCameraParameters: int
        If true, commands camera to update Instrument Camera to current message's parameters.
    renderMode: int
        Value of 0 to render visual image (default), value of 1 to render depth buffer to image.
    depthMapClippingPlanes: 2-element double-list
        [m] Set the bounds of rendered depth map by setting the near and far clipping planes when in renderMode=1 (depthMap mode). Default values of 0.1 and 100.
    showHUDElementsInImage: int
        Value of 0 (protobuffer default) to use viz default, -1 for false, 1 for true
    """
    global firstSpacecraftName
    cameraConfigMsgPayload = messaging.CameraConfigMsgPayload()

    if parentName is None:
        parentName = firstSpacecraftName

    cameraConfigMsgPayload.cameraID = cameraID
    cameraConfigMsgPayload.parentName = parentName
    cameraConfigMsgPayload.fieldOfView = fieldOfView
    cameraConfigMsgPayload.resolution = resolution
    cameraConfigMsgPayload.cameraPos_B = cameraPos_B
    cameraConfigMsgPayload.sigma_CB = sigma_CB
    cameraConfigMsgPayload.skyBox = skyBox
    cameraConfigMsgPayload.postProcessingOn = assert_trinary(
        postProcessingOn, default=0
    )
    cameraConfigMsgPayload.updateCameraParameters = int(updateCameraParameters)
    cameraConfigMsgPayload.renderMode = int(renderMode)
    cameraConfigMsgPayload.showHUDElementsInImage = assert_trinary(
        showHUDElementsInImage, default=0
    )

    if renderRate is not None:  # convert to nano-seconds
        cameraConfigMsgPayload.renderRate = int(renderRate * 1e9)
    if ppFocusDistance is not None:
        if ppFocusDistance != 0 and ppFocusDistance < 0.1:
            raise ValueError("ppFocusDistance must be 0 or greater than 0.1")
        cameraConfigMsgPayload.ppFocusDistance = ppFocusDistance
    if ppAperature is not None:
        if ppAperature != 0 and (ppAperature < 0.05 or ppAperature > 32):
            raise ValueError("ppAperature must be 0 or within [0.05, 32]")
        cameraConfigMsgPayload.ppAperture = ppAperature
    if ppFocalLength is not None:
        if ppFocalLength != 0 and (ppFocalLength < 0.001 or ppFocalLength > 0.3):
            raise ValueError("ppFocalLength must be 0 or within [0.001, 0.3]")
        cameraConfigMsgPayload.ppFocalLength = ppFocalLength
    if ppMaxBlurSize is not None:
        cameraConfigMsgPayload.ppMaxBlurSize = assert_option(
            ppMaxBlurSize, low=0, high=4
        )
    if depthMapClippingPlanes is not None:
        if not cameraConfigMsgPayload.renderMode:
            raise ValueError(
                "depthMapClippingPlanes can only be set when renderMode is 1 (depthMap)."
            )
        cameraConfigMsgPayload.depthMapClippingPlanes = depthMapClippingPlanes
    else:
        cameraConfigMsgPayload.depthMapClippingPlanes = [-1.0, -1.0]

    cameraConfigMsg = messaging.CameraConfigMsg().write(cameraConfigMsgPayload)
    # need to add code to retain camera config msg in memory.  Below
    # the function makes vizInterface subscribe to the pointer to this Msg object
    viz.addCamMsgToModule(cameraConfigMsg)

    return cameraConfigMsgPayload, cameraConfigMsg


def ensure_correct_len_list(input, length, depth=1):
    # Allow lists of all None to pass through as long as they are the correct length
    if (
        isinstance(input, list)
        and all([i is None for i in input])
        and len(input) == length
    ):
        return input

    current_depth = 0
    level = input
    while isinstance(level, list):
        current_depth += 1
        # Skip over Nones when checking shapes at a given level
        level = next((item for item in level if item is not None), None)
        # A dict at this level is a valid terminal element (e.g. {"bodyName": [sensors]}
        # for per-body addressing in MJScene).  Count it as one more depth level so
        # the outer list is not spuriously wrapped.
        if isinstance(level, dict):
            current_depth += 1
            break

    for _ in range(current_depth, depth):
        input = [input]

    if len(input) != length:
        raise ValueError(f"List length should be {length}, not {len(input)}")

    return input


def _resolveBodyVisual(visual_entry, body_name, is_hub):
    """Return the visual element list for one body within an MJScene.

    *visual_entry* is the value at ``someList[c]`` when the corresponding
    entry in ``scList`` is an :ref:`MJScene`.  It may be:

    * ``None`` - no visuals for any body in this scene.
    * A ``dict`` mapping body names to their visual-element lists - used to
      target specific bodies (hub *or* child).
    * Any other value (e.g. a plain list) - applied to hub bodies only;
      child bodies receive ``None``.
    """
    if visual_entry is None:
        return None
    if isinstance(visual_entry, dict):
        return visual_entry.get(body_name)
    return visual_entry if is_hub else None


def _registerVizardSpacecraftName(spacecraftName, usedSpacecraftNames):
    """Record one emitted Vizard spacecraft name and reject duplicates."""
    if usedSpacecraftNames is None:
        return
    if spacecraftName in usedSpacecraftNames:
        raise ValueError(
            "Vizard spacecraft name "
            f"'{spacecraftName}' is used more than once. "
            "Use unique Spacecraft.ModelTag values, MJScene body names, and "
            "tuple names in scList."
        )
    usedSpacecraftNames.add(spacecraftName)


def _applyVisuals(
    scData,
    *,
    cssList=None,
    genericSensorList=None,
    ellipsoidList=None,
    lightList=None,
    genericStorageList=None,
    transceiverList=None,
    spriteList=None,
    spriteStyleInMsgList=None,
    modelOutlineList=None,
    modelOutlineInMsgList=None,
    modelDictionaryKeyList=None,
    logoTextureList=None,
    oscOrbitColorList=None,
    trueOrbitColorList=None,
    trueOrbitColorInMsgList=None,
    groundTrackColorList=None,
    groundTrackBodyNameList=None,
    msmInfoList=None,
):
    """Attach pre-resolved visual element lists directly to a VizSpacecraftData.

    Unlike :func:`_handleSubComponents`, the parameters here are the already-
    resolved lists for a *single* body (not indexed by spacecraft position).
    Reaction-wheel and thruster effectors are omitted because those are
    modelled as MuJoCo joints / actuators, not Basilisk effector objects.
    """
    if cssList:
        cssDeviceList = [css.cssConfigLogOutMsg.addSubscriber() for css in cssList]
        scData.cssInMsgs = messaging.CSSConfigLogMsgInMsgsVector(cssDeviceList)

    if genericSensorList:
        scData.genericSensorList = vizInterface.GenericSensorVector(list(genericSensorList))

    if ellipsoidList:
        scData.ellipsoidList = vizInterface.EllipsoidVector(list(ellipsoidList))

    if lightList:
        scData.lightList = vizInterface.LightVector(list(lightList))

    if genericStorageList:
        gsdList = []
        for gsd in genericStorageList:
            if len(gsd.color) > 1:
                if len(gsd.color) / 4 != len(gsd.thresholds) + 1:
                    print(
                        "ERROR: vizSupport: generic storage "
                        + gsd.label
                        + " threshold list does not have the correct dimension.  "
                        "It should be 1 smaller than the list of colors."
                    )
                    exit(1)
            else:
                if len(gsd.thresholds) > 0:
                    print(
                        "ERROR: vizSupport: generic storage "
                        + gsd.label
                        + " threshold list is set, but no multiple of colors are provided."
                    )
                    exit(1)
            gsdList.append(gsd)
        scData.genericStorageList = vizInterface.GenericStorageVector(gsdList)

    if transceiverList:
        scData.transceiverList = vizInterface.TransceiverVector(list(transceiverList))

    if spriteList is not None:
        scData.spacecraftSprite = spriteList
    if spriteStyleInMsgList is not None:
        scData.spriteStyleInMsg = spriteStyleInMsgList
    if modelOutlineList is not None:
        scData.modelOutline = modelOutlineList
    if modelOutlineInMsgList is not None:
        scData.modelOutlineInMsg = modelOutlineInMsgList

    if modelDictionaryKeyList is not None:
        scData.modelDictionaryKey = modelDictionaryKeyList

    if logoTextureList is not None:
        scData.logoTexture = logoTextureList

    if oscOrbitColorList is not None:
        scData.oscOrbitLineColor = vizInterface.IntVector(oscOrbitColorList)

    if trueOrbitColorList is not None:
        scData.trueTrajectoryLineColor = vizInterface.IntVector(trueOrbitColorList)

    if trueOrbitColorInMsgList is not None:
        scData.trueTrajectoryLineColorInMsg = trueOrbitColorInMsgList

    if groundTrackColorList is not None:
        scData.groundTrackLineColor = vizInterface.IntVector(groundTrackColorList)

    if groundTrackBodyNameList is not None:
        scData.groundTrackBodyName = groundTrackBodyNameList

    if msmInfoList is not None:
        scData.msmInfo = msmInfoList


def _handleMJScene(viz, sc, scSim, c, planetNameList, planetInfoList, spiceMsgList, *,
                   cssList, genericSensorList, ellipsoidList, lightList,
                   genericStorageList, transceiverList, spriteList,
                   modelDictionaryKeyList, logoTextureList, oscOrbitColorList,
                   trueOrbitColorList, trueOrbitColorInMsgList,
                   groundTrackColorList, groundTrackBodyNameList, msmInfoList,
                   usedSpacecraftNames=None, spriteStyleInMsgList=None,
                   modelOutlineList=None, modelOutlineInMsgList=None):
    """Register all MJScene bodies with the vizInterface messenger.

    Each world-parented MuJoCo body is emitted as an individual Vizard
    spacecraft.  Non-root MuJoCo bodies are emitted as child spacecraft using
    their MuJoCo parent body name as ``parentSpacecraftName``.

    Gravity bodies are pulled from the ``_vizGravBodies`` attribute on the
    scene if present.  Set this before calling
    :func:`enableUnityVisualization`::

        scene._vizGravBodies = gravFactory.gravBodies

    Visual elements (CSS, lights, sensors, etc.) follow the same list-per-
    spacecraft convention as the rest of :func:`enableUnityVisualization`.
    The entry at index *c* for each visual-element list may be:

    * ``None`` - no visuals.
    * A plain list / object - applied to root (world-parented) bodies only.
    * A ``dict {bodyName: list}`` - applied per named body (hub or child).
    """
    bodyNames = sc.getBodyNames()

    rootBodyNames = [name for name in bodyNames if sc.getBodyParentName(name) == "world"]
    if not rootBodyNames:
        raise ValueError(
            "MJScene has no world-parented body. Cannot determine Vizard spacecraft roots."
        )

    # Collect gravity bodies attached by the user for Vizard planet display.
    _registerGravBodies(
        scSim, list((getattr(sc, "_vizGravBodies", None) or {}).values()),
        planetNameList, planetInfoList, spiceMsgList,
    )

    def _visuals(name, is_hub):
        """Build kwargs for _applyVisuals for one body."""
        def resolve(lst):
            return _resolveBodyVisual(lst[c] if lst else None, name, is_hub)

        return dict(
            cssList=resolve(cssList),
            genericSensorList=resolve(genericSensorList),
            ellipsoidList=resolve(ellipsoidList),
            lightList=resolve(lightList),
            genericStorageList=resolve(genericStorageList),
            transceiverList=resolve(transceiverList),
            spriteList=resolve(spriteList),
            spriteStyleInMsgList=resolve(spriteStyleInMsgList),
            modelOutlineList=resolve(modelOutlineList),
            modelOutlineInMsgList=resolve(modelOutlineInMsgList),
            modelDictionaryKeyList=resolve(modelDictionaryKeyList),
            logoTextureList=resolve(logoTextureList),
            oscOrbitColorList=resolve(oscOrbitColorList),
            trueOrbitColorList=resolve(trueOrbitColorList),
            trueOrbitColorInMsgList=resolve(trueOrbitColorInMsgList),
            groundTrackColorList=resolve(groundTrackColorList),
            groundTrackBodyNameList=resolve(groundTrackBodyNameList),
            msmInfoList=resolve(msmInfoList),
        )

    bodyGeomVizInfos = _getMJSceneGeomVizInfos(sc)

    for hubName in rootBodyNames:
        scData = vizInterface.VizSpacecraftData()
        _registerVizardSpacecraftName(hubName, usedSpacecraftNames)
        scData.spacecraftName = hubName
        scData.scStateInMsg.subscribeTo(sc.getBody(hubName).getOrigin().stateOutMsg)
        _applyVisuals(scData, **_visuals(hubName, is_hub=True))
        _appendMJSceneMultiShapes(viz, scData, bodyGeomVizInfos.get(hubName, [])[1:])
        viz.scData.push_back(scData)

    for name in bodyNames:
        if name in rootBodyNames:
            continue
        scData = vizInterface.VizSpacecraftData()
        _registerVizardSpacecraftName(name, usedSpacecraftNames)
        scData.spacecraftName = name
        scData.parentSpacecraftName = sc.getBodyParentName(name)
        scData.scStateInMsg.subscribeTo(sc.getBody(name).getOrigin().stateOutMsg)
        _applyVisuals(scData, **_visuals(name, is_hub=False))
        _appendMJSceneMultiShapes(viz, scData, bodyGeomVizInfos.get(name, [])[1:])
        viz.scData.push_back(scData)

    _createCustomModelsFromMJScene(viz, sc, bodyGeomVizInfos)


def _registerGravBodies(scSim, gravBodies, planetNameList, planetInfoList, spiceMsgList):
    """Register a list of gravity bodies for Vizard planet display.

    Deduplicates by planet name across all spacecraft/scenes in the simulation.
    Called by both :func:`_handleSpacecraft` and :func:`_handleMJScene`.
    """
    kept = getattr(scSim, "_kept_grav_bodies", {})
    for gravBody in gravBodies:
        if gravBody.planetName not in kept:
            kept[gravBody.planetName] = gravBody
            planetNameList.append(gravBody.planetName)
            planetInfo = vizInterface.GravBodyInfo()
            planetInfo.bodyName = getattr(gravBody, "displayName", "") or gravBody.planetName
            planetInfo.mu = gravBody.mu
            planetInfo.radEquator = gravBody.radEquator
            planetInfo.radiusRatio = gravBody.radiusRatio
            planetInfo.modelDictionaryKey = gravBody.modelDictionaryKey
            planetInfoList.append(planetInfo)
            spiceMsgList.append(gravBody.planetBodyInMsg)
    scSim._kept_grav_bodies = kept


def _handleSpacecraft(scSim, sc, scData, planetNameList, planetInfoList, spiceMsgList):
    """Populate scData for a Spacecraft entry and collect grav body info.

    Returns the spacecraftParentName for use by subsequent effector entries.
    """
    scData.spacecraftName = sc.ModelTag
    scData.scStateInMsg.subscribeTo(sc.scStateOutMsg)
    mass_msg = getattr(sc, "scMassOutMsg", None)
    if mass_msg is not None:
        scData.scMassInMsg.subscribeTo(mass_msg)

    gravBodies = list(getattr(getattr(sc, "gravField", None), "gravBodies", []))
    _registerGravBodies(scSim, gravBodies, planetNameList, planetInfoList, spiceMsgList)

    return sc.ModelTag


def _handleEffector(sc, scData, spacecraftParentName):
    """Populate scData for an effector tuple (name, stateOutMsg) entry."""
    scData.parentSpacecraftName = spacecraftParentName
    scData.spacecraftName = sc[0]
    scData.scStateInMsg.subscribeTo(sc[1])


def _handleSubComponents(
    scData,
    c,
    *,
    rwEffectorList,
    thrEffectorList,
    thrColors,
    cssList,
    genericSensorList,
    ellipsoidList,
    lightList,
    genericStorageList,
    transceiverList,
    spriteList,
    spriteStyleInMsgList=None,
    modelOutlineList=None,
    modelOutlineInMsgList=None,
    modelDictionaryKeyList,
    logoTextureList,
    oscOrbitColorList,
    trueOrbitColorList,
    trueOrbitColorInMsgList,
    groundTrackColorList,
    groundTrackBodyNameList,
    msmInfoList,
):
    """Attach all per-spacecraft effector and display data to scData."""
    if rwEffectorList:
        rwList = []
        if rwEffectorList[c] is not None:
            for rwLogMsg in rwEffectorList[c].rwOutMsgs:
                rwList.append(rwLogMsg.addSubscriber())
        scData.rwInMsgs = messaging.RWConfigLogMsgInMsgsVector(rwList)

    if thrEffectorList:
        thrList = []
        thrInfo = []
        if thrEffectorList[c] is not None:
            clusterCounter = 0
            for thrEff in thrEffectorList[c]:
                thSet = vizInterface.ThrClusterMap()
                thSet.thrTag = thrEff.ModelTag
                if thrColors:
                    if thrColors[c] is not None:
                        thSet.color = thrColors[c][clusterCounter]
                # optionally offset the thruster positions, useful for effector branching corrections
                if scData.parentSpacecraftName != "":
                    thSet.thrOffset = thrEff.r_PcP_P
                for thrLogMsg in thrEff.thrusterOutMsgs:
                    thrList.append(thrLogMsg.addSubscriber())
                    thrInfo.append(thSet)
                clusterCounter += 1
        scData.thrInMsgs = messaging.THROutputMsgInMsgsVector(thrList)
        scData.thrInfo = vizInterface.ThrClusterVector(thrInfo)

    if cssList:
        cssDeviceList = []
        if cssList[c] is not None:
            for css in cssList[c]:
                cssDeviceList.append(css.cssConfigLogOutMsg.addSubscriber())
            scData.cssInMsgs = messaging.CSSConfigLogMsgInMsgsVector(cssDeviceList)

    if genericSensorList:
        gsList = []
        if genericSensorList[c] is not None:
            for gs in genericSensorList[c]:
                gsList.append(gs)
            scData.genericSensorList = vizInterface.GenericSensorVector(gsList)

    if ellipsoidList:
        elList = []
        if ellipsoidList[c] is not None:
            for el in ellipsoidList[c]:
                elList.append(el)
            scData.ellipsoidList = vizInterface.EllipsoidVector(elList)

    if lightList:
        liList = []
        if lightList[c] is not None:
            for li in lightList[c]:
                liList.append(li)
            scData.lightList = vizInterface.LightVector(liList)

    if genericStorageList:
        gsdList = []
        if genericStorageList[c] is not None:
            for gsd in genericStorageList[c]:
                if len(gsd.color) > 1:
                    if len(gsd.color) / 4 != len(gsd.thresholds) + 1:
                        print(
                            "ERROR: vizSupport: generic storage "
                            + gsd.label
                            + " threshold list does not have the correct dimension.  "
                            "It should be 1 smaller than the list of colors."
                        )
                        exit(1)
                else:
                    if len(gsd.thresholds) > 0:
                        print(
                            "ERROR: vizSupport: generic storage "
                            + gsd.label
                            + " threshold list is set, but no multiple of colors are provided."
                        )
                        exit(1)
                gsdList.append(gsd)
            scData.genericStorageList = vizInterface.GenericStorageVector(gsdList)

    if transceiverList:
        tcList = []
        if transceiverList[c] is not None:
            for tc in transceiverList[c]:
                tcList.append(tc)
            scData.transceiverList = vizInterface.TransceiverVector(tcList)

    if spriteList and spriteList[c] is not None:
        scData.spacecraftSprite = spriteList[c]
    if spriteStyleInMsgList and spriteStyleInMsgList[c] is not None:
        scData.spriteStyleInMsg = spriteStyleInMsgList[c]
    if modelOutlineList and modelOutlineList[c] is not None:
        scData.modelOutline = modelOutlineList[c]
    if modelOutlineInMsgList and modelOutlineInMsgList[c] is not None:
        scData.modelOutlineInMsg = modelOutlineInMsgList[c]

    if modelDictionaryKeyList and modelDictionaryKeyList[c] is not None:
        scData.modelDictionaryKey = modelDictionaryKeyList[c]

    if logoTextureList and logoTextureList[c] is not None:
        scData.logoTexture = logoTextureList[c]

    if oscOrbitColorList and oscOrbitColorList[c] is not None:
        scData.oscOrbitLineColor = vizInterface.IntVector(oscOrbitColorList[c])

    if trueOrbitColorList and trueOrbitColorList[c] is not None:
        scData.trueTrajectoryLineColor = vizInterface.IntVector(trueOrbitColorList[c])

    if trueOrbitColorInMsgList and trueOrbitColorInMsgList[c] is not None:
        scData.trueTrajectoryLineColorInMsg = trueOrbitColorInMsgList[c]

    if groundTrackColorList and groundTrackColorList[c] is not None:
        scData.groundTrackLineColor = vizInterface.IntVector(groundTrackColorList[c])

    if groundTrackBodyNameList and groundTrackBodyNameList[c] is not None:
        scData.groundTrackBodyName = groundTrackBodyNameList[c]

    if msmInfoList and msmInfoList[c] is not None:
        scData.msmInfo = msmInfoList[c]


def enableUnityVisualization(
    scSim,
    simTaskName,
    scList,
    saveFile=None,
    rwEffectorList=None,
    thrEffectorList=None,
    thrColors=None,
    cssList=None,
    genericSensorList=None,
    ellipsoidList=None,
    lightList=None,
    genericStorageList=None,
    transceiverList=None,
    spriteList=None,
    modelDictionaryKeyList=None,
    logoTextureList=None,
    oscOrbitColorList=None,
    trueOrbitColorList=None,
    groundTrackColorList=None,
    msmInfoList=None,
    trueOrbitColorInMsgList=None,
    groundTrackBodyNameList=None,
    liveStream=False,
    broadcastStream=False,
    noDisplay=False,
    spriteStyleInMsgList=None,
    modelOutlineList=None,
    modelOutlineInMsgList=None,
):
    """
    Create a vizInterface module and configure Vizard for this simulation.

    To show only the first spacecraft's osculating orbit in Vizard 2.5, set
    ``viz.settings.orbitLinesOn = -1`` and ``viz.scData[0].showOsculatingOrbitLine = 1``
    on the returned object. See :ref:`vizardLineVisibility` for all four line types.
    Set ``viz.scData[0].alwaysShowAsSprite = True`` to keep that spacecraft
    :ref:`visible as a sprite <vizardAlwaysShowAsSprite>` at all desktop zoom levels.

    To double the size of spacecraft models in Planet View, set
    ``viz.settings.spacecraftPlanetViewSizeFactor = 2.0``. Leave the factor
    unset to keep the user's preference. See :ref:`vizardSizeMultipliers`
    for the Solar System View controls and examples.

    Parameters
    ----------
    scSim:
        variable with the simulationBaseClass copy
    simTaskName:
        task to which to add the vizInterface module
    scList:
        :ref:`spacecraft` objects, :ref:`MJScene` objects, or tuples of (name, stateOutMsg).
        Can be a single object or list of objects.
        When an :ref:`MJScene` is provided, all bodies are auto-discovered and their
        parent-child hierarchy is resolved from the MuJoCo model.  Each
        world-parented MuJoCo body is emitted as an individual Vizard spacecraft;
        non-root MuJoCo bodies are emitted as child spacecraft.  Each emitted
        Vizard spacecraft name must be unique across this list.  For an
        MJScene, the emitted names are the local MuJoCo body names.

        Auto-generated MuJoCo shapes are retained for the lifetime of this
        visualization instance. Creating another visualization does not
        release those shapes.

        **Gravity bodies** - attach a ``gravBodyFactory`` body list to the scene
        before calling this function so that planets appear in Vizard::

            gravFactory = simIncludeGravBody.gravBodyFactory()
            earth = gravFactory.createEarth()
            earth.isCentralBody = True
            scene._vizGravBodies = gravFactory.gravBodies

        **Visual elements** - ``cssList``, ``lightList``, etc. support an extra
        addressing mode when the corresponding ``scList`` entry is an
        :ref:`MJScene`.  Instead of a plain list (which is applied to hub bodies
        only), you may pass a ``dict`` mapping body names to their element lists
        to target specific bodies::

            # CSS on the hub body only (flat list -> hub bodies):
            cssList = [[css1, css2]]

            # CSS on specific named bodies (dict):
            cssList = [{"hub": [css1], "panel_1": [css2]}]

    Keyword Args
    ------------
    saveFile: str
        can be a single python file name, or a full path + file name. In both cases a local results are stored
        in a local sub-folder called ``_VizFiles``.
        If a data file name is provided directly (i.e. it ends with ``.bin``), then the
        associated file path and name are used explicitly.
        Default: empty string resulting in the data not being saved to a file

    rwEffectorList: single or list of ``ReactionWheelStateEffector``
        The list must have the same length ``scList``.  Each entry is the :ref:`ReactionWheelStateEffector` instance
        for the spacecraft, or ``None`` if the spacecraft has no RW devices.
    thrEffectorList: single or double-list of :ref:`ThrusterDynamicEffector`
        The list must have the same length ``scList``.  Each entry is a list of :ref:`ReactionWheelStateEffector`
        instances
        for the spacecraft denoting a thruster cluster, or ``None`` if the spacecraft has no thruster devices.
    thrColors: single or vector of int(4)
        array of RGBA color values for each thruster set.  The list must have the same length as ``scList``.
        Each list entry is a list of RGBA array values for each cluster set.
    cssList:
        list of lists of :ref:`CoarseSunSensor` objects.  The outer list length must match ``scList``.
    genericSensorList:
        list of lists of ``GenericSensor`` structures.  The outer list length must match ``scList``.
    ellipsoidList:
        list of lists of ``Ellipsoid`` structures.  The outer list length must match ``scList``.
    lightList:
        list of lists of ``Light`` structures.   The outer list length must match ``scList``.
    genericStorageList:
        list of lists of ``GenericStorage`` structures.  The outer list length must match ``scList``.
    transceiverList:
        list of lists of ``Transceiver`` objects.  The outer list length must match ``scList``.
    spriteList:
        list of sprite information for each spacecraft.  The outer list length must match ``scList``.
    modelDictionaryKeyList:
        list of the spacecraft model dictionary.  The outer list length must match ``scList``.
    logoTextureList:
        list of the spacecraft logo texture file paths.  The outer list length must match ``scList``.
    oscOrbitColorList:
        list of spacecraft osculating orbit colors.  Can be 4 RGBA integer value (0-255) or
        ``None`` if default values should be used.  The array must be of the length of the spacecraft list
    trueOrbitColorList:
        list of spacecraft true or actual orbit colors.  Can be 4 RGBA integer value (0-255) or
        ``None`` if default values should be used.  The array must be of the length of the spacecraft list
    modelOutlineList:
        Optional :func:`modelOutline` settings, one per spacecraft. Use ``None`` for no outline.
    modelOutlineInMsgList:
        Optional ``VizModelOutlineMsg`` subscribers. Each write replaces the complete outline.
    spriteStyleInMsgList:
        Optional ``VizSpriteStyleMsg`` subscribers, one per spacecraft. A written snapshot
        replaces the initial style. Use ``None`` for a spacecraft with no dynamic updates.
    trueOrbitColorInMsgList:
        list of color messages to read and provide the true orbit color at each time step.  This overwrites
        the values set with trueOrbitColorList.
    groundTrackColorList:
        list of spacecraft ground track colors.  Can be 4 RGBA integer value (0-255) or
        ``None`` if default values should be used.  The array must be of the length of the spacecraft list
    groundTrackBodyNameList:
        list of celestial bodies relative to which to draw ground track on.
        If None the ground track will default to spacecraft's dominant grav body
    msmInfoList:
        list of MSM configuration messages

    liveStream: bool
        flag if live data streaming to Vizard should be used
    broadcastStream: bool
        flag if messages should be broadcast for listener Vizards to pick up.
    noDisplay: bool
        flag if Vizard should run performance opNav (no Vizard display)

    Returns
    -------
    :ref:`vizInterface` object
        copy of the vizInterface instance

    """
    if not vizFound:
        print("BSK is built without vizInterface support.")
        return

    # clear the list of point line elements
    del pointLineList[:]
    del actuatorGuiSettingList[:]
    del coneInOutList[:]
    del customModelList[:]
    global firstSpacecraftName

    # set up the Vizard interface module
    scSim.vizMessenger = vizInterface.VizInterface()
    # Internal ownership metadata, not a user-configurable SWIG field. The
    # simulation's task list retains this Python module while it is scheduled.
    object.__setattr__(scSim.vizMessenger, "_mjSceneMultiShapes", [])
    scSim.vizMessenger.settings = vizInterface.VizSettings()
    scSim.vizMessenger.ModelTag = "vizMessenger"
    scSim.AddModelToTask(simTaskName, scSim.vizMessenger)

    # ensure the spacecraft object list is a list
    if not isinstance(scList, list):
        scList = [scList]
    scListLength = len(scList)

    # firstSpacecraftName is the name used to default per-spacecraft helpers
    # like setInstrumentGuiSetting.  For MJScene, the scData entries are keyed
    # by *body* name (each world-parented body becomes one spacecraft in
    # Vizard) rather than the scene's ModelTag, so default to the first root
    # body name.
    if mujocoFound and isinstance(scList[0], mujoco.MJScene):
        sceneBodyNames = scList[0].getBodyNames()
        firstSpacecraftName = next(
            (n for n in sceneBodyNames if scList[0].getBodyParentName(n) == "world"),
            scList[0].ModelTag,
        )
    else:
        firstSpacecraftName = scList[0].ModelTag

    if rwEffectorList is not None:
        rwEffectorList = ensure_correct_len_list(rwEffectorList, scListLength)
    if thrEffectorList is not None:
        thrEffectorList = ensure_correct_len_list(
            thrEffectorList, scListLength, depth=2
        )
    if thrColors is not None:
        thrColors = ensure_correct_len_list(thrColors, scListLength, depth=3)
    if cssList is not None:
        cssList = ensure_correct_len_list(cssList, scListLength, depth=2)
    if genericSensorList is not None:
        genericSensorList = ensure_correct_len_list(
            genericSensorList, scListLength, depth=2
        )
    if ellipsoidList is not None:
        ellipsoidList = ensure_correct_len_list(ellipsoidList, scListLength, depth=2)
    if lightList is not None:
        lightList = ensure_correct_len_list(lightList, scListLength, depth=2)
    if genericStorageList is not None:
        genericStorageList = ensure_correct_len_list(
            genericStorageList, scListLength, depth=2
        )
    if transceiverList is not None:
        transceiverList = ensure_correct_len_list(
            transceiverList, scListLength, depth=2
        )
    if spriteList is not None:
        spriteList = ensure_correct_len_list(spriteList, scListLength)
    if spriteStyleInMsgList is not None:
        spriteStyleInMsgList = ensure_correct_len_list(spriteStyleInMsgList, scListLength)
        # The native vector copies readers. Keep their Python publishers alive as well.
        object.__setattr__(scSim.vizMessenger, "_spriteReaders", spriteStyleInMsgList)
    if modelOutlineList is not None:
        modelOutlineList = ensure_correct_len_list(modelOutlineList, scListLength)
    if modelOutlineInMsgList is not None:
        modelOutlineInMsgList = ensure_correct_len_list(modelOutlineInMsgList, scListLength)
        object.__setattr__(scSim.vizMessenger, "_outlineReaders", modelOutlineInMsgList)
    if modelDictionaryKeyList is not None:
        modelDictionaryKeyList = ensure_correct_len_list(
            modelDictionaryKeyList, scListLength
        )
    if logoTextureList is not None:
        logoTextureList = ensure_correct_len_list(logoTextureList, scListLength)
    if oscOrbitColorList is not None:
        oscOrbitColorList = ensure_correct_len_list(
            oscOrbitColorList, scListLength, depth=2
        )
    if trueOrbitColorList is not None:
        trueOrbitColorList = ensure_correct_len_list(
            trueOrbitColorList, scListLength, depth=2
        )
    if trueOrbitColorInMsgList is not None:
        trueOrbitColorInMsgList = ensure_correct_len_list(
            trueOrbitColorInMsgList, scListLength
        )
    if groundTrackColorList is not None:
        groundTrackColorList = ensure_correct_len_list(
            groundTrackColorList,scListLength, depth=2
        )
    if groundTrackBodyNameList is not None:
        groundTrackBodyNameList = ensure_correct_len_list(
            groundTrackBodyNameList, scListLength, depth=1
        )
    if msmInfoList is not None:
        msmInfoList = ensure_correct_len_list(msmInfoList, scListLength)

    # loop over all spacecraft to associate states and msg information
    planetNameList = []
    planetInfoList = []
    spiceMsgList = []
    scSim.vizMessenger.scData.clear()
    spacecraftParentName = ""
    usedSpacecraftNames = set()

    for c, sc in enumerate(scList):
        if mujocoFound and isinstance(sc, mujoco.MJScene):
            _handleMJScene(
                scSim.vizMessenger, sc, scSim, c,
                planetNameList, planetInfoList, spiceMsgList,
                cssList=cssList,
                genericSensorList=genericSensorList,
                ellipsoidList=ellipsoidList,
                lightList=lightList,
                genericStorageList=genericStorageList,
                transceiverList=transceiverList,
                spriteList=spriteList,
                spriteStyleInMsgList=spriteStyleInMsgList,
                modelOutlineList=modelOutlineList,
                modelOutlineInMsgList=modelOutlineInMsgList,
                modelDictionaryKeyList=modelDictionaryKeyList,
                logoTextureList=logoTextureList,
                oscOrbitColorList=oscOrbitColorList,
                trueOrbitColorList=trueOrbitColorList,
                trueOrbitColorInMsgList=trueOrbitColorInMsgList,
                groundTrackColorList=groundTrackColorList,
                groundTrackBodyNameList=groundTrackBodyNameList,
                msmInfoList=msmInfoList,
                usedSpacecraftNames=usedSpacecraftNames,
            )
            continue

        scData = vizInterface.VizSpacecraftData()

        if isinstance(sc, type(spacecraft.Spacecraft())):
            spacecraftParentName = _handleSpacecraft(
                scSim, sc, scData, planetNameList, planetInfoList, spiceMsgList
            )
        else:
            _handleEffector(sc, scData, spacecraftParentName)

        _registerVizardSpacecraftName(scData.spacecraftName, usedSpacecraftNames)
        _handleSubComponents(
            scData, c,
            rwEffectorList=rwEffectorList,
            thrEffectorList=thrEffectorList,
            thrColors=thrColors,
            cssList=cssList,
            genericSensorList=genericSensorList,
            ellipsoidList=ellipsoidList,
            lightList=lightList,
            genericStorageList=genericStorageList,
            transceiverList=transceiverList,
            spriteList=spriteList,
            spriteStyleInMsgList=spriteStyleInMsgList,
            modelOutlineList=modelOutlineList,
            modelOutlineInMsgList=modelOutlineInMsgList,
            modelDictionaryKeyList=modelDictionaryKeyList,
            logoTextureList=logoTextureList,
            oscOrbitColorList=oscOrbitColorList,
            trueOrbitColorList=trueOrbitColorList,
            trueOrbitColorInMsgList=trueOrbitColorInMsgList,
            groundTrackColorList=groundTrackColorList,
            groundTrackBodyNameList=groundTrackBodyNameList,
            msmInfoList=msmInfoList,
        )

        scSim.vizMessenger.scData.push_back(scData)

    scSim.vizMessenger.gravBodyInformation = vizInterface.GravBodyInfoVector(planetInfoList)
    scSim.vizMessenger.spiceInMsgs = messaging.SpicePlanetStateMsgInMsgsVector(spiceMsgList)

    # note that the following logic can receive a single python file name, or a full path + file name.
    # In both cases a local results are stored in a local sub-folder.
    # If a "*.bin" file is provided, then the provided path and name are used to store the data.
    scSim.vizMessenger.saveFile = False
    if saveFile is not None:
        if os.path.splitext(os.path.basename(saveFile))[1].lower() == ".bin":
            # here the provide file path, file name and file extension are used explicitly
            vizFileNamePath = saveFile
        else:
            # here the file path and name string are split into file path and a file name
            # next, the `_VizFiles` folder is created, if needed, and the binary data file
            # has the name of the provided file name with `_UnityViz.bin` appended
            fileName = os.path.splitext(os.path.basename(saveFile))[0]
            filePath = os.path.dirname(saveFile)
            if filePath == "":
                filePath = "."
            if not os.path.isdir(filePath + "/_VizFiles"):
                os.mkdir(filePath + "/_VizFiles")
            vizFileNamePath = filePath + "/_VizFiles/" + fileName + "_UnityViz.bin"
        scSim.vizMessenger.saveFile = True
        scSim.vizMessenger.protoFilename = vizFileNamePath

    if (liveStream or broadcastStream) and noDisplay:
        raise ValueError(
            "noDisplay mode cannot be used with liveStream or broadcastStream."
        )
    scSim.vizMessenger.liveStream = liveStream
    scSim.vizMessenger.broadcastStream = broadcastStream
    scSim.vizMessenger.noDisplay = noDisplay

    return scSim.vizMessenger
