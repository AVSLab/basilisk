# ISC License
# Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
# Permission to use, copy, modify, and/or distribute this software for any purpose
# with or without fee is hereby granted, provided that the above copyright notice
# and this permission notice appear in all copies.
# THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES WITH
# REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF MERCHANTABILITY
# AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY SPECIAL, DIRECT,
# INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES WHATSOEVER RESULTING FROM
# LOSS OF USE, DATA OR PROFITS, WHETHER IN AN ACTION OF CONTRACT, NEGLIGENCE OR
# OTHER TORTIOUS ACTION, ARISING OUT OF OR IN CONNECTION WITH THE USE OR
# PERFORMANCE OF THIS SOFTWARE.

"""Optical observing conditions for a ground station and one connected target."""

import math

from Basilisk.architecture import messaging, sysModel


class GroundOpticalVisibility(sysModel.SysModel):
    """Combine station darkness, target sunlight, and target/Sun separation.

    All position messages must use the same inertial frame and origin. Target
    access above the horizon remains the responsibility of ``groundLocation``.
    Configuration attributes can be set before ``Reset``; valid threshold changes
    also take effect on the next update.
    """

    def __init__(self):
        super().__init__()
        self.ModelTag = "groundOpticalVisibility"
        self.maxSunElevation = math.radians(-12.0)  # [rad] nautical twilight
        self.minSunSeparation = math.radians(30.0)  # [rad] simulation assumption
        self.minIlluminationFraction = 0.99  # [-] simulation assumption
        self.maxInputAge = 1.0  # [s] software freshness policy
        self.groundStateInMsg = messaging.GroundStateMsgReader()
        self.targetStateInMsg = messaging.SCStatesMsgReader()
        self.sunInMsg = messaging.SpicePlanetStateMsgReader()
        self.eclipseInMsg = messaging.EclipseMsgReader()
        self.visibilityOutMsg = messaging.DeviceStatusMsg()
        self._clear()

    def _validate_configuration(self):
        for name, lower, upper in (
            ("maxSunElevation", -math.pi / 2, math.pi / 2),
            ("minSunSeparation", 0, math.pi),
            ("minIlluminationFraction", 0, 1),
        ):
            value = getattr(self, name)
            if not math.isfinite(value) or not lower <= value <= upper:
                raise ValueError(f"{name} must be finite and in [{lower}, {upper}]")
        if not math.isfinite(self.maxInputAge) or self.maxInputAge <= 0:
            raise ValueError("maxInputAge must be positive and finite")

    def _clear(self):
        self.sunElevation = math.nan  # [rad]
        self.sunSeparation = math.nan  # [rad]
        self.phaseAngle = math.nan  # [rad] Sun-target-station angle
        self.illuminationFraction = math.nan  # [-] unocculted solar disk fraction
        self.inputsValid = False
        self.darkEnough = False
        self.sunSeparated = False
        self.illuminatedEnough = False
        self.visible = False
        self.reason = "awaiting_update"

    @staticmethod
    def _unit(vector):
        if not all(math.isfinite(x) for x in vector):
            raise ValueError("Nonfinite vector")
        norm = math.hypot(*vector)
        if not math.isfinite(norm) or norm == 0:
            raise ValueError("Invalid vector length")
        return tuple(x / norm for x in vector)

    @staticmethod
    def _subtract(left, right):
        return tuple(a - b for a, b in zip(left, right))

    @staticmethod
    def _dot(left, right):
        return max(-1.0, min(1.0, sum(a * b for a, b in zip(left, right))))

    def _write(self, time):
        payload = messaging.DeviceStatusMsgPayload()
        payload.deviceStatus = int(self.visible)
        self.visibilityOutMsg.write(payload, time, self.moduleID)

    def Reset(self, CurrentSimNanos):
        """Validate settings and publish a closed gate until the first update.

        :param CurrentSimNanos: Simulation time [ns].
        """
        self._validate_configuration()
        self._clear()
        self._write(CurrentSimNanos)

    def UpdateState(self, CurrentSimNanos):
        """Evaluate the current connected target and publish its visibility gate.

        :param CurrentSimNanos: Simulation time [ns].
        """
        self._clear()
        # Validate each update as configuration is publicly settable.
        self._validate_configuration()
        for name in ("groundState", "targetState", "sun", "eclipse"):
            reader = getattr(self, name + "InMsg")
            if not reader.isLinked():
                self.reason = "missing_" + name
                self._write(CurrentSimNanos)
                return
            if not reader.isWritten():
                self.reason = "unwritten_" + name
                self._write(CurrentSimNanos)
                return
            age = (CurrentSimNanos - reader.timeWritten()) / 1_000_000_000  # [s]
            if age < 0 or age > self.maxInputAge:
                self.reason = "stale_" + name
                self._write(CurrentSimNanos)
                return

        ground = self.groundStateInMsg()
        target = self.targetStateInMsg().r_BN_N
        sun = self.sunInMsg().PositionVector
        eclipse = self.eclipseInMsg()
        # The Python field name depends on the installed Basilisk version.
        fraction = (
            eclipse.illuminationFactor
            if hasattr(eclipse, "illuminationFactor")
            else eclipse.shadowFactor
        )
        if not math.isfinite(fraction) or not 0 <= fraction <= 1:
            self.reason = "invalid_illumination"
            self._write(CurrentSimNanos)
            return
        try:
            up = self._unit(ground.rHat_LP_N)
            station_sun = self._unit(self._subtract(sun, ground.r_LN_N))
            station_target = self._unit(self._subtract(target, ground.r_LN_N))
            target_sun = self._unit(self._subtract(sun, target))
            target_station = tuple(-x for x in station_target)
            elevation = math.asin(self._dot(up, station_sun))  # [rad]
            separation = math.acos(self._dot(station_sun, station_target))  # [rad]
            phase = math.acos(self._dot(target_sun, target_station))  # [rad]
        except ValueError:
            self.reason = "invalid_geometry"
            self._write(CurrentSimNanos)
            return

        self.inputsValid = True
        self.sunElevation, self.sunSeparation, self.phaseAngle = (
            elevation,
            separation,
            phase,
        )
        self.illuminationFraction = fraction
        self.darkEnough = elevation <= self.maxSunElevation
        self.sunSeparated = separation >= self.minSunSeparation
        self.illuminatedEnough = fraction >= self.minIlluminationFraction
        self.visible = self.darkEnough and self.sunSeparated and self.illuminatedEnough
        failures = [
            name
            for name, passed in (
                ("daylight", self.darkEnough),
                ("sun_separation", self.sunSeparated),
                ("insufficient_illumination", self.illuminatedEnough),
            )
            if not passed
        ]
        self.reason = ",".join(failures)
        self._write(CurrentSimNanos)
