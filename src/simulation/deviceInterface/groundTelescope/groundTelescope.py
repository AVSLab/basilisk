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

"""Kinematic ground-based alt-az telescope implemented as a Basilisk SysModel."""

import math

from Basilisk.architecture import messaging, sysModel
from Basilisk.architecture.messaging import _msgKeepAlive


class GroundTelescope(sysModel.SysModel):
    """Track the target supplied by native input links when access and visibility allow.

    Link and unlink inputs with subscribeTo() and unsubscribe(). The mount holds position
    while idle or waiting, and automatically resumes following an available
    target. Imaging actions and exposure timing belong to the tasking layer.
    """

    def __init__(self):
        super().__init__()
        self.ModelTag = "groundTelescope"
        self.maxRate = [0.1, 0.1]  # [rad/s] azimuth, elevation
        self.trackingGain = [0.5, 0.5]  # [1/s] proportional tracking gains
        self.azimuthLimits = [-math.pi, math.pi]  # [rad] physical travel bounds
        self.elevationLimits = [0.0, math.pi / 2]  # [rad] horizon to zenith
        self.initialAngles = [0.0, 0.0]  # [rad] azimuth, elevation
        self.pointingTolerance = 0.002  # [rad] angular separation on the sky
        self.rateTolerance = 0.002  # [rad/s] tracking-rate error per axis
        self.maxInputAge = 1.0  # [s] maximum permitted input-message age
        self.azimuthOutMsg = messaging.HingedRigidBodyMsg()
        self.elevationOutMsg = messaging.HingedRigidBodyMsg()
        self.accessInMsg = messaging.AccessMsgReader()
        self.visibilityInMsg = messaging.DeviceStatusMsgReader()
        self._last_sources = (None, None)
        self._source_readers = ()
        self._source_owners = ()
        self._was_available = False
        self._last_time = 0.0  # [s]
        self.angles = list(
            self.initialAngles
        )  # Stores actual mount angles and rates.
        self.rates = [0.0, 0.0]  # [rad/s]
        self.pointingError = math.nan  # [rad] undefined without usable target geometry
        self.status, self.reason = (
            "IDLE",
            "",
        )  # status describes the operational state. reason explains a blockage or terminal outcome.

    def _input_sources(self):
        """Retain input-link snapshots and identify sources by their payload addresses.

        Retain both reader copies and their storage owners until the next sample.
        Borrowed output proxies need their native producer to remain alive, too,
        so a replacement cannot reuse an address before a switch is observed.
        Return ``None`` for unlinked inputs; addresses are compared, not read.
        """
        readers = tuple(
            type(reader)(reader) for reader in (self.accessInMsg, self.visibilityInMsg)
        )
        owners = []
        for reader in readers:
            source = reader._get_source_owner()
            parent_reference = _msgKeepAlive._instance_attributes(source).get(
                "_bskMessageOwner"
            )
            if parent_reference is not None:
                # Pin the original producer even if its output was redirected
                # after subscription: this reader still points at the old storage.
                owner = parent_reference()
                if owner is None:
                    raise ReferenceError(
                        "The module owning a telescope input has been deleted"
                    )
            else:
                # Embedded C messages require a transferable owner lease.
                owner = _msgKeepAlive._retention_target(source)
            owners.append(owner)
        # Secure the new owners before releasing any previous snapshot.
        self._source_readers = readers
        self._source_owners = tuple(owners)
        return tuple(
            int(reader.GetPointers().payload) if reader.isLinked() else None
            for reader in readers
        )

    @staticmethod
    def angular_separation(first_angles, second_angles):
        """Return the sky separation of two azimuth/elevation directions.

        Use the cross-product magnitude and dot product in ``atan2`` to retain
        accuracy near alignment and for widely separated directions.

        :param first_angles: First direction's azimuth and elevation [rad].
        :param second_angles: Second direction's azimuth and elevation [rad].
        :return: Angular separation in the interval [0, pi] [rad].
        """
        directions = []
        for azimuth, elevation in (first_angles, second_angles):
            cos_elevation = math.cos(elevation)
            directions.append(
                (
                    cos_elevation * math.cos(azimuth),
                    cos_elevation * math.sin(azimuth),
                    math.sin(elevation),
                )
            )
        first, second = directions
        cross = (
            first[1] * second[2] - first[2] * second[1],
            first[2] * second[0] - first[0] * second[2],
            first[0] * second[1] - first[1] * second[0],
        )
        dot = sum(a * b for a, b in zip(first, second))
        return math.atan2(math.hypot(*cross), dot)

    @staticmethod
    def slew_duration(distance, max_rate):
        """Return a kinematic lower bound for a stationary single-axis slew.

        :param distance: Signed angular displacement [rad].
        :param max_rate: Positive angular speed limit [rad/s].
        :return: Absolute displacement divided by maximum rate [s], excluding
            the proportional controller's slower final approach.
        """
        if not all(math.isfinite(x) for x in (distance, max_rate)):
            raise ValueError("Slew parameters must be finite")
        if max_rate <= 0:
            raise ValueError("Maximum rate must be positive")
        return abs(distance) / max_rate

    def Reset(self, CurrentSimNanos):
        """Validate configuration and reset mount state, preserving target connections.

        :param CurrentSimNanos: Current simulation time [ns].
        """
        if len(self.maxRate) != 2 or any(
            not math.isfinite(x) or x <= 0 for x in self.maxRate
        ):
            raise ValueError("Maximum rates must have two positive finite values")
        if len(self.trackingGain) != 2 or any(
            not math.isfinite(x) or x <= 0 for x in self.trackingGain
        ):
            raise ValueError("Tracking gains must have two positive finite values")
        if len(self.initialAngles) != 2:
            raise ValueError("Initial angles must have two values")
        for index, limits in enumerate((self.azimuthLimits, self.elevationLimits)):
            if (
                len(limits) != 2
                or not all(math.isfinite(x) for x in limits)
                or limits[0] >= limits[1]
                or not limits[0] <= self.initialAngles[index] <= limits[1]
            ):
                raise ValueError("Invalid travel limits or initial angles")
        for value in (
            self.pointingTolerance,
            self.rateTolerance,
            self.maxInputAge,
        ):
            if not math.isfinite(value) or value <= 0:
                raise ValueError("Tolerances and input age must be positive")
        self.angles = list(self.initialAngles)
        self.rates = [0.0, 0.0]  # [rad/s]
        self._last_time = CurrentSimNanos * 1e-9  # [s]
        self._last_sources = self._input_sources()
        self._was_available = False
        self.status = "WAITING" if any(self._last_sources) else "IDLE"
        self.reason = "awaiting_update" if any(self._last_sources) else ""
        self.pointingError = math.nan  # [rad]
        self._write(CurrentSimNanos)

    def _target_state(self, time_ns):
        access, visibility = self.accessInMsg, self.visibilityInMsg
        for reader in (access, visibility):
            # Subtract integer timestamps before converting to preserve age boundaries.
            age = (time_ns - reader.timeWritten()) / 1_000_000_000  # [s]
            if not reader.isWritten() or age < 0 or age > self.maxInputAge:
                return None, "stale_input"
        data = access()
        if not data.hasAccess:
            return None, "inaccessible"
        if visibility().deviceStatus != 1:
            return None, "invisible"
        if not all(
            math.isfinite(x)
            for x in (data.azimuth, data.elevation, data.az_dot, data.el_dot)
        ):
            return None, "invalid_geometry"
        age = (time_ns - access.timeWritten()) / 1_000_000_000  # [s]
        azimuth = data.azimuth + data.az_dot * age  # [rad]
        elevation = data.elevation + data.el_dot * age  # [rad]
        lower, upper = self.azimuthLimits
        first = math.ceil((lower - azimuth) / (2 * math.pi))
        last = math.floor((upper - azimuth) / (2 * math.pi))
        if (
            first > last
            or not self.elevationLimits[0] <= elevation <= self.elevationLimits[1]
        ):
            return None, "travel_limit"
        branch = min(
            last, max(first, round((self.angles[0] - azimuth) / (2 * math.pi)))
        )
        angles = [azimuth + branch * 2 * math.pi, elevation]  # [rad]
        rates = [data.az_dot, data.el_dot]  # [rad/s]
        if any(abs(rate) > limit for rate, limit in zip(rates, self.maxRate)):
            return None, "tracking_rate_limit"
        return (angles, rates), ""

    def _move(self, duration, target):
        """Advance both mount axes toward the target over the elapsed time.

        Follow the target's angular rate and add a correction proportional to
        pointing error, limited by each axis's maximum speed. Assume constant
        target rates during the interval. Enforce travel bounds and stop outward
        motion at either limit. Acceleration is not modeled.

        :param duration: Elapsed simulation time [s].
        :param target: Target angles [rad] and rates [rad/s],
            or None to stop without changing position.
        """
        if target is None:
            self.rates = [0.0, 0.0]  # [rad/s] instantaneous stop
            return
        for index in range(2):
            angle, rate = target[0][index], target[1][index]  # [rad], [rad/s]
            gain, limit = (
                self.trackingGain[index],
                self.maxRate[index],
            )  # [1/s], [rad/s]
            error = angle - rate * duration - self.angles[index]  # [rad] interval start
            command = rate + gain * error  # [rad/s]
            if abs(command) <= limit:
                error *= math.exp(-gain * duration)
            else:
                saturated = math.copysign(limit, command)  # [rad/s]
                closing_rate = saturated - rate  # [rad/s]
                if closing_rate != 0:
                    boundary = closing_rate / gain  # [rad]
                    transition_time = (error - boundary) / closing_rate  # [s]
                    if duration <= transition_time:
                        error -= closing_rate * duration
                    else:
                        error = boundary * math.exp(
                            -gain * (duration - transition_time)
                        )
                # At a same-direction target rate equal to the limit, error persists.
            lower, upper = (self.azimuthLimits, self.elevationLimits)[index]
            self.angles[index] = max(lower, min(upper, angle - error))
            error = angle - self.angles[index]  # [rad] error after enforcing travel
            self.rates[index] = max(-limit, min(limit, rate + gain * error))
            if (self.angles[index] == lower and self.rates[index] < 0) or (
                self.angles[index] == upper and self.rates[index] > 0
            ):
                self.rates[index] = 0.0  # [rad/s] stop outward motion at a hard limit

    def UpdateState(self, CurrentSimNanos):
        """Hold position or follow the connected target without a time limit.

        :param CurrentSimNanos: Current simulation time [ns].
        """
        now = CurrentSimNanos * 1e-9  # [s]
        duration = now - self._last_time  # [s]
        if duration < 0:
            raise ValueError("Simulation time must be monotonic")
        self._last_time = now
        sources = self._input_sources()
        target = None
        if all(sources):
            target, self.reason = self._target_state(CurrentSimNanos)
        elif any(sources):
            self.reason = (
                "missing_access" if sources[0] is None else "missing_visibility"
            )
        else:
            self.reason = ""
        if sources != self._last_sources or not self._was_available:
            duration = 0.0  # [s] no retroactive motion after switching or blocked time
        self._last_sources = sources
        self._move(duration, target)
        self._was_available = target is not None
        if target is None:
            self.pointingError = math.nan  # [rad] no usable pointing reference
            self.status = "WAITING" if any(sources) else "IDLE"
        else:
            self.pointingError = self.angular_separation(self.angles, target[0])
            tracking = self.pointingError <= self.pointingTolerance and all(
                abs(a - b) <= self.rateTolerance for a, b in zip(self.rates, target[1])
            )
            self.status = "TRACKING" if tracking else "SLEWING"
        self._write(CurrentSimNanos)

    def _write(self, time_ns):
        for index, message in enumerate((self.azimuthOutMsg, self.elevationOutMsg)):
            payload = messaging.HingedRigidBodyMsgPayload()
            payload.theta, payload.thetaDot = self.angles[index], self.rates[index]
            message.write(payload, time_ns, self.moduleID)
