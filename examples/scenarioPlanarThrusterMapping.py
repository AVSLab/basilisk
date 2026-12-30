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


r"""
Overview
--------

Can a spacecraft slide and turn at the same time using fewer jets than
either maneuver alone? This example uses :ref:`forceTorqueThrForceMapping`
to command four thrusters on a 20 kg spacecraft. Each maneuver starts from
rest and lasts six seconds without gravity or feedback.

Run the script from ``basilisk/examples`` with::

    python3 scenarioPlanarThrusterMapping.py

From body commands to thruster forces
--------------------------------------

Number the jets in the order of their force directions, :math:`+X, -X, +Y, -Y`
in the body frame. The X jets have a 0.25 m moment arm. The Y jets have a
moment arm :math:`d` and produce the opposite sense of rotation. With average
jet forces :math:`f_i` in newtons and :math:`d` in meters, the three
controllable components are

.. math::

    F_x = f_1 - f_2, \qquad F_y = f_3 - f_4, \qquad
    \tau_z = 0.25(f_1 + f_2) - d(f_3 + f_4).

The mapper drops the zero rows for roll, pitch and Z force. It treats a
disconnected force or torque input as a zero request. Start with equal
moment arms of 0.25 m.

* **Slide.** Request 1 N along body X. Jet 1 also produces 0.25 N m of yaw
  torque. Jets 3 and 4 each supply 0.5 N to cancel that torque while their
  lateral forces cancel each other.
* **Turn.** Request 0.25 N m about body Z. Jets 1 and 2 each supply 0.5 N.
  Their forces cancel and their torques add.
* **Slide and turn.** Request both components. Jet 1 alone now supplies
  exactly the desired force and torque. The body X axis turns with the
  spacecraft, so its path curves in the inertial frame.

The yaw plot shows the accumulated rotation from rest. For larger turns,
the script unwraps the angle to keep it continuous when the spacecraft
switches to the shadow set of Modified Rodrigues Parameters (MRPs).

.. image:: /_images/Scenarios/scenarioPlanarThrusterMapping1.svg
   :align: center
   :alt: Jet forces, inertial paths and yaw histories for all three maneuvers.

Changing the moment arms
------------------------

Repeat the slide with :math:`d = 0.125` m. For both layouts, the initial
minimum-norm solution is :math:`(0.5, -0.5, 0, 0)` N. Jet 2 cannot produce
negative thrust, so the mapper adds an offset to the jet commands.

With equal moment arms, adding 0.5 N to every jet leaves the force and
torque unchanged. With the shorter Y moment arms, that same offset would
introduce 0.125 N m of yaw torque. The mapper now adds
:math:`(0.5, 0.5, 1, 1)` N. Substituting these increments into the equations
above gives zero force and zero torque, so the slide command is preserved.

.. image:: /_images/Scenarios/scenarioPlanarThrusterMapping2.svg
   :align: center
   :alt: Slide commands for both layouts and yaw rate during one firing period.

Why does the first slide end with a small yaw angle? :ref:`thrFiringSchmitt`
converts each average force into an on-time for a 2 N jet every 40 ms.
:ref:`thrusterDynamicEffector` applies those pulses. With equal moment arms,
the Y jets fire for 10 ms and jet 1 fires for 20 ms. The yaw rate returns to
zero each period, but the area under the rate curve accumulates to about
:math:`-0.11^\circ` over 150 periods. With shorter Y moment arms, all three
active jets fire for 20 ms and their torques cancel throughout the pulse.
"""

from dataclasses import dataclass

import matplotlib.pyplot as plt
import numpy as np

from Basilisk.architecture import messaging
from Basilisk.fswAlgorithms import forceTorqueThrForceMapping, thrFiringSchmitt
from Basilisk.simulation import spacecraft, thrusterDynamicEffector
from Basilisk.utilities import SimulationBaseClass, macros, simIncludeThruster

# Each row describes one jet in the body frame, relative to the center of mass.
LOCATIONS = np.array([[-0.5, -0.25, 0], [0.5, 0.25, 0],
                      [-0.25, -0.5, 0], [0.25, 0.5, 0]])  # [m]
SHORT_ARM_LOCATIONS = LOCATIONS.copy()
SHORT_ARM_LOCATIONS[2:, 0] *= 0.5  # [-] Halve only the Y jets' moment arms.
DIRECTIONS = np.array([[1., 0., 0.], [-1., 0., 0.], [0., 1., 0.], [0., -1., 0.]])  # [-]
CONTROL_PERIOD = 0.04  # [s]
DURATION = 6.0  # [s]


@dataclass
class Maneuver:
    """Nozzle geometry, constant jet commands and motion measured from the first firing."""

    locations: np.ndarray  # [m] nozzle positions relative to the center of mass
    thrust: np.ndarray  # [N]
    on_time: np.ndarray  # [s]
    time: np.ndarray  # [s]
    position: np.ndarray  # [m] inertial X and Y
    yaw: np.ndarray  # [deg] accumulated rotation about Z
    yaw_rate: np.ndarray  # [deg/s]


def simulate(locations, force_x=None, torque_z=None):
    """Apply a constant body-frame command to a spacecraft initially at rest.

    :param locations: Body-frame nozzle positions in meters, in the order of ``DIRECTIONS``.
    :param force_x: Body X force in newtons or ``None`` to disconnect the force input.
    :param torque_z: Yaw torque in newton meters or ``None`` to disconnect the torque input.
    :return: A ``Maneuver`` containing jet commands and the spacecraft state history.
    """
    sim = SimulationBaseClass.SimBaseClass()
    dyn_step = 0.002  # [s]
    process = sim.CreateNewProcess("simulation")
    process.addTask(sim.CreateNewTask("fsw", macros.sec2nano(CONTROL_PERIOD)), 2)
    process.addTask(sim.CreateNewTask("dyn", macros.sec2nano(dyn_step)), 1)

    vehicle = spacecraft.Spacecraft()
    vehicle.ModelTag = "Platform"
    vehicle.hub.mHub = 20.0  # [kg]
    vehicle.hub.IHubPntBc_B = np.diag([2.5, 2.5, 4.0]).tolist()  # [kg*m^2]
    jets = thrusterDynamicEffector.ThrusterDynamicEffector()
    factory = simIncludeThruster.thrusterFactory()
    max_thrust = 2.0  # [N]
    min_on_time = 0.002  # [s]
    for location, direction in zip(locations, DIRECTIONS):
        factory.create("Blank_Thruster", location, direction, MaxThrust=max_thrust,
                       useMinPulseTime=True, MinOnTime=min_on_time)
    factory.addToSpacecraft("Jets", jets, vehicle)
    sim.AddModelToTask("dyn", vehicle)
    sim.AddModelToTask("dyn", jets)

    # Share the nozzle geometry with flight software. The body origin is the center of mass.
    thrConfigMsg = factory.getConfigMessage()
    vehConfigMsg = messaging.VehicleConfigMsg().write(messaging.VehicleConfigMsgPayload())
    mapper = forceTorqueThrForceMapping.forceTorqueThrForceMapping()
    mapper.ModelTag = "forceTorqueThrForceMapping"
    mapper.thrConfigInMsg.subscribeTo(thrConfigMsg)
    mapper.vehConfigInMsg.subscribeTo(vehConfigMsg)
    if force_x is not None:
        forceMsg = messaging.CmdForceBodyMsg().write(
            messaging.CmdForceBodyMsgPayload(forceRequestBody=[force_x, 0., 0.]))
        mapper.cmdForceInMsg.subscribeTo(forceMsg)
    if torque_z is not None:
        torqueMsg = messaging.CmdTorqueBodyMsg().write(
            messaging.CmdTorqueBodyMsgPayload(torqueRequestBody=[0., 0., torque_z]))
        mapper.cmdTorqueInMsg.subscribeTo(torqueMsg)
    sim.AddModelToTask("fsw", mapper)

    # Convert average thrust to one pulse per jet at the start of each control period.
    firing = thrFiringSchmitt.thrFiringSchmitt()
    firing.ModelTag = "thrFiringSchmitt"
    firing.thrMinFireTime = min_on_time
    firing.level_on = 0.75  # [-]
    firing.level_off = 0.25  # [-]
    firing.thrConfInMsg.subscribeTo(thrConfigMsg)
    firing.thrForceInMsg.subscribeTo(mapper.thrForceCmdOutMsg)
    jets.cmdsInMsg.subscribeTo(firing.onTimeOutMsg)
    sim.AddModelToTask("fsw", firing)

    states = vehicle.scStateOutMsg.recorder()
    sim.AddModelToTask("dyn", states)
    sim.InitializeSimulation()
    # At startup the firing logic needs two ticks to measure the control period.
    start = macros.sec2nano(2*CONTROL_PERIOD)  # [ns]
    sim.ConfigureStopTime(start + macros.sec2nano(DURATION))
    sim.ExecuteSimulation()

    thrust = np.array(mapper.thrForceCmdOutMsg.read().thrForce[:len(locations)])
    on_time = np.array(firing.onTimeOutMsg.read().OnTimeRequest[:len(locations)])
    times = states.times()
    burn = times >= start
    time = (times[burn] - start)*macros.NANO2SEC
    # For planar motion sigma_3 = tan(yaw/4). Remove full-turn jumps at MRP shadow switches.
    yaw = np.degrees(np.unwrap(4*np.arctan(states.sigma_BN[burn, 2])))
    return Maneuver(
        locations=np.array(locations),
        thrust=thrust,
        on_time=on_time,
        time=time,
        position=states.r_BN_N[burn, :2],
        yaw=yaw,
        yaw_rate=np.degrees(states.omega_BN_B[burn, 2]),
    )


def plot_platform(ax, name, maneuver, color, peak_thrust):
    """Draw a top view with arrows for the average force on the spacecraft.

    :param ax: Axes for the schematic.
    :param name: Maneuver or layout name.
    :param maneuver: Simulated maneuver supplying the nozzle positions and average thrusts.
    :param color: Color for active jets.
    :param peak_thrust: Largest average jet force across all diagrams in newtons.
    """
    ax.set_aspect("equal")
    ax.set(xlim=(-1.2, 1.2), ylim=(-1.16, 1.16))
    ax.axis("off")
    ax.add_patch(plt.Rectangle((-0.5, -0.5), 1., 1., facecolor="#f0f4f8", edgecolor="#5f7288", lw=1.3))
    for axis in np.eye(2):
        ax.plot(*np.outer(axis, [-0.49, 0.49]), color="#b6c3cf", ls="--", lw=0.9)
    ax.plot(0, 0, "o", color="#203650", ms=5)
    ax.text(0.46, 0.03, "+X", ha="right", fontsize=9, color="#536880")
    ax.text(-0.04, 0.34, "+Y", ha="right", fontsize=9, color="#536880")
    for location, direction, magnitude in zip(maneuver.locations[:, :2], DIRECTIONS[:, :2], maneuver.thrust):
        active = magnitude > 1e-9  # [N]
        ink = color if active else "#97a6b3"
        ax.plot(*location, "s", color=ink, ms=6)
        if active:
            ax.annotate("", location, location-0.41*(magnitude/peak_thrust)*direction,
                        arrowprops=dict(arrowstyle="-|>", lw=2.4, shrinkA=0, shrinkB=3, color=ink))
        offset = 0.58 if direction[0] else 0.53
        ax.text(*(location-offset*direction), f"{magnitude:g}" if active else "0",
                ha="center", va="center", color=ink, fontweight="bold" if active else "normal")
    ax.set_title(name, color=color, fontsize=15, fontweight="bold", pad=12)


def _style_axis(ax, title):
    """Style the motion plots.

    :param ax: Axes for the motion history.
    :param title: Heading above the axes.
    """
    ax.set_title(title, loc="left", fontsize=12, weight="bold", pad=10, color="#182e48")
    ax.grid(True, color="#dfe6ed", lw=0.8)
    ax.set_axisbelow(True)
    ax.spines[["top", "right"]].set_visible(False)
    ax.spines[["left", "bottom"]].set_color("#a2b0be")
    ax.tick_params(colors="#516476")


def run(show_plots=True):
    """Compare three maneuvers, then repeat the slide with shorter Y moment arms.

    :param show_plots: Display the figures if true.
    :return: Dictionary of the maneuver and geometry comparison figures.
    """
    force_x = 1.0  # [N]
    torque_z = 0.25  # [N*m]
    cases = [("Slide", force_x, None), ("Turn", None, torque_z), ("Slide and turn", force_x, torque_z)]
    results = [simulate(LOCATIONS, force, torque) for _, force, torque in cases]
    slide = results[0]
    short_slide = simulate(SHORT_ARM_LOCATIONS, force_x=force_x)
    peak_thrust = max(result.thrust.max() for result in [*results, short_slide])  # [N]

    colors = ["#235ea6", "#b1451e", "#00766b"]
    fig = plt.figure(figsize=(11.6, 7.0), layout="none")
    grid = fig.add_gridspec(2, 6, height_ratios=[1.35, 1], top=0.83, bottom=0.11,
                            left=0.075, right=0.96, hspace=0.4, wspace=0.9)
    fig.suptitle("Four thrusters, three maneuvers", y=0.98, fontsize=20, weight="bold", color="#182e48")
    fig.text(0.5, 0.907, "Average thrust per jet in newtons   •   Arrows show force on the spacecraft",
             ha="center", color="#516476", fontsize=11)
    track = fig.add_subplot(grid[1, :3])
    angle = fig.add_subplot(grid[1, 3:])
    for i, ((name, force, torque), result, color) in enumerate(zip(cases, results, colors)):
        ax = fig.add_subplot(grid[0, 2*i:2*i+2])
        plot_platform(ax, name, result, color, peak_thrust)
        ax.text(0.5, -0.075, rf"$F_x$ = {force or 0:g} N     $\tau_z$ = {torque or 0:g} N·m",
                transform=ax.transAxes, ha="center", fontsize=11, color="#233b54")
        track.plot(*result.position.T, color=color, lw=2.4)
        track.plot(*result.position[-1], "o", color=color, ms=7, zorder=4)
        angle.plot(result.time, result.yaw, color=color, lw=2.5, ls="--" if i == 2 else "-")

    track.set(xlabel="Inertial X [m]", ylabel="Inertial Y [m]")
    track.set_aspect("equal", adjustable="datalim")
    angle.annotate(f"Slide ends at {slide.yaw[-1]:.2f}°", (DURATION, slide.yaw[-1]),
                   xytext=(-8, 8 if torque_z > 0 else -16), textcoords="offset points",
                   ha="right", color=colors[0], fontsize=10)
    angle.set(xlabel="Time [s]", ylabel="Yaw [deg]", xlim=(0., DURATION))
    _style_axis(track, f"Center-of-mass path over {DURATION:g} s")
    _style_axis(angle, "Yaw from rest")

    # Compare the same force-only command before and after moving the Y jets.
    comparison = plt.figure(figsize=(11.6, 4.4), layout="none")
    grid = comparison.add_gridspec(1, 3, width_ratios=[1, 1, 1.6], top=0.69, bottom=0.19,
                                    left=0.03, right=0.96, wspace=0.42)
    comparison.suptitle(f"Same {force_x:g} N slide, different moment arms", y=0.97, fontsize=19,
                        weight="bold", color="#182e48")
    comparison.text(0.5, 0.85, "Average thrust per jet in newtons   •   Each jet delivers 2 N while firing",
                    ha="center", color="#516476", fontsize=11)
    rate = comparison.add_subplot(grid[2])
    layouts = [("Balanced", slide, colors[0]), ("Unbalanced", short_slide, "#783c92")]
    for i, (name, result, color) in enumerate(layouts):
        ax = comparison.add_subplot(grid[i])
        plot_platform(ax, name, result, color, peak_thrust)
        arm = abs(result.locations[2, 0])  # [m]
        ax.text(0.5, -0.11, f"Y jets    {arm:g} m arm   •   {result.on_time[2]*1000:g} ms pulse",
                transform=ax.transAxes, ha="center", color=color)
        cycle = result.time <= CONTROL_PERIOD
        rate.plot(result.time[cycle]*1000, result.yaw_rate[cycle], color=color, lw=2.5, label=name)
    _style_axis(rate, "First firing period")
    rate.set(xlabel="Time [ms]", ylabel="Yaw rate [deg/s]", xlim=(0, CONTROL_PERIOD*1000))
    rate.legend(loc="lower right", frameon=False)

    if show_plots:
        plt.show()
    plt.close(fig)
    plt.close(comparison)
    return {"scenarioPlanarThrusterMapping1": fig, "scenarioPlanarThrusterMapping2": comparison}


if __name__ == "__main__":
    run()
