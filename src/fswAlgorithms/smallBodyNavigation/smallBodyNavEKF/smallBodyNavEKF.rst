Executive Summary
-----------------
This module provides a navigation solution for a spacecraft about a small body. A hybrid extended Kalman filter
estimates relative spacecraft position and velocity with respect to the small body and the attitude and attitude rate of
the asteroid's body frame with respect to the inertial frame.

This module is only meant to provide a somewhat representative autonomous small body proximity operations navigation solution
for POMDP solvers. Therefore, realistic measurement modules do not exist to support this module, and
not every source of uncertainty in the problem is an estimated parameter. Future work will build upon this filter.

Message Connection Descriptions
-------------------------------
The following diagram and table list all the module input and output messages.  The module message connection is
set by the user from Python.  The message type contains a link to the message structure definition, while the
description provides information on what this message is used for.

.. _ModuleIO_smallBodyNavEKF:

Note that this C++ FSW module provides both C- and C++-wrapped output messages.  The regular C++ wrapped output
messages end with the usual ``...OutMsg``.  The C wrapped output messages have the same payload type, but end
with ``...OutMsgC``.

.. bsk-module-io:: smallBodyNavEKF
    :caption: Module I/O Messages

    input navTransInMsg NavTransMsgPayload
        Translational nav input message
    input navAttInMsg NavAttMsgPayload
        Attitude nav input message
    input asteroidEphemerisInMsg EphemerisMsgPayload
        Small body ephemeris input message
    input sunEphemerisInMsg EphemerisMsgPayload
        Sun ephemeris input message
    input thrusterInMsgs THROutputMsgPayload
        Vector of thruster input messages
    input cmdForceBodyInMsg cmdForceBodyMsgPayload
        Commanded force input
    output navTransOutMsg NavTransMsgPayload
        Translational nav output message
    output navTransOutMsgC NavTransMsgPayload
        C-wrapped translational nav output message
    output smallBodyNavOutMsg SmallBodyNavMsgPayload
        Small body nav output msg - states and covariances
    output smallBodyNavOutMsgC SmallBodyNavMsgPayload
        C-wrapped small body nav output msg - states and covariances
    output asteroidEphemerisOutMsg EphemerisMsgPayload
        Small body ephemeris output message
    output asteroidEphemerisOutMsgC EphemerisMsgPayload
        C-wrapped small body ephemeris output message

Detailed Module Description
---------------------------
General Function
^^^^^^^^^^^^^^^^
The ``smallBodyNavEKF()`` module provides a state estimate for a spacecraft in proximity of a small body. The
relative spacecraft position and velocity and small body attitude and rate are estimated
by the filter. The filter assumes full observability of each state. The "measurements" are typically messages written
out by :ref:`simpleNav` and :ref:`planetNav` modules. However, future developers can implement measurement models
that adhere to the required I/O format. The full state vector may be found below:

.. math::
    :label: eq:x_hat

    \mathbf{X} =
    \begin{bmatrix}
    \mathbf{x}_1\\
    \mathbf{x}_2\\
    \mathbf{x}_3\\
    \mathbf{x}_4
    \end{bmatrix}=
    \begin{bmatrix}
    {}^O\mathbf{r}_{S/O} \\
    {}^O\dot{\mathbf{r}}_{S/O} \\
    \boldsymbol{\sigma}_{AN} \\
    {}^A\boldsymbol{\omega}_{AN}
    \end{bmatrix}

The associated frame definitions may be found in the following table.

.. list-table:: Frame Definitions
    :widths: 25 25
    :header-rows: 1

    * - Frame Description
      - Frame Definition
    * - Small Body Hill Frame
      - :math:`O: \{\hat{\mathbf{o}}_1, \hat{\mathbf{o}}_2, \hat{\mathbf{o}}_3\}`
    * - Small Body Body Frame
      - :math:`A: \{\hat{\mathbf{a}}_1, \hat{\mathbf{a}}_2, \hat{\mathbf{a}}_3\}`
    * - Spacecraft Body Frame
      - :math:`B: \{\hat{\mathbf{b}}_1, \hat{\mathbf{b}}_2, \hat{\mathbf{b}}_3\}`
    * - J2000 Inertial Frame
      - :math:`N: \{\hat{\mathbf{n}}_1, \hat{\mathbf{n}}_2, \hat{\mathbf{n}}_3\}`

Initialization
^^^^^^^^^^^^^^

Set ``x_hat_k`` to 12 entries in the state order above. The covariance ``P_k``
and noise matrices ``Q`` and ``R`` must each have 12 rows and 12 columns.
Invalid dimensions raise ``BasiliskError`` in Python during reset or update.

Algorithm
^^^^^^^^^^
This module employs a hybrid extended Kalman filter (EKF) to estimate the relevant states. First, :math:`\hat{\mathbf{x}}_0`
and :math:`P_0` are initialized by the user. The dynamics matrix :math:`A_0` is initialized to identity by the module.

.. math::
    :label: eq:init_x

    \hat{\mathbf{x}}_k = \hat{\mathbf{x}}_0

.. math::
    :label: eq:init_covar

    P_k = P_0

The apriori state estimate :math:`\hat{\mathbf{x}}_{k+1}^-` and STM :math:`\Phi(k+1,k)` are propagated using the equations below:

.. math::
    :label: eq:predict_state

    \dot{\hat{\mathbf{x}}}_{k} = f(\hat{\mathbf{x}}_k, \mathbf{u}_k, w_k, t_k)

.. math::
    :label: eq:stm_dot

    \dot{\Phi}(k+1,k) = A_{k+1}\Phi(k+1,k)

The apriori estimation error covariance :math:`P_{k+1}^-` is then computed by propagating the equations below:

.. math::
    :label: eq:predict_covar

    P_{k+1}^- = \Phi(k+1, k) P_k^+ \Phi(k+1, k)^T + L_kQ_kL_k^T

After reset, the filter waits until all four required inputs have been
written at or before the current simulation time. A write at time zero
counts. The filter treats the initial state as valid at
the first complete update and uses a zero propagation interval for that update.
Subsequent predictions use the elapsed time since the last completed update.
Calling the filter again at the same time leaves the estimate, covariance
and outputs unchanged. An initial call waiting for required inputs can be
retried at the same time because it has not completed an update.

An interval greater than :math:`2^{53}` nanoseconds between completed
updates exceeds the precision limit of ``diffNanoToSec()``. The filter
reports ``BSK_ERROR`` before changing its input history, state, covariance
or outputs. Use a step appropriate for the dynamics or reset the filter
with an estimate at the new epoch. The limit applies to the interval
between updates. The initial epoch can be any simulation time.

The filter defers future writes until their message-header time. During
prediction it keeps the last usable value of each input, including the Sun
and asteroid ephemerides, while a future write is pending. The optional
commanded force and thruster inputs contribute zero until they supply
usable data. Reset clears the retained input history.

The filter applies the measurement correction below only when the write
times of ``navTransInMsg``, ``navAttInMsg`` and ``asteroidEphemerisInMsg``
each match the current simulation time. Otherwise it publishes the predicted
state and covariance without a measurement correction. Both become the
starting values for the next update. Each prediction starts the state
transition matrix at the identity and adds process noise once, including
when several consecutive updates have no synchronized measurements.

.. math::
    :label: eq:kalman_gain

    K_{k+1} = P_{k+1}^-H_{k+1}^T(H_{k+1}P_{k+1}^-H_{k+1}^T + M_{k+1}R_{k+1}M_{k+1}^T)^{-1}

.. math::
    :label: eq:update_state

    \hat{\mathbf{x}}_{k+1}^+ = \hat{\mathbf{x}}_{k+1}^- + K_{k+1}[y_{k+1} - h(\hat{\mathbf{x}}_{k+1}^-, v_{k+1}, t_{k+1})]

.. math::
    :label: eq:update_covar

    P_{k+1}^+ = (I-K_{k+1}H_{k+1})P_{k+1}^-(I-K_{k+1}H_{k+1})^T+K_{k+1}M_{k+1}R_{k+1}M_{k+1}^TK_{k+1}^T

The dynamics for each element of :math:`f(\hat{\mathbf{x}}_k, \mathbf{u}_k, w_k, t_k)` may  be found below. The relative
position and velocity dynamics are described in detail by `Takahashi <https://doi.org/10.2514/1.G005733>`__ and
`Scheeres <http://dx.doi.org/10.2514/1.57247>`__. The equations for attitude dynamics are described in detail in Chapters 3 and 4
of `Analytical Mechanics of Space Systems <http://doi.org/10.2514/4.105210>`__. We assume that the small body rotates at a
constant rate.

.. math::
    :label: eq:smn_x_dot_1

    \dot{\mathbf{x}}_1 = ^O\dot{\mathbf{r}}_{S/O} = \mathbf{x}_2

.. math::
    :label: eq:smn_x_dot_2

    \begin{split}
    \dot{\mathbf{x}}_2 = ^O\ddot{\mathbf{r}}_{S/O} = -\ddot{F}[\tilde{\hat{\mathbf{o}}}_3]\mathbf{x}_1 - 2\dot{F}[\tilde{\hat{\mathbf{o}}}_3]\mathbf{x}_2 - \dot{F}^2[\tilde{\hat{\mathbf{o}}}_3][\tilde{\hat{\mathbf{o}}}_3]\mathbf{x}_1- \dfrac{\mu_a \mathbf{x}_1}{||\mathbf{x}_1||^3} + \dfrac{\mu_s(3{}^O\hat{\mathbf{d}}{}^O\hat{\mathbf{d}}^T-[I_{3 \times 3}])\mathbf{x}_1}{d^3} \\
    + C_{SRP}\dfrac{P_0(1+\rho)A_{sc}}{M_{sc}}\dfrac{(1\text{AU})^2}{d^2}\hat{\mathbf{o}}_1 + \sum_i^I\dfrac{{}^O\mathbf{F}_i}{M_{sc}} + \sum_j^J\dfrac{{}^O\mathbf{F}_j}{M_{sc}}
    \end{split}

.. math::
    :label: eq:smn_x_dot_3

    \dot{\mathbf{x}}_3 = \dot{\boldsymbol{\sigma}}_{A/N} = \dfrac{1}{4} \Bigr [ \Bigr ( 1-||\mathbf{x}_3||^2 \Bigr ) [I_{3 \times 3}] + 2[\tilde{\mathbf{x}}_3] + 2\mathbf{x}_3\mathbf{x}_3^T \Bigr]\mathbf{x}_4

.. math::
    :label: eq:smn_x_dot_4

    \dot{\mathbf{x}}_4 = {}^A\dot{\boldsymbol{\omega}}_{A/N} = \mathbf{0}

Note that the MRP switching is checked following the procedure outlined in `Karlgaard <https://link.springer.com/content/pdf/10.1007/BF03321529.pdf>`__.

The derivation of the state dynamics matrix :math:`A` is not shown here for brevity.


Module Assumptions and Limitations
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The module assumptions and limitations are listed below:

 - The spacecraft's attitude and rate are perfectly known
 - The small body's position and velocity in the inertial frame are perfectly known
 - The inertial frame is heliocentric, with the Sun at the origin. The first
   Hill basis vector :math:`\hat{\mathbf{o}}_1` therefore points away from
   the Sun, in the direction of the solar radiation pressure acceleration.
 - Please refer to the cited works for specific assumptions about the filter dynamics
 - The matrix :math:`H_{k+1}` is identity

User Guide
^^^^^^^^^^
The user then must set the following module variables:

- ``A_sc``, the area of the spacecraft in :math:`\text{m}^2`
- ``M_sc``, the mass of the spacecraft in kg
- ``mu_ast``, the gravitational constant of the small body in :math:`\text{m}^3/\text{s}^2`
- ``Q``, the process noise covariances
- ``R``, the measurement noise covariance
- ``x_hat_k`` to initialize :math:`x_0`
- ``P_k`` to initialize the state covariance

The filter models solar radiation pressure (SRP) along the outward radial
direction :math:`\hat{\mathbf{o}}_1` of the Hill frame. The pressure at 1 AU,
``P_0``, defaults to :math:`4.56 \times 10^{-6}\,\mathrm{N/m^2}`.
The filter scales this pressure by :math:`(1\,\mathrm{AU}/d)^2`, where
:math:`d` is the distance between the Sun and the small body. The surface
reflectivity ``rho`` defaults to 0.4 and the scaling coefficient ``C_SRP``
defaults to 1. Set ``C_SRP`` to zero to disable SRP.

Connect the translational navigation, attitude, asteroid ephemeris and Sun
ephemeris inputs. The force command and thruster inputs are optional.
