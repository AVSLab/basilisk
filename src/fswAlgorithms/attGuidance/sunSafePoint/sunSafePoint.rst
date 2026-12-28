Executive Summary
-----------------

``sunSafePoint`` computes the attitude and rate errors needed to point a
body-fixed axis (``sHatBdyCmd``) toward the Sun. The measured Sun vector
(``vehSunPntBdy``) need not be normalized.

The module tracks the Sun when the vector's magnitude is finite, positive,
and at least ``minUnitMag``. Otherwise, it reports zero attitude error and
uses the body-fixed search rate ``omega_RN_B``. A zero vector always triggers
a search, even when ``minUnitMag`` is zero.

The attitude error is expressed as modified Rodrigues parameters (MRPs).
If the pointing error is at most ``smallAngle`` radians, the MRPs are zero.
Within the same tolerance of 180 degrees, the module uses a rotation axis
perpendicular to ``sHatBdyCmd``. This also handles exactly opposite directions
when ``smallAngle`` is zero.

During tracking, ``sunAxisSpinRate`` sets the reference spin rate about the
Sun direction (zero by default). In both modes, the rate error is the
measured body rate minus the reference rate.

See the :download:`module guide </../../src/fswAlgorithms/attGuidance/sunSafePoint/_Documentation/Basilisk-sunSafePoint-20180427.pdf>`
for the equations, configuration, and tests.

Message Connection Descriptions
-------------------------------
The following diagram and table list all the module input and output messages.  The module message connection is
set by the user from Python.  The message type contains a link to the message structure definition, while the
description provides information on what this message is used for.

.. bsk-module-io:: sunSafePoint
    :caption: Module I/O Messages

    output attGuidanceOutMsg AttGuidMsgPayload
        attitude guidance output message
    input sunDirectionInMsg NavAttMsgPayload
        sun direction input message
    input imuInMsg NavAttMsgPayload
        IMU input message
