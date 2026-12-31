Executive Summary
-----------------

Evaluate a centered dipole magnetic field model about a planet for a range of spacecraft locations.
For more information on this module see this :download:`PDF Description </../../src/simulation/environment/magneticFieldCenteredDipole/_Documentation/Basilisk-magFieldDipole-20190309.pdf>`.


Message Connection Descriptions
-------------------------------
The module inherits these messages from :ref:`magneticFieldBase`. See the base class
for instructions on adding spacecraft and setting the state timing.

.. bsk-module-io:: magneticFieldCenteredDipole

    input scStateInMsgs SCStatesMsgPayload
        State of each spacecraft where the model evaluates the dipole field.
    output envOutMsgs MagneticFieldMsgPayload
        Magnetic field at each spacecraft, in the order the spacecraft were added.
    input planetPosInMsg SpicePlanetStateMsgPayload
        (Optional) Position and orientation of the planet.
    input epochInMsg EpochMsgPayload
        (Optional) UTC epoch read by the magnetic field base class.
