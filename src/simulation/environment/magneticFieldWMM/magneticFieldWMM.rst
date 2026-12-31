Executive Summary
-----------------

Evaluate a magnetic field model about Earth for a range of spacecraft locations using the World Magnetic Model (WMM).

For more information, see the :download:`PDF Description </../../src/simulation/environment/magneticFieldWMM/_Documentation/Basilisk-magFieldWMM-20190618.pdf>`.

Message Connection Descriptions
-------------------------------
The module inherits these messages from :ref:`magneticFieldBase`. See the base class
for instructions on adding spacecraft and setting the state timing.

.. bsk-module-io:: magneticFieldWMM

    input scStateInMsgs SCStatesMsgPayload
        State of each spacecraft where the model evaluates Earth's magnetic field.
    output envOutMsgs MagneticFieldMsgPayload
        Magnetic field at each spacecraft, in the order the spacecraft were added.
    input planetPosInMsg SpicePlanetStateMsgPayload
        (Optional) Position and orientation of Earth.
    input epochInMsg EpochMsgPayload
        (Optional) UTC epoch for the field model. This overrides ``epochDateFractionalYear``.

User Guide
----------
The :ref:`MagneticFieldWMM` model is created using:

.. code-block:: python
    :linenos:

    from Basilisk.utilities.supportDataTools.dataFetcher import get_path, DataFile
    from Basilisk.simulation import magneticFieldWMM

    magModule = magneticFieldWMM.MagneticFieldWMM()
    magModule.ModelTag = "WMM"

    # Configuration of WMM coefficient file
    wmm_file = get_path(DataFile.MagneticFieldData.WMM)
    magModule.configureWMMFile(str(wmm_file))

    scSim.AddModelToTask(dynTaskName, magModule)
