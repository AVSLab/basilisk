Executive Summary
-----------------

The SPICE interface class gets time and planetary or spacecraft body information from the JPL ephemeris library


The module
:download:`PDF Description </../../src/simulation/environment/spiceInterface/_Documentation/Basilisk-SPICE_INTERFACE20170712.pdf>`
contains further information on this module's function,
how to run it, as well as testing.



Message Connection Descriptions
-------------------------------
The following table lists all the module input and output messages.  The module msg connection is set by the
user from python.  The msg type contains a link to the message structure definition, while the description
provides information on what this message is used for.

.. bsk-module-io:: spiceInterface
    :caption: Module I/O Messages

    output spiceTimeOutMsg SpiceTimeMsgPayload
        spice time sampling output message.
    input epochInMsg EpochMsgPayload
        (optional) input epoch message.
    output planetStateOutMsgs SpicePlanetStateMsgPayload
        vector of planet state output messages.
    output scStateOutMsgs SCStatesMsgPayload
        vector of spacecraft state messages.
    output attRefStateOutMsgs AttRefMsgPayload
        vector of spacecraft attitude reference state output messages.
    output transRefStateOutMsgs TransRefMsgPayload
        vector of spacecraft translation reference state output messages.


User Guide
----------
This module uses the JPL Spice software to determine the position and orientation of both a celestial body, or a spacecraft.
The appropriate Spice kernel must be loaded up to provide the state information for the selected body names.

The default kernels include JPL's ``de442.bsp`` for planetary states and
``gm_de440.tpc`` for SPICE gravitational parameters. Python downloads them
on first use. Include both files in ``SPICEDataPath`` when using the native
directory loader. For a different solution, specify the kernel paths
explicitly. Changing the planetary SPK leaves the IAU orientation models
unchanged. Loading a mass kernel does not set a gravity body's ``mu``.
Scripts that read the legacy ``AU`` variable from the SPICE kernel pool can
still request ``de-403-masses.tpc`` explicitly. The new mass kernel omits
that variable.

See :ref:`planetCenterOrBarycenter` for guidance on choosing a translation
target for gravity and environmental models. The automatic satellite-kernel
selection described there is provided by ``gravBodyFactory.createSpiceInterface()``.
When configuring ``SpiceInterface`` directly, supply the required kernels for
the selected targets and observer.

All live interfaces in one process share SPICE data. Load every required
kernel on each interface so that unloading one simulation cannot remove
another's data. Use consistent time and orientation kernels across interfaces
because they can affect every simulation in the process.

Choose at most one of ``de430.bsp`` and ``de442.bsp``. Mission SPKs can
overlap a planetary SPK on one interface in priority order. Loading distinct
SPKs with overlapping coverage for the same target across interfaces raises
a Basilisk error. Use separate processes to compare conflicting solutions.

To setup a celestial body, use the module method ``addPlanetNames(vector<string>)`` in python.  Multiple object names can be
provided by providing a list of names.  With each module update cycle, the corresponding celestial body
states are provided in the vector of output messages ``planetStateOutMsgs[]``.  Note that the vector elements are in
the order that the celestial body names were added.

To use this module to read in spacecraft states from a spice kernel, then the spacecraft Spice name is added using
the method ``addSpacecraftNames(vector<string>)``.  The module provides a vector out corresponding spacecraft state output
messages in three different formats.

- ``scStateOutMsgs[]``: these are the :ref:`SCStatesMsgPayload` state output messages that the :ref:`spacecraft` module provides
- ``attRefStateOutMsgs[]``: these are the attitude reference messages :ref:`AttRefMsgPayload`.  These are useful to
  only prescribe the spacecraft attitude motion.
- ``transRefStateOutMsgs[]``: these are the translational reference message :ref:`TransRefMsgPayload`.  These are useful to only
  prescribe the translational motion and leave the attitude motion free.

The time output message ``spiceTimeOutMsg`` of type :ref:`SpiceTimeMsgPayload` provides the current time in
the following time scales:

- ``J2000Current``: the ephemeris time (TDB) in seconds past J2000.
- ``JulianDateCurrent``: the UTC Julian date.  Following the SPICE JDUTC convention, this value is held
  at the following midnight during an inserted leap second.  Use ``J2000Current`` or the GPS fields to
  distinguish instants within that second.
- ``GPSWeek``, ``GPSSeconds`` and ``GPSRollovers``: the GPS week modulo 1024, the seconds of week and the number of
  1024 week rollovers.  GPS time is atomic time (TAI - 19 s) elapsed since the GPS epoch 1980 January 6,
  00:00:00 UTC, and therefore includes the leap seconds introduced since that epoch.  Negative GPS time is not
  modeled: if the simulation starts before the GPS epoch, the module emits a warning at reset and the GPS outputs
  are held at zero until the GPS epoch is reached.
