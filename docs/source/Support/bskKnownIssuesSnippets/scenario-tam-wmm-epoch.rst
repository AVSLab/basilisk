- In Basilisk 2.10.0 through 2.13.0, :ref:`scenarioMagneticFieldWMM`,
  :ref:`scenarioTAM` and :ref:`scenarioTAMcomparison` extrapolated WMM2025
  back to 2019, outside the model's validity period. All three examples now
  start the WMM calculation on 27 June 2025. On affected versions, change the
  year in each example's ``timeStringToGregorianUTCMsg()`` call to 2025.
  The elliptical Earth cases demonstrate radial limits at altitudes above
  the published accuracy ranges for the field components.
- Through Basilisk 2.13.0, :ref:`scenarioTAM` (since 2.0.0) and
  :ref:`scenarioTAMcomparison` (since 2.1.0) used Vizard's default epoch
  of 1 January 2019 for Earth orbits even when the magnetic field used a
  different date. Both examples now share the WMM epoch with Vizard.
  On affected versions, save the interface returned by
  ``enableUnityVisualization()`` as ``viz`` and call
  ``viz.epochInMsg.subscribeTo(epochMsg)`` before initialization when
  Vizard is available and the example uses WMM.
