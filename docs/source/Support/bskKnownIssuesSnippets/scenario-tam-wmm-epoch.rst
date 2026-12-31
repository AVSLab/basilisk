- In Basilisk 2.10.0 through 2.13.0, :ref:`scenarioMagneticFieldWMM`,
  :ref:`scenarioTAM` and :ref:`scenarioTAMcomparison` extrapolated WMM2025
  back to 2019, outside the model's validity period. All three examples now
  start the WMM calculation on 27 June 2025. On affected versions, change the
  year in each example's ``timeStringToGregorianUTCMsg()`` call to 2025.
  The elliptical Earth cases demonstrate radial limits at altitudes above
  the published accuracy ranges for the field components.
