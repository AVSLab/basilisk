- :ref:`scenarioMomentumDumping` used inconsistent centers of mass and
  plotted wheel momentum and time incorrectly in Basilisk 2.1.4 through
  2.13.0. From 2.2.0 through 2.13.0, late commands could also shorten or
  suppress thruster pulses. The example now uses a common center of mass,
  corrects the plots and applies commands on time.
- In Basilisk 2.13.0, both :ref:`scenarioMomentumDumping` and
  :ref:`scenarioMomentumDumpingMuJoCo` fired too early. Both now fire at
  10 s and 110 s. Corrected thrust allocation and timing also prevent
  the MuJoCo example from dumping too much wheel momentum.
