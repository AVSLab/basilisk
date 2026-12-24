- In Basilisk 2.13.0, :ref:`scenarioAttitudeFeedback2T_TH`,
  :ref:`scenarioAttitudeFeedback2T_stateEffTH`, :ref:`scenarioOrbitManeuverTH`
  and :ref:`scenarioFormationReconfig` could miss short pulses or deliver
  too little impulse. The updated examples use task ordering and dynamics
  time steps that account for the commanded burn durations.
- In Basilisk 2.13.0, :ref:`scenarioBasicOrbitStream` and
  :ref:`scenario_StationKeepingMultiSat` could delay thruster commands
  and show outdated or mislabeled data. Both examples now synchronize
  thrust and Vizard updates and correct the affected plots. The streaming
  example also responds immediately to stop commands.
