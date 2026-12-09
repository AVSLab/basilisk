- GitHub issue 1684: These timing and telemetry issues were present in Basilisk v2.12.2. Some also affected earlier releases.

  - Spacecraft state and energy could describe different times. Write initial ephemerides and motion references before initialization. Subscribe directly to the original ephemeris to preserve its timestamp. Leave ``attRefInMsg`` disconnected on translation-only spacecraft.
  - Spacecraft sharing a gravity body or using a central body away from the inertial origin could report incorrect gravity-gradient torques. Give each spacecraft its own ``GravBodyData`` and express ephemerides relative to the central body.
  - Prescribed-motion telemetry could lag its commands. Publish a fresh command before each effector update. Constraints could report spurious loads on articulated bodies. For constraint telemetry, schedule the effector once per dynamics tick after both spacecraft.
  - SOSRI stages before zero could give incorrect gravity or stop a run using ``ExtPulsedTorque``. For additive-noise models, SOSRA avoids the negative stage.
  - Thruster messages could report trial-stage loads. To reconstruct nozzle loads, use the accepted thrust factor from the state named by ``nameOfKappaState`` and the mount geometry.
  - For time-dependent MuJoCo callbacks using SOSRI, start late enough to keep stage times nonnegative. At nonnegative stages, publish moving or rotating sources' ephemerides on the scene dynamics task before :ref:`NBodyGravity <NBodyGravity>` runs. Read synchronized telemetry on a scheduled task after the scene and spacecraft updates.
