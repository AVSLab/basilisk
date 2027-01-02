.. _examples:


Integrated Example Scripts
==========================

To learn how to use Basilisk it is often convenient to study sample scripts and see how they were implemented.  Below are a series of example Basilisk scripts grouped by topics and complexity.  In each script the primary simulation is executed by the ``run`` method.  The reader can learn from this implementation and the numerous associated in-line comments.  The first sections illustrate how to setup simple spacecraft simulations and then the following sections begin to add more complexity.

The example script source code can be viewed directly within the browser by clicking on the Source link next to the ``run`` method name as shown in the image below:

.. image:: /_images/static/scenarioSourceLink.png
   :width: 1316px
   :height: 106px
   :scale: 50%
   :alt: scenario python source link
   :align: center

The python code contains additional comments to explain what is being setup and tested here.  The example instructions are all stored as extensive comments within the python script.  Read the script source to study how this example functions.


Orbital Simulations
-------------------

.. toctree::
   :maxdepth: 1

   Basic Orbit Simulations <scenarioBasicOrbit>
   Delta_v Orbit Maneuvers <scenarioOrbitManeuver>
   Hyperbolic Jupiter Arrival Orbit <scenarioJupiterArrival>
   Multiple Gravitational Bodies <scenarioOrbitMultiBody>
   Verifying Spherical Harmonic Propagation Consistency <scenarioOrbitConsistencyVerification>
   Lagrange Point Orbits <scenarioLagrangePointOrbit>
   Defining Motion Relative to Planet <scenarioCentralBody>
   Simulating Trajectory about Multiple Celestial Bodies <scenarioPatchedConics>
   Including Custom Gravitational Bodies <scenarioCustomGravBody>
   Near-Halo Orbit Simulation <scenarioHaloOrbit>
   Showing Ground Tracks on a Planet <scenarioGroundTracks>
   Initializing Orbits from OMM Data <scenarioOrbitFromOmm>


Attitude Simulations
--------------------

Attitude Regulation Control
^^^^^^^^^^^^^^^^^^^^^^^^^^^

.. toctree::
   :maxdepth: 1

   Inertial Attitude Pointing <scenarioAttitudeFeedback>
   Inertial Attitude Pointing with Numba FSW <scenarioAttitudeFeedbackNumba>
   Using Separate Task Group for Control <scenarioAttitudeFeedback2T>
   Basic Attitude Pointing in Deep Space <scenarioAttitudePointing>
   Basic Attitude Pointing in Deep Space with Numba Control <scenarioAttitudePointingNumba>
   Complex Attitude Pointing in Deep Space <scenarioAttitudeFeedbackNoEarth>
   Sun-Pointing Constraint Violation in Space <scenarioAttitudeConstraintViolation>
   Inertial Pointing with Spice prescribed translational motion <scenarioSpiceSpacecraft>
   Basic attitude pointing flight mode with Hohmann transfer <scenarioHohmann>
   Thrusted Hohmann Transfer Maneuver <scenarioOrbitManeuverTH>


Attitude Guidance
^^^^^^^^^^^^^^^^^

.. toctree::
   :maxdepth: 1

   Hill Frame Pointing on Elliptic Orbit <scenarioAttitudeGuidance>
   Velocity Frame Pointing on Hyperbolic Orbit <scenarioAttGuideHyperbolic>
   Pointing at Earth Location <scenarioAttLocPoint>
   Prescribing the spacecraft orientation <scenarioAttitudePrescribed>
   Layered spiral attitude guidance <scenarioInertialSpiral>
   Constrained Attitude Maneuver Guidance <scenarioAttitudeConstrainedManeuver>
   Performing Sweeping Maneuvers <scenarioSweepingSpacecraft>
   Earth Strip Imaging Tasks <scenarioStripImaging>



Attitude Control with Actuators
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

.. toctree::
   :maxdepth: 1

   Pointing with Reaction Wheels <scenarioAttitudeFeedbackRW>
   Pointing with Attitude State Effector Thrusters <scenarioAttitudeFeedback2T_stateEffTH>
   Pointing with Attitude Dynamic Effector Thrusters <scenarioAttitudeFeedback2T_TH>
   Sliding and Turning with Four Thrusters <scenarioPlanarThrusterMapping>
   Reaction Wheel Momentum Dumping using Thrusters <scenarioMomentumDumping>
   Continuous Momentum Management using Dual-Gimbaled Electric Thruster <scenarioSepMomentumManagement>


Attitude Steering Control
^^^^^^^^^^^^^^^^^^^^^^^^^

.. toctree::
   :maxdepth: 1

   MRP Steering Law <scenarioAttitudeSteering>

Orbit Control
-------------
.. toctree::
   :maxdepth: 1

   Small Body Waypoint-to-Waypoint Control <scenarioSmallBodyFeedbackControl>
   Lambert Solver Delta-V Maneuver <scenarioLambertSolver>



Planetary Environments
----------------------

Magnetic Field Models
^^^^^^^^^^^^^^^^^^^^^

.. toctree::
   :maxdepth: 1

   Centered Dipole Model <scenarioMagneticFieldCenteredDipole>
   World Magnetic Model WMM <scenarioMagneticFieldWMM>

Gravity Gradient Torque
^^^^^^^^^^^^^^^^^^^^^^^
.. toctree::
   :maxdepth: 1

   Gravity Gradient Perturbed Hill Pointing <scenarioAttitudeGG>

Atmospheric Drag
^^^^^^^^^^^^^^^^^^^^^^^
.. toctree::
   :maxdepth: 1

   Satellite Drag Deorbit about Earth <scenarioDragDeorbit>
   Satellite Drag with Stochastic (Random) Density using Spacecraft <scenarioStochasticDragSpacecraft>

Access to Communication Locations
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
.. toctree::
   :maxdepth: 1

   Satellite communicating to Earth ground station <scenarioGroundDownlink>
   Satellite checking communication access to another satellite <scenarioSpacecraftLocation>
   Showing access and activity at overlapping ground stations <scenarioLocationLinks>

Planet Albedo
^^^^^^^^^^^^^
.. toctree::
   :maxdepth: 1

   Albedo CSS simulation about Multiple Celestial Objects <scenarioAlbedo>


Spacecraft Sensors
------------------

Instrument Cameras
^^^^^^^^^^^^^^^^^^

.. toctree::
   :maxdepth: 1

   Independent Moving Camera Platforms <scenarioMovingCamera>
   Nearby Satellite Camera Demo <scenarioCameraDemo>

Coarse Sun Sensors
^^^^^^^^^^^^^^^^^^

.. toctree::
   :maxdepth: 1

   Adding CSS Sensors <scenarioCSS>
   Estimating Sun Heading with CSS <scenarioCSSFilters>


Three-Axis Magnetometers
^^^^^^^^^^^^^^^^^^^^^^^^

.. toctree::
   :maxdepth: 1

   Adding a Three-Axis Magnetometer (TAM)  <scenarioTAM>
   RW Momentum Management using TAMs and MTBs <scenarioMtbMomentumManagementSimple>
   RW Momentum Management using TAMs and MTBs Using desired Nominal RW Speed <scenarioMtbMomentumManagement>
   TAM Comparison <scenarioTAMcomparison>

Spacecraft Sub-Systems
----------------------

Power Sub-System
^^^^^^^^^^^^^^^^

.. toctree::
   :maxdepth: 1

   Basic Power Usage and Tracking  <scenarioPowerDemo>
   Power Usage with RW-Based ADCS  <scenarioAttitudeFeedbackRWPower>

Data Sub-System
^^^^^^^^^^^^^^^^

.. toctree::
  :maxdepth: 1

  Basic Data Generation and Transmission  <scenarioDataDemo>
  Ground Target Imaging and Downlink <scenarioGroundLocationImaging>
  Mapping A Body <scenarioGroundMapping>

Thermal Sub-System
^^^^^^^^^^^^^^^^^^

.. toctree::
  :maxdepth: 1

  Thermal Modeling of a Sensor  <scenarioSensorThermal>
  Temperature Measurement with Random Seed Noise <scenarioTempMeasurementAttitude>

Multi-Body Dynamics Simulations with MuJoCo
-------------------------------------------
It's recommended to study the first 6 scenarios in order:

.. toctree::
  :maxdepth: 1

  CubeSat with Reaction Wheel <mujoco/scenarioReactionWheel>
  CubeSat with 4 Unbalanced Thrusters and Fuel Tanks <mujoco/scenarioUnbalancedThrusters>
  Branching Deployable Arm with Thrusters <mujoco/scenarioArmWithThrusters>
  Chained Hinged Panel Deployment <mujoco/scenarioDeployPanels>
  Solar Radiation Pressure Model on Arbitrary Surfaces <mujoco/scenarioSRPInPanels>
  Landing on Asteroid with Contact Physics <mujoco/scenarioAsteroidLanding>
  Earth-Moon Gravity with SPICE or PlanetEphemeris <mujoco/scenarioMJEarthMoonGravity>
  Optimizing SPICE Cost with Ephemeris Reconstruction (Position) <scenarioSpiceReconstruction>
  Optimizing SPICE Cost with Ephemeris Reconstruction (Orientation) <scenarioVestaOrientation>
  Docking between Two CubeSats <mujoco/scenarioSimpleDocking>
  Branching Panel Deployment with Locking Mechanisms <mujoco/scenarioBranchingPanels>
  Pointing with Reaction Wheels in MuJoCo <mujoco/scenarioAttitudeFeedbackRWMuJoCo>
  Translation-only formation flying under differential drag <mujoco/scenarioFormationFlyingWithDrag>
  Satellite Drag with Stochastic (Random) Density using MuJoCo <mujoco/scenarioStochasticDrag>
  Spacecraft Regulation Control with Thruster Arms using MuJoCo <mujoco/scenarioThrArmControl>
  Spacecraft Tracking Control with Thruster Arms using MuJoCo <mujoco/scenarioThrArmTracking>
  Combining MuJoCo Scenes and a Spacecraft in Vizard <mujoco/scenarioMJSceneVizard>
  Hinged Rigid Body Dynamics using MuJoCo <mujoco/scenarioHingedRigidBodyMuJoCo>
  Flexible Multi-Segment Solar Panel using MuJoCo <mujoco/scenarioFlexiblePanelMuJoCo>
  Reaction Wheel Momentum Dumping using MuJoCo <mujoco/scenarioMomentumDumpingMuJoCo>

Support Files
^^^^^^^^^^^^^

.. toctree::
   :maxdepth: 1

   Master File <mujoco/BSK_mujocoMasters>
   Models Folder <mujoco/mujocoModels/index>

Comparing the Backsubstitution Method and MuJoCo Dynamics Engines
-----------------------------------------------------------------
These scenarios validate and benchmark the Backsubstitution :ref:`spacecraft`
against the MuJoCo-based :ref:`MJScene<MJScene>` on equivalent problems of increasing
complexity, best studied in order. Start with the overview for build requirements,
execution order, expected artifacts, approximate runtimes, and interpretation limits.

.. toctree::
  :maxdepth: 1

  Comparison Overview and Execution Guide <dynamicsComparison/runAllComparisons>
  Keplerian Orbit Baseline <dynamicsComparison/scenarioCompareOrbit>
  Rigid Body with Constant Torque <dynamicsComparison/scenarioCompareTorque>
  Hub with Reaction Wheels and Hinged Panels <dynamicsComparison/scenarioCompareRwPanels>
  Lumped-Mass Flexible Panels and Runtime Scaling <dynamicsComparison/scenarioCompareFlexPanels>
  Multi-Body in Orbit with Gravity-Gradient Torque <dynamicsComparison/scenarioCompareOrbitMultibody>
  Variable-Mass Fuel Slosh and Depletion <dynamicsComparison/scenarioCompareVariableMass>
  Accuracy vs Runtime Pareto Front (Reaction Wheels and Panels) <dynamicsComparison/scenarioCompareParetoRwPanels>
  Accuracy vs Runtime Pareto Front (Stiff Flexible Panels) <dynamicsComparison/scenarioCompareParetoFlexPanels>

Research Sweeps and Publication Tools
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
These drivers probe numerical mechanisms, parameter sensitivity, and publication
artifacts rather than serving as introductory tutorials.

.. toctree::
  :maxdepth: 1

  Integrator-Step Sweep (Keplerian Orbit) <dynamicsComparison/sweepOrbitDt>
  Velocity-Regime Round-Off Sweep (Constant Torque) <dynamicsComparison/sweepTorqueArtifact>
  Torque-Artifact Mechanism Checks <dynamicsComparison/sweepTorqueMechanismChecks>
  Bookkeeping-Mass Sweep (Reaction Wheels) <dynamicsComparison/sweepRwBookkeepingMass>
  Slosh-Displacement Metric (Variable Mass) <dynamicsComparison/sweepSloshDisplacement>
  Pendulum-Inertia and Step Sweep (Variable Mass) <dynamicsComparison/sweepVariableMassPendulumInertia>
  Paper Figure Rendering <dynamicsComparison/paperFigures>

Constrained Spacecraft Dynamics Simulations
-------------------------------------------

.. toctree::
   :maxdepth: 1

   Two Spacecraft Connected Using Holonomic Constraints <scenarioConstrainedDynamics>
   Constraint Gain Tuning Analysis With Maneuvers <scenarioConstrainedDynamicsManeuverAnalysis>
   Constrained Motion Component Analysis Using a Truth Model <scenarioConstrainedDynamicsComponentAnalysis>
   Frequency Analysis of Solar Panel Resonance Using the Constraint Effector   <scenarioConstrainedDynamicsFrequencyAnalysis>

Complex Spacecraft Dynamics Simulations
---------------------------------------

.. toctree::
   :maxdepth: 1

   IMU Gyro Random Walk <scenarioGaussMarkovRandomWalk>
   Fuel Slosh <scenarioFuelSlosh>
   Flexible (Hinged) Panels <scenarioHingedRigidBody>
   Bending and Torsional Flexible Panels <scenarioFlexiblePanel>
   Sensors Attached to a Rotating Panel <scenarioRotatingPanel>
   Hinged Panel Deployment <scenarioDeployingPanel>
   MSM Simulation of Charged Spacecraft <scenarioTwoChargedSC>
   Spacecraft with 1- or 2-DOF Panel using single effector <scenarioSpinningBodiesTwoDOF>
   Three General Rigid Bodies in Mars Orbit <scenarioGeneralSingleBody>
   Robotic Arm Effector with Profiler <scenarioRoboticArm>
   Spacecraft with an multi-link extending component <scenarioExtendingBoom>
   Solar Array Debris Impact <scenarioImpact>

Effector Branching Simulations
------------------------------
Effector branching routes a dynamic effector's forces and torques through a moving platform
rather than applying them directly to the central hub. These scenarios demonstrate the supported
parent and child pairings across an articulated thruster arm, a robotic grappling arm between two
spacecraft, and hinged panels experiencing drag in an atmosphere. Each contrasts the branched model
against the hub-direct assumption it replaces, or exercises a topology the hub-direct assumption
cannot express at all.

.. toctree::
   :maxdepth: 1

   Thruster on a Two-Axis Articulated Arm <scenarioThrusterArm>
   Robotic Grappling and Berthing of a Target <scenarioRoboticGrappling>
   Aerobraking with Deflecting Panels <scenarioAerobrake>
   Verification of the Branched Equations of Motion <scenarioBranchingVerification>

Prescribed Motion Spacecraft Dynamics Simulations
-------------------------------------------------

.. toctree::
   :maxdepth: 1

   Prescribed Helical Screw Motion <scenarioPrescribedScrewMotion>
   Prescribed Motion Rotational Solar Array Deployment <scenarioDeployingSolarArrays>
   Prescribed Motion with Rotating and Translating Solar Array Deployment <scenarioRotTransArrayDeployment>
   Prescribed Motion with Translating Effector Branching <scenarioPrescribedMotionWithTranslationBranching>
   Prescribed Motion with Rotating Effector Branching <scenarioPrescribedMotionWithRotationBranching>

Mission Simulations
---------------------------------------

.. toctree::
   :maxdepth: 1

   Heliocentric Translation Using Custom Spice Files <scenarioHelioTransSpice>
   Planetary Flybys Using Custom Spice File <scenarioFlybySpice>
   Asteroid Arrival <scenarioAsteroidArrival>
   Aerocapture Scenario <scenarioAerocapture>



Spacecraft Formation Flying
---------------------------

.. toctree::
   :maxdepth: 1

   Basic Servicer/Debris Simulation <scenarioFormationBasic>
   Showing Live Status Labels on Selected Objects <scenarioDynamicLabels>
   Selecting Orbit Lines and Ground Tracks in a Constellation <scenarioOrbitLineVisibility>
   Observing Targets with Spacecraft Sprites and Outlines <scenarioSpriteObservation>
   Comparing Lit and Unlit Ellipsoids <scenarioEllipsoidLighting>
   Mean orbit element based relative motion control <scenarioFormationMeanOEFeedback>
   Impulsive feedback control of relative motion <scenarioFormationReconfig>
   Electrostatic Tractor Debris Reorbiting <scenarioDebrisReorbitET>
   Attitude-Driven differential drag control <scenarioDragRendezvous>
   Servicer approaching a debris object with 3 flight modes <scenarioRendezVous>
   Walker-Delta Satellite Constellation <scenarioSatelliteConstellation>

Small Body Navigation Simulations
---------------------------------

.. toctree::
   :maxdepth: 1

    Proximity Operations Hybrid EKF <scenarioSmallBodyNav>
    Non-Keplerian Acceleration Estimation using UKF <scenarioSmallBodyNavUKF>
    Landmarks-based Navigation <scenarioSmallBodyLandmarks>


Ground Telescope Simulation
---------------------------

.. toctree::
   :maxdepth: 1

   Tracking a LEO Target During an Optical Visibility Window <scenarioGroundTelescope>


``bskSim()`` Architecture
-------------------------

Single Satellite
^^^^^^^^^^^^^^^^

.. toctree::
   :maxdepth: 1
   :numbered:

   Basic Orbital Simulation  <BskSim/scenarios/scenario_BasicOrbit>
   Attitude Detumble Control with RW  <BskSim/scenarios/scenario_FeedbackRW>
   Hill Pointing Attitude Control  <BskSim/scenarios/scenario_AttGuidance>
   Velocity Frame Pointing Control  <BskSim/scenarios/scenario_AttGuidHyperbolic>
   MRP Steering Attitude Control  <BskSim/scenarios/scenario_AttSteering>
   Sun Pointing Mode Include Eclipse Evaluation  <BskSim/scenarios/scenario_AttEclipse>
   Alternating FSW Attitude Pointing Modes <BskSim/scenarios/scenario_AttModes>
   Reaction Wheel Fault Scenario Simulation <BskSim/scenarios/scenario_AddRWFault>
   Lambert Guidance Scenario <BskSim/scenarios/scenario_LambertGuidance>
   Attitude Control <BskSim/scenarios/scenario_AttFeedback>
   Fault Simulation <BskSim/scenarios/scenario_FaultList>

Satellite Formation
^^^^^^^^^^^^^^^^^^^

.. toctree::
   :maxdepth: 1
   :numbered:

   Two-Spacecraft Formation using BskSim  <BskSim/scenarios/scenario_BasicOrbitFormation>
   Relative Pointing Control  <BskSim/scenarios/scenario_RelativePointingFormation>


Support Files
"""""""""""""

.. toctree::
   :maxdepth: 1

   Master File <BskSim/BSK_masters>
   Models Folder <BskSim/models/index>
   Plotting Functions <BskSim/plotting/index>




``MultiSatBskSim()`` Architecture
---------------------------------

Scenarios
^^^^^^^^^

.. toctree::
   :maxdepth: 1
   :numbered:

   Three-Spacecraft Formation using MultiSat architecture  <MultiSatBskSim/scenariosMultiSat/scenario_BasicOrbitMultiSat>
   Attitude Guidance Modes Scheduling  <MultiSatBskSim/scenariosMultiSat/scenario_AttGuidMultiSat>
   Formation Flying Control  <MultiSatBskSim/scenariosMultiSat/scenario_StationKeepingMultiSat>
   Constellation from TLE  <MultiSatBskSim/scenariosMultiSat/scenario_constellationFromTle>

Support Files
"""""""""""""

.. toctree::
   :maxdepth: 1

   Master file <MultiSatBskSim/BSK_MultiSatMasters>
   Models Folder <MultiSatBskSim/modelsMultiSat/index>
   Plotting Functions <MultiSatBskSim/plottingMultiSat/index>


Optical Navigation Simulations
------------------------------

Scenarios
^^^^^^^^^

.. toctree::
   :maxdepth: 1
   :numbered:

   BSK OpNav Sim Master File  <OpNavScenarios/BSK_OpNav>
   Hough Circles for Pointing and Orbit Determination  <OpNavScenarios/scenariosOpNav/scenario_OpNavAttOD>
   Limb-based method for Pointing and Orbit Determination  <OpNavScenarios/scenariosOpNav/scenario_OpNavAttODLimb>
   CNN for Pointing and Orbit Determination   <OpNavScenarios/scenariosOpNav/scenario_CNNAttOD>
   Perform fault detection with two OpNav methods  <OpNavScenarios/scenariosOpNav/scenario_faultDetOpNav>
   Orbit Determination with Hough Circles  <OpNavScenarios/scenariosOpNav/scenario_OpNavOD>
   Orbit Determination with Limb-based method   <OpNavScenarios/scenariosOpNav/scenario_OpNavODLimb>
   Pointing with Hough Circles  <OpNavScenarios/scenariosOpNav/scenario_OpNavPoint>
   Pointing with Limb-based method   <OpNavScenarios/scenariosOpNav/scenario_OpNavPointLimb>
   Filter Heading measurements  <OpNavScenarios/scenariosOpNav/scenario_OpNavHeading>

Support Files
"""""""""""""

.. toctree::
   :maxdepth: 1

   Models Folder <OpNavScenarios/modelsOpNav/index>
   Plotting Functions <OpNavScenarios/plottingOpNav/index>

CNN Image Generation
^^^^^^^^^^^^^^^^^^^^
.. toctree::
   :maxdepth: 1

   Monte-Carlo Script to Create Image Set  <OpNavScenarios/scenariosOpNav/CNN_ImageGen/OpNavMonteCarlo>
   Scenario called by MC Image Generation Script  <OpNavScenarios/scenariosOpNav/CNN_ImageGen/scenario_CNNImages>

CNN Image Generation
^^^^^^^^^^^^^^^^^^^^
.. toctree::
   :maxdepth: 1

   Monte-Carlo Simulations using a OpNav Scenario  <OpNavScenarios/scenariosOpNav/OpNavMC/MonteCarlo>
   Optical Limb Tracking Scenario  <OpNavScenarios/scenariosOpNav/OpNavMC/scenario_LimbAttOD>
   Optical Navitation Scenario  <OpNavScenarios/scenariosOpNav/OpNavMC/scenario_OpNavAttODMC>


Monte Carlo Simulations
-----------------------

.. toctree::
   :maxdepth: 1

   MC run with RW control  <scenarioMonteCarloAttRW>
   MC run using Python Spice setup  <scenarioMonteCarloSpice>
   MC bskSim example folder with bokeh visualization <MonteCarloExamples/index>
   Sensitivity Analysis of a differential drag spacecraft control <scenarioDragSensitivity>





Advanced Simulation Options
---------------------------

.. toctree::
   :maxdepth: 1

   Setting Type of Integrator <scenarioIntegrators>
   Using a Variable Time Step Integrator <scenarioVariableTimeStepIntegrators>
   Comparison of different integrators <scenarioIntegratorsComparison>
   Benchmark Numba Models <scenarioBenchmarkNumba>
   Using a Python BSK Module Inherited from SysModel Class <scenarioAttitudePointingPy>
   Changing the bskLog Verbosity from Python <scenarioBskLog>

Multi-Threading Basilisk Simulations
------------------------------------

.. toctree::
   :maxdepth: 1

   Simulation of Multiple independent spacecraft <MultiSatBskSim/scenariosMultiSat/scenario_BasicOrbitMultiSat_MT>


Advanced Visualizations
-----------------------

Interfacing with Vizard
^^^^^^^^^^^^^^^^^^^^^^^

.. toctree::
   :maxdepth: 1

   Live Streaming to Vizard  <scenarioBasicOrbitStream>
   Pointing a Vizard Camera  <scenarioVizPoint>
   Convert Simulation Data File to Vizard File <scenarioDataToViz>
   Creating QuadMap Surface Visualizations <scenarioQuadMaps>
