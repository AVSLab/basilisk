``DynParamManager`` gives a dynamic object and its effectors access to named
states and shared properties. Integrators advance states; properties hold
matrices that modules read or update directly.

Using the manager
-----------------

Declare states in your module's registration callback and retain the returned
``StateData`` handles. Use ``getStateObject()`` to link another module's state.
Create shared matrices with ``createProperty()`` and link them with
``getPropertyReference()``. The manager owns these objects and must outlive
borrowed handles and property pointers.

The owning ``DynamicObject`` calls ``finalizeStates()`` during ``Reset()`` after
initial state registration. An individual effector only declares its own states.
A standalone manager follows the same pattern:

.. code-block:: cpp

    DynParamManager manager;
    StateData* position = manager.registerState(3, 1, "position");
    position->stateView().setZero();
    manager.finalizeStates();

Finalization and reset
----------------------

First finalization computes the fixed layout and allocates contiguous buffers.
Reacquire Eigen views after this allocation. Later resets reuse states by name;
they write directly into the live buffers without moving their addresses.
Repeated finalization has no effect. Shapes, update policies, and noise connections
cannot change, and new states cannot be added to a finalized manager.

Setup errors propagate to the caller. The manager does not checkpoint values or
provide a registration rollback operation.

Spacecraft step timing
----------------------

In C++, the spacecraft sets ``inertialFrame.scheduledEndNanos`` before calling
``applyPrescribedCommands()`` at the start of a forward step. The callback
receives the accepted start tick. Effectors can use the two integer ticks
to average an input over the full task interval. The target stays fixed
through trial stages and adaptive substeps. The spacecraft clears it before
evaluating endpoint mass properties and publishing the accepted state.

Effectors with external pose messages can register a reader in
``externalPoseReaders`` during linking. The spacecraft invokes the readers
after refreshing the accepted hub and articulated poses and again before
advancing from that epoch. This allows a message written on either side
of a spacecraft update to match its parent by timestamp.
:ref:`thrusterDynamicEffector` also uses this callback to finish the ramp
at the accepted time before applying commands for the next interval.
Each effector owns its reader. The manager holds weak references and the
spacecraft clears the list on reset.

During initialization, the spacecraft samples the readers after publishing
the hub and articulated poses. When ``inertialFrame.initialMountFlow`` is set,
a thruster set connected to a tank calls ``sampleRate()`` before enabling
newly matched nozzles and passes the result to ``applyChange()`` immediately
afterward. Both samples use the same leak and command inputs. The spacecraft
updates the hub velocity before diagnostics or a synchronized secondary
can read the state. It clears these callbacks before publishing the first
endpoint beyond the reset epoch.

Native storage access
---------------------

Include ``stateRegistry.h`` and call ``getStateRegistry()`` to inspect finalized
layouts, read shared-noise topology, or resolve contiguous buffer segments from C++.
The returned registry is owned by this manager and has no Python proxy.

See :ref:`creatingDynObject` for a Reset example and :ref:`integratorArchitecture`
for the relationship between modules, storage, and numerical workspaces.
