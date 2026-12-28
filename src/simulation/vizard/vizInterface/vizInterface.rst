
Executive Summary
-----------------
This module provides an interface to package up Basilisk messages and pass them onto the :ref:`Vizard <vizard>`
application.  This allows for the Basilisk simulation data to be recorded to a file for play-back, or for
live streaming of the simulation data.  It is possible to record the simulation data of a single spacecraft or a
multitude of spacecraft.

Set :ref:`orbit line and ground track visibility <vizardLineVisibility>` on
each ``VizSpacecraftData`` entry. The four selections travel with each
spacecraft state so file playback and live updates use the same sample.
Set :ref:`alwaysShowAsSprite <vizardAlwaysShowAsSprite>` to keep a spacecraft
as a marker in the desktop viewer while sending its full state.

Module Assumptions and Limitations
----------------------------------
The module is only able to read Basilisk simulation state messages that are accessible from the task group that
is calling ``vizInterface``.


Message Connection Descriptions
-------------------------------
The following messages are set directly within ``vizInterface``.  Additional messages are set within the
``VizSpacecraftData`` data structures for each spacecraft.


.. bsk-module-io:: vizInterface

   input cameraConfInMsgs CameraConfigMsgPayload
      (optional) Camera configurations registered through ``vizInterface.addCamMsgToModule(msg)``.

   output opnavImageOutMsgs CameraImageMsgPayload
      One image output per registered camera, in the same order as ``cameraConfInMsgs``.

   input epochInMsg EpochMsgPayload
      (optional) simulation epoch date/time input msg

   input spiceInMsgs SpicePlanetStateMsgPayload
      (optional) vector of input messages of planet Spice data

The ``VizSpacecraftData`` structure, defined in :ref:`vizStructures`, contains a range of input messages for each spacecraft added.

.. bsk-module-io:: VizSpacecraftData
   :caption: Input messages per spacecraft

   input scStateInMsg SCStatesMsgPayload
      Spacecraft position and velocity at the body origin B and spacecraft attitude.

   input scMassInMsg SCMassPropsMsgPayload
      (optional) Aggregate mass properties for :ref:`vizardCenterOfMass`. The module sends
      the body-frame offset ``c_B`` in meters when the mass and state timestamps match.
      Supply ``v_CN_N`` on ``scStateInMsg`` for the osculating orbit of C. The module
      omits the extra velocity vector when ``v_CN_N`` equals ``v_BN_N``.

   input rwInMsgs RWConfigLogMsgPayload
      (optional) Vector of reaction wheel state messages.

   input thrInMsgs THROutputMsgPayload
      (optional) Vector of thruster input messages.

   input cssInMsgs CSSConfigLogMsgPayload
      (optional) Vector of coarse sun sensor configuration messages.


Handshaking Protocol
--------------------
``vizInterface`` facilitates the port configuration and handshaking process between BSK and Vizard. The current implementation of this protocol is defined here for developers, for use if an alternate visualization destination is desired.

BSK instantiates the broadcast socket using ``zmq_bind``, and the 2-way socket using ``zmq_connect``. Vizard joins these sockets using reciprocal ``connect`` and ``bind`` structure where appropriate.

The two-way socket couples BSK and Vizard in lockstep. During ``Reset``,
``vizInterface`` sends ``PING``, waits for ``PONG``, and sends a second ``PING``.
It checks the second reply before sending the first simulation update.
Each reply must be a single frame containing exactly ``PONG``. An invalid
reply raises a Basilisk error. A simulation update consists of
``SIM_UPDATE``, two empty frames, and the serialized simulation protobuf.
Except when requesting viewer termination, the module waits for a reply.
An accepted update receives a single ``OK`` frame.

If the update is incompatible with the loaded scene, Vizard replies with two
frames. The first contains ``SCENE_MISMATCH`` and the second contains a reason
of 1 to 256 printable ASCII characters. The module closes the connection and
raises ``BasiliskError`` without requesting input or images for that update.
The handshake and keep-alive pings still receive ``PONG``. See
:ref:`vizardLiveSceneCompatibility` for the rules on reusing a viewer.

Set the following positive wall-clock limits before initializing the simulation.
Both default to 30 seconds.

* ``startupTimeoutMs`` covers both pings and the first ``SIM_UPDATE`` acknowledgement.
  The clock starts when Basilisk prepares the two-way connection in ``Reset``.
  Advance the simulation to a positive time promptly so the viewer receives its first scene.
* ``headlessTimeoutMs`` applies separately to each subsequent headless request
  and its complete reply, including camera images and keep-alive pings.

After the first acknowledgement, a connected ``liveStream`` viewer can pause
indefinitely unless the caller sets an additional deadline. If Vizard closes
or crashes, ZeroMQ reports the disconnect and the pending or next exchange
raises ``BasiliskError`` with the operation and endpoint.

To launch Vizard after Basilisk is ready, set ``viz.deferConnection = True``
before initializing the simulation. In this mode, ``Reset`` queues the initial
``PING`` and returns. Start the viewer, then call ``viz.waitForConnection(timeoutMs)``.
It returns ``True`` after validating the first reply and queuing the second
``PING``. Zero polls immediately. A short poll that returns ``False`` leaves
the original request pending, so the caller can check the viewer process and
poll again. Passing -1 waits up to the active deadlines.

Use ``viz.setCommunicationDeadline(timeoutMs)`` to impose an additional shared
deadline across requests. If this deadline expires during a handshake poll,
the poll returns ``False``. Renew the deadline before polling again or pass -1
to remove the additional limit. The startup and headless limits still apply.
See :ref:`scenarioCameraDemo` for an example that also checks the viewer process.

A startup timeout, failed transfer or invalid reply raises ``BasiliskError``
with the operation and endpoint. The module closes the sockets without
resending the request. Call ``viz.closeConnection()`` to cancel startup or
release all sockets at the end of a session. A new session requires ``Reset``.

In ``liveStream`` mode, ``REQUEST_INPUT`` requests user input from Vizard.
A successful reply has two frames, ``VIZARD_INPUT`` followed by a serialized
``VizInput`` protobuf. An empty second frame represents no input events.
The status ``ERROR`` indicates a failed request.

Each ``REQUEST_IMAGE_<cameraID>`` reply has two frames. The first contains
a four-byte unsigned length in network byte order. The second contains
exactly that many image bytes. Empty images are invalid. Headless mode sends
a keep-alive ``PING`` after each simulation exchange and waits for its ``PONG``.

Malformed replies raise a Basilisk error before the affected output is
updated. If a camera request times out or its reply is malformed, the
output retains the last published image and timestamp. The module owns
those pixels until it publishes the next image for that camera, resets
or is destroyed. A reset clears the previous images and user input while
keeping existing subscriptions.

In every mode, the module opens the recording only when the first validated
frame is ready to write. A two-way session also waits for the first successful
exchange. If initialization or validation fails before that first write,
an existing recording remains intact. A successful run replaces the file,
so choose a new filename to keep both runs.

Recording and broadcasting continue at the task rate even
when no sensor exposure is due. Changes made between headless exposures
appear in the recording at their original times. The next scene sent to
Vizard includes the latest settings and epoch, along with any pending
locations, map regions and dialogs.

See :ref:`vizardCameraCadence` for image timing and startup behavior. For more
specifics in message packaging and handling, see the source code for this module.


User Guide
----------
The ``vizInterface`` module can be directly configured, or setup using the helper methods in :ref:`vizSupport`.
More information can be found in :ref:`vizardSettings` page.  The :ref:`scenarioFormationBasic` illustrates and
discusses how to configure ``vizInterface`` for use with multiple satellites.

.. _vizardSetupFrames:

What each frame contains
~~~~~~~~~~~~~~~~~~~~~~~~
The first frame of a recording or two-way connection describes the scene
and includes the first measurements. For example, it gives the location,
spin axis and limits of a reaction wheel, along with its speed and torque.
Later frames keep the wheel in the same slot and report its speed and torque.
This saves space without dropping samples or changing numerical precision.

We recommend **Vizard 2.5 or later** for compact recordings and streams.
Vizard 2.4 can read the messages but may combine thruster groups or lose
storage labels after the first frame. Open older recordings directly in
Vizard 2.5 without converting them.

* **Recording** (``saveFile``). Open the file normally. Vizard reads the
  setup before seeking and includes it when you save a selected time range.
* **Two-way connection** (``liveStream`` or ``noDisplay``). A new run starts
  with a complete setup. In headless mode, setup changes between camera
  exposures reach Vizard with the next scene.
* **Broadcast** (``broadcastStream``). A viewer that joins later receives a
  complete scene on the next setup frame. The default interval is two
  seconds of wall time. If you also save a file, only the broadcast
  receives the periodic copies.

Keep the device list and order fixed within a run. Schedule the spacecraft
and device modules to run before ``vizInterface``. Each spacecraft state
and each configured reaction wheel, thruster and coarse sun sensor input
must have published at least once by the first outgoing frame. A zero
reading is valid. If a sample is missing, Basilisk stops and identifies
the spacecraft and missing input. Slower devices can keep their last
reading on later frames.

If you read the binary file yourself, keep the first frame's spacecraft
models, parent names, celestial body constants and device configurations.
Match devices by spacecraft and list index. A device entry with no fields
can mean that its readings are zero. Use the current frame for measurements,
positions, attitudes, camera parameters and label changes. If you change
a supported setting during a run, ``viz.settings.dataFresh = True``
sends a fresh setup with the next frame. You do not need to set it for
normal telemetry.

.. _vizardCameraCadence:

Camera Image Cadence
~~~~~~~~~~~~~~~~~~~~
In ``liveStream`` and ``noDisplay`` modes, each registered camera's
:ref:`CameraConfigMsgPayload` controls image requests. Despite its name,
``renderRate`` is a time interval, not a frequency. The units depend on how you
configure the camera:

* The Python helper ``vizSupport.createCameraConfigMsg`` accepts ``renderRate``
  in **seconds** and converts it to nanoseconds. Pass ``renderRate=3.0`` for a
  three-second interval.
* The message payload's ``renderRate`` field stores **nanoseconds**. When editing
  a payload directly, use ``cameraConfig.renderRate = macros.sec2nano(3.0)`` for
  the same interval.

An image is requested when the camera is on (``isOn == 1``), its interval is
positive, and the current simulation time is an exact multiple of that interval.
The module must execute at that time; missed image times are not queued for
later delivery. For example, a three-second interval with module updates every
second produces requests at 3, 6, 9 seconds, and so on. No simulation updates or
image requests are sent at simulation time zero.

Periodic Vizard screenshots are **off by default**. To restore the previous
behavior, set ``viz.saveCameraImagesInVizard = True`` before initializing the
simulation. Vizard can then save screenshots for each instrument camera with
a positive ``renderRate``. Vizard 2.4 skips periodic screenshots in **No Display**
mode.

The setting applies to all instrument cameras registered with this
``vizInterface`` instance, including broadcasts and newly saved replays.
Existing replay files retain their original intervals. Standard cameras
and manual snapshots are unaffected. With screenshots off, the module
sends Vizard a zero screenshot interval and still uses the camera's
original ``renderRate`` for DirectComm requests.

A zero ``renderRate`` disables image requests for that camera, even when
``isOn == 1``. No new message is written to its ``opnavImageOutMsgs`` entry while
requests are disabled. An image already published remains in the output message,
including its ``valid`` flag and timestamp. Consumers should check the message's
write time or the payload's ``timeTag`` to distinguish a new reply from a retained
one. Basilisk sets ``timeTag`` to the simulation time of the image request.
Successive replies can contain identical pixels. Before the first image, the
output message is unwritten and its zero payload has ``valid = 0`` and ``timeTag = 0``.

Delayed Camera Configuration
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
To start taking images later, publish valid camera settings with a zero interval
before initializing the simulation. When images are needed, set a positive
interval and ``isOn = 1``, then write the updated payload to the same message.
Changing the Python payload alone does not update the message.

The following example extends an existing simulation ``scSim`` with a spacecraft
``scObject`` already added to the task named ``simTaskName``. The task runs every
second, starting at simulation time zero. Run this setup before
``InitializeSimulation`` and keep ``cameraMsg`` alive throughout the simulation.
Vizard must be running to answer the headless connection request.

.. code-block:: python

    from Basilisk.utilities import macros, vizSupport

    viz = vizSupport.enableUnityVisualization(
        scSim, simTaskName, scObject, noDisplay=True
    )
    cameraConfig, cameraMsg = vizSupport.createCameraConfigMsg(
        viz,
        cameraID=1,
        parentName=scObject.ModelTag,
        fieldOfView=40.0 * macros.D2R,  # [rad]
        resolution=[640, 480],  # [pixel]
        cameraPos_B=[0.0, 0.0, 1.0],  # [m]
        sigma_CB=[0.0, 0.0, 0.0],  # [-]
        renderRate=0.0,  # [s] Helper argument: start without image requests.
    )
    cameraConfig.isOn = 1
    cameraMsg.write(cameraConfig)

    scSim.InitializeSimulation()
    scSim.ConfigureStopTime(macros.sec2nano(14.0))  # [ns]
    scSim.ExecuteSimulation()

    # The simulation is now paused at 14 seconds; enable image requests.
    cameraConfig.renderRate = macros.sec2nano(3.0)  # [ns] Payload field.
    cameraMsg.write(cameraConfig, scSim.TotalSim.CurrentNanos)
    scSim.ConfigureStopTime(macros.sec2nano(21.0))  # [ns]
    scSim.ExecuteSimulation()

The helper creates, writes, and registers the camera input message; do not also
call ``addCamMsgToModule`` for that message. If creating a message directly,
register it with ``addCamMsgToModule(msg)`` before simulation initialization.

This example requests images at 15, 18, and 21 seconds. The module reads the new
settings at its next update, and the interval remains aligned to simulation
time zero. No reset is needed. Setting the payload's interval back to zero and
writing it again pauses requests; a later positive interval resumes them at
multiples of that interval.

A registered input that has never been written also supplies a zero interval.
It produces no image requests and does not prevent other configured cameras
from requesting images, regardless of registration order. The module omits
the unwritten camera from scene updates until its first configuration arrives.

Headless Startup Exchange
~~~~~~~~~~~~~~~~~~~~~~~~~
Headless mode (``noDisplay = True``) requires Vizard and at least one linked
camera configuration. Register cameras with ``addCamMsgToModule`` before
initialization. Leave ``liveStream`` off. A zero interval pauses image requests
and still allows startup communication. Each ``Reset`` starts a new session.
The first 11 module updates at positive simulation times send scene data
even when every camera is paused. These exchanges let Vizard initialize
its scene. An enabled camera can still request images during startup when
its positive interval is due.

After startup, headless mode sends simulation data only when at least one camera
is due for an image or the simulation requests termination. The module keeps reading
configuration messages at its task rate so that image requests can resume later.
Updating a camera does not restart the startup sequence. In the example above,
startup exchanges occur at 1 through 11 seconds, followed by exchanges and image
requests at 15, 18, and 21 seconds.

Each headless exchange waits for Vizard's acknowledgement and sends a keep-alive
message, as described under `Handshaking Protocol`_. In ``liveStream`` mode,
simulation data continues to be sent at every module update after time zero,
regardless of camera intervals.
