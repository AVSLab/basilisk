.. _vizardCustomModels:

Using Custom 3D Models
======================

Choose **File > Import Model** to try a model in Vizard. To load it every time
you run a scenario, use ``vizSupport.createCustomModel()``. Both methods
accept **GLB** and **OBJ** files without installing the Unity Editor.

.. figure:: /_images/static/vizard-meshsat-assembly.png
   :alt: MeshSat with a white spacecraft bus connected to a four-panel solar wing.
   :width: 100%

   MeshSat is a concept model inspired by
   `Sierra Space's spacecraft illustration <https://www.sierraspace.com/wp-content/uploads/2024/04/SDA-T2TRK-SierraSpace-V4_015.png>`__.
   The dimensions and materials are illustrative.

Choose a file format
--------------------

.. list-table::
   :widths: 16 42 42
   :header-rows: 1

   * - Format
     - When to use it
     - Files to share
   * - **GLB**
     - Recommended for new models. Supports base color, textures, metallic
       surfaces, roughness, normal maps, emission and transparency.
     - Export as binary glTF (``.glb``) with embedded textures to share one file.
   * - **OBJ**
     - Useful for existing meshes. Supports diffuse color, textures, specular
       highlights, shininess, bump maps and opacity.
     - Keep the ``.obj``, its referenced ``.mtl`` material file and any texture
       images together. Preserve the paths in those files.

For other formats, including ``.gltf``, ``.fbx``, ``.stl`` and ``.blend``, export
a GLB or OBJ file first. To use a built-in spacecraft such as a CubeSat,
see :ref:`specifySpacecraftCAD_label`.

Load your first model
---------------------

:download:`Download the MeshSat models <../../resources/MeshSat.zip>`
and unzip the archive. Start with ``Assembly.glb``, which keeps the bus and
solar wing fixed together.

* **In Vizard**, open a scenario, choose **File > Import Model**, select GLB
  and open ``Assembly.glb``. Check the size and orientation, select the
  spacecraft and apply the model. See the :ref:`illustrated steps <vizardImportModelGUI>`.
* **In Basilisk**, add these lines to a scenario after creating the spacecraft
  and before initializing the simulation. Place ``Assembly.glb`` beside the
  resulting ``orbit.bin`` recording.

.. code-block:: python

   from Basilisk.utilities import vizSupport

   viz = vizSupport.enableUnityVisualization(
       scSim, simTaskName, scObject, saveFile="orbit.bin"
   )
   vizSupport.createCustomModel(viz, modelPath="./Assembly.glb")

Open ``orbit.bin`` in Vizard. The ``./`` path starts in the recording's directory.
Share both files. For live streaming, use an absolute path on the computer
running Vizard.

Vizard expects **meters for spacecraft** and **kilometers for celestial bodies**.
Use :ref:`offset, rotation and scale <vizardCreateCustomModel>` to align a model
with the simulated body.

Materials and reflections
-------------------------

Both GLB and OBJ surfaces can reflect planets in Vizard 2.5. For a GLB solar
panel, choose a neutral gray **base color** to preserve the planet's colors.
Increase **metallic** for a more mirror-like surface and lower **roughness**
for a sharper reflection. A **normal map** adds surface detail without extra
geometry. **Emission** makes a surface appear self-lit.

.. figure:: /_images/static/vizard-meshsat-materials.png
   :alt: The same solar cells in blue, neutral gray and polished gray, with different reflections of Earth.
   :width: 100%

   From left to right, the same wing rendered in Unity with blue, neutral
   and polished cells. Only the base color changes between the first two
   views. The download uses the middle finish.
   Earth texture by `Solar System Scope <https://www.solarsystemscope.com/textures/>`__
   (`CC BY 4.0 <https://creativecommons.org/licenses/by/4.0/>`__).

Try these starting values in a GLB material editor. Both factors range from
``0`` to ``1``.

.. list-table::
   :widths: 34 26 20 20
   :header-rows: 1

   * - Surface
     - Base color
     - Metallic
     - Roughness
   * - Painted bus
     - White
     - 0.0
     - 0.60
   * - Aluminum
     - Light gray
     - 1.0
     - 0.25
   * - MeshSat cells
     - Dark gray
     - 0.39
     - 0.26
   * - Polished cells
     - Neutral gray
     - 0.93
     - 0.008
   * - Thermal blanket
     - Gold
     - 1.0
     - 0.35

Set :ref:`vizardSpacecraftReflections` to **Medium** and zoom
in on a spacecraft near a sunlit planet. Orbit the camera until the horizon
appears in the panel. Reflection quality controls the image resolution.
The model's material controls the tint and sharpness.

Moving the solar wing
---------------------

.. figure:: /_images/static/vizard-meshsat-parts.png
   :alt: The spacecraft bus on the left and the rotated solar wing on the right, separated at their bearing.
   :width: 100%

   ``Bus.glb`` and ``Wing.glb`` are separate models. The four panels rotate
   together as one wing.

For a Sun-tracking wing, send the bus and wing states to Vizard as
:ref:`separate moving components <vizardMovingComponents>`. Call
``createCustomModel()`` once for each file, using ``simBodiesToModify`` to
match each part to its Basilisk name. Basilisk supplies the motion.
See :ref:`scenarioDeployingPanel` for an example with hinged panels.

.. _vizardCustomUnityModels:

Advanced option for Unity users
-------------------------------

For complex models that you reuse often, Unity Addressables can reduce
loading time. This optional workflow requires Vizard 2.1.1 or later.

1. In Vizard, open **File > About Vizard**. Install the
   `matching Unity Editor version <https://unity.com/releases/editor/archive>`__
   with build support for each target platform.
2. Open the `Vizard public content project <https://hanspeterschaub.info/bskFiles/VizardPublicContentUnityProject.zip>`__
   with that editor. Follow the `model preparation guide <https://hanspeterschaub.info/bskFiles/ImportAndPrepareCustomModelForVizard.pdf>`__
   to import the model and assign a unique key.
3. Follow the `bundle export guide <https://hanspeterschaub.info/bskFiles/CreateAndExportCustomVizardContentBundles.pdf>`__
   to build separate bundles for macOS, Linux or Windows. Follow the
   :ref:`installation instructions <vizardDownload>` for each platform.
4. Select the model by its key for a :ref:`spacecraft <specifySpacecraftCAD_label>`
   or a :ref:`celestial body <specifyCelestialCAD_label>`.
