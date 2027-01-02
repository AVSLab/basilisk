.. _vizardUnityEditor:

Building the Vizard Unity Project
=================================

Vizard 2.5 uses **Unity 6.3 LTS**. To play a recording without installing
Unity, see :ref:`vizardDownload`.

#. **Check the editor version.** Open
   ``VizardUnityProject/ProjectSettings/ProjectVersion.txt`` in the Vizard
   checkout. The ``m_EditorVersion`` entry for this release is
   ``6000.3.31f1``. When building a different branch or tag, use the version
   specified in its own file.

#. **Install the editor.** Install `Unity Hub <https://unity.com/download>`__
   and open the `Unity 6000.3.31f1 release page <https://unity.com/releases/editor/whats-new/6000.3.31f1>`__.
   Select **Install** and open Unity Hub when prompted. Choose the editor for
   your platform and add build support for any additional targets.

   For example, a local Mono build on macOS needs only the editor. To build
   for Windows or Linux from a Mac, add **Windows Build Support (Mono)** or
   **Linux Build Support (Mono)**. The Vizard 2.5 macOS player requires
   macOS 12 (Monterey) or later.

#. **Open the project.** In Unity Hub, select **Projects > Add > Add project
   from disk**, then select the ``VizardUnityProject`` folder. Open it with
   the editor version you checked above.

   .. note::

      Let Unity restore the packages listed in ``Packages/manifest.json``
      and ``Packages/packages-lock.json``. If Unity offers to upgrade the
      project, check the editor version in Unity Hub before continuing.

#. **Load the startup scene.** After ``VizardUnityProject`` finishes importing, type
   ``VizardStartupScene`` into the Project search bar and double-click the scene asset
   to open it.
#. **Import TextMesh Pro resources if prompted.** In **TMP Importer**, select
   **Import TMP Essentials**. You can skip **TMP Examples & Extras**. If text
   resources are missing, select **StartUpCanvas > Panel > VersionText** in
   the startup scene hierarchy to open the importer.

#. **Test the local installation.** Press **Play** in Unity. In the Game window,
   choose **Playback** and click **Browse…**. Select a Basilisk ``.bin`` recording
   and click **Start visualization**. Check that the 3D scene opens.
#. **Optional: Install a C# IDE.** A C# IDE is recommended for script editing. Both
   Visual Studio and JetBrains Rider provide optional packages for Unity development.

.. important::

   The atmosphere shader materials for Earth, Mars, and Venus, together with
   installation instructions, are available through the ``Vizard_HD_Materials``
   bundle listed on :ref:`vizardDownload`.
   The atmosphere and ring shader used in Vizard are adapted from the
   `Planet Shader and Shadowing System <https://assetstore.unity.com/packages/vfx/shaders/planet-shader-and-shadowing-system-49693>`__
   package available in the Unity Asset Store.
