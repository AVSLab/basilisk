
.. _vizardDownload:

Download
========

.. image:: /_images/static/basiliskVizardLogo.png
       :align: right
       :width: 22 %
       :alt: Vizard logo

Choose the official release for everyday use or the public beta to try new
features. See the :ref:`Vizard release notes <vizardReleaseNotes>` for changes
in each version.

.. list-table::
    :header-rows: 1
    :widths: 50 50

    * - Official release 2.4.1
      - Public beta 2.5.0-b8
    * - :download:`macOS 11 or later <https://hanspeterschaub.info/bskFiles/Vizard_macOS.zip>`
      - :download:`macOS 12 or later <https://hanspeterschaub.info/bskFiles/Vizard_macOS-beta.zip>`
    * - :download:`Linux <https://hanspeterschaub.info/bskFiles/Vizard_Linux.zip>`
      - :download:`Linux <https://hanspeterschaub.info/bskFiles/Vizard_Linux-beta.zip>`
    * - :download:`Windows (64-bit) <https://hanspeterschaub.info/bskFiles/Vizard_Windows64.zip>`
      - :download:`Windows (64-bit) <https://hanspeterschaub.info/bskFiles/Vizard_Windows64-beta.zip>`

You can run either version without installing Unity. Both macOS downloads
support Apple silicon and Intel processors.

Optional asset bundles
----------------------

.. warning::

    The custom Unity asset loading requires Vizard v2.1.1 or later.

.. warning::

    Starting with Vizard 2.4 the atmosphere shaders and HD textures are now separated from the released binary and
    can be downloaded below.

The following optional downloads contain models for a range space objects that are too large to
include in the main Vizard binary. You download the desired binaries for the platform you are using
and put them in a specific file location.  On start-up, Vizard checks for their presence and will
load in the space object model if needed.

Select the bundle for your platform and Vizard version. To check which Unity
version built your application, open **File > About Vizard**.

The bundle must be installed in specific directories on each platform.  On macOS install the bundle in::

    ~/Library/Application Support/Vizard/Vizard/Resources/CustomModels

On Linux, install the bundle contents in::

    home/your_user_name/.config/unity3d/Vizard/Vizard/Resources/CustomModels

On Window, install the bundle contents in::

    C:/Users/your_user_name/AppData/LocalLow/Vizard/Vizard/Resources/CustomModels

Download the platform specific bundles file, unzip it, and move the contents to the ``CustomModels`` folder.

.. note::

    Vizard does not support sub-folders in the ``CustomModels`` folder.  All Unity asset files should
    be directly installed in the ``CustomModels`` folder.

.. list-table:: Unity Asset Download (Vizard 2.1.1 - current)
    :widths: 15 40 15 15 15
    :header-rows: 1

    * - Asset Name
      - Summary
      -
      -
      -
    * - HD Materials
      - Includes the high-fidelity atmosphere shader, nice ring shader, and Milkyway Skybox
      - :download:`macOS<https://hanspeterschaub.info/bskFiles/Assets/Vizard_HD_Materials_macOS.zip>`
      - :download:`Linux<https://hanspeterschaub.info/bskFiles/Assets/Vizard_HD_Materials_Linux.zip>`
      - :download:`Windows<https://hanspeterschaub.info/bskFiles/Assets/Vizard_HD_Materials_Windows.zip>`
    * - :ref:`assetAsteroids`
      - Asteroid model package including high fidelity models of Bennu, Ryugu, Itokawa, as well as some
        generic asteroid models
      - :download:`macOS<https://hanspeterschaub.info/bskFiles/Assets/asteroids_macOS.zip>`
      - :download:`Linux<https://hanspeterschaub.info/bskFiles/Assets/asteroids_Linux.zip>`
      - :download:`Windows<https://hanspeterschaub.info/bskFiles/Assets/asteroids_Windows.zip>`
    * - :ref:`assetMartianMoons`
      - Package including models for Phobos and Deimos
      - :download:`macOS<https://hanspeterschaub.info/bskFiles/Assets/martianmoons_macOS.zip>`
      - :download:`Linux<https://hanspeterschaub.info/bskFiles/Assets/martianmoons_Linux.zip>`
      - :download:`Windows<https://hanspeterschaub.info/bskFiles/Assets/martianmoons_Windows.zip>`
    * - :ref:`assetIceSat2_Kepler`
      - Package including models for spacecraft IceSat2 and Kepler
      - :download:`macOS<https://hanspeterschaub.info/bskFiles/Assets/IceSat2_Kepler_macOS.zip>`
      - :download:`Linux<https://hanspeterschaub.info/bskFiles/Assets/IceSat2_Kepler_Linux.zip>`
      - :download:`Windows<https://hanspeterschaub.info/bskFiles/Assets/IceSat2_Kepler_Windows.zip>`

.. toctree::
   :hidden:

   assetAsteroids
   assetMartianMoons
   assetIceSat2_Kepler
