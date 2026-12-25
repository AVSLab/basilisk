Optional: Install Native File Browser
=====================================

Vizard includes a basic file browser. For native file dialogs, follow these steps.

#. Purchase the
   `Crosstales File Browser PRO <https://assetstore.unity.com/packages/tools/utilities/file-browser-pro-98713>`__
   asset from the Unity Asset Store.
#. In the Unity Editor, open the Package Manager through
   **Window > Package Management > Package Manager**.
   Make sure the Editor is not in play mode.
#. In the Package Manager panel, click ``My Assets`` in the left-hand list.
#. Select ``File Browser PRO``.
#. In the right panel, import the package into the project.
#. In the ``Import Unity Package`` panel, click ``Import``.

   .. note::

      It is recommended to import the entire File Browser PRO package unless you are
      already familiar with its contents.

#. When the ``FB PRO`` panel appears, close it.
#. Open the Unity Player settings through ``Edit / Project Settings`` and select ``Player``.
#. Scroll to ``Scripting Define Symbols``, click ``+``, add ``USE_NATIVE_FILE_BROWSER``,
   and click ``Apply``.
#. Press ``Play`` in the Unity Editor and then select ``Select`` to test the native file browser.

.. note::

   Some versions of ``FileBrowserEditor.cs`` use the deprecated
   ``EditorUtility.InstanceIDToObject`` to draw a Hierarchy icon.
   This warning only affects the editor extension.
