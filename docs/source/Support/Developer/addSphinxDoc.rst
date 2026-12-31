
.. _addSphinxDoc:

Using Sphinx to Document Basilisk Modules and Folders
=====================================================

.. note::

   This document assumes you are already familiar with the Restructured Text format.  Some sources for help can be found at:

   - `restructured Text <http://docutils.sourceforge.net/rst.html>`__
   - `Sphinx Documentation <http://www.sphinx-doc.org/en/master/>`__
   - `Quickguide for restructured text <http://docutils.sourceforge.net/docs/user/rst/quickref.html>`__

Adding Documentation to a Basilisk Module
-----------------------------------------
Assuming you want to document a Basilisk module called `genericModule`.  This means that the folder ``genericModule`` contains the files:

- ``genericModule.c/cpp``
- ``genericModule.h``
- ``genericModule.i``

Simply add the desired module documentation as ``genericModule.rst`` to this folder.  The :ref:`cModuleTemplate` has a sample module documentation file that you can copy into your folder.  This content will be parsed ahead of the module function descriptions.  When running ``cmake`` the ``genericModule.rst`` file should be included in the IDE such as Xcode if the module is a C++ module.  The ``*.rst`` is not shown in the IDE if it is a C-module. Rust module documentation follows the same ``<moduleName>.rst`` convention; see :ref:`rustModules`.

For the standard module sections and RST authoring examples, see :ref:`makingModules-3`.
The :ref:`cModuleTemplate` and :ref:`cppModuleTemplate` pages demonstrate documentation of
an implemented calculation, message interfaces, reset behavior, and runnable Python usage.


Module Type Labels
------------------
The generated HTML pages for BSK modules include a module type label next to
the page title.  The documentation build infers this label from the module
source files and applies ``C``, ``C++``, ``Python``, or ``Rust`` automatically. Module
documentation files do not need to add this label manually.

The labels are only applied to BSK module pages under ``src/fswAlgorithms`` and
``src/simulation``.  The template modules under ``src/moduleTemplates`` are also
tagged for developer reference.  Documentation pages for ``src/architecture``,
message definitions, ``_GeneralModuleFiles`` support code and other support
files use regular untagged titles.


Automatic Module Catalog
------------------------

The :ref:`Documentation landing page <Folder_Documentation>` includes a
searchable catalog of C, C++, Python, and Rust modules under
``src/fswAlgorithms``, ``src/simulation``, and ``src/moduleTemplates``.
Developers do not maintain a catalog entry or register their modules separately.
The documentation build uses the same generated module titles and language
labels described above; the category comes from the module's folder.

The description is a short excerpt of the first paragraph in the module's
``Executive Summary``. Keep that paragraph focused on what the module does.
For older pages without this heading, the build uses the opening paragraph
when available, or a link-only description. Unit tests, helper files, and
architecture support pages are not listed as modules.

The search field matches the module name, category, language, and full authored
module guide, including the detailed description and user guide. Only the
displayed excerpt is shortened. Generated API listings and auxiliary unit-test
pages are excluded from this search; no manually maintained keywords are needed.

After adding, removing, or editing a module, rebuild the documentation as
described in :ref:`createHtmlDocumentation`. The catalog updates automatically,
including during incremental builds. Do not edit the generated
``docs/source/Documentation/index.rst`` or the catalog's HTML output.


Table Headings
--------------

Standard documentation tables with column headings automatically keep their
headings visible while the reader scrolls through the table. No additional RST
classes or containers are needed. For a ``list-table``, declare the heading rows
with the usual ``:header-rows:`` option. Module I/O tables already supply headings.

Tables that are too wide for the available space retain horizontal scrolling
instead. Tables without column headings and API field lists are unchanged.

Automatic Example Usage Links
-----------------------------

The module's ``Auxiliary Files`` box can include up to three ``Example usage``
links. These are generated from documented ``scenario*.py`` files under
``examples/``; developers do not maintain a separate list. Top-level scenarios
are selected first, then scenarios in subfolders, alphabetically by filename
within each group.

The build recognizes ordinary Basilisk imports and direct constructor calls,
including import aliases. It does not run scenarios, match comments or keywords,
or follow setup helpers in other files. Dynamic imports, factories, and
ambiguous or reassigned aliases are not inferred. These links demonstrate usage;
they are not a ranking of teaching quality or a complete list of simulations
using the module. Authors can recommend a particular introductory scenario in
the module's user guide.

Rebuilding the documentation refreshes the links automatically when scenarios
are added, removed, or edited.


Incremental Builds
------------------

After editing documentation or adding modules or scenarios, run ``make html``
from the ``docs/`` directory. A clean build is not needed for these changes.
For new top-level scenarios, also add the usual entry in
``examples/_default.rst`` so readers can find them in the example navigation.
There is no separate catalog or example-usage registration step.

Each normal build rescans the source folders and scenario code. Generated RST
files are replaced only when their content changes, allowing Sphinx to reuse
unchanged pages and cached Doxygen output. The catalog is refreshed from the
collected module descriptions, and module pages are rewritten when their
selected example links change, even if only the scenario's Python code changed.
The rescan does not execute scenarios.

Changes to navigation can require rewriting HTML across the site so that every
page has the same sidebar. This does not require reparsing every source page or
rerunning every Doxygen project. An ordinary content edit is more localized.

Use a normal ``make html`` build to check these site-wide features; the
single-page preview mode intentionally skips source-tree generation and does
not represent the complete catalog or example selection. Use ``make clean``
before a publication build when pages have been removed or renamed: stale
generated RST is removed automatically, but Sphinx can leave old HTML files in
the output directory.


Documenting Module I/O Messages
--------------------------------
In HTML, the ``bsk-module-io`` directive generates an SVG diagram and the
standard Basilisk I/O message table from one RST block. The diagram shows
inputs on the left and outputs on the right, with a separate arrow for each
message. The center block uses the language badge on a generated module page.
Use ``:module-type:`` to specify ``C``, ``C++``, ``Python`` or ``Rust`` explicitly.
An explicit option takes precedence over the badge. Set it when multiple
classes share a SWIG interface and their individual pages lack language
badges, as in :ref:`forceAtSiteLTI`. Without a badge or an explicit type,
the diagram displays a neutral ``MODULE`` label. An unsupported option value
also uses this label and emits a build warning.

For a C++ module, use the class name as the directive argument. The initial
letter can be lowercase to match the module name. Include the namespace when
two classes on the same page share a name. Use ``:caption:`` for the table
title.

Sphinx places documented public base classes above the module, with the
direct parent closest to it.
Direct parents at the same level share a row. Select a class to open its
documentation in a new tab. For example, :ref:`magneticFieldWMM` inherits
from :ref:`magneticFieldBase`, which inherits from :ref:`SysModel <sys_model>`.
Python modules that document their inheritance from ``SysModel`` also link to
that class. When the column is too narrow, select **Expand diagram** to view
the linked diagram at full size. The class links also work in the enlarged
view. No extra directive options are needed.

.. code-block:: rst

   .. bsk-module-io:: GenericModule
      :caption: Module I/O Messages
      :module-type: C++

      input dataInMsg DataMsgPayload
         Input data message.

      output dataOutMsg DataMsgPayload
         Output data message.

Each entry begins with ``input`` or ``output``, followed by the module message
variable name and the payload type.  The indented text below the entry is used
as the table description.  Payload types are automatically rendered as
``:ref:`` links in the generated table.

When a description begins with ``(optional)`` or ``Optional`` (case insensitive),
the diagram also labels that message as optional. The table retains the full
description. An unlabeled message has no implied connection requirement.

Sphinx tracks changes to the directive and SVG renderer for pages that use
them. When Sphinx writes a page, it replaces missing or damaged diagrams and
preserves unchanged SVGs. After a warning-free HTML build, Sphinx removes
obsolete module diagrams only if no output page references them and their
contents still match their generated filenames.

To restore images when no source files have changed,
run ``make html SPHINXOPTS="-a"`` from ``docs`` or set ``SPHINXOPTS`` to ``-a``
before running ``.\make.bat html`` on Windows.


Adding Documentation to a Basilisk Folder
-----------------------------------------
Some modules in Basilisk are organized into sub-folders.  If you want to add documentation to a particular sub-folder, as is done with :ref:`Folder_power` found at ``src/simulation/power``, then add the name the restructured text file inside that folder and call it ``_doc.rst``.  If a file with this name is found, then its contents will be parsed ahead of show the folders files or sub-folders.


Overriding the Folder's Auto-Generated ``index.rst`` File
---------------------------------------------------------
In some cases, such as with the Basilisk example scripts folder in ``basilisk/examples``, we want to over-ride the auto-generated ``index.rst`` file with a custom file to control how the folder contents is rendered.  This is done by placing a restructured text file called ``_default.rst`` inside this folder.  The sample output can be found in :ref:`examples`.
