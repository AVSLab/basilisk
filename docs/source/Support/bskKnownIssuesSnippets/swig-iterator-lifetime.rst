- In Basilisk 2.12.2 and 2.13.0, iterating directly over a vector property
  such as ``viz.scData`` or ``planetElements`` could crash Python when the loop
  ended, even if the vector was empty. The crash depended on module import
  order. The SWIG bindings now hold Python's global interpreter lock when
  copying or destroying an iterator.

  On affected versions, keep a reference to the vector until the loop finishes::

      spacecraft_data = viz.scData
      for entry in spacecraft_data:
          print(entry.spacecraftName)
