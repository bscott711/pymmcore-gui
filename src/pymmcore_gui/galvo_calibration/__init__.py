"""Galvo slice-step calibration: offline analysis of bead volumes.

The submodules are pure numpy and import nothing from Qt or pymmcore:

- :mod:`~pymmcore_gui.galvo_calibration.analysis` -- projections, bead finding,
  shift estimation and the stage-ruler fit that gives the slice step and slope.
- :mod:`~pymmcore_gui.galvo_calibration.synthetic` -- synthetic bead volumes on
  the oblique-plane geometry, for tests and estimator studies.

Nothing is imported here on purpose: import the submodule you need.
"""
