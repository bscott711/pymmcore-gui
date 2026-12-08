# Pixel ruler: measure the camera pixel size with the stage

The Plugins menu entry "Pixel Size (Stage Ruler)" (`src/pymmcore_gui/pixel_ruler/`, entry point
`pixel-ruler` in `pyproject.toml`, group `pymmcore_gui.plugins`) measures the sample-plane pixel size of the camera
you are looking at, using the XY stage as the ruler. It reads frames and stage positions only: it never moves a
stage, never writes a device property, and does no device I/O when the GUI starts or the panel opens.

## Procedure (OPM, 100 um)

1. Snap or start Live on a frame with beads (no acquisition running: there is no frame during one).
2. Capture A. The panel stores a copy of the latest frame of the chosen camera and `getXYPosition()`.
3. Move the stage with the stage widget (five clicks of the 20 um step), Snap or Live again.
4. Capture B. The panel phase-correlates the two frames (sub-pixel) and shows nm/px, the image axis the shift lies
   on, the angle off that axis and the difference from the configured size. Keep the measurement; repeat; the list
   gives the mean and spread. Expect about 735 px at 136 nm and about 820 px at 122 nm for 100 um.
5. Manual mode replaces the correlation by the x, y you read from the hover readout for the same feature in A and B.

`nm/px = |stage displacement um| * 1000 / |image shift px|`, along the axis that carries the shift. The shift is B
relative to A (a feature at (x, y) in A is at (x + dx, y + dy) in B, x the column, y the row); the stage move is B
minus A. The result is flagged for a stage move under 1 um, an image shift under 2 px, a low correlation peak, both
stage axes moved, a shift more than 5 degrees off an image axis, and a shift along rows.

## Which stage axis moves which image axis

- OPM (Kinetix): a raw frame is (plane, row, column) with sample x along the columns and no cos or sin factor for a
  column shift (`galvo_calibration/analysis.py:7-20`). The stage axis that scans (nominally Y, swept by the galvo)
  moves no pixels of a frame; only a height change moves features along rows. Use the stage axis that shifts features
  along the columns (nominally X). Which of X or Y that is on this rig is not documented: the result's "image axis"
  line tells.
- EPI (Orca): no stage-to-image mapping is documented, so the shift vector and the angle are shown. A record of 2026-12-07
  has 100 um shifting a bead 1545 px along rows and 19 px along columns (0.70 deg, 64.72 nm/px).
- ROI does not change shifts. Binning would change the value; the panel refuses frames of different shapes.

## What it can write

- OPM: nothing. The OPM size (0.136 um) is a cfg preset (`Pixel_OPM_136nm`) and opym's `XY_PIXEL_SIZE_UM`; the panel
  only reports it (`core.getPixelSizeUm()`).
- EPI: "Apply to EPI setting" (enabled only in EPI mode with a kept measurement) asks for confirmation naming the old
  and the new value (mean of the list, 4 significant digits), then sets `epi.camera.pixel_size_um` and nothing else.
  A mode change clears the captures and the list.

The analysis (`analysis.py`) is pure numpy and Qt-free; tests are `tests/test_pixel_ruler.py` (synthetic bead scenes
with known shifts) and `tests/test_pixel_ruler_panel.py` (stub providers).
