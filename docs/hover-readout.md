# Hover pixel readout

Moving the mouse over a camera image shows `x=<col>  y=<row>  value=<v>` in a
left-aligned label below the image. It updates on mouse move only (nothing runs
per frame, so live view and acquisition speed are unaffected) and is blank when
the pointer leaves the image or is off it.

| viewer | where | how |
|---|---|---|
| Live and Snap (`PygfxImagePreview`) | label below the canvas | pygfx `pointer_move` on the renderer, `pointer_leave` on the canvas; value read from the displayed texture |
| MDA / acquisition (`ndv.ArrayViewer`) | label below the viewer, in the dock container of `_main_window._on_mda_viewer_created` | `attach_array_viewer_readout` reformats ndv's own hover text after ndv has set it, so the value is the displayed z, t and channel plane's |

Code: `src/pymmcore_gui/widgets/image_preview/_pixel_readout.py` (pure helpers
`pixel_from_world`, `readout_text`; `PixelReadoutLabel`; `attach_array_viewer_readout`).
`PygfxImagePreview(show_pixel_readout=False)` turns it off.

## What x and y mean

- x is the column and y the row of the frame on screen, counted from 0 at the
  top-left pixel. Pixel `i` is centred at world `i`, so the pixel under a point is
  `floor(world + 0.5)`.
- ROI: a camera set to a region of interest delivers a frame that starts at the
  ROI origin, so shown index 0 is the ROI's first pixel. Sensor pixel = shown index
  plus the ROI origin.
- Binning: the shown index counts binned pixels, not sensor pixels. Whether the
  camera's reported ROI is in binned or sensor pixels was not determined.
- Differences between two shown positions (as in a stage-ruler measurement) do not
  depend on the ROI origin.
- Values: integers print as integers, floats with 4 significant digits, a
  multi-component (RGB) pixel as a tuple. In the MDA viewers the value is ndv's text,
  rounded to 2 decimals, with a channel prefix when several channels are composited.
- ndv's own `[row, col] value` text above the MDA canvas is unchanged (row first).

## Private access

The MDA hookup uses ndv's private `viewer._canvas.mouseMoved` / `mouseLeft`
signals (this repo already reaches `viewer._canvas` elsewhere). If they are missing
after an ndv change, it logs one warning and the label stays blank; nothing raises.
