# Galvo slice calibration

This page describes the **Galvo Slice Calibration** panel (menu **Plugins > Galvo Slice Calibration**): what it
measures, how to run it, how to read the result, what it stores and what it does not tell you.

## What the slope is and why it matters

The ASI SPIM engine builds a z-stack by sweeping a galvo mirror. The requested step in um is turned into a mirror angle
with the **slice slope**, the um of sample z that one degree of mirror angle gives: `angle = z / slope`. The nominal
slope is 100 um per degree. If the true slope is, say, 91 um per degree, every requested step is 9 % too large in the
sample and every volume is stretched by the same amount, which shows up in distances, deconvolution and any 3-D
measurement. The panel measures the true slope on the rig and, when you confirm, makes every later acquisition use it.

## The method

1. A sample with sparse, bright, fixed beads on a coverslip is imaged as a volume (a sweep of the galvo).
2. The XY stage is used as the ruler: it moves the sample by known distances (read back from the stage), and the same
   beads are imaged again after each move.
3. The moves are made along **two stage axes** (X and Y), so the geometry of the oblique plane (the sheet angle and the
   stage angle against the camera) is fitted, not assumed.
4. For each move the shift of the beads between volumes is measured in planes and pixels; a fit of all shifts
   gives the real step per plane in um, its uncertainty, and the residual of the fit.
5. The step gives the slope (`step / galvo degrees per plane`). The **two rulers**: the stage ruler is the one stored.
   The pixel ruler (the beads' shift in pixels times the camera's 0.136 um pixel) gives an independent step and an
   independent measured pixel size. The panel shows both side by side with their difference in percent.

## How to run it

The exact procedure on the rig is kept with the run notes. The generic steps:

1. Load the rig configuration (ASI SPIM engine). Without it the laser presets are empty and Start stays disabled.
2. Put a bead sample under the objective, focused, with the beads in the field of view and sparse enough to be told
   apart (about 30 or more beads in the first volume). Describe the sample in the **Sample** field; it is required and
   is stored with the calibration.
3. Choose the **laser preset** and set the **exposure**, number of **planes**, **nominal step**, the stage **moves** and
   the **settle time**. The defaults are 161 planes at 0.5 um (an 80 um scan), moves of 10 and 20 um, 20 ms exposure,
   0.5 s settle. The panel shows the scan length and how many volumes will be taken (reference, plus and minus each
   move on stage X and Y, and a return to the start). Pick moves that keep at least 20 beads matched.
4. Choose the **output folder** (default `~/galvo_calibration`). Each run makes its own time-stamped folder in it.
5. **Start**. Nothing else on the rig may run: Start refuses while an acquisition runs, and the checks it makes (engine,
   stage, laser preset, galvo device, moves in range) are listed in the panel when they fail. While running the
   parameters are locked and the progress bar shows `volume i of n` with the last message. **Cancel** stops the run and puts the rig back.
6. The panel puts the stage, galvo, lasers, laser preset and autoshutter back at the end of every run, cancelled or
   failed too, and reports each step. If a step failed, the result starts with "CHECK THE RIG" and says which: look at
   the rig before doing anything else.
7. Read the result (below). **Accept...** opens a confirmation that shows the slope in use and the new one. It is only
   enabled when a run completed with a fit (or a loaded folder has one) and no acquisition runs. Its default button is
   Cancel. On confirm, the new slope is written to the settings, every galvo control in the window is refreshed, and
   the status line at the top changes. Nothing is ever accepted automatically.

What Accept does: every acquisition started afterwards uses the new slope to turn the requested step into galvo angle,
so requested steps become real steps. Data taken before keep the slope recorded with them (see the per-acquisition
record below). The slope has to be plausible (within 3 times the nominal value); anything else is refused and the
nominal slope stays in use.

Other buttons: **Load run folder...** re-analyses a folder from disk and shows it like a fresh run (it can be accepted
too). **Revert to nominal...** (confirmation) puts the nominal 100 um per degree back. **Restore accepted value from
folder...** puts back the value an earlier Accept wrote to that folder's `accepted.json`.

The status line at the top always shows the slope in use, for example `Slice slope in use: 91.234 +/- 0.050 um/deg,
measured 2026-12-10, <method>`, or `100.000 um/deg (nominal, never measured)`. If a stored value was refused, the line
says so.

## Reading the result

- **Slope** and **step**, each with its uncertainty, and the step as a percentage of the nominal step. The slope is the
  stage-ruler value; this is what Accept stores.
- **Pixel ruler**: slope, step and measured pixel size against the camera's 0.136 um, then "the two rulers differ by X %".
  A difference above 1 % is flagged: the stage's own scale (or the pixel size) may be off, so check before accepting.
  The built-in warning only fires at 3 %.
- **Scan axis to stage X**, **axes apart** (how far from 90 degrees the two measured axes are) and **stage tilt**
  describe the geometry that was fitted.
- **Fit residual rms** in planes and pixels: how far the measured shifts are from the fit. Small (well below 0.3) is good.
- **Volumes** used, recorded, and the beads: found in the reference, matched per move. Fewer than 10 matched beads in
  a move gives a warning; fewer than 5 refuses the fit.
- **Return to the start disagrees by** the difference between the first and the last volume, taken at the same stage
  position: drift or backlash. It should be well below 0.3 planes or pixels.
- **The comparison sentence** says what the measured slope would change against the one in use, for example "acquisitions
  at the measured slope would sweep 9.00 % more galvo angle for the same requested range".
- **Warnings**, one per line. They name what to look at: few beads, scatter above the bead error (chi2), residual above
  0.3, a pixel size more than 3 % off 0.136 um, axes not 90 degrees apart, a return to the start that disagrees, an
  ambiguous bead match, a stage tilt above 2 degrees (informational, the correction is applied), an uncertainty above
  1 % of the step. A warning does not block Accept; it is listed again in the confirmation.
- **Status**: completed, cancelled or failed (with the error). Only a completed run, or a loaded folder with a fit, can be
  accepted.
- The **restore report** and the **run folder** path (the text can be selected and copied).

## The run folder

One run is one folder `<output folder>/<YYYYMMDD-HHMMSS>`:

| file | holds |
|---|---|
| `run.json` | the plan, software version, the start state of the rig, the stage positions read back for every volume, the `galvo_scan` record of the engine, the status and the restore report; rewritten after every volume, so a crash keeps what was measured |
| `vol_<NN>_<camera>.npz` | the two max projections of volume `NN` from that camera (the camera label is made filename-safe) |
| `result.json` | the fit of every camera (or why it failed), the camera chosen, and the bead counts (`reference_beads`, `matched_beads`) |
| `accepted.json` | written only when the result is accepted: the new record, the one it replaced and a summary of the fit |

The result can be recomputed on any machine, from the projections and read-back positions alone:

```
python -m pymmcore_gui.galvo_calibration <run folder> [--json]
```

It prints the result as text (or JSON) and exits with 0 when a fit was obtained, 1 otherwise. It also works on an
incomplete folder (at least three volumes) and says what is missing.

## What every acquisition records

Each acquisition on the ASI SPIM engine writes `<store>/.galvo_scan.json` once, at its start (strict JSON, never
rewritten). Keys (angles are the card's degrees; z is um of sample z):

| key | unit | meaning |
|---|---|---|
| `format` | | 1 |
| `galvo_label` | | the galvo device |
| `slope_um_per_deg` | um/deg | the slice slope the acquisition used |
| `slope_uncertainty_um_per_deg` | um/deg | its uncertainty; null if unknown, nominal, or not a finite number >= 0 |
| `slope_method` | | where the slope came from |
| `slope_measured_at` | ISO 8601 | when it was measured; empty if never |
| `amplitude_deg` | deg | `SingleAxisYAmplitude(deg)` as written: the sweep from the first slice to the last; its sign is the sweep direction (negative sweeps downward); 0.0001 for the stationary engine; null if not a finite number |
| `offset_deg` | deg | `SingleAxisYOffset(deg)` as written: the sweep centre (absolute galvo position, Live offset included) |
| `live_offset_deg` | deg | the Live offset the sweep is placed relative to (the card's offset before the run) |
| `nominal_step_um` | um | the REQUESTED step between consecutive slices, signed like `amplitude_deg`; 0.0 without a z plan |
| `num_slices` | | slices per sweep |
| `stationary` | | true if the galvo does not sweep |

The amplitude was computed from the requested step at the recorded slope, so the requested step is the real step only if
that slope is the true one. The actual step, whatever slope was in use, is

```
actual step = |amplitude_deg| * true slope / (num_slices - 1)
```

in um, with the sign of `amplitude_deg` for the direction. For data taken before a calibration, put the measured slope
in `true slope` to get the real step.

## Where the setting lives

The accepted slope is stored in the settings file `pmm_settings.json` in the app's user-data directory, under
`galvo.slice_calibration` (slope, uncertainty, time of measurement, method, sample and the run folder). After a save the
panel re-reads the file; if the file does not hold the value it says "the settings file does not hold the value" and
tells what to do. The value is then in use for this session only.

If the GUI is rolled back to an older version that does not know `galvo.slice_calibration`, the block is dropped at that
version's next settings write and the nominal slope is back in use. The calibration is not lost: update again and use
**Restore accepted value from folder...** on the run folder (its `accepted.json`).

## Limits

- The uncertainty is statistical only. It does not include a scale error of the stage.
- The stage's own scale is the reference. If it is off, the slope is off by the same fraction. The pixel ruler is a
  cross-check, not a second independent standard; look at the difference between the two rulers.
- Slice positions use the N-1 convention: `num_slices` slices span `num_slices - 1` steps, so the scan length is
  `(num_slices - 1) * step`.
- The calibration is a property of one rig and objective set-up; repeat it after realigning the galvo or the sheet.
