# Galvo slice calibration

This page describes the **Galvo Slice Calibration** panel (menu **Plugins > Galvo Slice Calibration**): what it
measures, how to run it, how to read the result, what it stores and what it does not tell you.

## What the slope is and why it matters

The ASI SPIM engine builds a z-stack by sweeping a galvo mirror. The requested step in um is turned into a mirror angle
with the **slice slope**, the um of sample z that one degree of mirror angle gives: `angle = z / slope`. The nominal
slope is 100 um per degree. If the true slope is below the one in use, say 91 um per degree against 100, the mirror turns
too little for every requested step: the real step is 9 % smaller than requested (91 / 100 - 1 = -9 %). A volume that is
treated as having the requested step is then reconstructed 9.9 % longer than the sample along the scan axis
(100 / 91 - 1 = +9.9 %), which shows up in distances, deconvolution and any 3-D measurement. The panel measures the
true slope on the rig and, when you confirm, makes every later acquisition use it.

## The method

1. A sample with sparse, bright, fixed beads on a coverslip is imaged as a volume (a sweep of the galvo).
2. The XY stage is used as the ruler: it moves the sample by known distances (read back from the stage), and the same
   beads are imaged again after each move.
3. The moves are made along **two stage axes** (X and Y), so the geometry of the oblique plane (the sheet angle and the
   stage angle against the camera) is fitted, not assumed.
4. For each move the shift of the beads between volumes is measured in planes and pixels; a fit of all shifts
   gives the real step per plane in um, its uncertainty, and the residual of the fit.
5. The step gives the slope (`step / galvo degrees per plane`). The **two rulers**: the stage ruler is the one stored.
   The pixel ruler (the beads' shift in pixels times the camera's 0.136 um pixel) gives a second step and a measured
   pixel size. The panel shows both side by side with their difference in percent. The two rulers agree whenever the
   stage scale is right **or wrong by the same fraction on both stage axes**; see Limits for what they cannot see.
6. The fit assumes a few fixed numbers (see Limits: saturation level, camera pixel, sheet angle) and a sign for the tilt
   of the stage plane, which is established for the default ascending sweep (see **The tilt sign** below).

This is the **full** mode. The panel also has a **single-move** mode, a quicker fallback with fewer cross-checks (see
**The single-move mode** below). Everything on this page applies to the full mode unless it says otherwise.

## How to run it

The exact procedure on the rig is kept with the run notes. The generic steps:

1. Load the rig configuration (ASI SPIM engine). Without it the laser presets are empty and Start stays disabled.
2. Put a bead sample under the objective, focused, with the beads in the field of view and sparse enough to be told
   apart (about 30 or more beads in the first volume). Describe the sample in the **Sample** field; it is required and
   is stored with the calibration.
3. Choose the **mode** (full, or single move; see **The single-move mode**), the **laser preset** and set the
   **exposure**, number of **planes**, **nominal step**, the stage **moves** and the **settle time**. The defaults are 161 planes at 0.5 um (an 80 um scan), moves of 10 and 20 um, 20 ms exposure,
   0.5 s settle. The panel shows the scan length and how many volumes will be taken (in the full mode: reference, plus
   and minus each move on stage X and Y, and a return to the start). Pick moves that keep at least 20 beads matched.
4. Choose the **output folder** (default `~/galvo_calibration`). Each run makes its own time-stamped folder in it.
5. **Start**. Nothing else on the rig may run: Start refuses while an acquisition runs, and the checks it makes (OPM
   mode, light-sheet engine, stage, laser preset, galvo device, moves in range) are listed in the panel when they fail.
   Start also refuses in EPI mode ("EPI mode is active; switch to OPM first."), and a switch to EPI mode between two
   volumes stops the run. While running the
   parameters are locked and the progress bar shows `volume i of n` with the last message. **Cancel** stops the run and
   puts the rig back. **Do not start another acquisition while a calibration runs** (not from the MDA widget, not Live
   for a long time): the calibration stops at its next volume, and its restore then moves the stage and galvo and
   switches the lasers off under that acquisition. The restore report then has a failed step `foreign_acquisition` and
   the run says CHECK THE RIG; discard that acquisition.
6. The panel puts the stage, galvo, lasers, laser preset and autoshutter back at the end of every run, cancelled or
   failed too, and reports each step. If a step failed, the result starts with "CHECK THE RIG" and says which, in plain
   words (a stage that did not come back, a volume that did not stop, another acquisition that ran under the restore):
   look at the rig before doing anything else. Closing the panel or the main window during a run cancels it and waits
   for the restore. A volume that does not obey the cancel is given 30 s to stop, then the restore asks it again for
   30 s, and puts everything else back in at most 30 s more: at most 90 s from the cancel (the window waits 95 s and
   says "Cancelling, restoring the rig..." meanwhile). If the volume still has not stopped by then, the restore reports
   the step `acquisition` as failed and the run says CHECK THE RIG.
7. Read the result (below). **Accept...** is only enabled when a run completed with a fit (or a loaded folder has one),
   nothing forbids accepting it, and no acquisition runs. A result that cannot be accepted says why in the result area
   under "Accept is not possible" (not only in a tooltip): when it depends on an unconfirmed tilt sign (see **The tilt
   sign**: only a descending sweep gives one), when its slope is not a finite, plausible number, when the run did not
   complete, or when the run folder lacks something its plan needs. The confirmation shows the slope in use, the new
   slope with its uncertainty, the time of the measurement, the sample and the run folder. Its default button is
   Cancel. On confirm, the new slope is written to the settings, every galvo control in the window is refreshed, and
   the status line at the top changes. Nothing is ever accepted automatically. The time stored as the measurement time
   is the time of the last volume used, not the time of the click.

What Accept does: every acquisition started afterwards uses the new slope to turn the requested step into galvo angle,
so requested steps become real steps. Data taken before keep the slope recorded with them (see the per-acquisition
record below). The slope has to be plausible (within 3 times the nominal value); anything else is refused and the
nominal slope stays in use.

Other buttons: **Load run folder...** re-analyses a folder from disk and shows it like a fresh run (it can be accepted
too, when nothing in the folder is missing). **Revert to nominal...** (confirmation) puts the nominal 100 um per degree
back. **Restore accepted value from folder...** puts back the value an earlier Accept wrote to that folder's
`accepted.json`. Before anything is changed it shows what the file holds (slope and uncertainty, measurement date,
sample, method, accepted date, run folder) next to the value now in use, and asks. The file must be a calibration made by
this tool (same method, a format this version reads, a plausible slope, a real measurement date that is not in the
future); a hand-typed or damaged file is shown with the list of problems and nothing is offered.

The status line at the top always shows the slope in use, for example `Slice slope in use: 91.234 +/- 0.050 um/deg,
measured 2026-12-10, <method>`, or `100.000 um/deg (nominal, never measured)`. If a stored value was refused, the line
says so.

## Reading the result

- **Slope** and **step**, each with its uncertainty, and the step as a percentage of the nominal step. The slope is the
  stage-ruler value; this is what Accept stores.
- **Pixel ruler**: slope, step and measured pixel size against the camera's 0.136 um, then "the two rulers differ by X %".
  A difference above 1 % is flagged: the stage's own scale (or the pixel size) may be off, so check before accepting.
  The built-in warning only fires at 3 %. Agreement of the two rulers rules out only a scale error **common to both
  stage axes**. A scale error of the one stage axis along the scan direction changes both results by the same amount
  and is invisible here.
- **Scan axis to stage X**, **axes angle** (the angle between the two measured axes, 90 degrees expected) and
  **stage tilt** describe the geometry that was fitted.
- **Fit residual rms** in planes and pixels: how far the measured shifts are from the fit. Small (well below 0.3) is good.
- **Volumes** used, recorded, and the beads: found in the reference, matched per move. Fewer than 10 matched beads in
  a move gives a warning; fewer than 5 refuses the fit.
- **Return to the start disagrees by** the difference between the first and the last volume, taken at the same stage
  position: drift or backlash. It should be well below 0.3 planes or pixels.
- **The comparison sentence** says what the measured slope would change against the one in use, for example "acquisitions
  at the measured slope would sweep 9.89 % more galvo angle for the same requested range" (100 in use, 91 measured:
  100 / 91 - 1 = 9.89 %, so the mirror turns more and the real step gets closer to the requested one).
- **Warnings**, one per line. They name what to look at: few beads, scatter above the bead error (chi2), residual above
  0.3, a pixel size more than 3 % off 0.136 um, axes not 90 degrees apart, a return to the start that disagrees, an
  ambiguous bead match, a stage tilt above 2 degrees (informational, the correction is applied), an uncertainty above
  1 % of the step, a tilt correction above 0.5 % (informational: level the sample), and the tilt sign warning (below). A
  warning does not block Accept, except the tilt sign warning; the others are listed again in the confirmation.
- **Status**: completed, cancelled or failed (with the error). Only a completed run, or a loaded folder with a fit, can be
  accepted; for a loaded folder, the folder's own run must also have completed with nothing missing.
- Both **candidate slopes** when the result depends on the tilt sign, and every warning of the fit.
- The **restore report** and the **run folder** path (the text can be selected and copied).

## The tilt sign

If the stage plane is tilted against the image plane, a stage move also moves the beads along the camera **rows**. The
fit removes that leak into the plane shift with a correction whose sign depends on a rig fact: whether the camera rows run
the same way as the galvo sweep (`row_sign = +1`) or the opposite way (`-1`).

**The sign in use is -1**: a fixed object appears at a larger row in later planes (camera rows and the sweep run opposite
ways). It was established in two ways. The production deskew passes the planes in acquisition order with the rows
unflipped and shifts later planes toward smaller x for every channel (`reverse = true`), and the deskewed output is
unsheared; a wrong sign would shear a 61-plane cell by about 220 pixels, which nobody could miss. A check on raw volumes
agrees: the covariance of plane and row positions of the puncta of 3 cells, both channels, has the sign of `-1` in
77 to 94 % of the 300 bright spots examined in each of 6 volumes, and all 6 volumes agree, with plane-reversed and
synthetic controls of both signs. The default `Geometry()` therefore has `row_sign = -1` and
`row_sign_confirmed = True`, and a result measured with it is not flagged. The simulated rig of the tests has the same
sign.

**When it does not apply**: the sign was established for the default **ascending** sweep. A run whose `galvo_scan`
record shows a **descending** sweep (a negative `amplitude_deg` or a negative `nominal_step_um`) has the other sign, and so
would a camera mounted mirrored against the ones that were examined. For a descending sweep the analysis uses
`row_sign = +1`, **unconfirmed**, and the result says so in its first warning. The calibration itself always sweeps
ascending; this applies to a run folder from another source, re-analysed with the tool. A mirrored camera cannot be
detected from the record.

**What the tool does then**: it derives the result with the opposite sign and without the correction too
(`step_um_opposite_row_sign`, `step_um_no_tilt_correction` in `result.json`). When the sign is unconfirmed and the two
signs differ by more than `max(3 x the uncertainty, 0.5 %)`, the result carries a warning: the stage plane is tilted along
the scan axis, the result depends on a sign that has not been confirmed on this microscope, the two candidates are X and
Y um/deg (both are shown in the panel). **Accept is refused while that warning stands.** What to do: level the sample so
the row drift (the stage tilt line) is small and measure again, or analyse with a geometry whose sign is known
(`Geometry(row_sign=..., row_sign_confirmed=True)` passed to `analyze_run_folder`).

**A level sample makes the sign irrelevant.** With a confirmed sign the correction still changes the step when the stage
is tilted; when it changes it by more than 0.5 %, the result carries one informational warning giving the stage tilt, the
size of the correction, the advice to level the sample to make the result independent of it, and the slope the other
row direction would give ("if this camera were mounted mirrored the result would be X um/deg"). That warning does not
block Accept. With 1 degree of tilt along the scan the wrong sign would be about 2 % off in the slope.

## The single-move mode

**When to use it.** For a quick check: take one step with the galvo, then one step with the stage to bring the bead back
to the same place, and the two together give the slope. It takes one volume after one stage move (the full mode at its defaults
takes eight, then the return), and makes no move along stage Y. It also checks less than the full mode (see **What it does not check**), so use the full mode for
a calibration you want to rely on.

**What it does on the rig.** A reference volume at the start position, then ONE volume after a move of `+d` along stage
X (stage X is the scan axis on this rig: moving it carries a bead through the light sheet), then a return to the start
position with a last volume there. The stage is never moved along Y. The stage, galvo, lasers, laser preset and
autoshutter are put back at the end, cancelled or failed too, and the restore report is the same as in the full mode.

**In the panel.** Choose **Single move (stage X only)** in the mode selector. The **Moves** list is then replaced by one
distance, default 10 um. Everything else (sample, laser preset, exposure, planes, nominal step, settle, output folder)
is as in the full mode. The same limits on the move apply: the move may not exceed the move limit (50 um by default, 100
um at most) and may not be more than 25 % of the scan length (20 um for the default 80 um scan), and a distance of 0
is refused. A move that shifts the beads by fewer than about 10 nominal planes (the distance divided by the nominal
step) is warned about, not blocked: 1 um at a 0.5 um step is 2 planes and costs about 5 % in bead localisation, so use
5 um or more (10 um is better, and the default).

**The axis is a plan field.** `move_axis` in the plan is `"x"` by default and is not shown in the panel. `"y"` is accepted
by the plan, but a move along stage Y does not run through the light sheet here, so the analysis refuses it ("the move
axis is not the scan axis") after the run has put the rig back.

**The maths.** With `D` the move length read back from the stage, `(dk, du, dv)` the shift of the beads between the
reference and the moved volume (planes, rows, columns), `p` the camera pixel (0.136 um) and `theta` the sheet angle
(60 degrees):

```text
Dx = p dv                                  (the part of the move along the columns)
Dz = p sin(theta) du                       (the part along the light sheet's depth)
scan component = sqrt(D^2 - Dx^2 - Dz^2)   (the part along the scan axis)
step  = (scan component - tilt shear) / dk       tilt shear = row_sign p cos(theta) du
slope = step / deg_per_plane
```

The scan component does not assume which stage axis scans; it is found from the move length and the measured shift. The
tilt shear is the same correction as in the full
mode, with the row sign of **The tilt sign** (-1 in use). The uncertainty is statistical only: the errors of the three
shifts of the moved volume, each widened by a floor of 0.005, carried through the step. It excludes the stage scale,
which moves the step one for one, and the camera pixel size, which enters through `Dx` and `Dz` and the tilt shear.

**What it does not check.** The full mode measures and warns about these; the single-move mode does not, and its
result says so in its first warning:

- the angle of the scan axis against stage X, the orthogonality of the two stage axes and the stage scale (the pixel
  ruler of the full mode, and the stage handedness): none of them is measured, they are stored as `null`, and the
  result has no second ruler to compare with;
- the fit residual (there is one move, so nothing is left over) and the chi2 scatter;
- a scale error of the stage axis along the move: it moves the slope one for one and nothing in the result shows it.

The result relies on the camera pixel size, 0.136 um in the sample, a fixed assumption (see Limits): the move is split
into the scan component and the rest with it. The informational "tilt correction changes the step by X %" warning of the
full mode is not given.

**Warnings of the single-move result**, after the first: fewer than 10 planes of shift; less than half of the move along
the scan axis; fewer than 10 matched beads in the moved volume; the plane shift from the two projections disagreeing;
an ambiguous coarse bead match; no volume back at the start, or one that disagrees by more than 0.3 planes or pixels;
a stage tilt above 2 degrees; the unconfirmed tilt sign (as in the full mode); an uncertainty above 1 % of the step.
The run needs two volumes at least (a loaded folder with only the reference and the moved volume still gives a result,
but with the warning that no drift check was possible); a second moved volume, a move of 0.5 um or less (no move) or a
shift of less than one plane are refused.

**What is stored.** The plan in `run.json` carries `mode` (`"full"` or `"single_move"`) and `move_axis`, and the fit in
`result.json` carries `mode`. A run folder written before the mode existed has no `mode` and is analysed as a full
run. **Load run folder...** and `python -m pymmcore_gui.galvo_calibration <run folder>` take the mode from the stored
plan, so a single-move run is re-analysed as a single-move run. The text report starts with a "Mode: single move" line.
Accept, Revert to nominal and Restore accepted value from folder work as for a full result. An accepted single-move value
carries the single-move method (`acceptance.METHOD_NAME_SINGLE_MOVE`) in its `slope_method`, so the status line and the
per-acquisition record say that it came from the fallback and not from the full measurement.

## The run folder

One run is one folder `<output folder>/<YYYYMMDD-HHMMSS>`:

| file | holds |
|---|---|
| `run.json` | the plan (with its `mode` and `move_axis`), software version, the start state of the rig, the stage positions read back for every volume, the `galvo_scan` record of the engine, the status and the restore report; rewritten after every volume, so a crash keeps what was measured |
| `vol_<NN>_<camera>.npz` | the two max projections of volume `NN` from that camera (the camera label is made filename-safe) |
| `result.json` | the fit of every camera (or why it failed, each fit with its `mode`), the camera chosen, and the bead counts (`reference_beads`, `matched_beads`) |
| `accepted.json` | written only when the result is accepted: the new record, the one it replaced, a summary of the fit and the absolute run folder; an earlier `accepted.json` is moved to `accepted.<n>.json` (first free `n`), never overwritten |

All of these JSON files are strict JSON: a number that is not finite is written as `null`, never as `NaN` or `Infinity`,
so jq, MATLAB or JavaScript can read them. If another program holds `run.json` open (Windows: a virus scanner or an
editor), the write is retried a few times; a progress write that still fails is a warning in the run, and the final one
is attempted again at the end.

The result can be recomputed on any machine, from the projections and read-back positions alone:

```
python -m pymmcore_gui.galvo_calibration <run folder> [--json]
```

It prints the result as text (or strict JSON) and exits with 0 when a fit was obtained, 1 otherwise. It also works on an
incomplete folder (at least three volumes) and says what is missing and when the data were measured (the time of the last
volume used).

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
- The single-move mode checks neither the scan-axis angle, the orthogonality of the stage axes nor the stage scale, and
  depends on the camera pixel size (see **The single-move mode**); only the full mode has the pixel ruler.
- The stage's own scale is the reference. If it is off, the slope is off by the same fraction. The pixel ruler is a
  cross-check, not a second independent standard; look at the difference between the two rulers. Their agreement rules
  out a scale error **common to both stage axes** only. A scale error of the one stage axis along the scan direction
  changes both results equally and is invisible: a stage Y that is 2 % off at a stage angle of 0 gives a slope 2 % off
  with the two rulers still agreeing, a pixel size at 0.136 um and axes at 90 degrees. Check the stage scale of that
  axis separately (a calibrated scale or a known travel).
- Fixed assumptions in the analysis, not read from the rig: the saturation level 4095 (a 12-bit camera; beads whose raw
  peak reaches it are dropped, so a 16-bit mode drops the brightest beads wrongly), the camera pixel 0.136 um in the
  sample (binning trips the pixel warning), the sheet angle 60 degrees, and the tilt sign -1 (see **The tilt sign**:
  valid for an ascending sweep).
- The calibration owns the rig while it runs: another acquisition started in between is disturbed by the restore (see
  step 5 of How to run it).
- Slice positions use the N-1 convention: `num_slices` slices span `num_slices - 1` steps, so the scan length is
  `(num_slices - 1) * step`.
- The calibration is a property of one rig and objective set-up; repeat it after realigning the galvo or the sheet.
