# Rig hardware settings the software depends on

Two values decide how far the stage moves per command and what size a pixel is. One lives on the Tiger controller (the XY card's
lead screw pitch), one in the config (the pixel-size preset). Neither is written by the application: no code writes to the
controller for these, and nothing queries the card at startup. Checking them is a manual step (see "Reading them").

## What must read what

| What | Where | Must read |
|---|---|---|
| XY card | device `XYStage:XY:31` (card address 31) | the card the XY stage is on |
| Lead screw pitch flag | `31CCA X?` | `XY:RAo` (X=6, fine pitch 1.59 mm) |
| Listing of the setting | card build listing | `6 XY A PITCH 16/in` |
| Firmware default (not wanted) | | `XY:RXo`, 6.35 mm |
| Soft limits | `XYStage:XY:31` | X -3.8537 .. 3.6463 mm, Y -3.4810 .. 4.0190 mm |
| Unit multiplier | `UM X`, `UM Y` | 10000 |
| One 20 um stage click | camera image | 309 px |
| Pixel size preset | `Pixel_100x_65nm` | `core.getPixelSizeUm()` = 0.065 |

## Reading them (read-only, from the GUI console)

The console is the GUI's Python console, where `core` is the live core.

    core.setProperty("TigerCommHub", "SerialCommand", "31CCA X?")
    core.getProperty("TigerCommHub", "SerialResponse")      # expect the flags XY:RAo in the reply
    core.getPixelSizeUm()                                   # expect 0.065
    core.getCurrentPixelSizeConfig()                        # expect 'Pixel_100x_65nm'

Only the query form `31CCA X?` is used. Never write the setting (`31CCA X=...`) from code or from a script; it changes what every
XY move means.

## What it looks like when the pitch flag is lost

The card falls back to the firmware default, flags `XY:RXo` (6.35 mm). Then the soft limits read about 4x wider, XY moves come
out 4x short of what was asked, and tile distances, stage positions and the position list are wrong by that factor. If
`31CCA X?` does not show `XY:RAo`, stop and fix the card before acquiring.

## History, 2026-12-07

- The card had no pitch flag and ran with the firmware default (`XY:RXo`). XY moves were 4x short of the requested distance.
- The user set `31CCA X=6` and power-cycled the controller. ASI documents the X parameter of this command as saved automatically
  (docs.asiimaging.com/commands/customa). It survived the power cycle: `31CCA X?` reads `XY:RAo` afterwards.

Consequences:

- Tile distances and XY position lists recorded before 2026-12-07 are 4x too large.
- Saved XY positions need to be marked again.
- Datasets are never rewritten.

## Pixel size

- By theory: 6.5 um camera pixels at 100x give 0.065 um per pixel.
- Measured on 2026-12-07: 64.72 nm/px. Five clicks of 20 um moved a bead 1545 px.
- The config carries ONE preset for both cameras (Kinetix and Orca), in both `hardware_profiles/20261118-OPM_EPI.cfg` and
  `hardware_profiles/20260630-OPM.cfg`:

      ConfigPixelSize,Pixel_100x_65nm,PLogic:E:36,PLogicMode,diSPIM Shutter
      PixelSize_um,Pixel_100x_65nm,0.065

  Why a single preset bound to a Tiger pre-init value: after the worker handoff the cameras are unloaded from the main core, and
  the Orca is a worker device that is never in it. A preset bound to a camera property, `Core,Camera` or `Core,ChannelGroup` reads
  0.0 at run time (no match is not an error). The Tiger `PLogicMode` pre-init value is in the cfg, is not changed by the application
  and is present in OPM and EPI at every place the pixel size is read. A real core with demo devices confirmed this: a preset bound to a
  property of a device that stays loaded still gave 0.065 (cached and uncached) after the demo camera was unloaded; a preset bound to
  the camera gave 0.0 uncached.
- No rotation and no affine transform. A 0.7 degree tilt of the axes was seen and ignored on purpose.
- `tests/test_pixel_size_cfg.py` checks the preset text of both cfgs.

## Downstream: Argus

Argus ignores the pixel size the stream handshake sends (`xy_pixel_size`): the receiver never reads it
(`opym_local/src/opym/stream/receiver.py`, lines 1011-1060) and processing uses the constant 0.136 um
(`opym_local/src/opym/decon_config.py:71`). So the preset changes only additive things: the x/y coordinate arrays in the local store
and the PhysicalSize in snapshot OME metadata. The acquisition record's `pixel_size.value_um` stays empty in OPM and EPI (it reads the
summary's `image_infos`, which is empty with no camera in the main core); that is separate from this preset.

## Stop rule

No code writes to the controller for these settings and nothing queries the card at startup. Changing either means a manual step on
the rig, done and checked by the user.
