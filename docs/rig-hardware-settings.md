# Rig hardware settings the software depends on

Two kinds of value decide how far the stage moves per command and what size a pixel is. The stage pitch lives on the Tiger
controller (the XY card's lead screw pitch). The pixel size differs per mode: the OPM (Kinetix) value is a preset in the config, the
Orca (EPI) value is a setting. The application writes none of them to the controller, and nothing queries the card at startup.
Checking them is a manual step (see "Reading them").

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
| Pixel size, OPM (Kinetix) | cfg preset `Pixel_OPM_136nm` | `core.getPixelSizeUm()` = 0.136 |
| Pixel size, EPI (Orca) | setting `epi.camera.pixel_size_um` | `epi_pixel_size_um()` = 0.065 |

## Reading them (read-only, from the GUI console)

The console is the GUI's Python console, where `core` is the live core.

    core.setProperty("TigerCommHub", "SerialCommand", "31CCA X?")
    core.getProperty("TigerCommHub", "SerialResponse")      # expect the flags XY:RAo in the reply

The pixel size, once after the relaunch, in each mode (both read-only):

    # OPM mode (the default after a launch or a config load)
    core.getPixelSizeUm()                                   # expect 0.136
    core.getCurrentPixelSizeConfig()                        # expect 'Pixel_OPM_136nm'
    # EPI mode: the core still says 0.136; the EPI readers take the setting
    from pymmcore_gui.epi._pixel_size import epi_pixel_size_um; epi_pixel_size_um()   # expect 0.065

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

Two values, because the two modes have different optics: the OPM detection path (Kinetix pair, `Camera-1`/`Camera-2`) has a
different magnification than the Orca's direct 100x path (the user's statement, 2026-12-07).

| Mode | Value | Where it comes from |
|---|---|---|
| OPM (Kinetix) | 0.136 um | cfg preset `Pixel_OPM_136nm`; the same constant opym processes with (`opym_local/src/opym/decon_config.py:71`) |
| EPI (Orca) | 0.065 um | setting `epi.camera.pixel_size_um` in `pmm_settings.json`, default 0.065 |

- Orca by theory: 6.5 um camera pixels at 100x give 0.065 um per pixel. Measured on 2026-12-07: 64.72 nm/px (five clicks of 20 um
  moved a bead 1545 px).
- OPM: both cfgs, `hardware_profiles/20261118-OPM_EPI.cfg` and `hardware_profiles/20260630-OPM.cfg`, carry the same two lines:

      ConfigPixelSize,Pixel_OPM_136nm,PLogic:E:36,PLogicMode,diSPIM Shutter
      PixelSize_um,Pixel_OPM_136nm,0.136

  Why bound to a Tiger pre-init value: after the worker handoff the cameras are unloaded from the main core. A preset bound to a
  camera property, `Core,Camera` or `Core,ChannelGroup` reads 0.0 at run time (no match is not an error). The Tiger `PLogicMode`
  pre-init value is in the cfg, is not changed by the application and is present in OPM and EPI at every place the pixel size is
  read. A real core with demo devices confirmed this: a preset bound to a property of a device that stays loaded still gave its
  value (cached and uncached) after the demo camera was unloaded; a preset bound to the camera gave 0.0 uncached.
- EPI: the cfg cannot hold the Orca value. EPI mode shares the OPM cfg (`20261118-OPM_EPI.cfg`), the Orca is never in the main core,
  and the main core cannot tell the two modes apart (`Core,Camera` is empty in both; only `Core,ChannelGroup` differs, and a
  toolbar change would make a preset keyed on it read 0.0). So in EPI mode the core still answers 0.136 and is not used: the EPI
  engine (frame metadata), the EPI snapshot save (OME `PhysicalSizeX/Y` and sidecar) and the acquisition record read
  `epi.camera.pixel_size_um` through `epi_pixel_size_um()` (`src/pymmcore_gui/epi/_pixel_size.py`). OPM readers are unchanged and read
  the core. The setting is additive: a settings file without it loads with 0.065, and it is not one of the fields whose emptying
  refuses EPI entry (it must be above 0).
- No rotation and no affine transform. A 0.7 degree tilt of the axes was seen and ignored on purpose.
- `tests/test_pixel_size_cfg.py` checks the preset text of both cfgs; `tests/test_pixel_size_modes.py` checks the setting and the
  mode-aware readers.

## Downstream: Argus

Argus ignores the pixel size the stream handshake sends (`xy_pixel_size`): the receiver never reads it
(`opym_local/src/opym/stream/receiver.py`, lines 1011-1060) and processing uses the constant 0.136 um
(`opym_local/src/opym/decon_config.py:71`). The OPM handshake value is the core's 0.136, identical to what opym already assumes, so
nothing downstream changes. It affects only additive things: the x/y coordinate arrays in the local store and the PhysicalSize in
snapshot OME metadata. EPI runs are not streamed to Argus. In the acquisition record, `pixel_size.value_um` is the setting in EPI;
in OPM it stays empty (it reads the summary's `image_infos`, which is empty with no camera in the main core).

## Stop rule

No code writes to the controller for these settings and nothing queries the card at startup. Changing either means a manual step on
the rig, done and checked by the user.
