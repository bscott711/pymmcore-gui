# EPI mode

EPI mode runs the epifluorescence path of the scope: an Orca camera lit by the
TGLED card's LEDs. It sits next to the normal OPM (SPIM) path and never mixes
with it.

- **Mutually exclusive with OPM.** The app is in exactly one mode. In EPI the
  OPM cameras, lasers and galvo are idle.
- **Always starts in OPM.** The mode is never saved. After a restart you are in
  OPM and every LED is dark.
- **Any config load returns to OPM.** File > Load, the Config Wizard and the
  Console all do this. Switch to EPI again afterwards.

The LED panel itself is described in [TGLED epifluorescence LEDs](tgled_epi_leds.md).
This page covers the mode as a whole.

## One-time setup

### Load the EPI profile

1. In the app, use File > Load and pick `hardware_profiles/20261118-OPM_EPI.cfg`.
2. The app remembers the last loaded config, so this profile now loads at
   startup.

`hardware_profiles/20260630-OPM.cfg` is untouched and stays the fallback: load it
to run without any EPI devices. The EPI profile is a superset of the OPM one
(it adds the `LED:L:37:<n>` devices, the `EPI LED Selector` device and the
`EPI LEDs` config group). Keep both
in sync: after editing the OPM profile, regenerate the EPI one. A test fails
when the two drift apart.

Without the EPI profile loaded, switching to EPI is refused with a message
telling you to load it.

### Orca camera settings

The Orca is in no cfg file. The app starts its own camera process for it on the
first switch to EPI, then keeps it for the rest of the session. Its identity
comes from the app settings, section `epi.camera` of `pmm_settings.json` in the
app's user data folder. The section is pre-filled with the rig's Orca (see
[Confirmed hardware](#confirmed-hardware)), so there is nothing to enter. Edit
the JSON, with the app closed, only to override a value. There is no settings
dialog for it yet. EPI entry is refused ("Set the Orca camera in settings") if
any of the first six fields is emptied (`pixel_size_um` is not one of them):

| Field            | Meaning                                                                         | Default             |
| ---------------- | ------------------------------------------------------------------------------- | ------------------- |
| `label`          | Device label the camera is loaded under                                         | `Orca`              |
| `adapter_module` | Micro-Manager device adapter (library) for the Orca                             | `HamamatsuHam`      |
| `device_name`    | Device name inside that adapter                                                 | `HamamatsuHam_DCAM` |
| `width`          | Frame width in pixels                                                           | `2048`              |
| `height`         | Frame height in pixels                                                          | `2048`              |
| `dtype`          | Numpy dtype of a frame                                                          | `uint16`            |
| `pre_init_props` | Optional list of `[property, value]` pairs set before the camera is initialised | none                |
| `pixel_size_um`  | Orca pixel size in um, above 0 (the cfg's 0.136 is the OPM value)               | `0.065`             |

### LED channel names

Settings section `epi.leds` has one entry per card channel (1 to 4) with a
`name` (band, for example `488`), `visible` and the remembered `percent`. The
defaults match the confirmed channel map (`488`, `561`, `642` and a hidden
`405`), so there is nothing to set. Change them only to override.

## Using EPI mode

### Switching

Use the **Mode** toolbar: an OPM / EPI toggle plus a "Mode:" label. A switch is
refused, with a message, when an MDA is running, Live is on, no `LED:L:37:<n>`
device is loaded, or the Orca settings are empty.

What entering EPI does:

- stops OPM Live and closes all lasers;
- sets the channel group to `EPI LEDs`, so the Optical Configs toolbar offers
  the LED presets;
- closes every LED (nothing is written to the intensity; saved percentages are
  not applied);
- starts the Orca camera process if it is not running, and installs the EPI
  acquisition engine.

What leaving EPI does: closes every LED, restores the previous channel group
and the OPM acquisition engine, and checks that the galvo is idle.

What the switch does **not** do, in either direction:

- it never locks, unlocks or changes CRISP, and never moves stage Z or the piezo;
- it never touches the joystick wheels;
- it never changes Core Focus or Core Shutter.

### LED panel

Open **Plugins > Epi LEDs (TGLED)**. Each channel has an on/off toggle and a
1 to 100 percent slider and spinbox.

- Percent is the card's native unit, **not calibrated power**.
- Off means the shutter is closed. 0 is never written.
- Percentages are remembered across restarts but are never applied by
  themselves. A percent reaches the card only just before a channel is opened.
- In OPM mode the panel is visible but its controls are disabled.

### Snap and Live

Snap and Live use the Orca and light only the LED of the currently selected
`EPI LEDs` preset (for example `LED488`) at its stored percent. The LED is
closed again when Snap or Live ends. Pick the preset in the Optical Configs
toolbar; the preset is read from the `EPI LED Selector`, so it does not depend
on which LEDs are on. If the selector has no matching preset, Snap and Live ask
you to select one first. Known limit: changing the preset during Live does not
switch the lit LED; it takes effect when Live is restarted. The exposure widget and the
camera ROI widget follow the Orca while in EPI. Right after switching, the Orca
may still be starting: a Snap in that moment is refused, so retry.

### Time series (MDA)

Version 1 runs a **single-plane time series** with `EPI LEDs` channels:

- no z-stack, autofocus, grid or more than one stage position (refused with a
  message before anything moves);
- at least one channel (a run with nothing to light is refused);
- every channel must be an `EPI LEDs` preset that maps to a loaded, visible LED;
- no lasers or galvo are touched, and no PLogic at all, except that the [strobe](#stroboscopic-illumination-strobe), when on with its optional `plogic` wiring, uses cells 6 and 7 and BNC2/BNC4 (the default `direct` wiring sends no PLogic command).

CRISP Z is **recommended but not enforced**. Lock CRISP Z (`CRISPAFocus:Z:32`) in
the CRISPy panel before you start. The engine never moves Z. If the lock is
off, or the device is not loaded, the run still goes ahead and one warning is
written to the log. The lock state is read at every time point; a change during
the run is logged once as a warning, and the run never stops because of it.

For each frame the engine writes the run's percent for that LED, opens the LED,
takes one image with the Orca, and closes the LED again, even if the snap
fails. The percentages are frozen at the start of the run, so changing settings
mid-run has no effect on it.

Saving uses the normal single-camera path: one file for the Orca, written off
the acquisition thread. The metadata records the LED, channel, name, percent
and CRISP Z state per frame under `extra.epi`, plus a run summary (the LEDs, the
CRISP Z label and state, the stage Z read once, read-only, and the percent
units). The run's LED map is also copied into the sequence metadata under
`pymmcore_gui.epi`. The percent is stored as "card native, uncalibrated". Argus
streaming is skipped in EPI.

Save as OME-Zarr (recommended) or image sequence to keep per-frame `extra.epi`;
OME-TIFF drops it. The TIFF writer stores no per-frame metadata, and the
sequence metadata and run summary do not reach the TIFF either, so the LED
percentages of a TIFF run are lost.

### OPM panels in EPI mode

The OPM panels stay visible, but anything that would drive the OPM cameras or
galvo refuses with a message and changes nothing:

- Camera ROI (the OPM crop) and Spectral Channels save;
- the galvo offset controls;
- OPM camera exposure and the `Cameras` group presets;
- an MDA that is not a valid EPI run (see above).

The Property Browser, the Console and the stage "set as default" action have no
guard. They are for experts: if they change Core Focus, Core Shutter or the
channel group, the app restores the old values when you leave EPI and logs it.

## Confirmed hardware

The TGLED card is at Tiger address 37. The ASI LED command letters are X for
channel 1, Y for channel 2, Z for channel 3 and F for channel 4 (see the ASI
docs for the [TGLED](https://docs.asiimaging.com/tgled) and its
[LED command](https://docs.asiimaging.com/commands/led)). These are the serial
command letters, not the axis letter in the Micro-Manager device label.

| Channel | ASI letter | Band | Preset   | Visible            |
| ------- | ---------- | ---- | -------- | ------------------ |
| 1       | X          | 488  | `LED488` | yes                |
| 2       | Y          | 561  | `LED561` | yes                |
| 3       | Z          | 642  | `LED642` | yes                |
| 4       | F          | 405  | `LED405` | no (not connected) |

Micro-Manager exposes the card as four shutter devices under ASITiger.
Intensity is set through `LED Intensity(%)`, on/off through the shutter
`State`. The ASI docs treat 0 % as off, but the app keeps 1 to 100 percent plus
a separate on/off and never writes 0.

The `State` property is a string, not a number (driver source `ASILED.cpp`).
Its only legal values are `Open` and `Closed`. `0` and `1` are rejected by the
driver with `Invalid property value: State`. The app never writes `State`
directly: it uses the shutter API (`setShutterOpen`), which sends the card
`LED <letter>=0` on close and `LED <letter>=<cached percent>` on open.
`LED Intensity(%)` is an integer limited to 1 to 100; writing it while the LED
is closed only updates the cached value and shows no light.

The `EPI LEDs` presets (`LED488`, `LED561`, `LED642`) all set the same single
property: `Physical Shutter 1` of the `EPI LED Selector`, a Micro-Manager
`Utilities` `Multi Shutter` device, to the label `LED:L:37:1`, `:2` or `:3`.
The selector is used only to record which LED a channel uses. Setting that
property only stores the label (driver source `MultiShutter.cpp`); it does no
device I/O, so a preset never lights or darkens an LED, whatever else is
running. The app maps preset to LED by preset name (settings `epi.leds`), then
opens the LED itself (percent first) for Snap, Live and each MDA frame. A
preset never sets Core Shutter, an LED `State`, `LED Intensity(%)` or any other
device, and channel 4 (405) has no preset. The app never opens
`EPI LED Selector`; do not open it by hand, because it would open the selected
LED at its cached intensity.

Why not one preset per LED (for example `LED:L:37:1,State,Closed`)? The Optical
Configs widget (`PresetsWidget`) requires every preset of a group to set the
same (device, property) and deletes rows that differ, so the second and third
presets were stripped when the toolbar was built. And with every LED closed all
three presets matched, so `getCurrentConfig` always returned the first one and
Snap and Live always lit LED 1. A shared selector property gives each preset a
distinct, readable value.

The Orca is a Hamamatsu C11440-22C (ORCA-Flash4.0 V2), S/N 100201, DCAM 4.00,
Camera Link. Defaults in `settings.epi.camera`:

| Setting        | Value                                        |
| -------------- | -------------------------------------------- |
| Adapter        | `HamamatsuHam` (`mmgr_dal_HamamatsuHam.dll`) |
| Device         | `HamamatsuHam_DCAM`                          |
| Label          | `Orca`                                       |
| Frame          | 2048 x 2048, `uint16`                        |
| Pre-init props | none                                         |
| Exposure       | standard `Exposure` property                 |
| Trigger        | internal (the app never changes the camera's trigger); the strobe, when on, programs only the `OUTPUT TRIGGER ...` properties |

## Stroboscopic illumination (strobe)

A short LED pulse (for example 1 ms) inside a longer Orca exposure (for example 12 ms),
timed by hardware. **Off by default**: with the strobe off, Snap, Live and the MDA behave
exactly as described above (the LED is opened, the frame taken, the LED closed), and
nothing is sent to the PLogic, the TGLED's TTL registers or the Orca's output properties.
OPM is never affected: the strobe lives in `src/pymmcore_gui/epi/_strobe.py`, uses only EPI
paths, and touches none of OPM's PLogic cells (9-12) or BNCs (1, 3, 5-8). In the default
**direct** wiring it sends no PLogic command at all.

### How it works

Two wirings (setting `epi.strobe.wiring`; a settings file without the key loads as
`direct`).

**Direct (default).** One cable, no PLogic:

```
Orca TIMING 1 (OUTPUT TRIGGER ...[0])  --BNC-->  TGLED TTL IN
```

- The Orca's **programmable output** (`OUTPUT TRIGGER KIND[n] = PROGRAMABLE`, positive
  polarity, units milliseconds, source READOUT END if the camera offers it) does both
  timing jobs: `OUTPUT TRIGGER DELAY[n]` is the delay after the start of the
  all-rows-exposing window (the end of the readout of the last line; Hamamatsu SCAS0098E)
  and `OUTPUT TRIGGER PERIOD[n]` is the pulse width. The camera stays on its internal
  trigger. Times are rounded to 0.01 ms (the Orca's resolution is finer); the values
  applied are recorded in the run metadata.
- TGLED firmware **3.30 or newer**: `TTL X=22` (the LED follows TTL IN), so the Orca's
  period is the width. This is the rig's path: **TGLED firmware 3.41 on the rig (2026-12-10)**,
  read from `FirmwareVersion` on every TGLED LED device.
- TGLED firmware **3.14 to 3.29**, or unreadable: `TTL X=20` and `RT Y` = the width in
  whole milliseconds (+-0.25 to 0.5 ms); the Orca gives the delay and its period is only a
  short edge pulse (1 ms, or half the frame period if that is shorter). The panel and
  the log say so, and the width applied is the whole-millisecond one. Below 3.14 the
  strobe is refused.
- Delay plus pulse must fit before the next frame's trigger: the app warns (never refuses)
  when it does not, as it does when the pulse falls outside the all-rows window.
- The Orca's output edge, the LED's rise time and the card's own latency add a small delay:
  **measure the real pulse with a photodiode** and adjust the delay.

**PLogic (alternative; needs two free PLogic BNCs, BNC2 and BNC4).**

```
Orca output [n]  --SMA to BNC-->  PLogic BNC2 (input)
                                    cell 6: delay (NRT delay, `delay_ms`)
                                      -> cell 7: one-shot (NRT, `width_ms`)
                                        -> PLogic BNC4 (output) --BNC-->  TGLED TTL IN
```

- The Orca output is programmed as above (delay 0, period 1 ms: only its rising edge
  matters). PLogic cell 6 delays that edge by `delay_ms`; cell 7 makes a pulse of
  `width_ms`; BNC4 carries it to the TGLED. All times are whole 0.25 ms PLogic ticks
  (4 kHz clock). The cards add their own delay of one to two evaluation cycles per cell
  (0.25 to 1 ms).
- The TGLED mode is the same (22 on 3.30+, otherwise 20 with `RT Y` = the width).
- This route cannot be used on this rig today: all 8 PLogic BNCs are cabled (1-2 Kinetix
  camera triggers under the "diSPIM Shutter" preset, 3 global shutter, 4 unknown, 5-8
  lasers).

In both wirings only the channel of the current preset (Snap, Live) or event (MDA) gets
its percent; the other three channels are written 0. The LED shutter path is not used
for light.

### Cabling (the user runs the cables)

Direct (default): **one cable**, Orca **TIMING 1** (rear panel, in the group labelled
`TIMING`, not `EXT.TRIG`) to the TGLED card's **TTL IN** (the upper BNC of the TTL pair,
labelled `IN`). It is `OUTPUT TRIGGER ...[0]` that drives TIMING 1 (use the setting
`epi.strobe.orca_output` = 1 or 2 for the other two connectors). Nothing on the PLogic is
used or changed. Check the Orca's output level against the TGLED's TTL input range before
the first run.

PLogic wiring (alternative):

1. Orca output connector 1 (as above) to **PLogic front-panel BNC 2** with an SMA-to-BNC
   cable. The PLogic input accepts 0 to 5 V (low below about 0.95 V, high above about 1.6 V;
   absolute maximum 5.5 V).
2. **PLogic front-panel BNC 4** to the TGLED's **TTL IN** with a BNC cable.
3. BNC2 and BNC4 must be free: BNC1 (camera trigger), BNC3 (global shutter) and BNC5 to 8
   (lasers) stay as they are. While the strobe runs the app makes BNC2 an input (`CCA Y=0`)
   and BNC4 a push-pull output sourced from cell 7; leaving the strobe puts both back to the
   type and source read before. Cells 6 and 7 are blank in the diSPIM Shutter preset (which
   uses 1, 8, 10 and 12) and in OPM (9 to 12). Nothing is saved to the card (`SS Z` is never
   sent), so a power cycle also clears the strobe programming.

### Settings (`epi.strobe` in `pmm_settings.json`, and the LED panel)

| Field | Meaning | Default |
| ----- | ------- | ------- |
| `enabled` | Strobe on for Snap, Live and the MDA | `false` |
| `wiring` | `direct` (Orca TIMING 1 to TGLED TTL IN, no PLogic) or `plogic` (via PLogic cells 6/7, BNC2/BNC4) | `direct` |
| `width_ms` | Pulse width, up to 1000 ms; rounded to 0.01 ms (direct) or to 0.25 ms, at least one tick (plogic) | `1.0` |
| `delay_ms` | Delay after the start of the all-rows window, same rounding; ignored in auto mode | `0.0` |
| `auto_delay` | Centre the pulse in the window (exposure minus readout); falls back to `delay_ms` if it does not fit | `true` |
| `orca_output` | Orca output connector 0, 1 or 2 that is cabled to the TGLED (direct) or the PLogic | `0` |

The panel's Strobe box has the same controls except `wiring` and `orca_output`: the panel always uses direct wiring
(width and delay step 0.1 ms, rounded to 0.01 ms), and opening it switches a saved `plogic` to `direct`. The PLogic
route stays in the code but has no control; the rig uses direct only (user, 2026-12-10). The box also has a live readout: the all-rows window
(exposure minus readout), where the pulse falls in it, and a **warning, never a refusal**
when it falls outside (or when there is no window because the exposure is not longer than
the readout). The readout is the camera's `ReadoutTime` property when it can be read (the
adapter's unit is not documented, so it is taken as seconds or milliseconds, whichever is
closer to the row-timing model), otherwise the Flash4.0 row timing: about ROI-rows / 2 x 9.7 us
(fast scan) or 30 us (slow scan). A full 2048-row frame therefore needs an exposure of about
12 ms or more for a 1 ms pulse in fast scan; a 512-row ROI leaves about 7.5 ms of window at 10 ms.
The exposure is re-read for each MDA event (auto delay follows it); Live's strobe is set
when Live starts: restart Live after changing the exposure or the ROI.

### What the app does

At the start of Snap, Live or an MDA (first event): with PLogic wiring only, program the
PLogic cells and BNCs; set every TGLED percent to 0; set `TTL X=<mode>` (and `RT Y` in mode
20); set the Orca output properties (units to milliseconds, source, polarity, delay, period,
then kind); then write the chosen channel's percent. Between MDA events the percents are 0
again. When the exposure changes between MDA events and the delay is automatic, the new
delay (direct: the Orca's delay and period) is written again. At the end of a Snap, when
Live stops (also when it stops by itself), at the end or a failure of an MDA, on leaving EPI
mode, on a config load and at app exit, it restores in this order: TGLED percents to 0, then
`TTL X=0` (so leaving TTL mode never gives continuous light), the Orca output properties to
what they were, then (PLogic wiring only) the PLogic cells cleared and BNC2/BNC4 back. A step
that fails is retried by the LED panel's **All off** and raises one notice that stays, which
names the part. The LED panel's On buttons stay continuous light; they are refused while a
strobe is programmed.

The Orca is free-running on its internal trigger, so while it is armed it emits one pulse per
frame (the same extra frames the LED-on path already exposes); the TGLED is in TTL mode only
for the Snap, Live or MDA event, and the Orca is stopped between MDA events.

Every EPI store records the settings actually applied: `extra.epi.strobe` in the run summary
and in each frame's metadata (wiring, width and requested width, delay, auto, TTL mode,
TGLED firmware, Orca output, exposure, readout and its source, window, any warning; direct
wiring adds the Orca's delay and period and the 0.01 ms resolution, PLogic wiring adds the
cells, BNCs and tick: the PLogic fields are absent in direct mode).
With the strobe off the key is absent.

### Rig test (first strobe)

1. Close the app; cable Orca TIMING 1 to the TGLED TTL IN as above (direct wiring, the
   default). Start the app, load the EPI profile, switch to EPI.
2. In the LED panel, tick **Strobe**: width 1 ms, centre on, full-frame ROI,
   exposure 12 ms or more. Check the readout reads about 10 ms and the panel shows the
   firmware note (none for 3.30+; a mode 20 note otherwise).
3. Snap on a low percent. With a photodiode on a scope on the LED, and the scope's second
   channel on the TGLED TTL IN (the cable from Orca TIMING 1), confirm one pulse per frame
   about 1 ms wide inside the exposure, and measure its delay from the Orca's output edge.
   Adjust `delay_ms` (turn centring off) until it sits where wanted.
4. Check the Orca `OUTPUT TRIGGER ...` properties in the Property Browser return to their
   previous values after Snap. Direct wiring sends nothing to the PLogic: the PLogic cells
   and BNCs read exactly as before (`describe_plogic_cell` is not needed).
5. Live, then stop; an MDA of two LED channels; leave EPI mid-Live; each must leave the LED
   dark and the TGLED out of TTL mode (the LED panel's On works again).
6. (PLogic wiring only, if two BNCs ever become free.) Put the scope on PLogic BNC4 instead
   and confirm cells 6 and 7 read blank after Snap.

Not verified on hardware: the Orca property names and allowed values (read from the adapter's
strings, not the live camera), that the TGLED's TTL IN accepts the Orca's output level, whether
the Orca's output delay and period behave as described in the units used, and the pulse delay
and rise time. PLogic wiring only: that BNC2 accepts a rising edge from the Orca and the
cell-clearing command (recon, 2026-12-09).

## Needs rig confirmation

Nothing in the app guesses these.

| Id | What is missing                                                       | Where it shows up              |
| -- | --------------------------------------------------------------------- | ------------------------------ |
| O2 | Channel count (`LED:L:37:1` to `4`)                                   | `LED:L:37:1` to `4` in the cfg |

O2 is mostly settled. The label letter `L` is confirmed by the rig: an
`EPI LEDs` preset error named `LED:L:37:1`. The `LED Intensity(%)` limits
(1 to 100), the `State` strings (`Open` / `Closed`) and the ASI letters X/Y/Z/F
per channel are confirmed from the driver source (`ASILED.cpp`). Still to
confirm on the rig: that all four channels (`LED:L:37:1` to `4`) load.

The app looks the card up by address 37 plus channel number with any axis
letter, so a different letter still works. Also to confirm on the rig:
`HamamatsuHam_DCAM` exposes `Exposure` under that name, and frames come back
2048 x 2048 `uint16`. For O2, close the app and run `scripts/discover_tgled.py`
(see the LED doc). The percent response of the LEDs is also unmeasured: the rig
checklist records it.

## Rig checklist

Do these in order on the rig. Steps 2 and 3 compare against each other, so
note the BNC1 trigger count, frame counts and zarr shape each time.

1. Start with the OPM profile (`20260630-OPM.cfg`): the app is in OPM, no Orca
   process exists, logs look as before. Toggle to EPI: refused with a message
   to load `20261118-OPM_EPI.cfg`.
2. OPM baseline: Live, Snap and a spectral MDA. Record the numbers above.
3. File > Load `20261118-OPM_EPI.cfg`. The log shows `LED:L:37:1..N` loaded and
   OPM load time is unchanged. Repeat step 2: the results must match.
4. Toggle to EPI and straight back without acquiring. CRISP Z and CRISP P
   states are the same before and after. Repeat step 2.
5. In EPI:
   - with the app closed, confirm the `LED:L:37:n` labels, the channel count
     and the intensity limits with `scripts/discover_tgled.py` (O2). The script
     must list `LED:X:31` as "other LED";
   - after loading the EPI cfg, the `EPI LEDs` combo in Optical Configs lists
     all 3 presets (`LED488`, `LED561`, `LED642`); switching between them
     changes `EPI LED Selector` / `Physical Shutter 1` (Property Browser) and
     lights no LED, and Snap lights the LED of the selected preset. Changing
     the preset during Live does not switch the lit LED until Live restarts;
   - confirm channel 1, 2 and 3 light 488, 561 and 642 at a low percent;
   - confirm the Orca loads as `HamamatsuHam_DCAM`, exposes `Exposure`, and
     returns 2048 x 2048 `uint16` on Snap and Live. Its trigger setting stays
     at the camera default (the app never changes it);
   - LED panel on and off; Orca Live and Snap; the exposure spinbox changes the
     Orca, not the OPM cameras;
   - for each channel, set 10, 50 and 100 percent and Snap: the image mean (or a
     power meter) should rise steadily. Record how linear it is;
   - with the OPM panels still open, Camera ROI apply and Spectral save are
     refused with a message, the galvo offset is refused, and the OPM cameras
     log nothing;
   - run an MDA with CRISP Z **unlocked**: it runs, with a warning in the log
     (it is not refused). An MDA with a Z plan, autofocus, a grid or two
     positions is refused;
   - lock CRISP Z in CRISPy and run a single-plane, 2-channel time series at
     different percentages. Save as OME-Zarr (recommended) or image sequence
     to keep per-frame `extra.epi`; OME-TIFF drops it. The saved file has the
     right frame count, `frame_meta` shows the right `extra.epi.led_pct` per
     channel and the CRISP Z state, and the engine sent no piezo or stage Z
     command.
   Failure paths (added with the LED and mode safety fixes, which are tested
   on fakes only; they act only after something went wrong):
   - click Snap or Live in the first second after Run on an EPI run: it is
     refused with a message that an MDA is running, and no LED lights;
   - load a config (File > Load) while EPI Live runs: Live stops, the Orca
     stops streaming and the LED goes dark;
   - start the app with the Orca unplugged or its driver missing, enter EPI:
     a notice that stays says the Orca worker failed to start; Snap, Live and
     Run say to leave and re-enter EPI; re-entering after fixing it works;
   - if an LED close ever fails (serial error), a notice that stays names the
     LED: close it from the LED panel, or check the TGLED card.
6. Back to OPM: repeat step 2. CRISP states are as you left them and both
   joystick wheels work.
7. Restart the app: it starts in OPM, percentages are remembered, every LED is
   dark.
8. Close the app while in EPI: LEDs go off and the Orca process exits.
9. Reload a config while in EPI, once with File > Load and once with the Config
   Wizard. The mode is OPM, step 2 still passes, and the Orca process is still
   alive and reused on the next switch to EPI.
