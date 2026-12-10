# pymmcore-gui roadmap

Ordered from the 2026-12 review ([docs/review/2026-12-review.md](review/2026-12-review.md)); finding ids refer to it, and
"also X" names an id merged into the one before it. Scope: S one file or two, low risk; M several files in one subsystem;
L several files or repos, or touches live behaviour. Class: `safe` may ship under the stop rule (additive metadata,
failure-path hardening that acts only when something has already gone wrong, warnings, tests, CI, docs, dead-code
removal, literal-to-constant with a test); `user` changes what the rig does during an acquisition in a way the user would
see, or needs the rig's checkout or launcher moved, and waits for the user's word. Items are in priority order; items
without a dependency can run in parallel when their files do not overlap.

"Part A" is the galvo calibration work (run `galvo-calibration`, see "In progress under Part A"). Its first PR, #69
(`3712673`, merged 2026-12-04), changed `_settings.py`, `_async_writer.py`, `_snapshot_save.py`,
`asi_z_stack/engine.py`, `common.py`, `live_offset.py` and `widgets/_galvo_control.py`; the items that waited for it are
no longer blocked and build on `origin/main`, where the review's line numbers into those files (taken at `81d7789`) have
moved. Its remaining plugin PR touches only `pyproject.toml` (an entry point) and `src/pymmcore_gui/galvo_calibration/`.
EPI mode (`feat/epi-mode-toggle`, a950c72) is merged into main through `feat/epi-mode-integration`; the rig still runs
its own worktree until the user switches it. The EPI findings (ids EPI-) are in the review's "EPI findings" table with
their state; item 15 is the first fix PR (LED and mode safety). The rig switch steps follow in a separate change.

| # | Item | Scope | Class | Depends on | State (2026-12-04) |
|---|---|---|---|---|---|
| 1 | Lasers cannot stay on outside a volume | S | safe | none | done (PR #71) |
| 2 | Teardown always finishes | S | safe | Part A PR #69 (merged 2026-12-04) | done (PR #72) |
| 3 | Shutdown order and worker death reporting | M | safe | none | in progress (ACQ-08, CAM-07: PR #74) |
| 4 | Stream sender liveness | M | safe | none | in progress (STR-01, STR-07: PR #73) |
| 5 | Settings cannot be lost or crash startup | S | safe | Part A PR #69 (merged 2026-12-04) | done except SET-12 (PR #77) |
| 6 | The dataset describes itself | M | safe | Part A PR #69 (merged 2026-12-04) | partly done (PR #78) |
| 7 | Save failures are loud and bounded | S | safe | Part A PR #69 (merged 2026-12-04) | open |
| 8 | Run-ending errors stay visible | M | safe | none | done, not run on the rig (PR #79) |
| 9 | Silent sequence mishandling is announced | M | safe (warnings and failure-path checks) | Part A PR #69 (merged 2026-12-04) | open |
| 10 | A test command and a gate that exist | M | safe | none | open |
| 11 | Docs match the code | M | safe | 1 to 10 for the changelog | open |
| 12 | Worker pipe protocol | L | safe, hardware-unverified | 3 | open |
| 13 | Hardware profile checks at config load | M | safe (warnings) | none | open |
| 14 | Remaining P3 cleanup | M | safe | 2, 6 | open |
| 15 | EPI LED and mode safety | M | safe (failure paths only) | EPI merge (PR #76) | done, fake-tested only (`fix/epi-safety`) |

## 1. Lasers cannot stay on outside a volume

- What: when Live ends by itself (drain error, worker death, commit exhaustion, failed arm, config reload), close the
  laser BNCs Live opened, from the thread that stopped Live; skip this when `acquire_for_mda` stops Live, because the
  channel preset has already routed the BNCs and closing them would darken the first volume. `snap_image` and CRISPy's
  snap provider `snap_for_crispy` check the service state (`MDA`) before any laser write.
- Why: ACQ-02 (also CAM-01): Live routes the laser to the constant-high PLogic cell and only the toolbar toggle closes it,
  so a Live that stops any other way leaves the sample lit with the button showing off. GUI-01: Snap pressed during a run
  opens, then closes, the running channel's laser BNC and saves that to card flash before the service refuses the Snap;
  the engine does not re-apply an unchanged channel, so a one-channel run keeps a pulsed laser off for the remaining
  volumes (561, gated per volume, loses the rest of the current one).
- Class: safe. Disabling the Snap button during a run is the user's (GUI-01 under "Needs the user's word").
- Depends on: none.
- Done: PR #71 (2026-12-04). Tests: `tests/test_live_snap_lasers.py`, `tests/test_crisp_snap_provider.py`.

## 2. Teardown always finishes

- What: run each step of `ASISPIMEngine.teardown_sequence` in its own guarded block, `close_all_lasers` first; log each
  failure with its traceback and report it through `report_background_exception`; teardown never raises. Capture
  `_original_autoshutter` first in `setup_sequence` (or reset it to `None` and skip the restore while it is `None`).
- Why: ACQ-01: one serial error in teardown skips the laser safety net, the worker reclaim and everything after it. The
  runner logs one line with no traceback and emits neither `sequenceFinished` nor `sequenceCanceled`, so no store is
  finalized, the Argus stream never ends, `finish_reason` reads `completed`, and Snap and Live are refused until another
  MDA runs. ACQ-11: a setup failure before step 3 makes teardown restore autoshutter to the previous run's value.
- Class: safe.
- Depends on: Part A PR #69 (merged 2026-12-04). Files: `asi_z_stack/engine.py`, `tests/test_asi_zstack_engine.py`.
- Done: PR #72 (2026-12-04). Tests: `tests/test_asi_zstack_engine.py` (teardown tests).
- Left for the user / the rig: the laser close still comes after the galvo steps (lasers first changes the healthy
  order), and `ASIStationaryTriggerEngine.teardown_sequence` keeps the old structure.

## 3. Shutdown order and worker death reporting

- What: `shutdown_mmcore` cancels the MDA and joins its thread (join timeout longer than stall plus drain) before it
  stops the camera worker service; `shutdown_all` catches `BufferError` per worker. `EOFError`/`OSError` on a worker pipe
  becomes `WorkerDiedError(label, exitcode)`. A failed or timed-out spawn shuts its pool down, the service stores the pool
  before `spawn_all`, and an `atexit` hook ends the workers with a bounded join; the startup fallback to main-process
  cameras is reported as a sticky notice. An `ErrorMsg` during `stop_and_drain` counts as the acknowledgement and is
  logged; the idle-loop `StopCmd` handler is guarded and still replies `StoppedMsg`.
- Why: ACQ-08 (also CAM-03): closing during a run stops the workers first, so a truncated volume is accepted as complete,
  the next arm fails on a broken pipe, and teardown writes to devices that are being unloaded. CAM-07: a dead worker shows
  as a bare, non-sticky `EOFError()` toast with no camera label. CAM-04: workers of a failed spawn keep their camera, and
  closing the GUI while spawning leaves a process that never exits. GUI-06: a failed spawn at startup runs the cameras in
  the main process, the known-unsafe mode, with no notice. CAM-09: a stop error costs a 10 s wait and a misleading log.
  CAM-10: an exception in the idle `StopCmd` branch ends the worker process.
- Class: safe.
- Depends on: none.
- Done so far: PR #74 (2026-12-04): ACQ-08 (the MDA is cancelled and joined before the camera workers stop; a close with
  no acquisition is unchanged) and CAM-07 (a dead worker is reported as dead). Tests: `tests/test_mmcore_shutdown.py`,
  `tests/test_asi_zstack_worker_pool.py`. Open: CAM-04, CAM-09, CAM-10, GUI-06.
- Left for CI / the rig: the 8 real-core tests of `tests/test_mmcore_shutdown.py` did not run on Argus; a close during a
  real MDA with saving on can freeze the window up to 35 s (before: 10 s).

## 4. Stream sender liveness

- What: `_start_session()` moves inside the guarded block; `submit()` refuses new volumes once the worker is not alive
  and sets `paused`; an end-of-run fallback finishes the session (`client_abort`, detail "no end-of-run signal") when no
  plane arrives and no MDA runs; a cancel mid-volume takes the incomplete volume's slabs out of `unacked` and ends the
  session, with the give-up timer based on `acked_through`; names are checked with
  `opym.stream.rawmirror.check_path_component`/`check_raw_root` and the distinct-name rule before sending (skip with the
  reason); SESSION_END always carries `detail`; one test runs the sender against `opym.stream.receiver.StreamReceiver`
  in-process; a test checks every feature literal against `SERVER_FEATURES`; `direct_endpoint` is validated as
  `tcp://host:port`.
- Why: STR-01: an error in `_start_session()` ends the sender thread silently while `submit()` keeps queuing whole
  volumes in an unbounded queue (about 46 GB for a 100-timepoint two-channel run of 230 MB volumes). STR-07: with no
  end-of-run signal (ACQ-01) the session heartbeats "acquiring" and holds the Argus live lease for up to 3600 s. STR-02:
  a run stopped mid-volume in slab mode never ends its session; Argus holds it, and the live lease, for up to 3600 s.
  STR-03: a name opym rejects gets no reply, and the client resends SESSION_START for the rest of the run with no reason
  shown. STR-06: SESSION_END says `complete` for errored runs and `paused` with no reason. STR-08: no test exercises the
  real receiver, so STR-02 and STR-03 cannot show in tests. STR-11: a renamed opym feature would turn off silently.
- Class: safe. The mid-run gap rule in opym (STR-02) and changing `reason` (STR-06) are the user's.
- Depends on: none (the `direct_endpoint` validation in `_settings.py` waited for Part A PR #69, merged 2026-12-04).
- Done so far: PR #73 (2026-12-04): STR-01 (session start failure takes the failure path; `submit()` refuses once the
  sender is not alive) and STR-07 (end-of-run fallback). Tests: `tests/test_argus_stream_liveness.py`. Open: STR-02,
  STR-03, STR-06, STR-08, STR-11.
- Left for the rig / Argus: the 60 s fallback period against the real teardown time; the deployed receiver's handling
  of this `client_abort`.

## 5. Settings cannot be lost or crash startup

- What: one lock-guarded writer (dump on the calling thread, write `pmm_settings.json.tmp`, fsync, `os.replace`, keep
  `pmm_settings.json.bak`); when the file does not parse, load `.bak`, log at ERROR and show a persistent notice; a section
  that is not a dict or fails its constraints falls back alone (validate with the field metadata); unknown keys are kept
  on write, with a backup the first time a different app version writes the file; settings warnings reach the
  `pymmcore-gui` logger and the notification bar; one bad spectral channel entry is dropped instead of the whole list;
  `backlog_budget_mb` gets a lower bound; a test covers the write path with the file in `tmp_path`.
- Why: SET-01 (also TEST-07): overlapping flush threads, or a crash mid-write, corrupt `pmm_settings.json`; at the next
  start every section silently returns to its default (the galvo live offset is written to the card, spectral saving and
  streaming are off, timing is legacy, the consent dialog returns). SET-02: a section that is not a dict, or an
  out-of-range value, stops the GUI from opening. SET-06: one launch of an older version erases newer sections. SET-11:
  partial fallbacks (a saved `all_rows` running as `legacy`) reach only stderr. SET-12: a backlog budget of 0 drops most
  frames.
- Class: safe.
- Depends on: Part A PR #69 (merged 2026-12-04). Files: `_settings.py`, `tests/test_settings.py`.
- Done: PR #77 (2026-12-05): SET-01 (one writer, atomic write, a failed save is logged and shown), a bad or unreadable
  file is kept as `pmm_settings.corrupt-<UTC>.json` and never renamed by a reader, SET-02 (a bad section or value no
  longer stops the start), SET-06 (unknown keys are written back), SET-11 (warnings reach the log). Tests:
  `tests/test_settings_persistence.py`. Open: SET-12.
- Left for Windows / the rig: the move-aside has not run on Windows; after a start on defaults nothing restores the
  stored values (close the GUI and rename the copy back).

## 6. The dataset describes itself

- What: `<store>/.acquisition.json` written once at start (`.part` then `os.replace`, never overwrite, never raise):
  summary metadata, timing settings and per-channel slice timing, the readout used and its source, the cameras' armed
  timing, software versions (pymmcore-gui, opym pin, CRISPy), cfg name and sha256, `HardwareConstants`, the settings
  sections, the pixel size used, time anchors, the original sequence and each spectral store's rect. And
  `<store>/.acquisition_end.json` at the end: finish reason, frame tallies, writer errors, per-volume records with the
  trigger epoch, card properties including `FilterFreqX/Y`. `.run_status.json` stays as is.
- Why: REC-01: the full device state built at setup is thrown away by the writer. REC-02 (also TIM-06): slice timing,
  readout and settle exist only in the rig's log, which is why the 2026-10-29 settle and readout cannot be answered from
  the data. REC-03: drops, write errors and `finish_reason` are not marked in the store; missing planes read back as zeros.
  REC-07: spectral stores record `"channels": []` and no crop rect. REC-08: the local store has no absolute time anchor.
  REC-10: per-volume piezo, CRISP and XY state is only logged. REC-11: pixel size is recorded as 0.0. REC-12 (also
  SET-07): no versions, cfg, constants or settings are recorded, and defaults are not even written to the settings file.
  TIM-07: the held-on 561 gets 3.58, 4.05 or 1.45 times the 488 light per plane, recorded nowhere. TIM-11: `FilterFreqY`
  shapes every settle value and is never read.
- Class: safe (additive files).
- Depends on: Part A PR #69 (merged 2026-12-04); reuse the sidecar writer it added, `AsyncWriter._write_galvo_sidecar`
  in `_async_writer.py` (writes `.galvo_scan.json` once from `sequenceStarted`, the same hook). Files:
  `asi_z_stack/engine.py`, `_async_writer.py`, `tests/test_asi_zstack_engine.py`, `tests/test_async_writer.py`.
- Done: PR #78 (2026-12-05), the start file only: `<store>/.acquisition.json` (`schema` 1) written once at
  `sequenceStarted` through `AsyncWriter._write_acquisition_sidecar` (`.part` then `os.replace`, never overwritten, never
  raises). The engines build their half (`build_engine_record`, `_attach_acquisition_record`) and the writer adds time
  anchors, summary, sequence and a spectral store's rect. It holds the per-channel slice timing as planned at setup
  (Legacy: the values actually sent and the exposure the hardware got; All Rows: a prediction, not a log), the readout and
  its source, held-on and pulsed wavelengths with the light per plane (REC-02, TIM-06, TIM-07), software versions with the
  opym pin and checkout commit, cfg path, sha256 and mtime, `HardwareConstants`, the settings sections, the pixel size and
  its source (REC-11, REC-12), cached `FilterFreq*` values (TIM-11, a cached value, not a device read), time anchors
  (REC-08) and spectral rects (REC-07). Tests: `tests/test_acquisition_record.py` (not run on the rig).
- Open: `<store>/.acquisition_end.json` (finish reason, frame tallies, writer errors: REC-03), per-volume records with
  the trigger epoch and card properties read at run time (REC-10, the cameras' armed timing), and writing defaults to the
  settings file (REC-12, SET-07). The start file holds no per-volume log and no device read, so `FilterFreqX/Y` are only
  as fresh as the summary's cache.

## 7. Save failures are loud and bounded

- What: a writer that cannot be created is reported once (sticky) and its label remembered so frames do not retry it (or
  all writers are built before `run_mda`, as the single-camera path does); `AsyncWriter.sequenceFinished` joins the drain
  thread with a timeout, reports "save still writing" and writes the end file with `state: "writer_hung"`; a persistent
  write error raises a sticky notice.
- Why: REC-05: on the rig's two-camera spectral path a failed store creation makes every later frame retry and raise (6 of
  6 in the reproduction) with no toast or marker, and the run continues. REC-13: a write blocked on a hung share blocks
  the relay thread and the run never ends. REC-04 (notice half): a full disk is reported once by a non-sticky toast while
  the run goes on for hours with nothing saved.
- Class: safe. Cancelling the run (REC-04, REC-05) is the user's.
- Depends on: Part A PR #69 (merged 2026-12-04). Files: `_async_writer.py`, `tests/test_async_writer.py`.

## 8. Run-ending errors stay visible

- What: an exception from the MDA thread, or a run with `finish_reason == ERRORED`, gives a sticky notice and a status-bar
  "last run" label; `EXCEPTION_LOG` and the notification list are bounded and hold formatted text, not live tracebacks,
  and `show_locals` only under `--debug`; the excepthooks are installed at the top of `create_mmgui` and a config load
  failure shows a sticky error; plugin failures are shown as sticky notices after the window appears; the `aboutToQuit`
  safety net and preview fetch failures log through `logger`.
- Why: GUI-04: a run that ends in an error shows a toast that hides after 10 s. GUI-02: every traceback pins its frames
  and locals for the session, and each one costs about 66 ms of GUI time, which speeds up the memory exhaustion that
  caused it. GUI-05: under PyQt6 a slot that raises during startup aborts the process, and a config file that fails to
  load only warns on stderr. GUI-07: a plugin failure toasts while the window is still hidden. GUI-13: the quit path
  suppresses exceptions with no log, and repeated preview failures leave no trace after the first.
- Class: safe.
- Depends on: none.
- Done: PR #79: GUI-04 (an exception that ends the MDA thread, or a run that finished `errored` with no exception
  reported, gives a sticky notice; the status bar keeps a "Last run: <outcome> at <time>" label until the next run ends),
  GUI-02 (`EXCEPTION_LOG` holds at most 200 entries as formatted text with the `__cause__` chain, the notification list
  is bounded to 200, `show_locals` only under `--debug`; a notice opens the traceback of its own error), GUI-05 (the
  excepthooks are installed at the top of `create_mmgui`; a config that fails to load logs and shows a sticky error),
  GUI-07 (plugin failures are held until the window is shown, then shown sticky), GUI-13 (the `aboutToQuit` safety net
  logs its failure; a preview fetch failure is logged once per distinct message per streaming run). Tests:
  `tests/test_run_errors_visible.py`.
- Left for Windows / the rig: not run on hardware or in a long unattended run; the errored-run notice waits for the run
  thread to finish flushing (up to 60 s) before it decides whether an exception was reported, and that timing, the
  status-bar label and the held startup notices have only been exercised offscreen.

## 9. Silent sequence mishandling is announced

- What: at `setup_sequence`, warn for Legacy with differing exposures (naming the exposure used), a channel with "Z stack"
  unchecked, a nonzero `z_offset`, and per-position z or sub-sequence z plans; skip non-`AcquireImage` actions with a
  warning; override `_set_event_channel` and `_set_event_xy_position` to raise after a failed hardware command; compute
  and log the timing per channel in Legacy, with `galvo_moves_during_exposure` and a leading-edge check at WARNING; warn
  when a readout override is below the reported readout and when the margin is below one tick; refuse an exposure below
  one tick; fix the `or` that turns a stored override of 0.0 into 13.5; preview each channel's timing in the widget.
- Why: TIM-01 (also ACQ-04): Legacy, the default, runs every channel at the first channel's exposure and the frames
  contradict the stored sequence. ACQ-03: a channel with "Z stack" unchecked is never acquired; `z_offset` is ignored but
  written into `z_pos`. ACQ-05: per-position z and sub-sequence z plans are ignored, and an autofocus action fires a full
  laser volume written twice. ACQ-06: a failed laser preset or XY move only warns, and the volume is stored under the new
  label. TIM-02: in Legacy the galvo steps while 561 rows are still lit (85 % of the last row's light at 2400 rows) and the
  model's warning is never computed. TIM-03: margin 0 is accepted silently. TIM-04: only the trailing edge is checked.
  TIM-05: an override below the real readout is never compared. TIM-08: an exposure below 0.25 ms gives no camera pulse
  and a stall instead of an error. TIM-10: opening the timing widget rewrites stored values. TIM-09: the preview shows
  488 timing for 561 channels.
- Class: safe (warnings, plus three changes that act only on runs that already go wrong: ACQ-06 raises after a hardware
  command has failed, TIM-08 refuses an exposure that gives no camera pulse, ACQ-05 skips autofocus and custom-action
  events, which today fire an unrequested laser volume and which the rig's cfg cannot produce while Core-AutoFocus is
  unset). The behaviour halves are the user's.
- Depends on: Part A PR #69 (merged 2026-12-04). Files: `asi_z_stack/engine.py`, `tests/test_asi_zstack_engine.py`.

## 10. A test command and a gate that exist

- What: `tests/conftest.py` detects Micro-Manager and skips only tests that need it (a registered `requires_mm` marker
  with `--strict-markers`, `faulthandler_timeout = 120`); the two `run_mda` tests in `test_main_window` cancel and join in
  `try/finally`; an autouse fixture resets `CameraWorkerService._active`; `test_galvo_position` skips only when no
  Micro-Manager is found; a tracked file records the sibling SHAs; the app logs its commit, version and sibling HEADs to
  `pymmcore-gui.log` at startup (RIG-03, app half); a CI workflow checks this repo out beside `CRISPy`,
  `ndv`, `pymmcore-widgets` (and `peach-pit-plugin`) at those SHAs and runs `uv sync --frozen` on ubuntu and windows with
  Python 3.13, `setup-mm-test-adapters` pinned by SHA, the bundle job manual; the lint subset that can be green now (ruff
  format, ruff check, typos with the ASI `Aquisition` identifier allowed, `mypy src` against a baseline; pyright
  advisory); `fix_preview.py` and the tracked `.claude/current_plan.md` removed.
- Why: TEST-04: `uv run pytest` errors every test without Micro-Manager; the 545 tests that need none run only through an
  out-of-repo shim. TEST-05: `test_main_window` hangs at exit. TEST-13: a leaked class global makes a timing test depend
  on test order. TEST-14: a broken Micro-Manager environment shows as skipped. TEST-03 (also RIG-05, TEST-10, FORK-02):
  sibling refs are pinned nowhere; 64 failures and 1 collection error on CRISPy main all pass on `deab8fc`. TEST-01 (also
  TEST-02, RIG-06): CI has never run on the fork and could not install the project. TEST-09: no lint gate exists (mypy
  276, pyright 491 at base). TEST-12: the matrix tests neither Linux nor the rig's setup. RIG-09: `fix_preview.py` would
  revert the #21 live-view fix if run. RIG-03 (app half): nothing in the GUI or its logs records which commit runs.
  TEST-08: the failure paths of an unattended run that no test exercises. Each fix PR of items 1 to 9 adds the test for
  its own path (a raising teardown step with item 2, a writer that fails on every frame or cannot create its store with
  item 7, a real camera-worker process dying with item 3, the settings write path with item 5); item 10 adds the rest,
  among them a pause mid-volume against the SPIM engine.
- Class: safe. Enabling Actions and a required check on the fork is the user's (TEST-01). A read token for the private
  sibling `peach-pit-plugin`, if the workflow installs the `plugins` extra, is the user's too.
- Depends on: none. Shared file with Part A's plugin PR: `pyproject.toml` (markers and ini options; the plugin adds an
  entry point). The TEST-08 pause test goes into `tests/test_asi_zstack_engine.py`.

## 11. Docs match the code

- What: rewrite CONTRIBUTING "Deploying to the acquisition PC" (deploy branch, explicit push, rollback, sibling SHAs, the
  scheduled backfill task and a versioned wrapper and args example, the X710 1 Gbps rule, log locations, the current
  Argus path); README setup and tests; fill CHANGELOG `[Unreleased]` (#67, #68 and items 1 to 10); fix PRIVACY.md and the
  other drift of DOC-04; list the two behaviour changes in the vendored writers' docstrings; correct stale docstrings
  and comments; mark the `focus` settings "stored only, not applied" and warn at MDA start when `focus.enabled`; record
  the real base of the five hot files.
- Why: DOC-01: a fresh clone and `uv run pytest` on Argus both fail by the written instructions. DOC-02: CONTRIBUTING
  tells the rig to track `main` and names a stale Argus path. DOC-03 (also FORK-11): `[Unreleased]` is empty with 6
  commits after `v0.3.0`. DOC-04: upstream text still presented as current. RIG-02: the natural rollback, `git reset
  --hard`, is undone by the next launch, and no procedure is written. RIG-07: the scheduled backfill task is in no repo.
  STR-09 (also RIG-08): the X710 rule lives only in a NIC setting and the sender is uncapped. SET-05 (also FORK-05): the
  `focus` docstring says offsets are applied; nothing reads them. ACQ-15 (also TIM-12): docstrings misstate what
  teardown restores and which `SPIMDelay*` values are written. FORK-08: the vendored writers are called unmodified but
  differ in two behaviours. FORK-03 (docs half): CHANGELOG says the fork is based on upstream up to 2026-04-07, false for
  five files.
- Class: safe.
- Depends on: items 1 to 10 for the changelog. Files: `_settings.py` (SET-05), `asi_z_stack/engine.py` and
  `asi_z_stack/common.py` (ACQ-15).

## 12. Worker pipe protocol

- What: an arm id in `ArmCmd`, echoed in `ArmedMsg`/`FrameMsg`/`StoppedMsg`, mismatches discarded; request ids for ROI and
  property replies; the service claims its state under the lock before any pipe I/O (one owner per pipe) and keeps
  `_live_thread` until it exits; at MDA arm the cached ROI is checked against the ROI each camera reports; the worker logs
  frames left in the buffer at the natural end and the engine warns when the last frame reports `images_remaining > 0`;
  a preset that no longer fits the slots is refused with a clear message; `begin_release` failures reload what was
  unloaded.
- Why: CAM-02: a stale `ArmedMsg` after an arm timeout loses one camera's volume with only a log warning. CAM-05: Snap or
  Live during MDA setup puts two threads on the same pipes. CAM-06: a late ROI reply is cached, and spectral channels are
  cropped at the wrong pixels. CAM-08: one stray trigger shifts every z label by one while the count stays exact. CAM-11:
  a preset that enlarges the frame fails every acquisition with a message that does not name the cause. CAM-12: an error
  in `begin_release` keeps the main window from ever showing.
- Class: safe, hardware-unverified.
- Depends on: 3 (same files). Also `asi_z_stack/engine.py` (the CAM-08 per-volume warning).

## 13. Hardware profile checks at config load

- What: at config load, parse each `Lasers` preset's `OutputChannel` and compare it with `laser_bnc_addr` and
  `shutter_gated_wavelengths` (ERROR and a notice on mismatch); warn when Live starts on a preset with no BNC; warn with
  a persistent notice when an ASI config lacks a required device label; log Tiger replies that do not start with `:A`
  (no raise until bench-verified) and retry a failed laser-off once before reporting; keep each device name in one place
  with a test that the values are identical.
- Why: SET-03: the laser wiring is stored twice and the 2025 profiles disagree with the code; a preset name not in the
  table gives Snap and Live with no laser and no 561 hold-open, silently. SET-04: with one ASI label renamed the stock
  engine is installed and the next MDA is a software z-stack, with nothing logged. ACQ-07: Tiger replies are never
  checked, so a failed laser-off passes silently and may edit another PLogic cell. SET-09: the same device names live in
  up to three places.
- Class: safe (warnings).
- Depends on: none. Also touches `asi_z_stack/common.py`, `_settings.py` (SET-09).

## 14. Remaining P3 cleanup

- What: remove `ASIStationaryTriggerEngine` or move it to the bench tools (ACQ-12); an MDA-running guard and a `get()`
  timeout in the bench tools (ACQ-14); remove `close_global_shutter` and `processes_alive` (FORK-10); stop the ndv
  debounce from re-dispatching after `forget_viewer` (FORK-01); bound-method connections instead of lambdas over `self`
  (TEST-06, also GUI-09); prune per-pid log files at startup (CAM-13, also GUI-14); a `QLockFile` single-instance lock
  (SET-14, also GUI-12); atomic, fsynced snapshot sidecar with ROI and trigger mode (REC-15); vendored writer `t` times
  assigned by index (REC-14); the zarr `z` array written at the first frame (REC-06); Qt imports through
  `pymmcore_gui._qt` and status colours in `_design.py` (FORK-04); `pytest.skip` instead of `return` in the stage-control
  test (FORK-09); a warning in the spectral config when a channel name fails opym's rule (STR-12).
- Why: each is P3 or a small P2 (FORK-01: a viewer response can land on a deleted dock and pin the display store; REC-06:
  a crash loses the `z` array that opym's step reader needs).
- Class: safe.
- Depends on: 2 and 6. Files: `asi_z_stack/engine.py` (ACQ-12), `widgets/_galvo_control.py`
  (GUI-09), `_snapshot_save.py` and `_async_writer.py` (REC-15), `tests/test_stage_control.py` (FORK-09).

## 15. EPI LED and mode safety

- What: on the EPI path, a failed LED close is retried once and then a sticky notice names the LED, at Snap, Live, each run,
  run end, mode exit, the LED panel's All off and app shutdown, without stopping the run (EPI-01, EPI-23). EPI Snap, Live
  and the CRISPy EPI snap are refused while the MDA runner is anywhere but idle, before any LED write, as main's OPM Snap
  is (EPI-05, EPI-27, EPI-42). A config load from EPI stops Orca Live (EPI-22). The mode switch and `force_opm` use the
  runner phase, as PR #74 does (EPI-25). A failed Orca spawn gives a sticky notice, stops the half-started worker and
  says to leave and re-enter EPI; the run pre-check refuses a dead Orca worker with the restart message (EPI-07,
  EPI-44, EPI-13). The Snap and Live stall guards and the close-time MDA join budget grow with the exposure (EPI-52,
  EPI-11). EPI-26 (entry refused after the OPM Live stop) is pinned by a test: main's laser guard closes the lasers.
- Why: each only acts after something has already gone wrong, so none changes what the rig does during a good run.
- Class: safe. OPM behaviour is unchanged (`tests/test_opm_mode_pinning.py` green; the new service hooks do nothing in the
  OPM service).
- State: done in `fix/epi-safety`, fake-tested only (no Orca or TGLED on Argus); re-check the EPI "Rig checklist" in
  `docs/epi_mode.md` when the rig is next updated. Not built, needs the user's word: EPI-06, EPI-14/24/45, EPI-20, EPI-10;
  the record (EPI-40, 41, 02, 08, 47, 43, 03) is handoff 4; settings and panel (EPI-29, 46, 30, 48) are not scheduled.
  Also not done: an Orca spawn still in flight when the app closes keeps its worker (part of EPI-07).

## Needs the user's word

Each line: what would change; why; what the user would see on the rig.

- RIG-01: the rig tracks a dedicated deploy branch (or a ref named in an untracked file) that moves only by an explicit
  push after the user's go, and CONTRIBUTING stops saying "track main". Why: whoever pushes to the branch the rig has
  checked out deploys at its next launch; local refs show GitHub `feat/piezo-camera-only` moved to `81d7789` (#67, #68)
  between 2026-11-08 and 2026-12-04, and whether that was intended is unknown. Rig: if it is still on that branch, its
  next launch pulls #68 (the checkout held #67 on 2026-11-08); after the change nothing new runs until the user's push.
- RIG-02 (launcher message): after a detached rollback the launcher logs "detached at X, not updating" instead of "pull
  failed". Why: the rollback that sticks is logged as a failure. Rig: a different line in `update.log`.
- RIG-03 (launcher half): the launcher logs branch, HEAD sha and pull result at every launch, and the app toasts when the
  last pull failed. Why: a no-op pull logs nothing and a failed one only appends to `update.log`. Rig: more lines in
  `update.log` and a toast after a failed pull.
- RIG-04: the launcher runs `uv sync --frozen` as its own logged step, falling back to the existing environment, then
  `uv run --frozen --no-sync`. Why: `uv run` at launch syncs and may re-lock; a lock change while offline, or while the
  backfill holds `.venv` files, can stop the GUI from starting. Rig: a failed sync launches the previous environment with
  a log line; launch never rewrites `uv.lock`.
- SET-14 (launcher half, also GUI-12): the launcher skips `git pull` while a GUI instance holds the lock. Why: a second
  desktop launch pulls into the checkout a running session uses. Rig: a second launch no longer changes the code under a
  running session.
- REC-04 (cancel): cancel the run on the first ENOSPC/EIO/EROFS or after N consecutive write failures, optionally as a
  setting. Why: a full disk lets the run illuminate and move hardware for hours with nothing saved. Rig: such a run
  stops with a sticky notice.
- REC-05 (cancel): cancel the run when a store's writer cannot be created. Why: the run continues with one camera or
  channel unsaved. Rig: the run stops at start with a notice.
- REC-09: drop the per-frame copy of the sequence from `frame_meta` and/or write attrs compact. Why: 3.65 KB per frame
  (77 MB for 21,150 frames); a 12 h run would exceed the backfill's 2 GB metadata limit and hold about 3 GB of RAM per
  store. Rig: smaller `p0/.zattrs` with different per-frame content.
- TIM-01 (per-channel exposure): in Legacy, reprogram the pulses per volume so each channel runs at its own exposure.
  Why: Legacy runs every channel at the first channel's exposure. Rig: each channel's exposure, light dose and slice
  period change to what the channel table says.
- ACQ-03: refuse channels with "Z stack" unchecked or a nonzero `z_offset`, or implement them. Why: such a channel is
  never acquired, and the offset is written into `z_pos` without being applied. Rig: the run is refused with a message,
  or the channel is acquired.
- ACQ-05 (refuse): refuse plans with per-position z, sub-sequence z plans or autofocus actions. Why: they run wrong
  silently. Rig: such plans are refused at start.
- ACQ-09: drop `SS Z` from per-burst and Snap/Live laser toggles and keep it for session setup. Why: a crash between ON
  and OFF can leave the 561 routed always-on in card flash at the next Tiger power-up, and repeated writes wear the flash.
  Rig: fewer card writes; the bench-proven sequence changes.
- ACQ-10: read the volume state before opening the shutter-gated 561. Why: the sample gets 561 light during about 5 Tiger
  queries per volume. Rig: slightly less 561 dose per volume.
- ACQ-13 (also RIG-11, FORK-06): remove the `microscope-control` script and the 2025 profiles only it uses, or make it an
  alias of `mmgui`. Why: it loads a cwd-relative 2025 cfg on top of the last config and skips the GUI file log. Rig: that
  command goes away or behaves like `mmgui`; whether anyone launches it is not known.
- TIM-02: change Legacy 561 timing so the galvo does not step while rows are lit. Why: rows integrate across the step.
  Rig: the Legacy 561 slice period and light window change.
- TIM-03: a minimum margin above 0. Why: margin 0 leaves no slack, and the 0.5 um datasets most likely ran with it.
  Rig: the widget no longer accepts 0, and slice periods set with 0 grow.
- TIM-04: change the settle for held-on lasers. Why: a settle tuned on 488 is the real settle for 561. Rig: the slice
  period changes.
- TIM-08: use the model's rounding in the Legacy PLogic path. Why: pulses are truncated while the log and preview round
  up. Rig: pulses change by up to 0.25 ms when the exposure is not a multiple of 0.25 ms.
- TIM-10 (bounds): `Field(ge=...)` bounds on the timing settings. Why: unbounded values run as stored. Rig: a stored
  out-of-range value falls back to the default.
- STR-02 (opym rule): opym ACKs the slabs of an abandoned volume, or accepts a client "abandon" message. Why: one missing
  plane mid-run would freeze the ACK floor until the RAM cap pauses the stream (plausible, not reproduced). Rig: such a
  run keeps streaming; needs an opym protocol change.
- STR-10: the stream skips plans with a grid, or a position sub-sequence with a grid, as it already skips plans with more
  than one position. Why: today Argus keeps one tile per (t, c) and labels that copy complete. Rig: a grid-plan run is not
  streamed (the status bar shows "Argus: skipped") and reaches Argus by backfill.
- STR-04: the stream sends the sanitized channel name the local save uses. Why: names with spaces or parentheses differ
  between the PC and Argus. Rig: Argus store names change to match the PC.
- STR-05: take the volume time from data stamped on the MDA thread. Why: today it is when the GUI thread dequeued the
  first plane, so GUI stalls shift it. Rig: recorded per-volume times on Argus shift.
- STR-06 (`reason`): send `client_abort` when fewer volumes were submitted than declared. Why: errored runs end as
  `complete`. Rig: Argus and the dashboard show such runs as aborted.
- STR-09 (rate cap): a `max_send_mbps` setting with a default cap for the live stream and the backfill (needs an opym
  field). Why: uncapped bulk sends at an unsoaked link speed froze the PC. Rig: sends are limited to the cap.
- SET-05 (removal): remove the unused `focus` settings group and `crisp_focus_offset_tuning.py`. Why: nothing reads them.
  Rig: those settings disappear.
- SET-06 (app name): a fork-specific `APP_NAME`. Why: one settings file serves every install, upstream's included. Rig:
  the GUI starts from a new settings file location.
- SET-08: a never-saved `live_offset_deg` means "do not restore"; log when timing values are code defaults. Why: on a
  fresh profile this rig's -0.26 deg is written to the card at every config load. Rig: a fresh profile no longer moves
  the mirror at config load.
- SET-10 (also GUI-11): overlay and viewer colours by channel index (channel 1 green, channel 2 magenta, then cyan,
  yellow), camera mode matched to ndv. Why: the overlay draws 488 + 638 red-green and swaps the camera colours. Rig: the
  alignment overlay and viewer colours change.
- SET-13 (also RIG-12, GUI-10): telemetry off in the fork (or a lab-owned DSN, locals off, a random id),
  `--no-telemetry` in the launcher, PRIVACY.md corrected. Why: reports would go to upstream's project with locals and the
  MAC address. Rig: no consent dialog after a settings reset; the "Send error reports" box goes or is redirected.
- GUI-01 (disable Snap): the Snap action is disabled between `sequenceStarted` and `sequenceFinished`. Why: Snap mid-run
  is refused only after the laser writes (item 1 moves the check first). Rig: Snap is greyed out during runs.
- GUI-03: viewers fed through a bounded latest-wins relay that drops display frames when the GUI lags. Why: a GUI stall
  queues frames in RAM at the full frame rate. Rig: the viewer may skip frames during a run; saved data is unchanged.
- GUI-08: one MDA-running gate disables the optical-config toolbar, Snap/Live, config loading, the Config Wizard, stage
  moves, Poll and CRISPy's operations. Why: these act on hardware mid-run and are not recorded. Rig: those controls are
  greyed out during runs.
- FORK-03: re-apply the upstream commits merge `65bd7ee` dropped, one by one (#120 and #118 are small). Why: the Stage
  Explorer, the pixel-configuration close fix, non-floatable docks and PySide6 support were lost. Rig: dock and dialog
  behaviour changes.
- RIG-10 (also FORK-07, the preset): move `MDA_savet.yaml` to `examples/` or delete it. Why: an unreferenced 2026-06
  preset at the root. Rig: the file moves if anyone loads it by hand.
- TEST-01 (enable Actions, required check): enable GitHub Actions on the fork and require the CI check on `main`. Why: no
  CI run has ever happened. Rig: nothing; merges wait for green CI.
- TEST-03 (merge the CRISPy branch): merge CRISPy `feat/piezo-led-joystick-on-ui-polish` (`deab8fc`) into CRISPy main,
  tag, raise the floor. Why: this repo's tests and v0.3.0 need that unmerged branch. Rig: nothing if the rig already runs
  `deab8fc` (not verified 2026-12-04); otherwise the spot-lock UI changes.

## In progress under Part A

Run `galvo-calibration`, not findings of the review. On main since PR #69 (`3712673`, merged 2026-12-04): the galvo
slice calibration slope is one persisted setting with provenance, `Settings.galvo.slice_calibration` (read through
`asi_z_stack/slice_calibration.py`), instead of a constant and two literal fallbacks, and every store gets the
per-acquisition sidecar `.galvo_scan.json`. Still in progress: the calibration plugin `pymmcore_gui.galvo_calibration`
(`src/pymmcore_gui/galvo_calibration/` and a `pyproject.toml` entry point), not merged. The hardware measurement of the
slope on the rig is outstanding; until then the setting's default is the nominal 100 um/deg, "nominal, never measured".
Part A's own open questions are tracked there, not here.

## Report to other repos (not acted on)

- CRISPy (`bscott711/CRISPy`): merge `feat/piezo-led-joystick-on-ui-polish` (`deab8fc`, 10 commits ahead of main) and tag
  (TEST-03, FORK-02); move the CRISPy-only tests (`test_spot_focus_widget.py`, `test_spot_live_view.py`) into CRISPy
  (TEST-11); give `control_gate`/`tool_may_start` an MDA-running input (GUI-08). Unverified lead: the two branches persist
  different `FocusCalibration` shapes (`edge=` vs `edges=[...]`), so a saved spot calibration may not load across them.
- ndv fork (`bscott711/ndv`, debounce commit `23e24e5`): the debounced dispatch should respect cancel and close, for
  example a closed flag checked in `_on_debounced_request_data` (FORK-01).
- pymmcore-widgets fork (`bscott711/pymmcore-widgets`): the local sibling has never been fetched, sits at `2f13240`
  (v0.10-era) and installs as `0.1.dev321`, below the declared `>=0.12.0`; `enable_set_origin` (fork #1) is missing; the
  int32 property overflow, stage polling off the GUI thread and the TimePlan zero-interval fixes exist only on the
  unmerged `fix/integer-property-overflow` (FORK-09).
- Upstream candidates, listed in the review's "Fork delta": superqt `a355236`; pymmcore-gui upstream (plugin loader,
  sticky notifications, `freeze_support`, threading excepthook, log isolation, splash, clean core shutdown); pymmcore-plus
  (`AsyncWriter`).
- opym docs (STR-13): `docs/STREAMING_PROTOCOL.md` still describes a hand-ported `_protocol.py` and calls
  `backfill_client` a diverged copy not to use from Windows; `docs/SSH_BACKFILL.md` says to run `opym-backfill-send` from
  the pymmcore-gui install, which no longer declares it (the rig runs `python -m pymmcore_gui._argus_stream.backfill_send`);
  the "Names" section lacks the #86 rules. The opym-side halves of STR-02, STR-03 and STR-09 are in items 4 and 11 and
  in "Needs the user's word".
