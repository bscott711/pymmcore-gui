# Rig deploy: the desktop icon runs main (EPI and OPM) from the `rig-deploy` branch

Written 2026-12-05 from read-only checks of the rig PC (`EEP230-OPM`) and a test run on its Micro-Manager. A merged PR is not a
deploy. The user's word ("deploy") is needed for every step on the rig and for every push to `rig-deploy`.

## Status (read from the rig on 2026-12-09)

The switch below was done on 2026-12-05. The **not run** marks in the steps date from before it; they are kept as the plan.

- The icon checkout `C:\Users\opm\pymmcore-gui\pymmcore-gui` moved from `feat/piezo-camera-only` to `rig-deploy` on 2026-12-05
  09:36 rig time (reflog, at `4e41c94`); it tracks `refs/heads/rig-deploy`. The launcher's pulls since then: `4b10db6`
  (2026-12-07), then `650d1d0`, `027a0ca`, `fd7f94c`, `cf78773` (2026-12-09).
- `rig-deploy` is main plus the Oxxius laser commits (`feat/oxxius-laser-panel`), which are not on main yet. Every merge of main
  into it is a deploy at the next launch.
- The GUI runs from the icon checkout. Its `.venv` lists the `galvo-calibration` and `pixel-ruler` plugin entry points, and has
  no `peach_pit_plugin` (synced without `--extra plugins`, as step 4 warns).
- Still on the rig as rollback or development worktrees: `pymmcore-gui-tgled` (`feat/epi-mode-toggle`, `a950c72`, the rollback
  until the user retires it), `pymmcore-gui-galvo`, `pymmcore-gui-laser`, `pymmcore-gui-park`.
- The scheduled backfill last ran 2026-11-08, before the switch. It now runs in the `rig-deploy` checkout; not yet run there.

## Decision

- The rig runs ONE checkout, started from ONE desktop icon: `C:\Users\opm\Desktop\pymmcore gui.lnk`, which runs
  `wscript.exe C:\Users\opm\pymmcore-gui\pymmcore-gui\launch_gui.vbs`, then `launch_gui.ps1`, then `uv run python -m pymmcore_gui
  run --debug` in that checkout.
- That checkout follows a dedicated branch `rig-deploy` on the fork (`bscott711/pymmcore-gui`). `launch_gui.ps1` runs `git pull
  --ff-only` at every launch, so the branch it follows IS the deploy. `rig-deploy` moves only when the user says deploy; a merged PR
  never reaches the rig by itself (this is RIG-01 in `docs/ROADMAP.md`).
- The alternative, following `main` directly, was not chosen: every merged PR would reach the rig at its next launch.
- The command-line launch of the second checkout (`C:\Users\opm\pymmcore-gui\pymmcore-gui-tgled`, `uv run mmgui`, branch
  `feat/epi-mode-toggle`, `a950c72`) goes away. Leave that worktree untouched as a rollback until the user retires it.

## What the rig really has (read-only, 2026-12-05)

| Item | Fact |
|---|---|
| Icon checkout | `pymmcore-gui` on `feat/piezo-camera-only` at `81d7789`, clean, tracks `origin/feat/piezo-camera-only` (up to date). Its last GUI launch log is from 2026-11-18; since then the user ran the other checkout. `update.log` last line: 2026-11-05 "pull failed ... Cannot fast-forward to multiple branches". |
| Other checkout | `pymmcore-gui-tgled` on `feat/epi-mode-toggle` at `a950c72`, clean, launched by `cd ...\pymmcore-gui-tgled; uv run mmgui` (PowerShell history). `uv run` syncs the environment at every start. |
| One git directory | Both are worktrees of one repository; `git fetch` in one updates the other's `origin/*` refs. The same branch cannot be checked out in both. |
| Launchers | `launch_gui.vbs` and `launch_gui.ps1` are identical in both checkouts and identical between `81d7789` and main. Main's launcher still fits: pull, activate `.venv`, `uv run python -m pymmcore_gui run --debug`. |
| Siblings | Both `.venv`s are editable installs pointing at the same folders under `C:\Users\opm\pymmcore-gui\`: CRISPy `feat/piezo-led-joystick-on-ui-polish` `deab8fc` (the commit the tests need), ndv `main` `23e24e5`, pymmcore-widgets `feat/stage-set-origin` `6c95e6c`, peach-pit-plugin `fix/link-logging-and-dns-hint` `07c8e8c`; all clean. Moving the icon checkout changes none of them. |
| Environments | The icon's `.venv` has every package the other has, plus `peach_pit_plugin` and `pyserial` (the `plugins` extra). The other has no `peach_pit_plugin`. Neither has the `galvo-calibration` entry point (installed project metadata predates it), so Plugins > Galvo Slice Calibration appears only after a re-sync. |
| Dependencies | `uv.lock` is identical between `81d7789`, `a950c72` and main; `pyproject.toml` differs only by the `pymmcore_gui.plugins` entry point `galvo-calibration`. The opym pin, numpy and zarr do not move. `uv lock --check` on main's `pyproject.toml` and `uv.lock` passes (run on Argus, not on the rig). |
| Backfill | Task `opym-backfill-send` (Ready, no next run, last run 2026-11-08 10:05, result 0) runs `opym-backfill-run.ps1`, which does `Set-Location` to the icon checkout and `uv run --no-sync python -m pymmcore_gui._argus_stream.backfill_send`. Between `81d7789` and main, `_argus_stream` differs only in `_session.py` (the live sender); `backfill_send.py` imports `opym.stream.backfill_client` and lazily `_settings` and `_tunnel`. The move therefore does not change what the backfill needs, but do it while the task is not running (`Get-ScheduledTaskInfo`, last line of `opym-backfill-run.log` is `=== exit`). |
| Settings | One shared file, `%LOCALAPPDATA%\pymmcore-gui\pymmcore-gui\pmm_settings.json` (last written 2026-12-04 16:56). `last_config` is the other checkout's `hardware_profiles\20261118-OPM_EPI.cfg`; that folder's contents equal main's `hardware_profiles` (no diff `a950c72`..main). It has no `spim_timing` block, so OPM runs Legacy timing unless All Rows is set again. |
| Reach GitHub | `git ls-remote origin` from the rig works and shows main at `cd32de2` (the rig's own `origin/main` is stale at `81d7789` until a fetch). |
| Rig tests | Suite run with the repository's own conftest and the other checkout's `.venv` site-packages (the two environments differ only in `peach_pit_plugin` and `pyserial`, which no test imports, so one environment was enough). `a950c72`: 997 passed, 3 failed, 2 skipped. main `cd32de2`: 1565 passed, 18 failed, 8 skipped. Details under "Test evidence". |

## Why the branch is not named `rig`

The fork has the branch `rig/opym-b9189d2` (tip `b927586`, an ancestor of main). Git cannot hold both `rig` and `rig/...`, so a
branch named `rig` cannot be pushed while it exists. The user chose the name `rig-deploy` on 2026-12-05, and that old branch is
left untouched. The `rig-deploy` branch was created at the first deploy on 2026-12-05.

## Deploy (the user says deploy a named commit of main)

Check what the move brings before pushing: `git diff <current rig> <sha> -- uv.lock pyproject.toml`. The lock must hold no
other package change, and numpy and zarr must not move on the rig. A changed lock needs the sync in step 4 on the rig.

1. On Argus, in a clean main checkout: `git fetch origin`, then
   `git push origin <sha>:refs/heads/rig-deploy`. The push is refused unless it is a fast-forward; never add `--force`. **not run.**
2. On the rig, before touching anything (GUI closed, tests and backfill not running):
   - `Get-CimInstance Win32_Process | Where-Object { $_.CommandLine -match "pymmcore_gui|mmgui" } | Select ProcessId,CommandLine`
     shows no GUI (VS Code formatter servers are always there; read the command lines). The GUI owns the hardware.
   - `git -C C:\Users\opm\pymmcore-gui\pymmcore-gui status --short` is empty and the branch is `feat/piezo-camera-only`.
   - `Get-ScheduledTaskInfo -TaskName opym-backfill-send` shows no run in progress. **not run.**
3. First deploy only, in `C:\Users\opm\pymmcore-gui\pymmcore-gui`:
   `git fetch origin`, then `git switch -c rig-deploy --track origin/rig-deploy`. Check `git config branch.rig-deploy.merge` is
   `refs/heads/rig-deploy` (that is what the launcher's bare `git pull --ff-only` follows) and `git log -1 --oneline` is `<sha>`.
   Later deploys need no rig step: the next icon launch pulls. **not run.**
4. Sync the environment in the desktop session (`uv` fails over SSH with "untrusted mount point"):
   `uv sync --frozen --extra plugins` in the icon checkout. Without `--extra plugins`, `uv sync` makes the environment exact and
   removes `peach_pit_plugin` and `pyserial` (inferred from `uv.lock`, not run); the launcher's own `uv run` is expected (inferred from uv's documented behaviour, not run) not to remove
   packages but to reinstall the project, which is what adds the `galvo-calibration` entry point. With an identical lock, the
   expected change is only the reinstalled project (version metadata and the new entry point). **not run.** Check afterwards:
   `.venv\Scripts\python.exe -c "from importlib.metadata import entry_points as e; print([x.name for x in e(group='pymmcore_gui.plugins')])"`
   lists `galvo-calibration`.
5. Start from the icon. **not run.**

Not touched by any step: the other checkout and its `.venv`, the sibling repositories, `pmm_settings.json` (the GUI writes it as
always), the backfill task and its files, the branch `feat/piezo-camera-only`.

## After the switch (the user at the rig)

1. EPI: `docs/epi_mode.md` section "Rig checklist", in order. EPI must behave as it did from the other checkout: same devices,
   same config. Loading a config: File > Load; `last_config` still names the other checkout's copy of
   `20261118-OPM_EPI.cfg`, whose content equals main's. Load the copy under the icon checkout's `hardware_profiles` once so the
   setting no longer depends on the other worktree.
2. OPM smoke: load `20260630-OPM.cfg`, Snap, Live (start, stop), one short two-channel volume. The store holds
   `.galvo_scan.json`, and Argus received the run.
3. Plugins > Galvo Slice Calibration exists (needs step 4 above).
4. peach-pit-plugin is in this environment (it was not in the other one): note whether its panel appears and whether it
   complains without the firmware (it needs PEACH-PIT firmware with remote commands, not on the rig).
5. Set All Rows timing again: open the SPIM Timing panel, Mode "All Rows (delayed laser, matches Live)", tick "Level Trigger
   Overlap", galvo settle 0.25 ms. The last values logged on the rig (2026-11-12) were
   `all_rows (overlap): settle 0.25 + hold 14.25 = 14.5 ms/slice (E 10, readout 4.167 ...)`. Confirm what a run used from its
   log line: `Select-String "$env:LOCALAPPDATA\pymmcore-plus\pymmcore-plus\logs\pymmcore-gui.log" -Pattern "Slice timing:" | Select -Last 1`.
6. Hardware settings: in the GUI console, `31CCA X?` (via `TigerCommHub` `SerialCommand`, then read `SerialResponse`) must show
   `XY:RAo`, and in OPM mode `core.getPixelSizeUm()` must print 0.136; in EPI mode `epi_pixel_size_um()` (import it with
   `from pymmcore_gui.epi._pixel_size import epi_pixel_size_um`) must print 0.065 (see `docs/rig-hardware-settings.md`).
7. Launch results: `<icon checkout>\update.log` (pull results) and `<icon checkout>\logs\info-<stamp>.log`.
8. If anything is worse than before the move: roll back first, then report.

## Rollback

- Back to the old state at once (the GUI closed): `git switch feat/piezo-camera-only` in the icon checkout. The branch and
  `81d7789` are untouched and the launcher's pull is then a no-op. Re-sync with `uv sync --frozen --extra plugins` to drop the
  `galvo-calibration` entry point; if skipped, the plugin loader logs that plugin as failed to load and the app starts. **not run.**
- Without any rig git work: start the other checkout from the command line as before (`cd
  C:\Users\opm\pymmcore-gui\pymmcore-gui-tgled; uv run mmgui`, still `a950c72`). **not run.**
- A rollback that sticks for every launch of the icon: push a NEW commit on `rig-deploy` whose tree is the last good commit's. Rewinding
  `rig-deploy` does not reach the rig: `git pull --ff-only` on a checkout that is ahead of the remote prints "Already up to date"
  (checked in a scratch repository). On Argus:
  `new=$(git commit-tree <good>^{tree} -p origin/rig-deploy -m "rollback rig-deploy to <good>")`, then `git push origin $new:refs/heads/rig-deploy`.
  The commit has the good tree and descends from the tip, so it is a fast-forward (checked in a scratch repository, not on
  the fork). **not run.**

## Test evidence (rig Micro-Manager, 2026-12-05)

How: `git archive` of `src`, `tests`, `pyproject.toml`, `hardware_profiles`, `scripts` for each commit (about 0.7 and 0.9 MB) copied
to a temporary folder on the rig, run with the real CPython 3.13 and the other checkout's `.venv\Lib\site-packages`, one
process per test file with a 300 s limit, `-rA`. The repository's own `tests/conftest.py` was used (it loads `test_config.cfg`
with the demo devices; Micro-Manager `2.0.3_20260708` from `%LOCALAPPDATA%\pymmcore-plus`). The conftest isolates the settings
object but not the settings file or the log file, so the run pointed `pymmcore_gui._settings.SETTINGS_FILE_NAME` and
`USER_DATA_DIR` and `Path.home()` at a temporary folder and set `PYTEST_RUNNING=1` and `PYMM_LOG_FILE=none`; the rig's settings
file and logs kept their 2026-12-04 timestamps. The temporary folder was deleted; both checkouts stayed clean.

| | `a950c72` (what the rig runs) | main `cd32de2` |
|---|---|---|
| passed / failed / skipped | 997 / 3 / 2 | 1565 / 18 / 8 |
| files not run to a result | `test_spot_focus_widget` timed out; `test_bundle` has no tests without a built app | same |
| tests that pass on `a950c72` and not on main | none (`compare_suite.py`) | |

Failures on main, classified (all 18):

- 2 `test_mda_dock_retention` (`test_closing_*`): fail on `a950c72` too, a different subset each run (reruns: main 1 and 3
  failures, `a950c72` 2 and 2). Flaky, not a regression.
- 10 tests that list `tmp_path` and expect only the file they wrote (`test_galvo_calibration_acceptance` 2,
  `test_galvo_calibration_storage` 4, `test_settings_persistence` 4): the failure is always `['icons', ...] == [...]`. The
  conftest fixture `_mock_pyconify` writes `tmp_path/icons` into every test, so these fail with the repository's conftest on
  any machine. Argus never saw them because its shim drops the conftest. A test defect; the code under test ran first.
- 4 `test_slice_calibration::test_the_guard_catches_a_reintroduced_fallback`: `KeyError: 'asi_z_stack/engine.py'`; the test
  builds its keys with `str(path.relative_to(...))`, which uses backslashes on Windows. A test defect.
- 1 `test_run_errors_visible::test_exception_log_widget_lists_records`: after typing `e2` into the search box the list still
  has 3 rows instead of 1. Fails 4 of 4 runs (also alone, also with a different folder name), passes in a debugging copy of the test with a `print` of the log
  inserted before the search (copy and output not kept; suggests timing). Not explained; the widget is the Exception Log of PR #79. Needs a look before
  the deploy, though it does not touch acquisition.
- 1 `test_galvo_calibration_plugin::test_importing_the_plugin_does_not_import_the_panel`: the test spawns a child Python that
  could not import `pymmcore_gui` under this runner; passes when the child gets the same paths. Runner artifact, not a failure.
- Skipped on main: `test_galvo_calibration_plugin` (1) "the environment was not re-synced since the entry point was added"
  (the expected re-sync case), `test_settings_persistence` (4, POSIX only), `test_acquisition_record` (1, the temporary copy is
  not a git checkout), plus the two skips shared with `a950c72`.

Not covered: hardware (none was opened) and the GUI itself. `test_spot_focus_widget` never finishes on the rig, on either commit
(300 s limit; rerun with `-v` and 150 s, logs in the run's findings folder): it spawns a worker (which prints "Discovering USB Devices"; the tests use a fake
camera source) and hangs partway. With `-v`, both commits show the same first failures
(`test_preview_error_appears_after_calibrate`, `test_calibrate_gives_a_two_line_label_for_the_one_edge[1.0]`), 13 passes, and
then stall; `a950c72` got as far as `test_rig_shaped_single_edge_calibration_locks_at_negative_p` with 4 failures. So the file
cannot be compared test by test, and no failure seen in it is specific to main. Orphaned spawned workers of the timed-out runs were
stopped by process id.
