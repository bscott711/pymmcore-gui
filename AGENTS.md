# pymmcore-gui (OPM rig fork)

A Qt application for microscope control, built on `pymmcore-plus` (Micro-Manager core bindings), `pymmcore-widgets`,
`ndv` (image viewing) and `useq-schema` (acquisition sequences). This repo is `bscott711/pymmcore-gui`, a fork of
`pymmcore-plus/pymmcore-gui` at upstream `3e40fed` (2026-04-07, never merged again), and it runs the oblique plane
light-sheet rig (Windows PC `EEP230-OPM`) unattended for hours. PRs go into the FORK's main
(`gh pr create --repo bscott711/pymmcore-gui --base main`), never upstream. If a change does not need application-wide
awareness, consider the lower-level library instead (the user's forks only). Review and plan:
[docs/review/2026-12-review.md](docs/review/2026-12-review.md), [docs/ROADMAP.md](docs/ROADMAP.md).

## Layout

- `src/pymmcore_gui/asi_z_stack/`: the OPM engine `ASISPIMEngine` (`engine.py`), Tiger and PLogic commands
  (`asi_controller.py`), the slice timing model (`spim_timing.py`), galvo scan and live offset, `common.py`
  (`HardwareConstants`), bench tools (`diagnostics.py` and others, run from the GUI console). The galvo slice slope is
  the setting `Settings.galvo.slice_calibration` (value and provenance; 100 um/deg, measured on the rig on 2026-12-09 and matching an earlier measurement),
  read through `slice_calibration.py` (`slice_slope_um_per_deg`, `effective_slope`) at each use, never a code constant.
- Camera workers (also in `asi_z_stack/`): each camera lives in its own process (`camera_worker.py`), driven over pipes
  by `worker_pool.py` and owned by `camera_worker_service.py`; `camera_handoff.py` moves the cameras out of the main core.
- Writers: `_async_writer.py` (background writer, bounded backlog; writes each store's `.galvo_scan.json` once at
  sequence start, and `.run_status.json` for a store that got no frames), `_multi_camera_handler.py`,
  `_spectral_channel_handler.py` (one store per spectral region), `_vendored/mda_handlers/` (copy of the pymmcore-plus
  0.18.1 writers with two changes, FORK-08).
- `_argus_stream/`: live stream to Argus and the backfill wrapper `backfill_send.py` (contracts from opym, below).
- `_settings.py` (all persisted settings), `_plugins.py` (`pymmcore_gui.plugins` entry points), `_main_window.py`,
  `_ndv_viewers.py`, `widgets/`. `galvo_calibration/` (the calibration plugin) arrives with Part A's second PR, not
  merged yet (Part A in the roadmap; its first PR, #69, added the slope setting and `.galvo_scan.json`).
- Siblings, editable path sources in `pyproject.toml`: `../CRISPy` (the tests need branch
  `feat/piezo-led-joystick-on-ui-polish` at `deab8fc`; on CRISPy main 64 tests fail and one module fails to collect),
  `../ndv`, `../pymmcore-widgets`, and `../peach-pit-plugin` for the `plugins` extra. No file pins their SHAs (TEST-03).
- Work in a worktree, `~/projects/.worktrees/pymmcore-gui/<topic>`, with symlinks `CRISPy`, `ndv`, `pymmcore-widgets`,
  `peach-pit-plugin` beside it pointing at `~/projects/science/<name>` so `../X` resolves. Do not `uv run` in the main
  checkout `~/projects/science/pymmcore-gui` (its `.venv` was stale on 2026-12-04, without opym).

## Run

- Install `uv sync`; run `uv run mmgui` (the same as `uv run mmgui run`; `-c <cfg>` works on both). The options
  `--demo-config`, `--no-telemetry` and `--debug` need the subcommand spelled out: `uv run mmgui run --debug`. Settings:
  `uv run mmgui settings --edit|--reveal|--reset`.
- The rig: desktop shortcut, `launch_gui.vbs` (hidden), `launch_gui.ps1`: `git pull --ff-only` of the checked-out branch,
  activate `.venv`, `uv run --extra plugins python -m pymmcore_gui run --debug` (the extra keeps peach-pit-plugin installed; a plain `uv sync` removes it until the next launch); a nonzero exit shows a message box.
- Settings file: `%LOCALAPPDATA%\pymmcore-gui\pymmcore-gui\pmm_settings.json` (Linux `~/.local/share/pymmcore-gui/`),
  env `PMM_*` overrides. Rig logs: `<checkout>\update.log` (pull results), `<checkout>\logs\info-<stamp>.log` (stderr per
  launch, pruned at 30 days), and `pymmcore-gui.log` beside the per-pid pymmcore-plus and worker logs in
  `%LOCALAPPDATA%\pymmcore-plus\pymmcore-plus\logs\` (per-pid files are never pruned).

## Test

- `uv run pytest` works everywhere. `tests/conftest.py` detects Micro-Manager (`find_micromanager()`): tests that need the
  real core skip without it (marker `requires_mm`, or the `mmcore` fixture, which skips); tests that render with pygfx
  skip without a wgpu device (`requires_gpu`). `PMM_REQUIRE_MM=1` (set in CI) turns a missing Micro-Manager into an
  error, so a broken install cannot hide as skips. A dev PC with the demo adapters runs everything. Not in the rig's
  checkout: see the rig procedure below.
- CI (`.github/workflows/gate.yml`, jobs `test` on ubuntu and windows with Python 3.13, and `lint`: ruff format and check):
  checks CRISPy, ndv and pymmcore-widgets out beside the repo at the SHAs in `.github/siblings.txt` (what the rig runs;
  bump them there), `uv sync --frozen` without the `plugins` extra (the private `peach-pit-plugin` is not needed), installs
  the MM test adapters, runs `uv run pytest`. Run `uvx ruff@0.12.0 format --check . && uvx ruff@0.12.0 check .` before pushing.
- On Argus (no Micro-Manager, no GPU): from a worktree after `uv sync --frozen`, put a CRISPy checkout at the SHA in
  `.github/siblings.txt` first on `PYTHONPATH` (`git -C ~/projects/science/CRISPy worktree add --detach /tmp/crispy-pin <sha>`,
  then `PYTHONPATH=/tmp/crispy-pin/src QT_QPA_PLATFORM=offscreen .venv/bin/python -m pytest -q -p no:cacheprovider tests`;
  CRISPy main fails 64 tests). Most tests run, the ones needing the core or a GPU skip.
- Lint gate (CI): `ruff format --check` and `ruff check`, both clean. mypy (276 at 2026-12-04), pyright (491) and typos are
  not gated yet.
- On the rig, never run tests in its checkout. Per `~/projects/science/CLAUDE.md` "Rig PC": `tar` the tree, `scp -P 2222`
  it to `C:\Users\opm\tmp\<name>`, run the uv-managed CPython 3.13 with a small runner that adds the checkout's
  `.venv\Lib\site-packages`, puts `<name>\src` first and calls `pytest.main` with the repo conftest; delete it after.
- Never run tests or `uv run` in a production checkout of opym or bioimaging.

## Deploy (rig facts read 2026-12-09)

- The desktop icon runs the checkout `C:\Users\opm\pymmcore-gui\pymmcore-gui`, which follows the branch `rig-deploy` since
  2026-12-05 (main plus work the rig needs first, e.g. the Oxxius lasers). Plan, status, rollback: [docs/rig-deploy.md](docs/rig-deploy.md).
- A merged PR is not a deploy, and nothing reaches the rig until the user says so. The launcher pulls `rig-deploy` at every
  launch, so whoever pushes to it deploys at the next launch (RIG-01). Never push to `rig-deploy`, never tag, never pull or
  switch the rig's checkout without the user's word.
- Rollback: `git reset --hard <good>` on the rig is undone by the next launch's pull. What sticks is a revert pushed to
  the rig's GitHub branch, or on the rig `git switch --detach <tag>` (the pull then fails, is logged, and the pinned
  commit launches); siblings are rolled back by neither (RIG-02). Pull failures show only in `update.log` (RIG-03), and
  `uv run` at launch syncs and may re-lock (RIG-04).
- opym pin bump: deploy Argus first, then `uv sync` on the PC before the next scheduled backfill. The scheduled backfill
  (Task Scheduler wrapper `opym-backfill-run.ps1` with `C:\Users\opm\opym-backfill-args.txt`, in no repo) runs
  `uv run --no-sync python -m pymmcore_gui._argus_stream.backfill_send`; never the bare `opym-backfill-send`.
- X710 NIC: only forced 1 Gbps passed the soaks; no bulk send at another link speed without a soak. Nothing in code caps
  the rate (`--max-mbps` defaults to none, 4 links), so this rule is the only protection (STR-09).
- Reach the rig with `ssh -p 2222 opm@127.0.0.1` (PowerShell shell; checkout `C:\Users\opm\pymmcore-gui\pymmcore-gui`).
  Check the branch and `Get-Process python` first; the GUI owns the hardware. The rig clock is 1 h behind Argus.

## Argus stream contracts come from opym

`src/pymmcore_gui/_argus_stream/` imports the wire protocol, the backfill wire
format and the backfill sender from `opym` (`opym.stream.protocol`, `.bfill`,
`.bfill_run`, `.backfill_client`), pinned by SHA in `pyproject.toml`. Do not
copy them back here; change them in the opym repo and bump the pin (`rev`, then
`uv lock`; the lock diff must hold no other package, and numpy/zarr must not
move on the rig). The dependency is plain `opym`, not `opym[stream]`, whose
`zarr>=2.18.7` would move the rig's 2.18.3. The rig's scheduled backfill runs
`python -m pymmcore_gui._argus_stream.backfill_send` with `--no-sync`: keep that
module and its `main`.

## Gotchas

- Stop rule: a change that alters what the rig does during an acquisition in a way the user would see (timing, light
  dose, file layout, default settings) needs the user's word. Warnings, failure-path hardening, additive metadata, tests
  and docs do not.
- Cameras live in worker processes, not in the main core; Snap, Live and the MDA go through `CameraWorkerService`.
  If the worker spawn fails at startup the cameras fall back to the main process with no notice (GUI-06).
- Lasers are routed by PLogic BNC cells (`set_laser_outputs`, two steps: `M E=` then `CCA`); Tiger replies are not
  checked (ACQ-07). Live leaves its laser on if it stops by itself (ACQ-02); Snap during a run writes the run's laser
  (GUI-01).
- Legacy timing (the default) programs the card once from the first channel's exposure (TIM-01); All Rows re-times per
  volume. The 561 line is shutter-gated and held on through the volume, so its dose differs from the pulsed lines.
- A channel with "Z stack" unchecked is never acquired (ACQ-03). A teardown step that raises ends the run with no
  `sequenceFinished` and skips the laser safety net (ACQ-01). The store does not record slice timing or readout (REC-02).
- `pmm_settings.json` is one per-user file shared by every install, written non-atomically (SET-01, SET-06).
- `PYMM_SIGNALS_BACKEND=qt` (`__init__.py`): slots of plain objects run on the thread that connected them, the GUI thread.
- `fix_preview.py` at the root must not be run (it reverts the #21 live-view fix, RIG-09).
- Channel 2 is magenta everywhere, never red-green. Datasets under `/mmfs1` and `/mmfs2` are never deleted or rewritten.
- EPI mode (`feat/epi-mode-toggle`, a950c72) is merged into main through `feat/epi-mode-integration` and lives in
  `src/pymmcore_gui/epi/`; the rig runs it from `rig-deploy` since 2026-12-05. The EPI findings (ids EPI-)
  follow in a separate change.
- EPI strobe (`epi/_strobe.py`, off by default, [docs/epi_mode.md](docs/epi_mode.md#stroboscopic-illumination-strobe)): setting
  `epi.strobe.wiring`, default `direct`: Orca TIMING 1 (programmable output) -> TGLED TTL IN, the Orca's `OUTPUT TRIGGER DELAY` and
  `PERIOD` time the pulse (`TTL X=22`, firmware 3.30+; the rig's TGLED is 3.41) and no PLogic command is ever sent. `plogic` keeps
  the old route (Orca -> PLogic BNC2 -> cells 6 and 7 -> BNC4 -> TTL IN), which needs two free PLogic BNCs (none free on the rig). The 2026-11-18 rule "never write
  Orca trigger properties" is lifted for the `OUTPUT TRIGGER ...` properties only (user, 2026-12-09); `TriggerMode` stays untouched.
  It must restore on every exit path (percent 0, then `TTL X=0`, Orca output, PLogic when used) and never touch OPM's cells 9-12 or BNCs 1, 3, 5-8.
- Pixel size differs per mode: OPM (Kinetix) 0.136 um is a cfg preset (`Pixel_OPM_136nm`) bound to a Tiger pre-init value; EPI
  (Orca) 0.065 um is the setting `epi.camera.pixel_size_um`, read through `epi_pixel_size_um()`. The XY card's lead screw pitch
  (`31CCA X?` must read `XY:RAo`) lives on the controller; the app writes neither. See [docs/rig-hardware-settings.md](docs/rig-hardware-settings.md).
- No time or effort estimates in plans or docs.

## Conventions & Project Principles

- Use `uv` for everything.
- CI (workflow "Gate", `gate.yml`: `test` on ubuntu and windows, `lint`) installs the siblings at `.github/siblings.txt` and is the gate
  for PRs; see "Test". `bundle.yml` is manual only. Keep new tests runnable without Micro-Manager, or mark them
  `requires_mm` / `requires_gpu`.
- Resist using `setStyleSheet`.  Theming will be done application-wide.
- All qt library objects should be imported from `pymmcore_gui._qt` (our custom
  wrapper around PyQt/PySide).

## Git Workflow

- Use conventional commits: `feat:`, `fix:`, `docs:`, `refactor:`, `test:`
