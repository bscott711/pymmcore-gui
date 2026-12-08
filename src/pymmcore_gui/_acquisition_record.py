"""Build the ``<store>/.acquisition.json`` record written once at the start of a run.

The file answers "with which timing, readout, settle, versions, config and
settings was this dataset acquired". It is built in two halves:

* :func:`build_engine_record` runs at the end of an ASI engine's
  ``setup_sequence`` and rides in ``summary["extra"]["acquisition"]``. It holds
  what only the engine knows (the slice timing it planned, its readout and the
  readout's source, hardware constants, settings, versions, the pixel size).
* :func:`build_start_text` runs in :class:`~pymmcore_gui._async_writer.AsyncWriter`
  at ``sequenceStarted`` and adds the time anchors, the summary metadata, the
  original sequence and, for a spectral store, its crop rectangle. It returns the
  file's text.

Every part is built on its own and guarded: a part that cannot be built is left
out and named in the file's ``errors`` list, the rest is still written. Nothing
here touches a device: every value comes from Python state, the summary metadata
(device values are the core's cached ones), the settings and the installed
packages. The only I/O is reading the loaded ``.cfg`` file once for its hash.

Keys of the file (``"schema": 1``; a key is absent when its part was left out):

- ``errors`` (list of str): the parts that could not be built.
- ``engine``: engine class, device labels, slices per volume, setup exposure.
- ``timing``: the slice timing as planned at setup. ``mode``, ``readout_ms`` and
  ``readout_source`` (``override``, ``camera_reported`` or ``fallback``),
  ``settings`` (the timing settings used), ``applied_at_setup`` (the timing
  model applied at setup; the values actually sent are in ``programmed``) and
  ``channels``: per sequence channel the timing (every field of ``SliceTiming``,
  ``slice_period_ms``, ``volume_ms``), whether the laser is held on, the
  ``held_on_wavelengths`` and ``pulsed_wavelengths`` of the channel's preset, and
  ``laser_on_ms_per_plane`` (for the held-on lines; pulsed lines get
  ``laser_pulse_ms``) with ``laser_on_vs_pulsed``. Legacy never refits: every
  channel entry is the timing model for the first channel's exposure, which is
  the exposure the hardware got, with ``requested_exposure_ms``,
  ``exposure_differs_from_request`` and ``exposure_note`` for what the channel
  asked for; ``programmed`` lists the values sent (PLogic pulse, card durations,
  card settle) and the light dose of a Legacy entry is worked out from them, not
  from the model's rounded fields. All Rows refits
  per volume and channel and after the cameras arm, so its entries are a
  prediction at setup, not a log of every volume.
- ``galvo_card_cached``: the cached ``FilterFreq*`` values of the galvo card, if
  the summary has them (a cached value, not a device read).
- ``software``: versions of pymmcore-gui, opym (with its pinned commit),
  pymmcore-plus, useq-schema and CRISPy, and the Python version. A version is
  install-time metadata: ``editable``, ``source_dir`` and, for an editable
  install, ``checkout_commit`` (HEAD read from ``.git``) say which checkout the
  code came from; ``version_note`` marks an editable install's version string
  that has no commit behind it.
- ``hardware``: the loaded cfg path, sha256 and mtime (of the file at setup), and
  ``HardwareConstants`` without its unused ``cfg_path`` default.
- ``settings``: the settings sections as the app holds them.
- ``pixel_size``: the pixel size in the summary metadata and where it came from.
- ``started``: wall-clock UTC ISO time, ``time.time()``, ``time.monotonic()`` and
  ``time.perf_counter()`` taken when this store's ``sequenceStarted`` ran
  (``taken`` says where; it is not the runner's t0).
- ``sequence``: the original ``useq.MDASequence`` as JSON.
- ``spectral``: for a spectral crop store, the store's channel and every ready
  channel's name, camera, laser preset and rect.
- ``summary``: the summary metadata the engine built, without ``mda_sequence``
  (see ``sequence``) and ``extra.acquisition`` (this record).
"""

from __future__ import annotations

import dataclasses
import functools
import hashlib
import importlib.metadata
import json
import logging
import math
import re
import sys
import time
from collections.abc import Mapping
from datetime import datetime, timezone
from pathlib import Path
from typing import TYPE_CHECKING, Any
from urllib.parse import urlparse
from urllib.request import url2pathname

from pymmcore_plus.metadata.serialize import to_builtins

from pymmcore_gui.asi_z_stack.spim_timing import LEGACY_SETTLE_MS

if TYPE_CHECKING:
    from collections.abc import Callable

    import useq

logger = logging.getLogger(__name__)

# Sidecar holding the record of how the run was acquired. Written once at
# sequence start, never rewritten (see ``AsyncWriter._write_acquisition_sidecar``).
ACQUISITION_NAME = ".acquisition.json"

SCHEMA = 1

# Packages whose installed version goes into ``software``.
_PACKAGES = ("pymmcore-gui", "opym", "pymmcore-plus", "useq-schema", "CRISPy")

# Settings sections stored in ``settings`` (as ``SettingsV1`` attribute names).
_SETTINGS_SECTIONS = (
    "spim_timing",
    "galvo",
    "spectral",
    "mda_writer",
    "focus",
    "argus_stream",
)

_MISSING = object()


def _finite(value: Any) -> Any:
    """Return *value* with every non-finite float replaced by None (strict JSON)."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {str(k): _finite(v) for k, v in value.items()}
    if isinstance(value, list | tuple):
        return [_finite(v) for v in value]
    return value


def json_safe(value: Any) -> Any:
    """Return *value* as plain JSON types; raise if it cannot be converted."""
    safe = _finite(to_builtins(value))
    json.dumps(safe, allow_nan=False)  # raises for anything left that is not JSON
    return safe


def _guarded(errors: list[str], name: str, build: Callable[[], Any]) -> Any:
    """Run *build*; on failure note it in *errors*, warn, and return ``_MISSING``."""
    try:
        return json_safe(build())
    except Exception as exc:
        errors.append(f"{name}: {exc!r}")
        logger.warning(
            "acquisition record: part %r left out (%r)", name, exc, exc_info=True
        )
        return _MISSING


def _add(
    record: dict[str, Any],
    errors: list[str],
    name: str,
    build: Callable[[], Any],
) -> None:
    """Set ``record[name]`` to the guarded result of *build*; skip None / failure."""
    value = _guarded(errors, name, build)
    if value is not _MISSING and value is not None:
        record[name] = value


# ----------------------------------------------------------------------
# engine half
# ----------------------------------------------------------------------


def _laser_lines(engine: Any, config: str) -> tuple[list[str], list[str]]:
    """The (held-on, pulsed) wavelengths a channel on laser preset *config* drives.

    The same rule as the engine's ``_shutter_gated_bncs`` (a shutter-gated
    wavelength among the lasers the preset drives is held on for the volume; the
    others keep per-frame blanking), worked out from the hardware constants
    only, so no device or core is read. A preset that drives no known laser gives
    two empty lists.
    """
    hw = engine.hw
    if config == hw.all_lasers_preset:
        active = set(hw.laser_bnc_addr)
    elif config in hw.laser_bnc_addr:
        active = {config}
    else:
        return [], []
    held = (
        active & set(hw.shutter_gated_wavelengths)
        if hw.laser_open_full_stack
        else set()
    )
    return sorted(held), sorted(active - held)


def _channel_timing(engine: Any, channel: Any) -> dict[str, Any]:
    """The slice timing one sequence channel runs with, with its light time.

    All Rows refits per volume, so each channel gets its own planned timing (a
    prediction). Legacy never reprograms the hardware after setup: every channel
    runs with the first channel's exposure, so every entry is computed from the
    exposure that was programmed and what the channel asked for is kept as
    ``requested_exposure_ms``.
    """
    legacy = engine._timing_cfg.mode == "legacy"
    requested = float(channel.exposure) if channel.exposure else None
    if legacy:
        applied = getattr(engine, "_applied_timing", None)
        exposure = (
            float(applied.exposure_ms) if applied is not None else engine._exposure_ms
        )
    else:
        exposure = requested if requested is not None else engine._exposure_ms
    held_lines, pulsed_lines = _laser_lines(engine, channel.config)
    held_on = bool(held_lines)
    timing = engine._timing_for(exposure, held_on)
    n_slices = engine._num_slices
    entry: dict[str, Any] = {
        "config": channel.config,
        "group": channel.group,
        **dataclasses.asdict(timing),
        "slice_period_ms": timing.slice_period_ms,
        "volume_ms": timing.volume_ms(n_slices),
        "text": timing.describe(n_slices),
        "held_on_wavelengths": held_lines,
        "pulsed_wavelengths": pulsed_lines,
    }
    # Laser light the sample sees per plane: a pulsed laser is on for its pulse;
    # a held-on laser is on for the whole slice period. Excludes the
    # ``shutter_open_settle_ms`` opening lead per volume (see ``hardware``).
    pulse_ms = timing.laser_pulse_ms
    period_ms = timing.slice_period_ms
    if legacy:
        entry["requested_exposure_ms"] = requested
        entry["exposure_differs_from_request"] = (
            requested is not None and requested != exposure
        )
        entry["exposure_note"] = (
            "Legacy programs the first channel's exposure for the whole run. The "
            "timing fields in this entry are the timing model for that exposure, "
            "not for the exposure this channel asked for; the values sent are in "
            "timing.programmed."
        )
        # The dose follows the values sent, not the model's rounded fields: the
        # PLogic pulse is truncated to its clock, the card's period is its
        # settle plus the exposure (the sum the engine logs at setup).
        pulse_ms = int(exposure * engine.hw.pulses_per_ms) / engine.hw.pulses_per_ms
        period_ms = LEGACY_SETTLE_MS + exposure
    on_ms = period_ms if held_on else pulse_ms
    entry["laser_on_ms_per_plane"] = on_ms
    entry["laser_on_vs_pulsed"] = on_ms / pulse_ms if pulse_ms > 0 else None
    if held_lines and pulsed_lines:
        entry["laser_on_note"] = (
            "laser_on_ms_per_plane is for the held-on lines "
            f"({', '.join(held_lines)}); the pulsed lines "
            f"({', '.join(pulsed_lines)}) are on for the laser pulse "
            "(laser_pulse_ms; in Legacy programmed.plogic_laser_pulse_ms) per "
            "plane."
        )
    return entry


def _legacy_programmed(engine: Any, applied: Any) -> dict[str, Any]:
    """The values Legacy setup sends to the hardware, worked out without a device.

    PLogic gets ``int(E * pulses_per_ms)`` clock cycles for the camera and the
    laser pulse (truncated, ``configure_plogic_for_dual_nrt_pulses``); the card
    gets ``E`` as its laser and camera duration and the proven settle.
    """
    hw = engine.hw
    exposure = (
        float(applied.exposure_ms) if applied is not None else engine._exposure_ms
    )
    plogic_pulse = int(exposure * hw.pulses_per_ms) / hw.pulses_per_ms
    return {
        "exposure_ms": exposure,
        "plogic_camera_pulse_ms": plogic_pulse,
        "plogic_laser_pulse_ms": plogic_pulse,
        "card_laser_duration_ms": exposure,
        "card_camera_duration_ms": exposure,
        "card_settle_ms": LEGACY_SETTLE_MS,
        "card_delay_before_side_ms": hw.delay_before_side_ms,
        "note": (
            "What Legacy setup sends: PLogic cycles truncated to the clock, the "
            "card's durations equal to the exposure. Not read back from the "
            "device."
        ),
    }


def _timing_part(engine: Any, sequence: useq.MDASequence) -> dict[str, Any] | None:
    cfg = getattr(engine, "_timing_cfg", None)
    if cfg is None:  # an engine without the slice-timing model (stationary)
        return None
    applied = getattr(engine, "_applied_timing", None)
    n_slices = engine._num_slices
    if cfg.mode == "legacy":
        note = (
            "Legacy programs PLogic and the card once at setup from the first "
            "channel's exposure and never refits, so every channel entry shows "
            "that timing; 'programmed' lists the values sent. The timing fields "
            "are the timing model, not a readback."
        )
    else:
        note = (
            "A prediction made at setup from the readout above. All Rows refits "
            "per volume and channel, and after the cameras arm if they report "
            "another readout. A channel without an exposure is shown with the "
            "setup exposure; the engine uses the previous volume's. Whether a "
            "laser is held on is derived here from the channel's preset; the "
            "engine reads the current preset of the laser config group."
        )
    part: dict[str, Any] = {
        "mode": cfg.mode,
        "readout_ms": engine._readout_ms,
        "readout_source": engine._readout_source,
        "settings": cfg.model_dump(mode="json"),
        "applied_at_setup": None if applied is None else dataclasses.asdict(applied),
        "applied_at_setup_text": (
            None if applied is None else applied.describe(n_slices)
        ),
        "num_slices": n_slices,
        "shutter_open_settle_ms": engine.hw.shutter_open_settle_ms,
        "channels": [_channel_timing(engine, ch) for ch in sequence.channels],
        "note": note,
    }
    if cfg.mode == "legacy":
        part["programmed"] = _legacy_programmed(engine, applied)
    return part


def _engine_part(engine: Any) -> dict[str, Any]:
    hw = engine.hw
    return {
        "class": type(engine).__name__,
        "galvo_label": hw.galvo_a_label,
        "piezo_label": hw.piezo_a_label,
        "num_slices": engine._num_slices,
        "exposure_ms": engine._exposure_ms,
    }


def _filter_freq_part(engine: Any, summary: Mapping[str, Any]) -> dict[str, Any] | None:
    """Cached ``FilterFreq*`` values of the galvo card from the summary, if any."""
    label = engine.hw.galvo_a_label
    for device in summary.get("devices", ()):
        if device.get("label") != label:
            continue
        values = {
            p["name"]: p.get("value")
            for p in device.get("properties", ())
            if str(p.get("name", "")).startswith("FilterFreq")
        }
        if values:
            return {
                "device": label,
                "values": values,
                "source": "summary metadata (cached value, not a device read)",
            }
    return None


_SHA_RE = re.compile(r"[0-9a-f]{40}|[0-9a-f]{64}")


def _read_text(path: Path) -> str:
    return path.read_text(encoding="utf-8").strip()


def _checkout_commit(source: Path) -> str | None:
    """The commit a git checkout's HEAD points at, read from ``.git`` (no subprocess).

    Handles a plain ``.git`` directory and a worktree (a ``.git`` file with
    ``gitdir:``), follows a symbolic HEAD to its ref file or ``packed-refs``.
    Returns None when anything is missing or unreadable.
    """
    try:
        git = source / ".git"
        gitdir = git
        if git.is_file():
            target = _read_text(git)
            if not target.startswith("gitdir:"):
                return None
            gitdir = (source / target.removeprefix("gitdir:").strip()).resolve()
        common = gitdir
        if (gitdir / "commondir").is_file():
            common = (gitdir / _read_text(gitdir / "commondir")).resolve()
        head = _read_text(gitdir / "HEAD")
        if not head.startswith("ref:"):
            return head if _SHA_RE.fullmatch(head) else None
        ref = head.removeprefix("ref:").strip()
        for base in (gitdir, common):
            ref_file = base / ref
            if ref_file.is_file():
                sha = _read_text(ref_file)
                return sha if _SHA_RE.fullmatch(sha) else None
        packed = common / "packed-refs"
        if packed.is_file():
            for line in packed.read_text(encoding="utf-8").splitlines():
                if line.startswith(("#", "^")):
                    continue
                sha, _, name = line.partition(" ")
                if name.strip() == ref and _SHA_RE.fullmatch(sha):
                    return sha
    except (OSError, ValueError):
        return None
    return None


def _package_entry(dist: Any) -> dict[str, Any]:
    """The ``software`` entry of one installed distribution."""
    entry: dict[str, Any] = {"version": dist.version}
    direct: Any = None
    try:
        direct = json.loads(dist.read_text("direct_url.json") or "null")
    except Exception:
        pass
    direct = direct if isinstance(direct, dict) else {}
    commit = (direct.get("vcs_info") or {}).get("commit_id")
    if commit:
        entry["commit"] = commit
    editable = bool((direct.get("dir_info") or {}).get("editable"))
    entry["editable"] = editable
    if editable:
        url = str(direct.get("url") or "")
        if url.startswith("file://"):
            source = Path(url2pathname(urlparse(url).path))
            entry["source_dir"] = str(source)
            checkout = _checkout_commit(source)
            if checkout:
                entry["checkout_commit"] = checkout
                entry["checkout_commit_note"] = (
                    "HEAD of the source directory when the first record of this "
                    "process was built; not the version string's commit. "
                    "Uncommitted edits, and a checkout changed after the process "
                    "started, are not detected."
                )
    if editable and not commit:
        entry["version_note"] = (
            "The version string is install-time metadata (for an editable "
            "install, stamped when it was last built), not the checked-out code."
        )
    return entry


@functools.cache
def _software() -> dict[str, Any]:
    versions: dict[str, Any] = {}
    for name in _PACKAGES:
        try:
            dist = importlib.metadata.distribution(name)
        except importlib.metadata.PackageNotFoundError:
            continue
        try:
            versions[name] = _package_entry(dist)
        except Exception as exc:  # one odd package must not drop every version
            versions[name] = {"version": dist.version, "entry_error": repr(exc)}
    versions["python"] = {"version": sys.version.split()[0]}
    return versions


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _hardware_part(engine: Any, summary: Mapping[str, Any]) -> dict[str, Any]:
    # ``HardwareConstants.cfg_path`` is a dataclass default only the standalone
    # ``asi_z_stack`` entry point uses, never the GUI: leave it out so it cannot
    # be read as the loaded config (that is ``cfg_path`` below).
    constants = dataclasses.asdict(engine.hw)
    constants.pop("cfg_path", None)
    out: dict[str, Any] = {"constants": constants}
    cfg = (summary.get("system_info") or {}).get("system_configuration_file")
    if cfg:
        out["cfg_path"] = str(cfg)
        out["cfg_name"] = Path(str(cfg)).name
        try:
            out["cfg_sha256"] = _sha256(Path(str(cfg)))
        except OSError as exc:
            out["cfg_sha256"] = None
            out["cfg_sha256_error"] = repr(exc)
        try:
            mtime = Path(str(cfg)).stat().st_mtime
            out["cfg_mtime_utc"] = datetime.fromtimestamp(
                mtime, timezone.utc
            ).isoformat(timespec="seconds")
        except OSError:
            pass
        out["cfg_note"] = (
            "cfg_sha256 and cfg_mtime_utc describe the file as it was when this "
            "record was built at setup, not when Micro-Manager loaded it."
        )
    return out


def _settings_part() -> dict[str, Any]:
    from pymmcore_gui._settings import SettingsV1

    settings = SettingsV1.instance()
    return {
        name: getattr(settings, name).model_dump(mode="json")
        for name in _SETTINGS_SECTIONS
    }


def _pixel_size_part(summary: Mapping[str, Any]) -> dict[str, Any]:
    """The pixel size the run's consumers see, and where it comes from.

    OPM: the Argus session handshake sends ``xy_pixel_size`` from the first entry of
    the summary's ``image_infos`` (falling back to the core's pixel size); frames
    carry the core's ``getPixelSizeUm`` taken at the worker handoff (the cfg's
    0.136). 0.0 means no pixel-size configuration is active in Micro-Manager. EPI:
    the Orca's pixel size is the setting ``epi.camera.pixel_size_um`` (the main core
    holds the OPM value), which is what EPI frames carry.
    """
    from pymmcore_gui.epi._mode import ScopeMode, current_mode
    from pymmcore_gui.epi._pixel_size import epi_pixel_size_um

    infos = list(summary.get("image_infos") or ())
    values = [i.get("pixel_size_um") for i in infos]
    configs = [c.get("name") for c in (summary.get("pixel_size_configs") or ())]
    if current_mode() is ScopeMode.EPI:
        return {
            "value_um": epi_pixel_size_um(),
            "image_infos_um": values,
            "source": "setting epi.camera.pixel_size_um (the Orca's pixel size; the "
            "main core's pixel-size preset is the OPM Kinetix value). EPI runs are "
            "not streamed to Argus.",
            "pixel_size_configs": configs,
        }
    return {
        "value_um": values[0] if values else None,
        "image_infos_um": values,
        "source": "summary metadata image_infos[0].pixel_size_um "
        "(the value the Argus handshake sends as xy_pixel_size). Argus ignores "
        "the handshake value and processes with a fixed 0.136 um pixel size, so "
        "this value is not what its processing used.",
        "pixel_size_configs": configs,
    }


def build_engine_record(
    engine: Any, sequence: useq.MDASequence, summary: Mapping[str, Any]
) -> dict[str, Any]:
    """Build the engine half of the record (see the module docstring); never raises.

    Called at the end of ``setup_sequence``, after the timing has been applied.
    Reads no device: *summary* carries the core's cached device values.
    """
    record: dict[str, Any] = {}
    errors: list[str] = []
    try:
        _add(record, errors, "engine", lambda: _engine_part(engine))
        _add(record, errors, "timing", lambda: _timing_part(engine, sequence))
        _add(
            record,
            errors,
            "galvo_card_cached",
            lambda: _filter_freq_part(engine, summary),
        )
        _add(record, errors, "software", _software)
        _add(record, errors, "hardware", lambda: _hardware_part(engine, summary))
        _add(record, errors, "settings", _settings_part)
        _add(record, errors, "pixel_size", lambda: _pixel_size_part(summary))
    except Exception as exc:  # pragma: no cover - every part is guarded
        errors.append(f"record: {exc!r}")
    record["errors"] = errors
    return record


# ----------------------------------------------------------------------
# writer half
# ----------------------------------------------------------------------


def _sanitize(label: str) -> str:
    """Same rule as ``_multi_camera_handler._sanitize`` (file-name-safe label)."""
    return re.sub(r"[^\w.-]+", "_", label).strip("_") or "camera"


def _spectral_part(store_label: str) -> dict[str, Any] | None:
    """The spectral crop channels, and which one this store holds, if any.

    The spectral handler names each store's writer ``_sanitize(channel.name)``;
    the channel (and its rect) is found by that name in the settings the run
    started with.
    """
    from pymmcore_gui._settings import SettingsV1

    spectral = SettingsV1.instance().spectral
    if not spectral.enabled:
        return None
    channels = [
        {
            "name": c.name,
            "camera": c.camera,
            "laser_preset": c.laser_preset,
            "rect_xywh": list(c.rect),
        }
        for c in spectral.channels
        if c.rect is not None
    ]
    mine = [c for c in channels if _sanitize(str(c["name"])) == store_label]
    if not mine:
        return None
    return {
        "this_store": mine[0],
        "channel_names": [c["name"] for c in channels],
        "channels": channels,
        "crop_camera_roi": spectral.crop_camera_roi,
        "rect_coordinates": "full-sensor pixels (x, y, w, h)",
    }


def _summary_part(meta: Mapping[str, Any]) -> dict[str, Any]:
    """The summary metadata without the sequence and this record's own copy."""
    out = {k: v for k, v in meta.items() if k != "mda_sequence"}
    extra = out.get("extra")
    if isinstance(extra, Mapping):
        out["extra"] = {k: v for k, v in extra.items() if k != "acquisition"}
    return out


def _started_part() -> dict[str, Any]:
    return {
        "taken": (
            "in this store's writer at sequenceStarted (relay thread), after the "
            "store was created; not the runner's t0. A writer started lazily "
            "from a first frame would stamp that frame's arrival."
        ),
        "utc": datetime.now(timezone.utc).isoformat(timespec="microseconds"),
        "time_time_s": time.time(),
        "monotonic_s": time.monotonic(),
        "perf_counter_s": time.perf_counter(),
    }


def build_start_text(
    meta: Mapping[str, Any],
    seq: useq.MDASequence,
    *,
    store_label: str,
) -> str | None:
    """Return the text of ``.acquisition.json``, or None if *meta* has no record.

    *meta* is the run's summary metadata; the engine's half is at
    ``meta["extra"]["acquisition"]``. Without it (a run by another engine) there
    is nothing to write. Each part is guarded; the time anchors are taken first.
    """
    started = _started_part()
    extra = meta.get("extra")
    engine_record = extra.get("acquisition") if isinstance(extra, Mapping) else None
    if not isinstance(engine_record, Mapping):
        return None

    record: dict[str, Any] = {"schema": SCHEMA}
    errors: list[str] = []
    for key, value in engine_record.items():
        if key == "errors":
            errors.extend(str(e) for e in value)
        else:
            record[key] = value
    record["started"] = started
    _add(
        record,
        errors,
        "sequence",
        lambda: meta["mda_sequence"] if "mda_sequence" in meta else seq,
    )
    _add(record, errors, "spectral", lambda: _spectral_part(store_label))
    _add(record, errors, "summary", lambda: _summary_part(meta))
    record["errors"] = errors
    return json.dumps(record, indent=2, allow_nan=False) + "\n"
