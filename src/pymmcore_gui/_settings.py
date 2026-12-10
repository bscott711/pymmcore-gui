import atexit
import contextlib
import json
import logging
import math
import numbers
import os
import re
import shutil
import threading
import time
import warnings
from collections.abc import Iterator
from contextvars import ContextVar
from datetime import datetime, timezone
from pathlib import Path
from typing import Annotated, Any, Literal, cast

from CRISPy.spot.settings import SpotFocusSettingsV1
from opym.stream.protocol import STREAM_PORT
from platformdirs import user_data_dir
from pydantic import (
    Base64Bytes,
    BaseModel,
    ConfigDict,
    Field,
    SerializerFunctionWrapHandler,
    TypeAdapter,
    ValidationError,
    ValidationInfo,
    WrapSerializer,
    field_validator,
    model_serializer,
    model_validator,
)
from pydantic.fields import FieldInfo
from pydantic_settings import (
    BaseSettings,
    EnvSettingsSource,
    PydanticBaseSettingsSource,
    SettingsConfigDict,
)

from pymmcore_gui.actions.widget_actions import WidgetAction

APP_NAME = "pymmcore-gui"
USER_DATA_DIR = Path(user_data_dir(appname=APP_NAME))
USER_DATA_DIR.mkdir(parents=True, exist_ok=True)
SETTINGS_FILE_NAME = USER_DATA_DIR / "pmm_settings.json"
TESTING = "PYTEST_VERSION" in os.environ
_GLOBAL_SETTINGS: "SettingsV1 | None" = None

# Child of the ``pymmcore_gui`` logger, which ``_gui_log`` writes to a file.
logger = logging.getLogger(__name__)

# Keys this version still recognises in a file but no longer uses: they are
# migrated (``window.initial_widgets``) or removed, so they are not carried over
# when the file is rewritten. Any other key this version does not know is kept.
_RETIRED_KEYS: frozenset[tuple[str, ...]] = frozenset(
    {
        ("window", "initial_widgets"),
        ("image_focus",),
        ("spot_focus", "edge_box_2"),
        ("spot_focus", "params", "hold_band_um"),
        ("spot_focus", "params", "max_edge_disagreement_um"),
    }
)


class BaseMMSettings(BaseSettings):
    """Config shared across all settings subclasses."""

    model_config = SettingsConfigDict(
        # don't fail if an extra key is present.  just ignore it
        # (this is important for backwards compatibility)
        # note: this could also be "include", if we want an older version of the app
        # to be able to open a newer version's settings file, without losing data
        extra="ignore",
    )


_READ_ATTEMPTS = 5
_READ_PAUSE_S = 0.05


class MMGuiUserPrefsSource(PydanticBaseSettingsSource):
    """Loads variables from file json file persisted to disk."""

    @staticmethod
    def exists() -> bool:
        """Return True if the settings file exists."""
        return SETTINGS_FILE_NAME.exists()

    @staticmethod
    def content() -> str:
        """Return the contents of the settings file."""
        return SETTINGS_FILE_NAME.read_text(errors="ignore")

    @staticmethod
    def values() -> dict[str, Any]:
        """Return the contents of the settings file."""
        if not MMGuiUserPrefsSource.exists():
            return {}

        if not (content := MMGuiUserPrefsSource.content()):
            # file exists but is empty
            logger.warning(
                "Settings file %s is empty; every setting is at its default",
                SETTINGS_FILE_NAME,
            )
            return {}

        values = json.loads(content)
        if not isinstance(values, dict):
            raise ValueError("Settings file does not contain a dictionary.")
        return values

    @staticmethod
    def _values_with_retry() -> dict[str, Any]:
        """``values()``, trying a read that fails with an OS error a few times.

        A file another process holds for a moment (Windows) can be read soon after.
        """
        for attempt in range(_READ_ATTEMPTS):
            try:
                return MMGuiUserPrefsSource.values()
            except OSError:
                if attempt == _READ_ATTEMPTS - 1:
                    raise
                time.sleep(_READ_PAUSE_S)
        raise AssertionError("unreachable")  # pragma: no cover

    def _read_settings(self) -> dict[str, Any]:
        """Return the settings values from the source."""
        try:
            return MMGuiUserPrefsSource._values_with_retry()
        except Exception as e:
            # Never block the application from starting because of a settings file,
            # but keep the unreadable file: the next flush writes over it.
            copy = _keep_unreadable_copy(SETTINGS_FILE_NAME)
            if copy:
                outcome = f"is kept as {copy}"
            elif SETTINGS_FILE_NAME in _NOT_COPIED:
                outcome = (
                    "is left as it is; a save by this process moves it aside first"
                )
            else:
                outcome = "could not be copied"
            logger.error(
                "Could not read settings from %s (%s); every setting is at its "
                "default. The unreadable file %s",
                SETTINGS_FILE_NAME,
                e,
                outcome,
            )
            warnings.warn(
                f"Failed to read settings from {SETTINGS_FILE_NAME}: {e}",
                RuntimeWarning,
                stacklevel=2,
            )
        return {}

    def __call__(self) -> dict[str, Any]:
        """Return Settings values for this source."""
        if os.getenv("MMGUI_NO_SETTINGS"):  # pragma: no cover
            return {}
        values = self._read_settings()
        cleaned = _good_data_only(SettingsV1, values, warn=True)
        if (guard := _BUILD_GUARD.get()) is not None:
            guard.apply(cleaned)
        return cleaned

    def get_field_value(
        self, field: FieldInfo, field_name: str
    ) -> tuple[Any, str, bool]:
        """Return the value for a field (required by ABC)."""
        # Nothing to do here. Only implement the return statement to make mypy happy
        return None, "", False  # pragma: no cover


def _settings_warning(message: str, path: tuple[str, ...]) -> None:
    """Warn about a value of the settings file that is not used, and log it."""
    # log first: with warnings turned into errors, the warn call raises
    logger.warning("%s [settings key %s]", message, ".".join(path))
    warnings.warn(message, RuntimeWarning, stacklevel=3)


def _model_annotation(field: FieldInfo) -> type[BaseModel] | None:
    """Return the field's model class if the field is a nested section, else None."""
    annotation = field.annotation
    if isinstance(annotation, type) and issubclass(annotation, BaseModel):
        return annotation
    return None


def _field_adapter(field: FieldInfo) -> TypeAdapter[Any]:
    """Validator for one field, with its constraints (``ge=`` etc.) applied."""
    if field.metadata:
        annotated = cast("Any", Annotated)[(field.annotation, *field.metadata)]
        return TypeAdapter(annotated)
    return TypeAdapter(field.annotation)


def _good_data_only(
    cls: type[BaseModel],
    data: dict[str, Any],
    warn: bool = True,
    *,
    _path: tuple[str, ...] = (),
) -> dict[str, Any]:
    """Attempt to extract only the good fields from `data` that are valid for `cls`."""
    cleaned: dict[str, Any] = {}
    model_fields = cls.model_fields
    for key, value in data.items():
        path = (*_path, key)
        if key in model_fields:
            # check whether the value is valid for the field
            field = model_fields[key]
            if (section := _model_annotation(field)) is not None:
                if isinstance(value, dict):
                    cleaned[key] = _good_data_only(section, value, warn, _path=path)
                elif warn:
                    # null, a number, a list...: the section keeps its defaults
                    _settings_warning(
                        f"Could not validate key {key!r} from settings file: "
                        f"expected an object, got {value!r}",
                        path,
                    )
            else:
                try:
                    _field_adapter(field).validate_python(value)
                    cleaned[key] = value
                except ValidationError as e:
                    if warn:
                        _settings_warning(
                            f"Could not validate key {key!r} from settings file: {e}",
                            path,
                        )
        elif warn:
            # user supplied something that doesn't exist in the model
            # ignore it, but warn the user
            _settings_warning(
                f"Key {key!r} from settings file not found in model.", path
            )
            # we still include it for backwards compatibility
            # it could be an additional function that "cleans" settings.
            cleaned[key] = value
    return cleaned


class _BuildGuard:
    """Values of the settings file left out of one ``SettingsV1()`` build.

    ``_good_data_only`` checks each field on its own, so a value can still fail
    the model build (a model validator, or a field that a migration fills).
    ``SettingsV1.__init__`` then names the failing field here and builds again;
    the file source leaves that field out. A field that keeps failing is
    widened to its section, and finally to the whole file.
    """

    def __init__(self) -> None:
        self.drops: dict[tuple[str, ...], str] = {}
        self.reported: set[tuple[str, ...]] = set()
        self.file_read = False

    def apply(self, values: dict[str, Any]) -> None:
        """Remove the dropped fields from the file's *values* (in place)."""
        self.file_read = True
        for path, reason in self.drops.items():
            removed = False
            if not path:
                removed = bool(values)
                values.clear()
            else:
                parent: Any = values
                for key in path[:-1]:
                    parent = parent.get(key) if isinstance(parent, dict) else None
                if isinstance(parent, dict) and path[-1] in parent:
                    del parent[path[-1]]
                    removed = True
            if removed and path not in self.reported:
                self.reported.add(path)
                what = repr(".".join(path)) if path else "every value"
                _settings_warning(
                    f"Could not use {what} from settings file ({reason}); "
                    "using the default",
                    path or ("*",),
                )

    def drop_failing(self, error: ValidationError) -> bool:
        """Name the fields of the file behind *error*; False if nothing is left."""
        added = False
        for err in error.errors():
            unit = _field_unit(SettingsV1, err["loc"])
            while unit and unit in self.drops:
                unit = unit[:-1]
            if unit in self.drops:
                continue
            self.drops[unit] = err["msg"]
            added = True
        return added


def _field_unit(cls: type[BaseModel], loc: tuple[int | str, ...]) -> tuple[str, ...]:
    """The path of the field (or section) that a validation error location is in."""
    unit: list[str] = []
    model: type[BaseModel] | None = cls
    for part in loc:
        if model is None or not isinstance(part, str):
            break
        if part not in model.model_fields:
            break
        unit.append(part)
        model = _model_annotation(model.model_fields[part])
    return tuple(unit)


_BUILD_GUARD: ContextVar[_BuildGuard | None] = ContextVar("_BUILD_GUARD", default=None)
_MAX_BUILD_ATTEMPTS = 32


def _copy_names(path: Path) -> Iterator[Path]:
    """Names for a copy of *path* kept aside: ``<stem>.corrupt-<UTC time><suffix>``."""
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    for n in range(100):
        extra = f"-{n}" if n else ""
        yield path.with_name(f"{path.stem}.corrupt-{stamp}{extra}{path.suffix}")


# Settings files that could not be opened to copy them. Reading never moves a
# file (a process that only reads the settings must leave it alone); the save
# that is about to replace the file moves it aside first.
_NOT_COPIED: set[Path] = set()


def _move_aside(path: Path) -> Path | None:
    """Rename a settings file that cannot be opened; return the new name, or None.

    A rename needs no permission to read the file, and it means the save that
    follows does not replace the file: what it held stays under the new name.
    """
    for copy in _copy_names(path):
        if copy.exists():
            continue
        os.rename(path, copy)
        return copy
    return None


def _keep_unreadable_copy(path: Path) -> Path | None:
    """Copy an unreadable settings file aside; return the copy, or None.

    The copy is ``<stem>.corrupt-<UTC time><suffix>`` beside *path*. An earlier
    copy is never overwritten, and a file already copied is not copied again. A
    file that cannot be opened is not touched here: it is noted in ``_NOT_COPIED``
    and the next save moves it aside before it writes the new file.
    """
    try:
        try:
            data = path.read_bytes()
        except OSError:
            logger.exception(
                "Could not read %s to copy it; it is left as it is, "
                "a save by this process moves it aside first",
                path,
            )
            _NOT_COPIED.add(path)
            return None
        for earlier in sorted(path.parent.glob(f"{path.stem}.corrupt-*{path.suffix}")):
            with contextlib.suppress(OSError):
                if earlier.stat().st_size == len(data) and earlier.read_bytes() == data:
                    return earlier
        for copy in _copy_names(path):
            try:
                with open(copy, "xb") as f:
                    f.write(data)
            except FileExistsError:
                continue
            return copy
    except OSError:
        logger.exception("Could not copy the unreadable settings file %s", path)
    return None


def _default_widgets() -> set[str]:
    """The default set widgets that open on launch."""
    return {WidgetAction.CONFIG_GROUPS, WidgetAction.MDA_WIDGET}


# set of widgets that are sorted when serialized
WidgetNames = Annotated[set[str], WrapSerializer(lambda v, h: sorted(h(v)))]


class WindowSettingsV1(BaseMMSettings):
    """Settings related to window positioning and geometry."""

    geometry: Base64Bytes | None = None
    """Position and size of the main window. Restored with .restoreGeometry()"""
    window_state: Base64Bytes | None = None
    """State of main window's toolbars and dockwidgets. Restored with .restoreState()"""
    dock_manager_state: Base64Bytes | None = None
    """State of dock_manager dockwidgets"""
    open_widgets: WidgetNames = Field(default_factory=_default_widgets)
    """Set of widgets to load on startup, or when restoring settings."""
    mda_viewer_keep_runs: int = Field(default=2, ge=1)
    """Number of newest MDA runs whose viewer tabs are kept open.

    Each run adds one viewer tab per camera, and each tab holds that run's
    in-RAM display data. When a new run starts, the tabs of older runs beyond
    this many are deleted (closing a tab also deletes it). The run being
    acquired always counts, so 2 keeps the current and the previous run.
    """

    @model_validator(mode="before")
    @classmethod
    def _migrate_names(cls, values: dict[str, Any]) -> dict[str, Any]:
        """Migrate old settings to new ones.

        This is a temporary solution until we have a proper migration system.
        """
        # migrate from old settings
        if "initial_widgets" in values:
            values["open_widgets"] = values.pop("initial_widgets")
        return values


class SpectralChannelConfig(BaseModel):
    """One splitter sub-region tied to one laser preset on one physical camera.

    Which regions are actually saved during an MDA is derived from the laser
    presets used by the running sequence (see
    :func:`~pymmcore_gui._spectral_channel_handler.channels_for_sequence`), not
    from a per-channel flag: exciting a laser always saves its region, and
    unused regions are skipped. The output file format follows the MDA save
    widget's choice rather than a per-channel setting.
    """

    # TODO: add an optional per-channel "always save this region even when its
    # laser isn't in the MDA" override for power users capturing extra regions.

    name: str
    """Per-file label, e.g. ``"mNG_488nm"``."""
    camera: str
    """Physical camera device label, e.g. ``"Camera-1"``."""
    laser_preset: str
    """The single-laser config preset this region maps to, e.g. ``"488nm"``."""
    position: Literal["top", "bottom"] = "top"
    """Which half of the image splitter's sensor this region occupies.

    Used only to auto-populate sibling regions when the first region on any
    camera is drawn (see :class:`~pymmcore_gui.widgets._spectral_channel_config.
    SpectralChannelConfigWidget`) -- it is not otherwise consulted for saving.
    """
    rect: tuple[int, int, int, int] | None = None
    """``(x, y, w, h)`` in full-sensor pixel coordinates. ``None`` until drawn."""

    @property
    def is_ready(self) -> bool:
        """Whether this channel has a drawn rect and can be saved."""
        return self.rect is not None


def _default_spectral_channels() -> list[SpectralChannelConfig]:
    return [
        SpectralChannelConfig(
            name="mNG_488nm", camera="Camera-1", laser_preset="488nm", position="top"
        ),
        SpectralChannelConfig(
            name="Electra_405nm",
            camera="Camera-1",
            laser_preset="405nm",
            position="bottom",
        ),
        SpectralChannelConfig(
            name="mScarlet_561nm",
            camera="Camera-2",
            laser_preset="561nm",
            position="top",
        ),
        SpectralChannelConfig(
            name="CF647_638nm",
            camera="Camera-2",
            laser_preset="638nm",
            position="bottom",
        ),
    ]


class SpectralChannelSettingsV1(BaseMMSettings):
    """Image-splitter crop-and-save-per-channel feature configuration."""

    enabled: bool = False
    """Master on/off switch for the whole feature."""
    crop_camera_roi: bool = False
    """Crop each camera's hardware ROI to the bounding box of its regions.

    Shorter rolling readout (faster slices) and less data per frame; the
    regions stay in full-sensor coordinates (see ``pymmcore_gui._camera_crop``).
    """
    region_gap_px: int = Field(default=40, ge=0)
    """Vertical gap (px) between a camera's top and bottom regions.

    Used when auto-populating sibling regions and by "Center on chip".
    """
    laser_config_group: str = "Lasers"
    all_lasers_preset: str = "AllLasers"
    channels: list[SpectralChannelConfig] = Field(
        default_factory=_default_spectral_channels
    )


class ArgusStreamSettingsV1(BaseMMSettings):
    """Real-time frame-streaming-to-Argus feature configuration.

    See ``pymmcore_gui._argus_stream`` for the streaming client this
    configures, and ``opym_local/src/opym/stream/`` (Argus side, canonical)
    for the wire protocol and receiver these fields feed. v1 only supports
    single-position MDA sequences (Argus's ``(T, C)`` grid has no position
    axis). Multi-camera sequences are supported *only* when spectral-channel
    cropping (see :class:`SpectralChannelSettingsV1`) resolves each camera's
    regions into distinct channel identities -- an uncropped multi-camera
    acquisition is skipped, same as multi-position (see
    ``_argus_stream._session.ArgusStreamSession``).
    """

    enabled: bool = False
    """Master on/off switch for the whole feature."""
    ssh_host: str = "Argus"
    """``Host`` alias from the user's ``~/.ssh/config`` to tunnel through."""
    direct_endpoint: str = ""
    """Argus's direct 10 GbE endpoint, e.g. ``tcp://137.216.250.14:5556``.

    Empty: stream through the SSH tunnel only. Set: each run connects here
    first and falls back to the tunnel if Argus doesn't answer within a few
    seconds. The tunnel moved ~33 MB/s; this link runs at 10 GbE. It is plain
    TCP, accepted by Argus only from this PC's IP (``opym-receive``'s
    ``OPYM_STREAM_ALLOW_IPS``) and allowed through the site firewall only
    from here.
    """
    compress_over_tunnel: bool = True
    """Compress frames (blosc: lz4 + bitshuffle, ~2.5x on camera data) when
    streaming through the SSH tunnel, if Argus accepts them. The tunnel moves
    ~33 MB/s, so this is ~2.5x the frames per second; the direct link is
    faster than one thread can compress, so frames always go to it raw.
    """
    local_port: int = STREAM_PORT
    """Local end of the SSH port-forward that the ZMQ DEALER connects to.

    With several ``stream_links``, link k's forward listens on
    ``local_port + k``.
    """
    stream_links: int = 4
    """Parallel connections each run streams over.

    Through the tunnel, each link is its own SSH forward (and ssh process).
    One SSH connection is capped by sshd's fixed 2 MB window per round trip,
    however fast the network is; measured from the rig on 2026-09-26: 1 link
    63 MB/s, 2: 128, 4: 255, 8: 514. 4 links carry ~600 MB/s of camera data
    after compression. Only used once Argus advertises "links"; otherwise
    link 0 carries everything. Measure with
    ``python -m pymmcore_gui._argus_stream.linkbench``. Read at app launch.
    """
    ssh_processes: int = 0
    """How many ``ssh`` processes carry the links; 0 means one per link.

    Separate processes are separate TCP connections (and encrypt in
    parallel); several links in one process share its connection.
    """
    remote_port: int = STREAM_PORT
    """Port ``opym-receive`` binds to on ``127.0.0.1`` on the Argus side.

    Is ``opym.stream.protocol.STREAM_PORT`` (``DEFAULT_BIND_ADDR`` is
    ``tcp://127.0.0.1:`` plus it).
    """
    buffer_budget_mb: int = 4096
    """RAM budget for buffered-but-unacked volumes before raising an alarm.

    Sized generously (several volumes deep) since the policy on exceeding it
    is to warn, not to drop data -- see ``_argus_stream._session``.
    """
    buffer_hard_cap_mb: int = 0
    """RAM the stream may hold unsent, across runs, before it gives up.

    Past it (Argus unreachable for too long), the current run stops
    streaming: its unsent volumes are dropped, Argus is told not to keep
    the partial copy, and the run goes to Argus by Globus instead.
    Acquisition and the local save are never affected. 0 means a quarter of
    this PC's RAM.
    """
    gpfs_scratch_root: str = ""
    """GPFS root the local save directory structure is mirrored under.

    Each run's actual ``raw_root`` is this root plus the MDA save widget's
    own ``save_dir``, drive letter stripped -- e.g. a local save to
    ``S:/20260922-SVO-YG_0.1umBead_PSF/...`` streams to
    ``<gpfs_scratch_root>/20260922-SVO-YG_0.1umBead_PSF/...``, matching
    what a Globus transfer of the same local tree would have produced.
    Each channel's raw store is then named
    ``<base_name>_<channel_name>.ome.zarr`` directly under THAT (see
    ``opym.stream.rawmirror.store_path_for_channel`` on the Argus side),
    not nested under a further ``base_name`` subdirectory. Streaming
    refuses to start if this is unset.
    """
    output_format: Literal["both", "ome-zarr", "tiff"] = "both"
    """Format the processed (deskewed/deconvolved) result is kept in on Argus.

    ``"tiff"``: per-frame OME-TIFFs, which ChimeraX opens directly.
    ``"ome-zarr"``: one pyramidal OME-Zarr per run (napari); the TIFF frames
    are removed once the zarr copy is verified. ``"both"``: keep both, at
    roughly twice the disk. PetaKit5D's MIPs are kept in every mode.
    """


class MdaWriterSettingsV1(BaseMMSettings):
    """Local MDA save-writer tuning.

    See ``pymmcore_gui._async_writer`` and
    ``pymmcore_gui._vendored.mda_handlers._ome_zarr_writer``.
    """

    zarr_compression: bool = False
    """Compress OME-Zarr chunks (blosc/lz4).

    Off by default: for fast multi-camera / SPIM acquisitions the compress
    step is the write-throughput bottleneck and raw camera frames compress
    poorly. Turn on only if disk space matters more than acquisition-keep-up.
    """
    backlog_budget_mb: int = 32768
    """Per-writer cap on frame bytes buffered in RAM waiting to be written.

    Each per-camera / per-channel writer drains its own queue on its own
    thread; if the disk can't keep up and a writer's backlog would exceed
    this, further frames for that writer are dropped (with a visible alarm)
    rather than growing until the process runs out of memory. A healthy run
    never approaches this -- the backlog stays near zero.
    """


class FocusOffsetSettingsV1(BaseMMSettings):
    """Per-excitation-wavelength focus (Z) offset configuration.

    Corrects axial chromatic aberration on the ASI SPIM rig: CRISP holds one
    physical plane, but each excitation wavelength focuses slightly
    differently. When enabled, a small per-wavelength Z offset is applied at
    the per-volume channel switch by shifting the CRISP lock setpoint (see
    ``pymmcore_gui.asi_z_stack.engine.ASISPIMEngine``); the offset travels
    into the sequence as ``useq.Channel.z_offset`` (see
    ``pymmcore_gui.widgets._mda_widget``).

    Offsets are stored **absolute** -- each measured against one calibration
    datum -- and ``locked_preset`` picks the runtime zero, so re-locking CRISP
    on a different channel never needs the offsets re-measured.
    """

    enabled: bool = False
    """Master on/off switch for the whole feature."""
    laser_config_group: str = "Lasers"
    """MM config group whose presets name the excitation wavelengths."""
    all_lasers_preset: str = "AllLasers"
    """Simultaneous-multi-wavelength preset -- never given an offset."""
    crisp_label: str = "CRISPAFocus:P:34"
    """CRISP AutoFocus device servoing the focus piezo. Empty => auto-discover."""
    counts_per_um: float | None = None
    """Signed CRISP lock-offset counts per micron of focus shift, from the
    bench probe (``crisp_focus_offset_tuning.probe_lock_offset_response``).
    ``None`` falls back to the device's own
    ``|Calibration Gain| / Calibration Range(um)`` sensitivity."""
    locked_preset: str = ""
    """Which wavelength CRISP is currently focused/locked on -- the runtime
    zero that gets no net move. Empty => use the running sequence's first
    channel."""
    apply_live: bool = False
    """Auto-apply the active channel's offset during ordinary live preview
    (opt-in; off by default -- otherwise it silently fights the CRISPy panel)."""
    offsets: dict[str, float] = Field(default_factory=dict)
    """Per-preset focus offset in microns, absolute vs the calibration datum,
    keyed by laser-preset name (e.g. ``{"561nm": 0.35}``)."""


class SpimTimingSettingsV1(BaseMMSettings):
    """Advanced per-slice timing for the ASI galvo SPIM MDA.

    See ``pymmcore_gui.asi_z_stack.spim_timing`` for the timing model; the
    engine writes these to the galvo card and PLogic for every MDA.
    """

    mode: Literal["legacy", "all_rows"] = "legacy"
    """``"all_rows"``: pseudo-global exposure -- the camera's Level Trigger
    pulse covers readout + exposure and PLogic delays the laser until every
    row is integrating, so every row gets the full exposure, matching Live.
    ``"legacy"``: the proven setup, camera and laser share one PLogic pulse
    (later-read rows get less light)."""
    galvo_settle_ms: float = 25.75
    """Galvo settle between each slice step and the camera trigger (written to
    both ``SPIMDelayBeforeCamera`` and ``SPIMDelayBeforeLaser``)."""
    volume_start_settle_ms: float = 0.0
    """Extra settle before each volume's first slice, for the galvo's jump
    back to the start of the sweep (``SPIMDelayBeforeSide``)."""
    park_at_start: bool = False
    """Hold the galvo at the sweep start between volumes (``SPIMState=Armed``)
    so the mirror has the whole inter-timepoint wait to settle, instead of
    returning to neutral and snapping to the start. Off until verified on the
    rig with ``diagnostics.probe_galvo_park``; if the card refuses, parking
    turns itself off for the run and the acquisition carries on."""
    readout_ms_override: float | None = None
    """Camera rolling readout time in ms; ``None`` uses the value the cameras
    report (PVCAM ``Timing-ReadoutTimeNs``, maximum over cameras)."""
    fallback_readout_ms: float = 13.5
    """Readout time assumed when the cameras haven't reported one yet (e.g.
    the first MDA of a session before any Snap/Live) and no override is set."""
    margin_ms: float = 0.5
    """All Rows safety margin: the laser starts this long after the last row
    has started, and the camera pulse ends this long after the laser."""
    level_trigger_overlap: bool = False
    """All Rows with the cameras in Level Trigger Overlap: the next frame
    starts exposing while the previous one reads out, so a slice costs about
    readout + exposure instead of 2 x readout + exposure."""


NOMINAL_SLICE_SLOPE_UM_PER_DEG = 100.0
"""Nominal galvo slice slope, in um of sample z per degree of mirror angle. The
only place this number is written down; every use reads the setting."""

SLICE_SLOPE_PLAUSIBLE_FACTOR = 3.0
"""A slice slope is plausible only within this factor of the nominal one (both
ways). This rig's slopes have ranged from 48.39 to 100 um/deg; the window catches
unit slips such as 9.073 or 1.0."""

NOMINAL_SLICE_METHOD = "nominal, never measured"
"""``SliceCalibrationV1.method`` of the nominal (never measured) record."""


def plausible_slice_slope(value: object) -> float | None:
    """Return *value* as a float if it is a plausible slice slope, else None.

    Plausible: a real number (``int``, ``float``, numpy scalars; not ``bool``),
    finite, and within ``SLICE_SLOPE_PLAUSIBLE_FACTOR`` of the nominal slope.
    Never raises (an ``int`` too large for a float is not plausible).
    """
    if not isinstance(value, numbers.Real) or isinstance(value, bool):
        return None
    try:
        slope = float(value)
    except (OverflowError, ValueError, TypeError):
        return None
    lo = NOMINAL_SLICE_SLOPE_UM_PER_DEG / SLICE_SLOPE_PLAUSIBLE_FACTOR
    hi = NOMINAL_SLICE_SLOPE_UM_PER_DEG * SLICE_SLOPE_PLAUSIBLE_FACTOR
    if math.isfinite(slope) and lo <= slope <= hi:
        return slope
    return None


class SliceCalibrationV1(BaseModel):
    """The galvo slice slope and where it came from.

    The slope is in um of sample z per degree of mirror angle.

    A plain model, not a ``BaseSettings`` like the other sections: this record
    sets hardware, so no environment variable may supply any of its fields.

    Read through ``pymmcore_gui.asi_z_stack.slice_calibration``, which validates
    the value (a stored slope that is not plausible degrades to the nominal one)
    and records it with every acquisition.

    The provenance (every field but the slope) never outlives its slope: when
    any of it is set, the slope is always written out, even if it equals the
    nominal value, and a record that has provenance but no slope (the key was
    missing or ``null``, e.g. dropped as unreadable by the settings reader, or a
    NaN that was written as ``null``) loads as the complete nominal record.
    """

    model_config = ConfigDict(extra="ignore")

    slope_um_per_deg: float = NOMINAL_SLICE_SLOPE_UM_PER_DEG
    """Slice slope in um per degree. Plain float: range constraints do not survive
    the tolerant settings reader, so the accessor validates it."""
    uncertainty_um_per_deg: float | None = None
    """Uncertainty of the slope in um per degree; ``None`` if unknown."""
    measured_at: str = ""
    """ISO 8601 time of the measurement; empty if never measured."""
    method: str = NOMINAL_SLICE_METHOD
    """How the slope was obtained."""
    sample: str = ""
    """What was imaged for the measurement."""
    raw_data_path: str = ""
    """Folder holding the raw measurement data."""

    @model_validator(mode="before")
    @classmethod
    def _no_provenance_without_slope(cls, data: Any) -> Any:
        """Load a record that has provenance but no slope as the nominal one."""
        if not isinstance(data, dict):
            return data
        if data.get("slope_um_per_deg") is not None:
            return data
        provenance = {
            k: v
            for k, v in data.items()
            if k in cls.model_fields
            and k != "slope_um_per_deg"
            and v != cls.model_fields[k].default
        }
        if not provenance:
            return data
        warnings.warn(
            "The galvo slice calibration has no slope but has provenance "
            f"{provenance!r}; using the nominal record instead",
            RuntimeWarning,
            stacklevel=2,
        )
        return {}

    @model_serializer(mode="wrap")
    def _keep_slope_with_provenance(
        self, handler: SerializerFunctionWrapHandler
    ) -> dict[str, Any]:
        """Keep the slope whenever any other field is set (``exclude_defaults``).

        Otherwise a measured slope equal to the nominal one would be written
        without its key, indistinguishable from a slope dropped at load. A fully
        nominal record still writes nothing.
        """
        data: dict[str, Any] = handler(self)
        has_provenance = any(
            getattr(self, name) != field.default
            for name, field in type(self).model_fields.items()
            if name != "slope_um_per_deg"
        )
        if has_provenance and "slope_um_per_deg" not in data:
            data = {"slope_um_per_deg": self.slope_um_per_deg, **data}
        return data


class GalvoSettingsV1(BaseMMSettings):
    """SPIM galvo settings that must survive restarts and power cycles.

    The ASI card forgets its ``SingleAxisYOffset(deg)`` when it powers down, so
    the app keeps the user's value and re-applies it on every config load (see
    ``pymmcore_gui.asi_z_stack.live_offset``).
    """

    live_offset_deg: float = -0.26
    """SPIM galvo Live offset in degrees, the card's ``SingleAxisYOffset(deg)``.
    -0.26 deg is -26 um at the nominal slope. Stored in degrees so the mirror
    angle is reproduced exactly even if the slope calibration changes. Re-applied
    (property write plus static mirror move) on every config load."""
    slice_calibration: SliceCalibrationV1 = Field(default_factory=SliceCalibrationV1)
    """Galvo slice slope with its provenance."""


class SnapshotSettingsV1(BaseMMSettings):
    """Where the Save Image action writes Snap/Live frames."""

    save_dir: Path | None = None
    """Destination folder; ``None`` means ask on the next save."""


class EpiLedChannel(BaseModel):
    """One TGLED card channel as the EPI panel and engine see it."""

    channel: int = Field(ge=1, le=4)
    """Card channel number, the ``<n>`` in ``LED:<axis>:37:<n>``."""
    name: str
    """Band name, e.g. ``"488"``; the config preset is ``LED<name>``."""
    visible: bool = True
    """Whether the panel shows this channel. Hidden channels are still closed
    by ``all_leds_off``."""
    percent: int = Field(default=50, ge=1, le=100)
    """Remembered intensity in the card's native 1-100 unit (uncalibrated).
    Written to the card only just before the channel is opened."""


def _default_epi_leds() -> list[EpiLedChannel]:
    # Confirmed mapping: ASI LED command letters X/Y/Z/F = card channel 1..4;
    # user-confirmed X=488, Y=561, Z=642 (2026-11-18). Channel 4 (405) is not
    # hooked up, so it is hidden.
    return [
        EpiLedChannel(channel=1, name="488"),
        EpiLedChannel(channel=2, name="561"),
        EpiLedChannel(channel=3, name="642"),
        EpiLedChannel(channel=4, name="405", visible=False),
    ]


class EpiCameraSettingsV1(BaseModel):
    """Identity and geometry of the EPI (Orca) camera, which lives in no cfg.

    Defaults describe the rig's Orca (Hamamatsu C11440-22C, ORCA-Flash4.0 V2,
    Camera Link, software / internal trigger). Every field stays overridable; EPI
    entry is refused with "Set the Orca camera in settings" while
    :meth:`is_configured` is false (e.g. a field was blanked).
    """

    # Source: Orca Flash4.0 V2 C11440-22C, S/N 100201, user-confirmed 2026-11-18.
    label: str = "Orca"
    """Device label the camera worker loads the camera under."""
    adapter_module: str = "HamamatsuHam"
    """Micro-Manager device-adapter module (library) the camera is loaded from."""
    device_name: str = "HamamatsuHam_DCAM"
    """Device name inside that adapter, passed to ``loadDevice``."""
    width: int = 2048
    """Frame width in pixels."""
    height: int = 2048
    """Frame height in pixels."""
    dtype: str = "uint16"
    """Numpy dtype of a frame, e.g. ``"uint16"``."""
    pre_init_props: list[tuple[str, str]] = Field(default_factory=list)
    """``(property, value)`` pairs set after ``loadDevice``, before
    ``initializeDevice``."""
    pixel_size_um: float = Field(default=0.065, gt=0)
    """Sample-plane pixel size of the Orca in um (6.5 um pixels at 100x; measured
    64.72 nm/px on 2026-12-07). The main core cannot hold it (EPI shares the OPM cfg,
    whose pixel-size preset is the Kinetix 0.136), so EPI frames, snapshots and the
    acquisition record read it from here. Not part of :meth:`is_configured`."""

    def is_configured(self) -> bool:
        """Whether every field needed to spawn the camera worker is set."""
        return bool(
            self.label
            and self.adapter_module
            and self.device_name
            and self.width > 0
            and self.height > 0
            and self.dtype
        )


#: PLogic evaluation clock: 4 kHz, so every delay and width is a whole number of
#: 0.25 ms ticks (``Z`` of a one-shot / delay cell counts clock pulses).
STROBE_TICK_MS = 0.25
#: Resolution used for the strobe times with direct wiring (the Orca's output
#: delay and period are floating point; 0.01 ms is a sensible rounding).
STROBE_DIRECT_RESOLUTION_MS = 0.01

#: How the Orca's pulse reaches the TGLED: ``"direct"`` (Orca TIMING 1 straight to
#: the TGLED's TTL IN, no PLogic) or ``"plogic"`` (Orca -> PLogic BNC2 -> cells 6/7
#: -> BNC4 -> TTL IN).
StrobeWiring = Literal["direct", "plogic"]


def _round_to_tick(value: float) -> float:
    """Round *value* (ms) to the nearest PLogic tick."""
    return round(round(value / STROBE_TICK_MS) * STROBE_TICK_MS, 6)


def round_strobe_ms(value: float, wiring: str) -> float:
    """Round a strobe time (ms) to the resolution of *wiring*."""
    if wiring == "plogic":
        return _round_to_tick(value)
    return round(
        round(value / STROBE_DIRECT_RESOLUTION_MS) * STROBE_DIRECT_RESOLUTION_MS, 6
    )


class EpiStrobeSettingsV1(BaseModel):
    """Stroboscopic EPI illumination: a short LED pulse inside the Orca exposure.

    Off by default; with ``enabled`` false EPI behaves exactly as without this
    section. The pulse is timed by hardware. With ``wiring`` ``"direct"`` (the
    default) the Orca's programmable output (TIMING 1) is cabled straight to the
    TGLED's TTL IN and the Orca gives both the delay and the width; with
    ``"plogic"`` the Orca starts a PLogic delay and one-shot, which drive the TTL
    IN (see ``docs/epi_mode.md``). Times are in milliseconds, rounded to 0.01 ms
    (direct) or to the PLogic's 0.25 ms ticks (plogic).
    """

    enabled: bool = False
    """Whether Snap, Live and the EPI MDA light the LED with a hardware pulse."""
    wiring: StrobeWiring = "direct"
    """``"direct"`` (default) or ``"plogic"``. A settings file without this key
    (written before direct wiring existed) loads as direct; an unknown value too."""
    width_ms: float = Field(default=1.0, ge=STROBE_DIRECT_RESOLUTION_MS, le=1000.0)
    """Pulse width. Whole milliseconds are used when the TGLED firmware is older
    than 3.30 (``RT Y`` has 1 ms resolution there); at least one tick with PLogic
    wiring."""
    delay_ms: float = Field(default=0.0, ge=0.0, le=1000.0)
    """Delay of the pulse after the start of the all-rows-exposing window (the
    end of the Orca's readout). Ignored while ``auto_delay`` is on."""
    auto_delay: bool = True
    """Centre the pulse in the all-rows-exposing window (exposure minus readout);
    ``delay_ms`` is used when the window is unknown or has no room."""
    orca_output: int = Field(default=0, ge=0, le=2)
    """Which Orca output connector (``OUTPUT TRIGGER ...[n]``) is cabled to the
    TGLED (direct) or the PLogic."""

    @field_validator("wiring", mode="before")
    @classmethod
    def _wiring(cls, value: object) -> object:
        # An unknown value must never route to the PLogic: fall back to direct.
        return value if value in ("direct", "plogic") else "direct"

    @field_validator("width_ms", "delay_ms", mode="after")
    @classmethod
    def _round(cls, value: float, info: ValidationInfo) -> float:
        wiring = info.data.get("wiring", "direct")
        rounded = round_strobe_ms(value, wiring)
        if (
            info.field_name == "width_ms"
            and wiring == "plogic"
            and rounded < STROBE_TICK_MS
        ):
            raise ValueError(
                f"width_ms must be at least {STROBE_TICK_MS} ms with PLogic wiring"
            )
        return rounded


class EpiSettingsV1(BaseMMSettings):
    """Epifluorescence (EPI) mode settings: the TGLED card's LED channels."""

    card_address: str = "37"
    """Tiger card address of the TGLED. Only devices at this address are LEDs
    for EPI; ``LED:X:31`` (an X-axis LED on the XY card) is never touched."""
    leds: list[EpiLedChannel] = Field(default_factory=_default_epi_leds)
    camera: EpiCameraSettingsV1 = Field(default_factory=EpiCameraSettingsV1)
    """The Orca camera identity (defaults to the rig's Orca Flash4.0 V2)."""
    strobe: EpiStrobeSettingsV1 = Field(default_factory=EpiStrobeSettingsV1)
    """Stroboscopic illumination (off by default)."""


class SettingsV1(BaseMMSettings):
    """Global settings for the PyMMCore GUI."""

    model_config = SettingsConfigDict(
        # Prefix for all environment variables. e.g. PMM_<key>=<value>
        env_prefix="PMM_",
    )

    version: Literal["1.0"] = "1.0"
    window: WindowSettingsV1 = Field(default_factory=WindowSettingsV1)
    spectral: SpectralChannelSettingsV1 = Field(
        default_factory=SpectralChannelSettingsV1
    )
    argus_stream: ArgusStreamSettingsV1 = Field(default_factory=ArgusStreamSettingsV1)
    mda_writer: MdaWriterSettingsV1 = Field(default_factory=MdaWriterSettingsV1)
    focus: FocusOffsetSettingsV1 = Field(default_factory=FocusOffsetSettingsV1)
    spot_focus: SpotFocusSettingsV1 = Field(default_factory=SpotFocusSettingsV1)
    snapshot: SnapshotSettingsV1 = Field(default_factory=SnapshotSettingsV1)
    spim_timing: SpimTimingSettingsV1 = Field(default_factory=SpimTimingSettingsV1)
    galvo: GalvoSettingsV1 = Field(default_factory=GalvoSettingsV1)
    epi: EpiSettingsV1 = Field(default_factory=EpiSettingsV1)

    send_error_reports: bool | None = None
    """Whether to send error reports to the developers, None means undecided."""

    last_config: Path | None = None
    """Path to the last used config file."""
    auto_load_last_config: bool | None = None
    """Load the last used config on startup. None means undecided."""
    fallback_to_demo_config: bool = False
    """Load demo config if no config is found."""

    def __init__(self, **values: Any) -> None:
        """Build the settings; a stored value never stops the build.

        A value of the settings file that fails the model build is left out (the
        smallest field or section that does), with a warning, and the build is
        retried. Errors from anything but the file are raised as before.
        """
        guard = _BuildGuard()
        token = _BUILD_GUARD.set(guard)
        try:
            for _ in range(_MAX_BUILD_ATTEMPTS):
                try:
                    super().__init__(**values)
                except ValidationError as e:
                    if not guard.file_read or not guard.drop_failing(e):
                        raise
                    guard.file_read = False
                else:
                    return
            super().__init__(**values)
        finally:
            _BUILD_GUARD.reset(token)

    @property
    def version_tuple(self) -> tuple[int, int, str]:
        """Return the version as a tuple of integers.

        The first two are guaranteed to be integers.  Any additional parts are joined
        with a period and returned as a string.
        """
        major, minor, *rest = self.version.split(".")
        return int(major), int(minor), ".".join(rest)

    # ----------------------- Configurations -----------------------

    @classmethod
    def instance(cls) -> "SettingsV1":
        """Return the singleton instance of the settings."""
        global _GLOBAL_SETTINGS
        if _GLOBAL_SETTINGS is None:
            _GLOBAL_SETTINGS = SettingsV1()
        return _GLOBAL_SETTINGS

    @classmethod
    def settings_customise_sources(
        cls,
        settings_cls: type[BaseSettings],
        init_settings: PydanticBaseSettingsSource,
        env_settings: PydanticBaseSettingsSource,
        dotenv_settings: PydanticBaseSettingsSource,
        file_secret_settings: PydanticBaseSettingsSource,
    ) -> tuple[PydanticBaseSettingsSource, ...]:
        """Define the sources and their order for loading the settings values.

        Values are loaded in the order of the sources. Priority is given to earlier
        sources (i.e. values explicitly passed to the constructor take priority,
        then environment variables, then dotenv files, then the user settings from
        SETTINGS_FILE, then file secrets).
        """
        if TESTING:
            # we're running in tests...
            # don't load the user settings, and change env-prefix
            # I started by using a fixture in conftest.py, to patch this method
            # but it's difficult to ensure that it always gets patched in time
            # this is more guaranteed to work
            cast("EnvSettingsSource", env_settings).env_prefix = "PMM_TEST_"
            return (init_settings, env_settings)

        return (
            init_settings,
            env_settings,
            dotenv_settings,
            MMGuiUserPrefsSource(settings_cls),
            file_secret_settings,
        )

    def flush(self, timeout: float | None = None) -> None:
        """Write the settings to disk.

        If `timeout` is not None, block until the write is complete, or until the
        timeout is reached.
        """
        if TESTING or os.getenv("MMGUI_NO_SETTINGS"):  # pragma: no cover
            return
        # The text is made here, so a later change to the settings cannot mix
        # into it; the file is written on the writer thread (see _SettingsWriter).
        path = SETTINGS_FILE_NAME
        try:
            text = self._settings_json()
        except Exception as exc:
            logger.exception("Could not serialize the settings; not saved")
            _report_save_failure(exc)
            return
        seq = _WRITER.submit(path, text)
        if timeout:
            _WRITER.wait(path, seq, timeout)

    def _settings_json(self) -> str:
        """The settings as written to the file (keys this version knows)."""
        return self.model_dump_json(indent=2, exclude_defaults=True)

    def _write_settings(self) -> None:
        """Write the settings now, on this thread: what ``flush`` does on its own."""
        _WRITER.write_now(SETTINGS_FILE_NAME, self._settings_json())


Settings = SettingsV1


def _unknown_keys(
    cls: type[BaseModel], data: dict[str, Any], path: tuple[str, ...] = ()
) -> list[tuple[tuple[str, ...], Any]]:
    """The ``(path, value)`` of every key in *data* that *cls* does not know.

    Nested sections are searched as ``_good_data_only`` does; retired keys are
    left out.
    """
    found: list[tuple[tuple[str, ...], Any]] = []
    for key, value in data.items():
        key_path = (*path, key)
        if key_path in _RETIRED_KEYS:
            continue
        field = cls.model_fields.get(key)
        if field is None:
            found.append((key_path, value))
        elif (section := _model_annotation(field)) is not None and isinstance(
            value, dict
        ):
            found.extend(_unknown_keys(section, value, key_path))
    return found


def _with_unknown_keys(path: Path, text: str) -> str:
    """Return *text* plus the keys of the file at *path* this version does not know.

    So a file written by a newer version keeps that version's keys when an older
    one rewrites it. With nothing to add, *text* is returned unchanged.
    """
    try:
        on_disk = json.loads(path.read_text(errors="ignore"))
    except (OSError, ValueError):
        return text
    if not isinstance(on_disk, dict):
        return text
    unknown = _unknown_keys(SettingsV1, on_disk)
    if not unknown:
        return text
    merged = json.loads(text)
    for key_path, value in unknown:
        parent = merged
        for key in key_path[:-1]:
            parent = parent.setdefault(key, {})
        parent[key_path[-1]] = value
    return json.dumps(merged, indent=2, ensure_ascii=False)


_REPLACE_ATTEMPTS = 10


def _report_save_failure(exc: BaseException) -> None:
    """Show a failed save as an error notification (it is also logged by the caller).

    The write used to run on a bare thread, so a failure reached the thread
    excepthook, which does this. Never raises.
    """
    with contextlib.suppress(Exception):
        from pymmcore_gui._exceptions import report_background_exception

        report_background_exception(exc, context="settings save")


_BACKUP_MIN_INTERVAL_S = 600
_BACKUP_KEEP = 50
_BACKUP_DIR_NAME = "settings_backups"
_BACKUP_STAMP_FORMAT = "%Y%m%d-%H%M%S"
_BACKUP_NAME = re.compile(r"(\d{8}-\d{6})(?:-(\d+))?")


def _backup_clock() -> datetime:
    """The UTC time that names and ages settings backups (a seam for tests)."""
    return datetime.now(timezone.utc)


def _list_backups(folder: Path, stem: str) -> list[tuple[datetime, Path]]:
    """The backups ``<stem>.<stamp>[-<n>].json`` in *folder*, oldest first."""
    keyed = []
    for p in folder.glob(f"{stem}.*.json"):
        m = _BACKUP_NAME.fullmatch(p.name[len(stem) + 1 : -len(".json")])
        if m is None or not p.is_file():
            continue  # not one of ours: never counted, never pruned
        try:
            when = datetime.strptime(m[1], _BACKUP_STAMP_FORMAT).replace(
                tzinfo=timezone.utc
            )
        except ValueError:
            continue
        keyed.append(((m[1], int(m[2] or 0)), when, p))
    keyed.sort(key=lambda k: k[0])  # by name sorts by time, a "-n" suffix after
    return [(when, p) for _, when, p in keyed]


def _backup_before_write(path: Path, new_text: str) -> None:
    """Keep a copy of the settings file *path* before *new_text* replaces it.

    Copies the file's current bytes to ``settings_backups/<stem>.<UTC stamp>.json``
    beside it, if it holds a JSON object that differs from the newest backup and
    either that backup is at least ``_BACKUP_MIN_INTERVAL_S`` old (or there is
    none) or *new_text* lacks a top-level key the file has (a section dropped, as
    when the settings reset to defaults). Keeps the newest ``_BACKUP_KEEP``.
    Best effort: never raises, so it can never stop the write.
    """
    try:
        try:
            old_bytes = path.read_bytes()
        except OSError:
            return  # no file yet, or unreadable: nothing to keep
        try:
            old = json.loads(old_bytes)
        except ValueError:
            return  # not JSON: the corrupt-file handling covers it
        if not isinstance(old, dict):
            return
        folder = path.parent / _BACKUP_DIR_NAME
        stem = path.stem
        now = _backup_clock()
        existing = _list_backups(folder, stem) if folder.is_dir() else []
        if existing:
            newest_time, newest = existing[-1]
            if newest.read_bytes() == old_bytes:
                return
            if (now - newest_time).total_seconds() < _BACKUP_MIN_INTERVAL_S:
                try:
                    new = json.loads(new_text)
                except ValueError:
                    return
                if not isinstance(new, dict) or not (old.keys() - new.keys()):
                    return
        folder.mkdir(parents=True, exist_ok=True)
        base = f"{stem}.{now.strftime(_BACKUP_STAMP_FORMAT)}"
        target = folder / f"{base}.json"
        n = 0
        while True:
            try:
                with target.open("xb") as f:  # never overwrite a backup
                    f.write(old_bytes)
                break
            except FileExistsError:
                n += 1
                target = folder / f"{base}-{n}.json"
        logger.info("Settings backed up to %s", target)
        with contextlib.suppress(Exception):
            for _, stale in _list_backups(folder, stem)[:-_BACKUP_KEEP]:
                with contextlib.suppress(OSError):
                    stale.unlink()
    except Exception:
        with contextlib.suppress(Exception):
            logger.warning("Could not back up %s before writing", path, exc_info=True)


def _write_file_atomic(path: Path, text: str) -> None:
    """Replace the file at *path* with *text*; never raises.

    The text goes to a temporary file in the same directory, is flushed and
    fsynced, and is then renamed over *path*, so *path* always holds either the
    previous file or the new one in full. A failure is logged and leaves the
    previous file as it was. If *path* is a symbolic link, its target is replaced
    and the link stays; the mode of an existing file is kept. A file that could
    not be opened when the settings were read is renamed first, so what it held
    is kept.
    """
    given = path
    with contextlib.suppress(OSError, ValueError):
        if path.is_symlink():
            path = Path(os.path.realpath(path))
    tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    try:
        try:
            text = _with_unknown_keys(path, text)
        except Exception:
            logger.exception("Could not merge unknown keys of %s; not kept", path)
        # Same encoding and newline handling as Path.write_text, so the bytes
        # written for a given text are those of the earlier in-place write.
        with tmp.open("w", errors="ignore") as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        if given in _NOT_COPIED:
            try:
                kept = _move_aside(path)
            except FileNotFoundError:
                kept = None  # the file is gone: nothing to keep
            # Any other OSError ends this save (handled below): the file is still
            # there and is not replaced; it stays noted, so the next save tries again.
            _NOT_COPIED.discard(given)
            if kept is not None:
                logger.error("The unreadable settings file is kept as %s", kept)
        if os.name == "posix" and path.exists():
            with contextlib.suppress(OSError):
                shutil.copymode(path, tmp)
        for attempt in range(_REPLACE_ATTEMPTS):
            try:
                os.replace(tmp, path)
                break
            except PermissionError:
                # Windows: another process holds the file open for a moment
                if attempt == _REPLACE_ATTEMPTS - 1:
                    raise
                time.sleep(0.02 * (attempt + 1))
        if os.name == "posix":
            with contextlib.suppress(OSError):
                fd = os.open(path.parent, os.O_RDONLY)
                try:
                    os.fsync(fd)
                finally:
                    os.close(fd)
    except Exception as exc:
        logger.exception(
            "Could not save the settings to %s; the previous file is unchanged", path
        )
        _report_save_failure(exc)
        with contextlib.suppress(OSError):
            tmp.unlink(missing_ok=True)


class _SettingsWriter:
    """Writes the settings file, one write at a time, newest text last.

    ``submit`` queues a text and returns at once; one thread writes the queued
    texts and ends when none is left (so interpreter exit waits for a pending
    write, and no thread is left idle). Texts queued for the same file while a
    write is running replace each other: only the newest is written. Every text
    carries a sequence number, and a text older than one already written to its
    file is never written.
    """

    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._io_lock = threading.Lock()
        self._seq = 0
        self._pending: dict[Path, tuple[int, str]] = {}
        self._written: dict[Path, int] = {}
        self._thread: threading.Thread | None = None
        self._last_thread: threading.Thread | None = None

    def submit(self, path: Path, text: str) -> int:
        """Queue *text* for *path*; return its sequence number."""
        with self._cond:
            self._seq += 1
            seq = self._seq
            self._pending[path] = (seq, text)
            if self._thread is not None:
                return seq
            thread = threading.Thread(target=self._run, name="pmm-settings-writer")
            self._thread = self._last_thread = thread
        try:
            thread.start()
        except RuntimeError:
            # no new threads at interpreter shutdown: write on this thread
            with self._cond:
                self._last_thread = None
            self._run()
        return seq

    def write_now(self, path: Path, text: str) -> None:
        """Write *text* to *path* on this thread, after any write in progress."""
        with self._cond:
            self._seq += 1
            seq = self._seq
            if (pending := self._pending.get(path)) is not None and pending[0] < seq:
                del self._pending[path]
        self._write(path, seq, text)

    def wait(self, path: Path, seq: int, timeout: float | None) -> bool:
        """Wait until text *seq* (or a newer one) for *path* has been written."""
        with self._cond:
            return self._cond.wait_for(
                lambda: self._written.get(path, 0) >= seq, timeout
            )

    def wait_idle(self, timeout: float | None) -> bool:
        """Wait until nothing is queued and the writer thread has ended."""
        with self._cond:
            idle = self._cond.wait_for(
                lambda: self._thread is None and not self._pending, timeout
            )
            thread = self._last_thread
        if idle and thread is not None and thread is not threading.current_thread():
            thread.join(timeout)
            return not thread.is_alive()
        return idle

    def _write(self, path: Path, seq: int, text: str) -> None:
        with self._io_lock:
            try:
                with self._cond:
                    if self._written.get(path, 0) >= seq:
                        return  # a newer text is already on disk
                _backup_before_write(path, text)
                _write_file_atomic(path, text)
            finally:
                with self._cond:
                    self._written[path] = max(self._written.get(path, 0), seq)
                    self._cond.notify_all()

    def _run(self) -> None:
        while True:
            with self._cond:
                if not self._pending:
                    self._thread = None
                    self._cond.notify_all()
                    return
                path = next(iter(self._pending))
                seq, text = self._pending.pop(path)
            try:
                self._write(path, seq, text)
            except Exception:
                # Whatever went wrong, the loop must reach the branch above that
                # clears ``_thread``: else no write is ever started again.
                with contextlib.suppress(Exception):
                    logger.exception("Settings writer: write of %s failed", path)


_WRITER = _SettingsWriter()
# A flush made by an exit callback (these run after the interpreter has joined
# its threads) is finished here, and not cut off while it is being written.
atexit.register(lambda: _WRITER.wait_idle(10))


def reset_to_defaults() -> None:
    """Erase user settings and reset to defaults."""
    global _GLOBAL_SETTINGS
    if TESTING or os.getenv("MMGUI_NO_SETTINGS"):  # pragma: no cover
        return
    # a write still queued must not bring the file back
    _WRITER.wait_idle(timeout=10)
    SETTINGS_FILE_NAME.unlink(missing_ok=True)
    _GLOBAL_SETTINGS = SettingsV1()
