import json
import math
import numbers
import os
import threading
import warnings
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
    WrapSerializer,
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


class BaseMMSettings(BaseSettings):
    """Config shared across all settings subclasses."""

    model_config = SettingsConfigDict(
        # don't fail if an extra key is present.  just ignore it
        # (this is important for backwards compatibility)
        # note: this could also be "include", if we want an older version of the app
        # to be able to open a newer version's settings file, without losing data
        extra="ignore",
    )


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
            return {}

        values = json.loads(content)
        if not isinstance(values, dict):
            raise ValueError("Settings file does not contain a dictionary.")
        return values

    def _read_settings(self) -> dict[str, Any]:
        """Return the settings values from the source."""
        try:
            return MMGuiUserPrefsSource.values()
        except Exception as e:
            # Never block the application from starting because of a settings file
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
        return _good_data_only(SettingsV1, values, warn=True)

    def get_field_value(
        self, field: FieldInfo, field_name: str
    ) -> tuple[Any, str, bool]:
        """Return the value for a field (required by ABC)."""
        # Nothing to do here. Only implement the return statement to make mypy happy
        return None, "", False  # pragma: no cover


def _good_data_only(
    cls: type[BaseModel], data: dict[str, Any], warn: bool = True
) -> dict[str, Any]:
    """Attempt to extract only the good fields from `data` that are valid for `cls`."""
    cleaned: dict[str, Any] = {}
    model_fields = cls.model_fields
    for key, value in data.items():
        if key in model_fields:
            # check whether the value is valid for the field
            field = model_fields[key]
            annotation = field.annotation
            if isinstance(annotation, type) and issubclass(annotation, BaseModel):
                if isinstance(value, dict):
                    cleaned[key] = _good_data_only(annotation, value, warn=warn)
                elif warn:
                    # null, a number, a list...: the section keeps its defaults
                    warnings.warn(
                        f"Could not validate key {key!r} from settings file: "
                        f"expected an object, got {value!r}",
                        RuntimeWarning,
                        stacklevel=2,
                    )
            else:
                try:
                    TypeAdapter(field.annotation).validate_python(value)
                    cleaned[key] = value
                except ValidationError as e:
                    if warn:
                        warnings.warn(
                            f"Could not validate key {key!r} from settings file: {e}",
                            RuntimeWarning,
                            stacklevel=2,
                        )
        elif warn:
            # user supplied something that doesn't exist in the model
            # ignore it, but warn the user
            warnings.warn(
                f"Key {key!r} from settings file not found in model.",
                RuntimeWarning,
                stacklevel=2,
            )
            # we still include it for backwards compatibility
            # it could be an additional function that "cleans" settings.
            cleaned[key] = value
    return cleaned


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


class EpiSettingsV1(BaseMMSettings):
    """Epifluorescence (EPI) mode settings: the TGLED card's LED channels."""

    card_address: str = "37"
    """Tiger card address of the TGLED. Only devices at this address are LEDs
    for EPI; ``LED:X:31`` (an X-axis LED on the XY card) is never touched."""
    leds: list[EpiLedChannel] = Field(default_factory=_default_epi_leds)
    camera: EpiCameraSettingsV1 = Field(default_factory=EpiCameraSettingsV1)
    """The Orca camera identity (defaults to the rig's Orca Flash4.0 V2)."""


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
        # write in another thread, so we don't block the main thread
        thread = threading.Thread(target=self._write_settings)
        thread.start()
        if timeout:
            thread.join(timeout)

    def _write_settings(self) -> None:
        json_str = self.model_dump_json(indent=2, exclude_defaults=True)
        SETTINGS_FILE_NAME.write_text(json_str, errors="ignore")


Settings = SettingsV1


def reset_to_defaults() -> None:
    """Erase user settings and reset to defaults."""
    global _GLOBAL_SETTINGS
    if TESTING or os.getenv("MMGUI_NO_SETTINGS"):  # pragma: no cover
        return
    SETTINGS_FILE_NAME.unlink(missing_ok=True)
    _GLOBAL_SETTINGS = SettingsV1()
