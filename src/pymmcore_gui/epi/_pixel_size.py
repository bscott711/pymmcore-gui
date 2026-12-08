"""The Orca's pixel size, which the main core cannot hold.

The OPM and EPI modes share one cfg whose pixel-size preset is the Kinetix value
(0.136 um). The main core cannot tell the modes apart, so in EPI mode every reader
of the pixel size takes the Orca's from the setting ``epi.camera.pixel_size_um``
through :func:`epi_pixel_size_um`; OPM keeps reading the core. See
``docs/rig-hardware-settings.md``.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

from pymmcore_gui._settings import SettingsV1
from pymmcore_gui.epi._mode import ScopeMode, current_mode

if TYPE_CHECKING:
    from pymmcore_gui._settings import EpiSettingsV1


def epi_pixel_size_um(settings: SettingsV1 | EpiSettingsV1 | None = None) -> float:
    """Return the Orca's sample-plane pixel size in um (``epi.camera.pixel_size_um``).

    *settings* is a ``SettingsV1`` or its ``epi`` section; ``None`` means the
    global settings.
    """
    if settings is None:
        settings = SettingsV1.instance()
    epi = settings.epi if isinstance(settings, SettingsV1) else settings
    return float(epi.camera.pixel_size_um)


def mode_pixel_size_um(core_value: float) -> float:
    """Return the Orca's pixel size in EPI mode, else *core_value* unchanged.

    For readers that already hold the core's pixel size (OPM: 0.136 from the cfg).
    """
    if current_mode() is ScopeMode.EPI:
        return epi_pixel_size_um()
    return core_value
