"""Finding and loading adapters.

The active kernel is: select(<id>) (the host, explicitly), else MECHFABER_CAD_KERNEL=<id> (environment; the old name
CADKERNEL is still read, after it, for one release), else the default, "solidcore". Adapters are found, in this order:
  1. register(id, factory) calls (tests, embedding applications)
  2. the entry-point group ``mechfaber_cad_kernel.adapters`` (installed distributions: ``solidcore = mechfaber_cad_solidcore:Kernel``);
     the old group ``cadkernel.adapters`` is still read, after it, for one release
  3. the built-in table below (a source checkout where the adapters are not installed)
"""
from __future__ import annotations

import importlib
import os
import sys
from pathlib import Path
from typing import Any, Callable

ENTRY_POINT_GROUP = "mechfaber_cad_kernel.adapters"
OLD_ENTRY_POINT_GROUP = "cadkernel.adapters"     # read after the new group, for one release (0.3.0)
ENV = "MECHFABER_CAD_KERNEL"
OLD_ENV = "CADKERNEL"                           # read after ENV, for one release (0.3.0)
DEFAULT_ID = "solidcore"

# id -> "module:attribute"; adapters/<id>/src is put on sys.path when the module is not importable
BUILTIN: dict[str, str] = {
    "solidcore": "mechfaber_cad_solidcore:Kernel",
    # "occt": "mechfaber_cad_occt:Kernel",          # step 10 of the plan
}

_factories: dict[str, Callable[[], Any]] = {}
_instances: dict[str, Any] = {}
_ROOT = Path(__file__).resolve().parents[2]          # cadkernel/ in a source checkout


def register(kernel_id: str, factory: Callable[[], Any]) -> None:
    """Make an adapter available under kernel_id (a class or any zero-argument callable)."""
    _factories[kernel_id] = factory
    _instances.pop(kernel_id, None)


def _entry_points() -> dict[str, Any]:
    try:
        from importlib.metadata import entry_points
        eps: Any = entry_points()
        found: dict[str, Any] = {}
        for name in (OLD_ENTRY_POINT_GROUP, ENTRY_POINT_GROUP):      # the new group wins on a clash
            group = eps.select(group=name) if hasattr(eps, "select") else eps.get(name, [])
            found.update({ep.name: ep for ep in group})
        return found
    except Exception:  # noqa: BLE001 - metadata problems never stop the built-in adapters
        return {}


def _load_spec(kernel_id: str, spec: str) -> Callable[[], Any]:
    mod_name, _, attr = spec.partition(":")
    try:
        mod = importlib.import_module(mod_name)
    except ImportError:
        src = _ROOT / "adapters" / kernel_id / "src"
        if not src.is_dir():
            raise
        sys.path.insert(0, str(src))
        mod = importlib.import_module(mod_name)
    factory: Callable[[], Any] = getattr(mod, attr)
    return factory


def available() -> list[str]:
    """Adapter ids that can be asked for (not necessarily loadable on this machine)."""
    return sorted(set(_factories) | set(_entry_points()) | set(BUILTIN))


_selected: str | None = None


def select(kernel_id: str) -> Any:
    """The host picks the process's kernel explicitly (e.g. from its own configuration): loads the adapter now
    (so a missing or incompatible one fails here, not at the first shape) and makes it the default. Takes
    precedence over the MECHFABER_CAD_KERNEL environment variable. Call it before the first shape is made (before importing
    a library that builds at import time); libraries that already hold an adapter keep it."""
    global _selected
    k = get_kernel(kernel_id)
    _selected = kernel_id
    return k


def default_id() -> str:
    """The active kernel's id: select()'s, else MECHFABER_CAD_KERNEL (environment; then the old CADKERNEL, for one
    release), else the default adapter."""
    return _selected or os.environ.get(ENV) or os.environ.get(OLD_ENV) or DEFAULT_ID


def get_kernel(kernel_id: str | None = None) -> Any:
    """The adapter instance for kernel_id (default: default_id()); one instance per id per process."""
    kid = kernel_id or default_id()
    k = _instances.get(kid)
    if k is not None:
        return k
    factory = _factories.get(kid)
    if factory is None:
        ep = _entry_points().get(kid)
        if ep is not None:
            factory = ep.load()
        elif kid in BUILTIN:
            factory = _load_spec(kid, BUILTIN[kid])
        else:
            raise LookupError(f"mechfaber_cad_kernel: no adapter {kid!r}; available: {available()}")
    k = factory()
    check_spi(k)
    _instances[kid] = k
    return k


def check_spi(k: Any) -> None:
    """Refuse an adapter built for another major SPI version."""
    from . import SPI_VERSION
    want = SPI_VERSION.split(".")[0]
    have = str(getattr(k, "spi_version", "")).split(".")[0]
    if have != want:
        raise ImportError(f"mechfaber_cad_kernel: adapter {getattr(k, 'id', k)!r} implements SPI {getattr(k, 'spi_version', '?')}, "
                          f"this mechfaber_cad_kernel is {SPI_VERSION}")
