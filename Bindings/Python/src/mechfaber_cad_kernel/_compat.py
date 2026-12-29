"""The old import names, for one release (0.3.0): ``faber``, ``cadkernel`` and ``cadkernel_solidcore`` are thin
packages that call alias() and become the renamed packages (mechfaber_cad_engine, mechfaber_cad_kernel,
mechfaber_cad_solidcore).

alias(old, new) puts the new package itself in sys.modules under the old name, and a finder on sys.meta_path
answers every ``old.<sub>`` import with the module object of ``new.<sub>`` (imported on first use), so
``import faber._backend`` and ``import mechfaber_cad_engine._backend`` give the same object: one module state,
and isinstance/identity hold across the two names. Pickles written with the old module paths load through it.
"""
from __future__ import annotations

import importlib
import importlib.abc
import importlib.machinery
import importlib.util
import sys
import warnings
from types import ModuleType
from typing import Any, Sequence

_ALIASES: dict[str, str] = {}      # old top-level name -> new


class _Loader(importlib.abc.Loader):
    def __init__(self, target: str) -> None:
        self.target = target
        self._spec: Any = None

    def create_module(self, spec: importlib.machinery.ModuleSpec) -> ModuleType:
        mod = importlib.import_module(self.target)
        self._spec = mod.__spec__          # the import system sets __spec__ on what we return; put it back after
        return mod

    def exec_module(self, module: ModuleType) -> None:
        module.__spec__ = self._spec


class _Finder(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname: str, path: Sequence[str] | None = None,
                  target: ModuleType | None = None) -> importlib.machinery.ModuleSpec | None:
        top, dot, rest = fullname.partition(".")
        new = _ALIASES.get(top)
        if new is None or not dot:
            return None
        name = f"{new}.{rest}"
        if importlib.util.find_spec(name) is None:
            return None
        return importlib.machinery.ModuleSpec(fullname, _Loader(name), is_package=False)


_FINDER = _Finder()


def alias(old: str, new: str, dist: str) -> ModuleType:
    """Make the package ``old`` the package ``new`` (call it from old/__init__.py). Warns once (DeprecationWarning)."""
    warnings.warn(f"the package {old!r} is renamed {new!r} (pip install {dist}); import {new} instead: "
                  f"{old!r} is a deprecated alias and goes in the next release", DeprecationWarning, stacklevel=3)
    mod = importlib.import_module(new)
    _ALIASES[old] = new
    if _FINDER not in sys.meta_path:
        sys.meta_path.insert(0, _FINDER)
    for name, m in list(sys.modules.items()):           # submodules already imported under the new name
        if name.startswith(new + "."):
            sys.modules.setdefault(old + name[len(new):], m)
    sys.modules[old] = mod
    return mod
