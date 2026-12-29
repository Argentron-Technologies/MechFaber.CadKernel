"""T0 SPI conformance.

    MECHFABER_CAD_KERNEL=<id> python -m pytest cadkernel/src/mechfaber_cad_kernel/conformance -q

Tests marked with requires(Cap.X) are skipped for adapters that do not claim the capability; the session header
lists the adapter, its version and the capabilities it lacks.
"""
from __future__ import annotations

import sys
from pathlib import Path
from typing import Any

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))   # cadkernel/src in a source checkout

import mechfaber_cad_kernel  # noqa: E402
from mechfaber_cad_kernel.caps import Cap  # noqa: E402


def pytest_report_header(config: Any) -> list[str]:
    k = mechfaber_cad_kernel.get_kernel()
    missing = sorted(c.value for c in Cap if c not in k.capabilities)
    return [f"mechfaber_cad_kernel SPI {mechfaber_cad_kernel.SPI_VERSION}; adapter {k.id}: {k.version}",
            f"capabilities not claimed (their tests skip): {missing or 'none'}"]


def pytest_configure(config: Any) -> None:
    config.addinivalue_line("markers", "requires(cap): skip unless the adapter claims the capability")


def pytest_collection_modifyitems(config: Any, items: list[Any]) -> None:
    k = mechfaber_cad_kernel.get_kernel()
    for item in items:
        for m in item.iter_markers("requires"):
            for cap in m.args:
                if cap not in k.capabilities:
                    item.add_marker(pytest.mark.skip(reason=f"adapter {k.id} lacks {cap.value}"))


@pytest.fixture(scope="session")
def k() -> Any:
    return mechfaber_cad_kernel.get_kernel()
