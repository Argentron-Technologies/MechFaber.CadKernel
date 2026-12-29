"""mechfaber_cad_kernel: the kernel SPI faber is written against.

    kernels (solidcore now; others later) -> adapters -> mechfaber_cad_kernel (this SPI) -> faber

This package holds the contract only: the Kernel Protocol (spi), neutral data types (types), the neutral error
model (errors), capability flags (caps), the adapter registry (registry) and the conformance suite
(mechfaber_cad_kernel.conformance). Adapters live in their own packages (adapters/<id>/src/mechfaber_cad_<id>).
"""
from __future__ import annotations

SPI_VERSION = "1.0"

from . import errors, types  # noqa: E402
from .caps import Cap  # noqa: E402
from .errors import KernelError  # noqa: E402
from .registry import available, default_id, get_kernel, register, select  # noqa: E402
from .spi import Kernel, Stats, spi_methods  # noqa: E402

__all__ = ["SPI_VERSION", "Cap", "Kernel", "KernelError", "Stats", "available", "default_id", "errors",
           "get_kernel", "register", "select", "spi_methods", "types"]
