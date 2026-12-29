"""Deprecated alias (0.3.0 only): the cadkernel package is now mechfaber_cad_kernel (pip install mechfaber-cad-kernel).

``import cadkernel`` gives the mechfaber_cad_kernel module itself, and ``cadkernel.<sub>`` (cadkernel.types,
cadkernel.registry, cadkernel.errors, ...) the same module objects as ``mechfaber_cad_kernel.<sub>``, so old
adapters, tools and pickles keep working. Warns DeprecationWarning; removed in the next release.
"""
from mechfaber_cad_kernel._compat import alias

alias("cadkernel", "mechfaber_cad_kernel", "mechfaber-cad-kernel")
