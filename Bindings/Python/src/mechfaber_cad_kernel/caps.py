"""Capability flags.

An adapter lists the optional operations it implements in Kernel.capabilities. Callers check a flag where they
have an alternative; otherwise they call, and the adapter raises KernelError("Unsupported"). The conformance
suite skips the tests of capabilities an adapter does not claim, and lists them.
"""
from __future__ import annotations

import enum


class Cap(str, enum.Enum):
    SWEEP_LAWS = "sweep_laws"                  # sweep with twist / end scale / rails
    SCREW = "screw"                            # exact helical sweep
    THREAD_CATALOGUE = "thread_catalogue"      # thread profiles by designation (thread_section, thread_groove)
    SURFACE_RULED = "surface_ruled"
    SURFACE_FILL = "surface_fill"
    SURFACE_NETWORK = "surface_network"
    SURFACE_GRID = "surface_grid"
    SURFACE_RATIONAL_GRID = "surface_rational_grid"
    VARIABLE_FILLET = "variable_fillet"
    CHAMFER_ANGLE = "chamfer_angle"
    DRAFT = "draft"
    THICKEN = "thicken"
    OFFSET_SHEET = "offset_sheet"
    SECTION = "section"                        # planar section in one step (callers fall back to split)
    HLR = "hlr"
    MESH_IMPORT = "mesh_import"
    IMPRINT = "imprint"
    PROJECT = "project"
    EXTRUDE_TO = "extrude_to"
    MERGE_FACES = "merge_faces"
    CURVE_OFFSET = "curve_offset"
    INTERPOLATE = "interpolate"
    CERTIFIED_DISTANCE = "certified_distance"  # distance brackets may be "undecided"; exact kernels: lower == upper
    STEP = "step"
    NATIVE_FORMAT = "native_format"
    PROFILE_FAST_PATH = "profile_fast_path"    # extrude / revolve / sweep of 2D line-arc profiles directly
    WEDGE = "wedge"
