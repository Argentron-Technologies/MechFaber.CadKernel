# Applies the OCCT source patches this shim requires.
#
#   cmake -DOCCT_ROOT=<occt source root> -P apply-occt-patches.cmake
#
# A CMake script rather than a .ps1 plus a .sh, so there is ONE implementation for
# Windows, Linux and macOS -- and cmake is already a hard requirement.
#
# Both patches are now COMMITS on our OCCT branch (third_party/OCCT, the
# mechfaber/<version> branch of Argentron-Technologies/OCCT; see its
# MECHFABER-PATCHES.md). On that tree this script finds them present and only
# verifies them -- which still matters, because losing either is a link error or a
# crash, not a visible diff. On a plain upstream tree it applies them: idempotent
# targeted edits, each verified after writing.
#
# Every patch must be:
#   - idempotent: re-running is a no-op
#   - verified: the script fails if the edit did not take
#   - loud on loss: a missing patch produces a LINK ERROR, never a silent
#     behaviour change
#
# ---------------------------------------------------------------------------
# PATCH 1 -- export BRepExtrema_OverlapTool
#
# BRepExtrema_OverlapTool declares its constructors, LoadTriangleSets and Perform in
# a PUBLIC header but without Standard_EXPORT, so those symbols are absent from
# TKTopAlgo's export table. Only RejectNode and Accept are exported. The class is
# therefore usable inside OCCT (which is how BRepExtrema_ShapeProximity uses it) and
# unusable from outside:
#
#   error LNK2019: unresolved external symbol
#       BRepExtrema_OverlapTool::LoadTriangleSets
#
# The definitions exist in BRepExtrema_OverlapTool.cxx, so this is an oversight
# rather than an intentional restriction. Worth reporting upstream.
#
# NOTE: patch 2 (Draco) is the one exception to "loud on loss" -- losing it produces
# an access violation rather than a link error. See its own header below.
#
# WHY WE NEED IT. The tool is the only way to run a triangle-pair overlap traversal
# against PRE-BUILT triangle sets. BRepExtrema_ShapeProximity builds its
# BRepExtrema_TriangleSet -- and the BVH over every triangle -- inside its own
# constructor, on every call, measured at 14 ms for one pair against 0.4 ms for the
# exact solver on the same analytic shapes. Over a 528-pair sweep that rebuilds each
# part's tree about 32 times. Caching one set per part and reusing this tool turns
# BVH construction from O(pairs) into O(parts).
#
# The alternative was writing the traversal and its triangle predicates ourselves.
# Rejected deliberately: exact triangle-triangle distance needs 6 vertex-face and 9
# edge-edge tests plus segment-triangle crossing, and a subtly wrong result there is
# a plausible-but-wrong number -- the exact failure mode that has cost the most time
# on this project. OCCT already ships and exercises those predicates.
#
# NO LONGER USED BY THE SHIM, as of 8.0.1-alpha.22. Posing a part without rebuilding
# its BVH means applying a transform during traversal, and OverlapTool reads its
# operands' vertices directly with nowhere to put one -- so shim_scene.cpp now runs
# its own traversal and triangle predicates after all, verified by the self-test
# against exact B-rep distances. The patch is kept because it is harmless and
# removing it would force a kernel rebuild for no gain.
# ---------------------------------------------------------------------------

cmake_minimum_required(VERSION 3.16)

if(NOT DEFINED OCCT_ROOT)
  message(FATAL_ERROR "Pass -DOCCT_ROOT=<occt source root>")
endif()

set(_applied 0)
set(_already 0)

# --- helper: one idempotent, verified replacement --------------------------
function(patch_line FILE_PATH FROM TO LABEL)
  if(NOT EXISTS "${FILE_PATH}")
    message(FATAL_ERROR "Patch target missing: ${FILE_PATH}")
  endif()

  file(READ "${FILE_PATH}" _content)

  # LITERAL searches, via string(FIND). CMake's MATCHES is a REGEX operator, and
  # these needles contain parentheses -- "BRepExtrema_OverlapTool()" would be read
  # as an empty capture group and never match.
  string(FIND "${_content}" "${TO}" _has_patched)
  if(NOT _has_patched EQUAL -1)
    set(_already 1 PARENT_SCOPE)
    return()
  endif()

  string(FIND "${_content}" "${FROM}" _has_original)
  if(_has_original EQUAL -1)
    message(FATAL_ERROR
            "Patch '${LABEL}' does not apply: neither the original nor the patched "
            "text was found in ${FILE_PATH}. The OCCT version may have changed.")
  endif()

  string(REPLACE "${FROM}" "${TO}" _content "${_content}")
  file(WRITE "${FILE_PATH}" "${_content}")

  # Verify, rather than trusting the write.
  file(READ "${FILE_PATH}" _check)
  string(FIND "${_check}" "${TO}" _verified)
  if(_verified EQUAL -1)
    message(FATAL_ERROR "Patch '${LABEL}' wrote but did not verify in ${FILE_PATH}")
  endif()

  message(STATUS "  patched: ${LABEL}")
  set(_applied 1 PARENT_SCOPE)
endfunction()

set(_overlap_hxx
    "${OCCT_ROOT}/src/ModelingAlgorithms/TKTopAlgo/BRepExtrema/BRepExtrema_OverlapTool.hxx")

message(STATUS "Applying OCCT patches in ${OCCT_ROOT}")

# NOTE: no trailing semicolons in these needles. A ";" inside a CMake quoted
# argument is ambiguous with the list separator, and "\;" is not portable across
# CMake versions. The declarations are unique without it -- "OverlapTool()" with
# adjacent parentheses cannot match the two-argument constructor.
patch_line("${_overlap_hxx}"
           "  BRepExtrema_OverlapTool()"
           "  Standard_EXPORT BRepExtrema_OverlapTool()"
           "export BRepExtrema_OverlapTool default ctor")

patch_line("${_overlap_hxx}"
           "  BRepExtrema_OverlapTool(const occ::handle<BRepExtrema_TriangleSet>& theSet1,"
           "  Standard_EXPORT BRepExtrema_OverlapTool(const occ::handle<BRepExtrema_TriangleSet>& theSet1,"
           "export BRepExtrema_OverlapTool two-set ctor")

patch_line("${_overlap_hxx}"
           "  void LoadTriangleSets(const occ::handle<BRepExtrema_TriangleSet>& theSet1,"
           "  Standard_EXPORT void LoadTriangleSets(const occ::handle<BRepExtrema_TriangleSet>& theSet1,"
           "export BRepExtrema_OverlapTool::LoadTriangleSets")

patch_line("${_overlap_hxx}"
           "  void Perform(const double theTolerance = 0.0)"
           "  Standard_EXPORT void Perform(const double theTolerance = 0.0)"
           "export BRepExtrema_OverlapTool::Perform")

# ---------------------------------------------------------------------------
# PATCH 2 -- set the Draco mesh's point count
#
# RWGltf_CafWriter builds a draco::Mesh by adding attributes and then calling
# Mesh::SetFace per triangle. It never calls Mesh::set_num_points, so the mesh is
# handed to the encoder claiming ZERO points while its faces index real vertices.
#
# draco::PointCloud::CreateAttribute does
#
#     num_attribute_values = std::max(num_points_, num_attribute_values)
#
# so the attribute buffers are still sized correctly and nothing looks wrong. What
# breaks is everything that walks the mesh by POINT rather than by attribute value:
#
#   compression level 0-3   MESH_PREDICTION_GEOMETRIC_NORMAL (and the portable
#                           texcoord predictor) -- selected only at speed < 4
#   compression level 10    MeshSequentialEncoder -- selected only at speed == 10
#
# Both index a corner table sized from num_points(), i.e. sized 0, using vertex ids
# taken from the faces. MEASURED, before this patch, on a 10 mm box with default
# meshing: levels 0, 1, 2, 3 and 10 take an access violation (0xC0000005) inside
# TKDEGLTF; levels 4-9 are fine, because parallelogram and difference prediction
# never consult the point count. So exactly half the documented range of OCCT's own
# RWGltf_DracoParameters::CompressionLevel crashes the process.
#
# THIS PATCH IS NOT LOUD ON LOSS -- and it is the only one that is not. Losing it
# does not fail to link and does not change a number; it reinstates a process-killing
# crash on five of eleven settings. The self-test therefore exercises every level
# rather than trusting the patch to be present.
#
# Worth reporting upstream: the fix is one line and the crash is in a shipped,
# documented parameter range.
# ---------------------------------------------------------------------------

set(_gltf_writer
    "${OCCT_ROOT}/src/DataExchange/TKDEGLTF/RWGltf/RWGltf_CafWriter.cxx")

# Anchored on the POSITION attribute's Init argument list, which appears exactly once
# -- writeNormalsToDracoMesh has the same "sizeof(float) * 3" but not the same
# attribute type. Single-line, so no assumption about the file's line endings.
#
# The ";" here is written plainly, NOT as "\;". Inside a CMake *quoted* argument a
# semicolon is a literal character and needs no escaping -- and "\;" is not unescaped
# on the way through, so escaping it writes a backslash into the C++ source and the
# translation unit stops compiling. The note above about semicolons applies to
# unquoted arguments, which these are not.
#
# Placed before AddAttribute, so the std::max in CreateAttribute stays a no-op rather
# than becoming a resize.
patch_line("${_gltf_writer}"
           "  const int              anId = theMesh.AddAttribute(anAttr, true, uint32_t(theNodes.Size()))"
           "  theMesh.set_num_points(uint32_t(theNodes.Size()));\n  const int              anId = theMesh.AddAttribute(anAttr, true, uint32_t(theNodes.Size()))"
           "set draco::Mesh point count")

# --- report ----------------------------------------------------------------
file(READ "${_overlap_hxx}" _final)
string(REGEX MATCHALL
       "Standard_EXPORT[ \t]+(void[ \t]+)?(BRepExtrema_OverlapTool|LoadTriangleSets|Perform)"
       _exports "${_final}")
list(LENGTH _exports _export_count)

if(_export_count LESS 4)
  message(FATAL_ERROR
          "Expected at least 4 exported OverlapTool members after patching, found ${_export_count}")
endif()

# Patch 2 cannot be verified by a link error, so verify it here.
file(READ "${_gltf_writer}" _gltf_final)
string(FIND "${_gltf_final}" "theMesh.set_num_points" _has_num_points)
if(_has_num_points EQUAL -1)
  message(FATAL_ERROR
          "The Draco point-count patch is absent from ${_gltf_writer}. Draco "
          "compression levels 0-3 and 10 would take an access violation.")
endif()

if(_applied)
  message(STATUS "OCCT patches applied. TKTopAlgo must be REBUILT for the new exports to appear.")
elseif(_already)
  message(STATUS "OCCT patches already present; nothing to do.")
endif()
