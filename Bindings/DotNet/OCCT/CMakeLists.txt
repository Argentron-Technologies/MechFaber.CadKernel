# occt_shim -- the native half of the MechFaber.CadKernel.OCCT SDK.
#
# Produces exactly ONE shared library per RID (occt_shim.dll / libocct_shim.so /
# libocct_shim.dylib) which the managed package ships under
# runtimes/<rid>/native/.
#
# Configure against an existing OCCT install:
#   cmake -S dotnet -B build/win-x64 -DCMAKE_BUILD_TYPE=Release \
#         -DOpenCASCADE_DIR=<occt-install>/cmake
#
# See build/build-native.ps1 (Windows) and build/build-native.sh (Unix).

cmake_minimum_required(VERSION 3.21)

project(occt_shim
        VERSION 8.0.2
        DESCRIPTION "Flat C ABI over Open CASCADE Technology for .NET"
        LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)          # matches OCCT 8.0's own default
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Hide everything that is not explicitly OCCT_API. This keeps the exported surface
# identical on every platform and stops OCCT's own symbols leaking out of our
# library, which would cause duplicate-symbol grief for a consumer that also loads
# OCCT.
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(OpenCASCADE REQUIRED)

message(STATUS "OCCT ${OpenCASCADE_VERSION} from ${OpenCASCADE_INSTALL_PREFIX}")

if(NOT OpenCASCADE_VERSION VERSION_GREATER_EQUAL 8.0.0)
  message(FATAL_ERROR
          "This shim targets OCCT 8.x. Found ${OpenCASCADE_VERSION}. The 7.x "
          "toolkit names (TKSTEP/TKSTL) differ from 8.x (TKDESTEP/TKDESTL).")
endif()

add_library(occt_shim SHARED
            shim/src/shim_core.cpp
            shim/src/shim_shape.cpp
            shim/src/shim_prim.cpp
            shim/src/shim_mesh.cpp
            shim/src/shim_exchange.cpp
            shim/src/shim_measure.cpp
            shim/src/shim_inspect.cpp
            shim/src/shim_bores.cpp
            shim/src/shim_bounds.cpp
            shim/src/shim_volume.cpp
            shim/src/shim_section.cpp
            shim/src/shim_section_mesh.cpp
            shim/src/shim_scene.cpp
            shim/src/shim_rays.cpp
            shim/src/shim_init.cpp
            shim/src/shim_gltf.cpp
            shim/src/shim_gltf_read.cpp)

target_include_directories(occt_shim
                           PUBLIC  shim/include
                           PRIVATE shim/src)

target_compile_definitions(occt_shim PRIVATE OCCT_SHIM_BUILD)

# Precompile the common OCCT headers. Every translation unit pulls in
# TopoDS_Shape, Standard_Failure and the gp_* primitives, and those alone are a few
# thousand lines of templates apiece -- which is why adding one export otherwise
# costs far more than the export's own code.
#
# Only genuinely universal headers belong here. Putting BRepAlgoAPI_* or RWGltf_* in
# the PCH would slow down the files that do not need them.
target_precompile_headers(occt_shim PRIVATE shim/src/shim_common.hpp)

# ccache/sccache when present. The shim is recompiled far more often than OCCT, and
# a warm cache turns a one-line change into a link.
#
# NOTE: the Visual Studio generator IGNORES CXX_COMPILER_LAUNCHER, so this only
# takes effect with Ninja or Makefiles.
find_program(OCCT_SHIM_CCACHE NAMES ccache sccache)
if(OCCT_SHIM_CCACHE)
  message(STATUS "Using compiler cache: ${OCCT_SHIM_CCACHE}")
  set_target_properties(occt_shim PROPERTIES CXX_COMPILER_LAUNCHER "${OCCT_SHIM_CCACHE}")
endif()

# Toolkit names verified against src/*/TOOLKITS.cmake in OCCT 8.0.1 (unchanged in 8.0.2).
# DataExchange was renamed in 8.0: TKSTEP -> TKDESTEP, TKSTL -> TKDESTL.
target_link_libraries(occt_shim PRIVATE
                      # FoundationClasses
                      TKernel
                      TKMath
                      # ModelingData -- TopAbs lives in TKG3d, GProp in TKGeomBase
                      TKG2d
                      TKG3d
                      TKGeomBase
                      TKBRep
                      # ModelingAlgorithms
                      TKGeomAlgo
                      TKTopAlgo
                      TKPrim
                      TKBO
                      TKBool
                      TKFillet
                      TKOffset
                      TKShHealing
                      TKMesh
                      # ApplicationFramework -- required transitively by XCAF, which
                      # RWGltf_CafWriter cannot work without.
                      TKCDF
                      TKLCAF
                      TKCAF
                      TKBin
                      TKBinL
                      # DataExchange
                      TKDE
                      TKXSBase
                      TKDESTEP
                      TKDEIGES
                      TKDESTL
                      TKXCAF
                      TKBinXCAF
                      TKRWMesh
                      TKDEGLTF)

if(MSVC)
  target_compile_options(occt_shim PRIVATE /W4 /permissive- /EHsc /utf-8 /bigobj)
  # OCCT headers are not warning-clean at /W4; do not let that fail our build.
  target_compile_options(occt_shim PRIVATE /wd4100 /wd4267)
  # /MP gives file-level parallelism inside the project. Without it MSVC compiles
  # each project's files serially and a 32-core machine sat at 10% utilisation.
  target_compile_options(occt_shim PRIVATE /MP)
else()
  target_compile_options(occt_shim PRIVATE -Wall -Wextra -Wno-unused-parameter)
endif()

# --- runtime discovery of the sibling OCCT libraries ------------------------
# The .NET host loads occt_shim from runtimes/<rid>/native/, and OCCT's own
# libraries sit right beside it. Windows resolves siblings from the application
# directory for free; ELF and Mach-O do not, and EVERY library in the chain needs a
# relative rpath, not just this one -- see build-native.sh, which passes
# CMAKE_INSTALL_RPATH to the OCCT build for exactly that reason.
if(APPLE)
  set_target_properties(occt_shim PROPERTIES
                        BUILD_WITH_INSTALL_RPATH ON
                        INSTALL_RPATH "@loader_path")
elseif(UNIX)
  set_target_properties(occt_shim PROPERTIES
                        BUILD_WITH_INSTALL_RPATH ON
                        INSTALL_RPATH "$ORIGIN")
endif()

install(TARGETS occt_shim
        RUNTIME DESTINATION .   # .dll on Windows
        LIBRARY DESTINATION .)  # .so / .dylib elsewhere
