#!/usr/bin/env bash
#
# Builds occt_shim for linux-x64 with its OCCT dependencies and stages a FLAT
# directory of real files (no symlinks) under
#     $HOME/occt-build/artifacts/native-flat/<rid>/
# ready for publish-stage-to-windows.sh to copy into artifacts/native/<rid>/.
#
# The Linux counterpart of build-native.ps1 -BuildOcct. Same kernel configuration
# (Draw, Tcl/Tk, FreeImage, FFmpeg, OpenVR, TBB, VTK all OFF; RapidJSON and Draco
# ON; the patches from patches/apply-occt-patches.cmake), plus two Linux-only
# decisions:
#
#   USE_XLIB=OFF, USE_OPENGL=OFF. The shim measures and exchanges; it never opens
#   a window. With them ON, TKService hard-links libX11 and TKOpenGl libGL, and a
#   headless box that loads the shim fails with a missing libX11.so.6.
#
#   CMAKE_INSTALL_RPATH=$ORIGIN on the OCCT build itself, not just the shim.
#   Windows resolves sibling DLLs from the application directory for free; ELF does
#   not, and every TK*.so that imports another TK*.so needs the relative rpath.
#
# osx-arm64 is the same build with Mach-O spellings: @loader_path for $ORIGIN,
# @rpath install names, otool for readelf. Apple Silicon only; Intel Macs are not
# a target. One more difference: macOS has no system FreeType, so it is built
# here as a static PIC archive and linked into TKService, like Draco.
#
# RUN IT FROM THE WSL/LINUX SIDE (or on the Mac), as a file, from a checkout of this repository
# with the third_party/OCCT submodule initialised:
#     bash Bindings/DotNet/OCCT/build/build-native.sh [linux-x64|osx-arm64] [--force-occt]
#
# The kernel is the sibling submodule third_party/OCCT, the mechfaber/<version> branch of
# Argentron-Technologies/OCCT. Its commit names the source copy and the OCCT build
# and install trees, so a moved submodule always builds a fresh kernel instead of
# reusing an older one.
#
# SAFETY, after the incident documented in publish-stage-to-windows.sh:
#   - this is a script file, never an inline wsl.exe command;
#   - every path used in a delete is ${VAR:?}-guarded and pattern-checked;
#   - nothing outside $HOME/occt-build/mechfaber is ever removed.

set -euo pipefail

RID="${1:-linux-x64}"
FORCE_OCCT=0
# --python: the kernel for the Python runtime's OCP wheel instead of the .NET shim.
# The same lean OCCT with the one difference the wheel needs: its OCP module and
# TKIVtk link the windowing toolkits (Xw_Window, OpenGl_*), so X11 and OpenGL are ON
# (macOS: OpenGL only; Cocoa needs no Xlib). Built into its own *-py-* trees, flattened
# to $WORK/artifacts/occt-python/<rid>, and no shim is built. The runtime's OCP wheel
# (cadquery-ocp-novtk) is compiled against this install.
PYTHON_FLAVOR=0
for a in "$@"; do
  [ "$a" = "--force-occt" ] && FORCE_OCCT=1
  [ "$a" = "--python" ] && PYTHON_FLAVOR=1
done

case "$RID" in
  linux-x64) OS=linux; ORIGIN_RPATH='$ORIGIN' ;;
  osx-arm64) OS=mac;   ORIGIN_RPATH='@loader_path' ;;
  *) echo "Unsupported RID: $RID (linux-x64 or osx-arm64)" >&2; exit 1 ;;
esac

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DOTNET_DIR="$(dirname "$SCRIPT_DIR")"          # Bindings/DotNet/OCCT
REPO="$(cd "$DOTNET_DIR/../../.." && pwd)/third_party/OCCT"           # the OCCT submodule (on /mnt/d under WSL)
DOWNLOADS="$DOTNET_DIR/artifacts/downloads"
[ -f "$REPO/CMakeLists.txt" ] || {
  echo "No OCCT source at $REPO. Run: git submodule update --init third_party/OCCT" >&2; exit 1; }

# The kernel's key: its commit, plus -dirty for uncommitted edits (always rebuilt).
# safe.directory: under WSL the checkout on /mnt/d belongs to another user id.
GIT=(git -c safe.directory='*' -C "$REPO")
KEY="$("${GIT[@]}" rev-parse --short=12 HEAD 2>/dev/null || echo unknown)"
if [ -n "$("${GIT[@]}" status --porcelain --untracked-files=no 2>/dev/null)" ]; then
  KEY="$KEY-dirty"; FORCE_OCCT=1
fi

# Apart from the 8.0.1 trees in $HOME/occt-build, which this never touches.
WORK="${HOME:?}/occt-build/mechfaber"
SRC="$WORK/source/$KEY"             # Linux-filesystem copy: 9p reads are ~10x slower
FLAVOR=""; [ "$PYTHON_FLAVOR" = 1 ] && FLAVOR="py-"
OCCT_BUILD="$WORK/artifacts/occt-build/$RID-$FLAVOR$KEY"
OCCT_INSTALL="$WORK/artifacts/occt-install/$RID-$FLAVOR$KEY"
WINDOWING=(-DUSE_XLIB=OFF -DUSE_OPENGL=OFF)
if [ "$PYTHON_FLAVOR" = 1 ]; then
  if [ "$OS" = mac ]; then
    WINDOWING=(-DUSE_XLIB=OFF -DUSE_OPENGL=ON)
  else
    # The cadquery-ocp wheel's OCCT is built with GCC's OLD C++ string ABI (no __cxx11
    # symbols at all). Every OCCT call taking a std::string or std::stringstream is named
    # differently under the new ABI, and the wheel's TKIVtk and OCP module ask for the
    # old names, so the Python flavour must use it too. Build in the manylinux_2_28 image
    # (build-python-kernel-manylinux.sh) for the rest of the match: GCC 14, glibc 2.28.
    WINDOWING=(-DUSE_XLIB=ON -DUSE_OPENGL=ON "-DCMAKE_CXX_FLAGS=-D_GLIBCXX_USE_CXX11_ABI=0")
  fi
fi
DEPS="$WORK/artifacts/deps"
SHIM_BUILD="$WORK/artifacts/shim-build/$RID"
SHIM_STAGE="$WORK/artifacts/native/$RID"
FLAT="$WORK/artifacts/native-flat/$RID"
JOBS="$(nproc 2>/dev/null || sysctl -n hw.ncpu)"

# Every cmake configure on the Mac gets these, OCCT, Draco, FreeType and the shim
# alike, so no library in the closure targets a newer macOS than the rest.
PLATFORM_ARGS=()
[ "$OS" = mac ] && PLATFORM_ARGS=(-DCMAKE_OSX_ARCHITECTURES=arm64 -DCMAKE_OSX_DEPLOYMENT_TARGET=13.0)

# Only ever delete inside $WORK/artifacts or $WORK/source.
safe_clear_dir() {
  local d="${1:?}"
  case "$d" in
    "${WORK:?}/artifacts/"*|"${WORK:?}/source/"*) ;;
    *) echo "REFUSING to clear unexpected path: $d" >&2; exit 1 ;;
  esac
  [ "${#d}" -ge 25 ] || { echo "REFUSING: path implausibly short: $d" >&2; exit 1; }
  mkdir -p "$d"
  find "$d" -mindepth 1 -delete
}

step() { printf '\n==> %s\n' "$*"; }

if [ "$OS" = mac ]; then TOOLS="cmake ninja c++ otool"; else TOOLS="cmake ninja g++ readelf"; fi
for tool in $TOOLS; do
  command -v "$tool" >/dev/null || { echo "Missing tool: $tool" >&2; exit 1; }
done

mkdir -p "$WORK/artifacts" "$DEPS"

# ------------------------------------------------------------- sync source
step "Syncing OCCT $KEY to $SRC"
mkdir -p "$SRC"
# tar rather than rsync (not installed everywhere). Only what the build reads.
parts=()
# The LICENSE/EXCEPTION files are not optional: OCCT's install step copies them
# and fails without them.
for p in CMakeLists.txt adm src resources tools data \
         LICENSE_LGPL_21.txt OCCT_LGPL_EXCEPTION.txt README.md; do [ -e "$REPO/$p" ] && parts+=("$p"); done
( cd "$REPO" && tar cf - "${parts[@]}" ) | ( cd "$SRC" && tar xf - )
# One copy per commit; tar keeps the mtimes, so re-syncing the same commit leaves
# ninja nothing to recompile.

# ------------------------------------------------------------- patches
# The patches are commits on our OCCT branch; this verifies they are present.
step "Verifying OCCT patches"
cmake -DOCCT_ROOT="$SRC" -P "$DOTNET_DIR/patches/apply-occt-patches.cmake"

# ------------------------------------------------------------- RapidJSON
RAPIDJSON="$DEPS/rapidjson-1.1.0"
if [ ! -f "$RAPIDJSON/include/rapidjson/document.h" ]; then
  step "RapidJSON 1.1.0"
  archive="$DOWNLOADS/rapidjson-1.1.0.tar.gz"
  [ -f "$archive" ] || { archive="$DEPS/rapidjson-1.1.0.tar.gz";
    curl -fsSL -o "$archive" https://github.com/Tencent/rapidjson/archive/refs/tags/v1.1.0.tar.gz; }
  tar xzf "$archive" -C "$DEPS"
fi
# GCC 14 (the manylinux build of the Python kernel) rejects 1.1.0's GenericStringRef::operator=,
# which assigns a const member. It is never called; upstream RapidJSON later reduced it to a
# declaration, which is what this does. Idempotent; a no-op for GCC 11 and clang, which accepted it.
sed -i.orig 's/GenericStringRef& operator=(const GenericStringRef& rhs) { s = rhs.s; length = rhs.length; }/GenericStringRef\& operator=(const GenericStringRef\& rhs);/' \
  "$RAPIDJSON/include/rapidjson/document.h"
grep -q 'GenericStringRef& operator=(const GenericStringRef& rhs);' "$RAPIDJSON/include/rapidjson/document.h" \
  || { echo "RapidJSON: the GenericStringRef::operator= fix did not apply" >&2; exit 1; }

# ------------------------------------------------------------- Draco (static, PIC)
DRACO="$DEPS/draco-install"
if [ ! -f "$DRACO/lib/libdraco.a" ]; then
  step "Draco 1.5.7 (static)"
  archive="$DOWNLOADS/draco-1.5.7.zip"
  if [ ! -d "$DEPS/draco-1.5.7" ]; then
    if [ -f "$archive" ] && command -v unzip >/dev/null; then
      unzip -q "$archive" -d "$DEPS"
    else
      curl -fsSL -o "$DEPS/draco-1.5.7.tar.gz" https://github.com/google/draco/archive/refs/tags/1.5.7.tar.gz
      tar xzf "$DEPS/draco-1.5.7.tar.gz" -C "$DEPS"
    fi
  fi
  cmake -S "$DEPS/draco-1.5.7" -B "$DEPS/draco-build" -G Ninja \
        ${PLATFORM_ARGS[@]+"${PLATFORM_ARGS[@]}"} \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX="$DRACO" \
        -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
        -DBUILD_SHARED_LIBS=OFF \
        -DDRACO_TESTS=OFF -DDRACO_JS_GLUE=OFF -DDRACO_TRANSCODER_SUPPORTED=OFF \
        -DDRACO_ANIMATION_ENCODING=OFF \
        -DDRACO_POINT_CLOUD_COMPRESSION=ON -DDRACO_MESH_COMPRESSION=ON
  cmake --build "$DEPS/draco-build" --target install --parallel "$JOBS"
  # Normalise: some Draco releases install into lib64/.
  if [ ! -f "$DRACO/lib/libdraco.a" ]; then
    found="$(find "$DRACO" "$DEPS/draco-build" -name 'libdraco.a' | head -1)"
    [ -n "$found" ] || { echo "Draco built but no libdraco.a" >&2; exit 1; }
    mkdir -p "$DRACO/lib" && cp "$found" "$DRACO/lib/libdraco.a"
  fi
fi

# ------------------------------------------------------------- FreeType (macOS: static, PIC)
# Linux has a system libfreetype; macOS does not. TKService needs it (CSF_FREETYPE),
# so on the Mac a minimal one is built and linked in statically - nothing extra
# to ship, nothing for the loader to look for.
OS_ARGS=()
if [ "$OS" = mac ]; then
  FREETYPE="$DEPS/freetype-install"
  if [ ! -f "$FREETYPE/lib/libfreetype.a" ]; then
    step "FreeType 2.13.3 (static)"
    archive="$DOWNLOADS/freetype-2.13.3.tar.gz"
    [ -f "$archive" ] || { archive="$DEPS/freetype-2.13.3.tar.gz";
      curl -fsSL -o "$archive" https://download.savannah.gnu.org/releases/freetype/freetype-2.13.3.tar.gz; }
    # A release tarball unpacks to freetype-2.13.3, a git-tag snapshot to
    # freetype-VER-2-13-3; ask the archive rather than guess.
    ft_src="$DEPS/$(tar tzf "$archive" | sed -n '1s#/.*##p')"
    [ -d "$ft_src" ] || tar xzf "$archive" -C "$DEPS"
    cmake -S "$ft_src" -B "$DEPS/freetype-build" -G Ninja \
          "${PLATFORM_ARGS[@]}" \
          -DCMAKE_BUILD_TYPE=Release \
          -DCMAKE_INSTALL_PREFIX="$FREETYPE" \
          -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
          -DBUILD_SHARED_LIBS=OFF \
          -DFT_DISABLE_ZLIB=ON -DFT_DISABLE_BZIP2=ON -DFT_DISABLE_PNG=ON \
          -DFT_DISABLE_HARFBUZZ=ON -DFT_DISABLE_BROTLI=ON
    cmake --build "$DEPS/freetype-build" --target install --parallel "$JOBS"
  fi
  # @rpath install names, so the flattened copies find each other through the
  # @loader_path rpath exactly as the .so files do through $ORIGIN.
  OS_ARGS=("${PLATFORM_ARGS[@]}"
           -DCMAKE_MACOSX_RPATH=ON -DCMAKE_INSTALL_NAME_DIR=@rpath
           -D3RDPARTY_FREETYPE_DIR="$FREETYPE"
           -D3RDPARTY_FREETYPE_INCLUDE_DIR_ft2build="$FREETYPE/include/freetype2"
           -D3RDPARTY_FREETYPE_INCLUDE_DIR_freetype2="$FREETYPE/include/freetype2"
           -D3RDPARTY_FREETYPE_LIBRARY_DIR="$FREETYPE/lib"
           -D3RDPARTY_FREETYPE_LIBRARY="$FREETYPE/lib/libfreetype.a")
fi

# ------------------------------------------------------------- OCCT
if [ "$FORCE_OCCT" = 1 ] || [ ! -f "$OCCT_INSTALL/lib/cmake/opencascade/OpenCASCADEConfig.cmake" ]; then
  step "Building OCCT ($JOBS jobs)"
  [ "$FORCE_OCCT" = 1 ] && safe_clear_dir "$OCCT_INSTALL"
  cmake -S "$SRC" -B "$OCCT_BUILD" -G Ninja \
        ${OS_ARGS[@]+"${OS_ARGS[@]}"} \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX="$OCCT_INSTALL" \
        -DCMAKE_INSTALL_RPATH="$ORIGIN_RPATH" \
        -DCMAKE_BUILD_WITH_INSTALL_RPATH=ON \
        -DBUILD_LIBRARY_TYPE=Shared \
        -DBUILD_MODULE_Draw=OFF -DUSE_TK=OFF \
        -DBUILD_DOC_Overview=OFF \
        "${WINDOWING[@]}" -DUSE_GLES2=OFF \
        -DUSE_FREETYPE=ON \
        -DUSE_FREEIMAGE=OFF -DUSE_FFMPEG=OFF -DUSE_OPENVR=OFF -DUSE_TBB=OFF \
        -DUSE_EIGEN=OFF -DUSE_VTK=OFF -DUSE_MMGR_TYPE=NATIVE \
        -DUSE_RAPIDJSON=ON \
        -D3RDPARTY_RAPIDJSON_DIR="$RAPIDJSON" \
        -D3RDPARTY_RAPIDJSON_INCLUDE_DIR="$RAPIDJSON/include" \
        -DUSE_DRACO=ON \
        -D3RDPARTY_DRACO_DIR="$DRACO" \
        -D3RDPARTY_DRACO_INCLUDE_DIR="$DRACO/include" \
        -D3RDPARTY_DRACO_LIBRARY="$DRACO/lib/libdraco.a" \
        -D3RDPARTY_DRACO_LIBRARY_DIR="$DRACO/lib" \
        -D3RDPARTY_DRACO_LIBRARY_DEBUG="$DRACO/lib/libdraco.a" \
        -D3RDPARTY_DRACO_LIBRARY_DIR_DEBUG="$DRACO/lib"
  cmake --build "$OCCT_BUILD" --target install --parallel "$JOBS"
else
  step "Reusing OCCT install at $OCCT_INSTALL (pass --force-occt after a patch change)"
fi

OCCT_CONFIG="$(dirname "$(find "$OCCT_INSTALL" -name OpenCASCADEConfig.cmake | head -1)")"
[ -n "$OCCT_CONFIG" ] || { echo "No OpenCASCADEConfig.cmake under $OCCT_INSTALL" >&2; exit 1; }

# ------------------------------------------------------------- python flavour: flatten, stop
if [ "$PYTHON_FLAVOR" = 1 ]; then
  PYFLAT="$WORK/artifacts/occt-python/$RID"
  step "Flattening the Python kernel into $PYFLAT"
  safe_clear_dir "$PYFLAT"
  # One real file per library, under its SONAME / install name (libTKernel.so.8.0,
  # libTKernel.8.0.dylib): the name the other libraries ask for.
  for f in "$OCCT_INSTALL"/lib/libTK*; do
    [ -L "$f" ] && continue
    if [ "$OS" = mac ]; then
      name="$(otool -D "$f" | sed -n 2p)"; name="${name##*/}"
    else
      name="$(readelf -d "$f" | sed -n 's/.*(SONAME).*\[\(.*\)\]/\1/p')"
    fi
    [ -n "$name" ] || { echo "no SONAME for $f" >&2; exit 1; }
    cp "$f" "$PYFLAT/$name"
  done
  printf '%s\n' "$KEY" > "$PYFLAT/OCCT_COMMIT"
  echo "    $(find "$PYFLAT" -name 'libTK*' | wc -l) libraries from OCCT $KEY"
  exit 0
fi

# ------------------------------------------------------------- shim
step "Building occt_shim"
cmake -S "$DOTNET_DIR" -B "$SHIM_BUILD" -G Ninja \
      ${PLATFORM_ARGS[@]+"${PLATFORM_ARGS[@]}"} \
      -DCMAKE_BUILD_TYPE=Release \
      -DOpenCASCADE_DIR="$OCCT_CONFIG" \
      -DCMAKE_INSTALL_PREFIX="$SHIM_STAGE"
cmake --build "$SHIM_BUILD" --target install --parallel "$JOBS"
if [ "$OS" = mac ]; then SHIM_LIB=libocct_shim.dylib; else SHIM_LIB=libocct_shim.so; fi
[ -f "$SHIM_STAGE/$SHIM_LIB" ] || { echo "No $SHIM_LIB in $SHIM_STAGE" >&2; exit 1; }

# ------------------------------------------------------------- flatten
# Each library is copied as a REAL FILE named by its SONAME, which is the name the
# dynamic loader asks for. Symlinks cannot cross into the Windows tree or survive a
# .nupkg, so libTKernel.so -> libTKernel.so.8.0 -> libTKernel.so.8.0.1 becomes one
# file, libTKernel.so.8.0.
step "Flattening into $FLAT"
safe_clear_dir "$FLAT"

cp "$SHIM_STAGE/$SHIM_LIB" "$FLAT/"

# On the Mac the name the loader asks for is the install name (@rpath/libTKernel.8.0.dylib),
# so the same rule keeps its basename.
OCCT_LIBDIR="$OCCT_INSTALL/lib"
if [ "$OS" = mac ]; then
  for f in "$OCCT_LIBDIR"/libTK*.dylib; do
    [ -L "$f" ] && continue
    id="$(otool -D "$f" | tail -n +2 | head -1)"
    cp "$f" "$FLAT/$(basename "${id:-$f}")"
  done
else
  for f in "$OCCT_LIBDIR"/libTK*.so*; do
    [ -L "$f" ] && continue
    soname="$(readelf -d "$f" | sed -n 's/.*(SONAME).*\[\(.*\)\]/\1/p')"
    [ -n "$soname" ] || soname="$(basename "$f")"
    cp "$f" "$FLAT/$soname"
  done
fi

# ------------------------------------------------------------- verify closure
# Every NEEDED entry must be either in the flat stage or a base system library a
# desktop Linux always has. Anything else fails here instead of as a
# DllNotFoundException on a customer machine.
step "Verifying dependency closure"
missing=0
if [ "$OS" = mac ]; then
# Mach-O: every @rpath dependency must be a sibling, everything else must be the
# OS's own (/usr/lib, /System). A Homebrew path here would load on this Mac and
# nowhere else.
for f in "$FLAT"/*; do
  while read -r need; do
    case "$need" in
      @rpath/*) [ -e "$FLAT/${need#@rpath/}" ] && continue ;;
      /usr/lib/*|/System/*) continue ;;
    esac
    echo "  UNRESOLVED: $(basename "$f") needs $need"
    missing=1
  done < <(otool -L "$f" | tail -n +3 | awk '{print $1}')
  otool -l "$f" | grep -A2 LC_RPATH | grep -q '@loader_path' \
    || { echo "  NO @loader_path RPATH: $(basename "$f")"; missing=1; }
done

# The shim must load from a clean environment, siblings found through @loader_path.
if env -u DYLD_LIBRARY_PATH -u DYLD_FALLBACK_LIBRARY_PATH \
     python3 -c 'import ctypes,sys; ctypes.CDLL(sys.argv[1])' "$FLAT/$SHIM_LIB"; then
  echo "  dlopen: $SHIM_LIB resolves every dependency from @loader_path"
else
  missing=1
fi
else
SYSTEM_OK='^(libc\.so|libm\.so|libdl\.so|libpthread\.so|librt\.so|libstdc\+\+\.so|libgcc_s\.so|ld-linux|libfreetype\.so|libfontconfig\.so|libz\.so)'
for f in "$FLAT"/*; do
  while read -r need; do
    [ -e "$FLAT/$need" ] && continue
    echo "$need" | grep -Eq "$SYSTEM_OK" && continue
    echo "  UNRESOLVED: $(basename "$f") needs $need"
    missing=1
  done < <(readelf -d "$f" | sed -n 's/.*(NEEDED).*\[\(.*\)\]/\1/p')
done

# The shim must find its siblings without LD_LIBRARY_PATH.
if ! LD_LIBRARY_PATH= ldd "$FLAT/libocct_shim.so" | grep -q "not found"; then
  echo "  ldd: libocct_shim.so resolves every dependency from \$ORIGIN"
else
  LD_LIBRARY_PATH= ldd "$FLAT/libocct_shim.so" | grep "not found"
  missing=1
fi
fi

[ "$missing" = 0 ] || { echo "Dependency closure failed" >&2; exit 1; }

links=$(find "$FLAT" -maxdepth 1 -type l | wc -l)
[ "$links" -eq 0 ] || { echo "Symlinks in flat stage" >&2; exit 1; }

printf '\n==> Staged %s files (%s) in %s\n' \
  "$(find "$FLAT" -maxdepth 1 -type f | wc -l)" "$(du -sh "$FLAT" | cut -f1)" "$FLAT"
if [ "$OS" = mac ]; then
  echo "    Next: copy $FLAT into artifacts/native/$RID of the Windows tree"
else
  echo "    Next: bash $SCRIPT_DIR/publish-stage-to-windows.sh $RID"
fi
