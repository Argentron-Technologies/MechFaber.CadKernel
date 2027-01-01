#!/usr/bin/env bash
# Compiles the kernel once and makes everything that ships from it: the .NET package's native library, the C one, and
# the Python wheel (in artifacts/wheels). ci.yml and release.yml both run this, so a release finds the kernel as CI
# compiled it.
#
# On Linux it runs inside the manylinux_2_28 image, so that both load on systems from 2018 on. The Rust toolchain and
# the compiled files are the machine's own, which is what lets them be kept between runs.
set -euo pipefail
cd "$(dirname "$0")/.."

IMAGE=quay.io/pypa/manylinux_2_28_x86_64
MATURIN="maturin>=1.9,<2"

if [ "$(uname -s)" = Linux ] && [ -z "${IN_IMAGE:-}" ]; then
  cargo="${CARGO_HOME:-$HOME/.cargo}" rustup="${RUSTUP_HOME:-$HOME/.rustup}"
  exec docker run --rm --user "$(id -u):$(id -g)" -v "$PWD:$PWD" -w "$PWD" -v "$cargo:$cargo" -v "$rustup:$rustup" \
    -e IN_IMAGE=1 -e HOME=/tmp -e CARGO_HOME="$cargo" -e RUSTUP_HOME="$rustup" -e CARGO_INCREMENTAL -e CARGO_TERM_COLOR \
    "$IMAGE" bash .github/build.sh
fi

if [ -n "${IN_IMAGE:-}" ]; then
  /opt/python/cp313-cp313/bin/python -m venv /tmp/maturin
  /tmp/maturin/bin/pip install -q "$MATURIN"
  export PATH="$CARGO_HOME/bin:/tmp/maturin/bin:$PATH"
  maturin=(maturin)
else
  maturin=(uvx "$MATURIN")
fi

cargo build --locked --profile dist -p solidcore-ffi -p mfcad-ffi -p mfcad-solidcore-py

# The kernel is compiled by now, and the wheel has to take it from there.
log=$(mktemp)
(cd Bindings/Python/SolidCore && "${maturin[@]}" build --locked --out ../../../artifacts/wheels) 2>&1 | tee "$log"
if grep -q "Compiling solidcore-kernel" "$log"; then
  echo "::error::The wheel compiled the kernel a second time"
  exit 1
fi
