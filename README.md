# MechFaber.CadKernel

One interface to boundary-representation (B-rep) CAD kernels, with bindings for .NET and C.
[MechFaber](https://mechfaber.com) builds on it, and so does
`mechfaber-build123d`, a kernel-independent implementation of build123d.

| Package | Kernel | For | Licence |
|---|---|---|---|
| `MechFaber.CadKernel.SolidCore` | [solidcore](https://github.com/Argentron-Technologies/solidcore) | .NET 11 | LGPL-2.1 |
| `MechFaber.CadKernel.OCCT` | Open CASCADE Technology 8 | .NET 10 | LGPL-2.1 |

The Python packages are in the repository mechfaber-build123d: the interface, the solidcore adapter and
build123d. The adapter is built from the Rust code here.

The platforms are Windows x64, Linux x64 and macOS on Apple silicon.

## Layout

| Folder | What is there |
|---|---|
| `Abstraction` | `ICadKernel`, the contract a kernel adapter implements, and the conformance tests every adapter must pass |
| `Adapters/SolidCore` | The contract on solidcore, with glTF, STL and IGES exchange, Draco compression and the interference scene |
| `Bindings/DotNet/SolidCore` | `MechFaber.CadKernel.SolidCore` and its native library |
| `Bindings/DotNet/OCCT` | `MechFaber.CadKernel.OCCT` and its native library, over OCCT itself |
| `Bindings/CABI` | The contract as a C interface |
| `third_party` | Draco, and the OCCT fork that `MechFaber.CadKernel.OCCT` is built from (submodules) |

## Build and test the solidcore side

You need Rust, a C++ compiler and the .NET 11 SDK.

```sh
git submodule update --init third_party/draco
cargo build --release -p solidcore-ffi -p mfcad-ffi
cargo test --release -p mfcad-kernel -p mfcad-solidcore -p solidcore-ffi -p mfcad-ffi
dotnet test Bindings/DotNet/SolidCore/MechFaber.CadKernel.SolidCore.slnx -c Release
```

This builds on [our solidcore](https://github.com/Argentron-Technologies/solidcore), at the commit `Cargo.toml`
pins: [the original](https://github.com/tangency-labs/solidcore) with the fixes and speed-ups its
`kernel-fixes.md` lists. To build on another copy of it, name that copy in `.cargo/config.toml`, which git
ignores:

```toml
[patch."https://github.com/Argentron-Technologies/solidcore"]
solidcore = { path = "/path/to/solidcore/crates/solidcore" }
# the same for solidcore-ops, -record, -tess, -step and -convert
```

## Build the OCCT side

`git submodule update --init third_party/OCCT`, then `Bindings/DotNet/OCCT/build/build-native.ps1` on Windows
or `build-native.sh` on Linux and macOS.

## Licence

Copyright (c) 2026-27 Argentron Technologies Private Limited.

**This repository is under the GNU Lesser General Public License 2.1** ([LICENSE](LICENSE)). Work by others that it
contains or builds on keeps its own licence:

| What | Where | Licence |
|---|---|---|
| Argentron's code: everything not named below | the whole repository | LGPL-2.1 |
| Code translated from Open CASCADE Technology | `clip.rs`, `fork.rs`, `nsections.rs` and `step6b_faces.rs` in `Adapters/SolidCore/adapter/src` | LGPL-2.1 |
| Open CASCADE Technology | `third_party/OCCT` (submodule) | LGPL-2.1 with the Open CASCADE Exception |
| Code adapted from SolidCraft | `iges_in.rs`, `iges_out.rs` and the container in `glb.rs` in `Adapters/SolidCore/exchange/src`; the builder in `Adapters/SolidCore/scene/src/bvh.rs`; parts of `inspect.rs` and `kcompat/trims.rs` in `Adapters/SolidCore/adapter/src` | Apache-2.0, our changes LGPL-2.1 |
| solidcore | not in this repository; the build fetches it, and the binary packages contain it | Apache-2.0 |
| Draco | `third_party/draco` (submodule) | Apache-2.0 |

The text of the Apache License 2.0 is in [Adapters/SolidCore/licenses/LICENSE](Adapters/SolidCore/licenses/LICENSE).
[NOTICE](NOTICE) has the copyright notices.
