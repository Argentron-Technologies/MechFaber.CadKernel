# MechFaber.CadKernel

One interface to boundary-representation (B-rep) CAD kernels, with bindings for .NET, Python and C.
[MechFaber](https://mechfaber.com) builds on it, and so does
`mechfaber-build123d`, a kernel-independent implementation of build123d.

| Package | Kernel | For | Licence |
|---|---|---|---|
| `MechFaber.CadKernel.SolidCore` | [solidcore](https://github.com/tangency-labs/solidcore) | .NET 11 | LGPL-2.1 |
| `MechFaber.CadKernel.OCCT` | Open CASCADE Technology 8 | .NET 10 | LGPL-2.1 |
| `mechfaber-cad-kernel` | solidcore | Python 3.10 and later | LGPL-2.1 |

The platforms are Windows x64, Linux x64 and macOS on Apple silicon.

## Layout

| Folder | What is there |
|---|---|
| `Abstraction` | `ICadKernel`, the contract a kernel adapter implements, and the conformance tests every adapter must pass |
| `Adapters/SolidCore` | The contract on solidcore, with glTF, STL and IGES exchange, Draco compression and the interference scene |
| `Bindings/DotNet/SolidCore` | `MechFaber.CadKernel.SolidCore` and its native library |
| `Bindings/DotNet/OCCT` | `MechFaber.CadKernel.OCCT` and its native library, over OCCT itself |
| `Bindings/Python` | `mechfaber_cad_kernel`; [ADAPTERS.md](Bindings/Python/ADAPTERS.md) says how to add a kernel |
| `Bindings/CABI` | The contract as a C interface |
| `third_party` | Draco, and the OCCT fork that `MechFaber.CadKernel.OCCT` is built from (submodules) |

## Build and test the solidcore side

You need Rust, a C++ compiler, the .NET 11 SDK, and Python 3.10 or later for the Python module.

```sh
git submodule update --init third_party/draco
cargo build --release -p solidcore-ffi -p mfcad-py -p mfcad-ffi
cargo test --release -p mfcad-kernel -p mfcad-solidcore -p solidcore-ffi -p mfcad-ffi
dotnet test Bindings/DotNet/SolidCore/MechFaber.CadKernel.SolidCore.slnx -c Release
```

This builds on the public solidcore, at the commit `Cargo.toml` pins. The packages we release are built on
our own copy, which adds fixes and speed-ups, so a few results can differ. To build on another copy, name it
in `.cargo/config.toml`, which git ignores:

```toml
[patch."https://github.com/tangency-labs/solidcore"]
solidcore = { path = "/path/to/solidcore/crates/solidcore" }
# the same for solidcore-ops, -record, -tess, -step and -convert
```

If that kernel has `Body::validity_failure`, add `--features mfcad-solidcore/remembered-checks` to the build: a
check the kernel already ran is then not run again.

## Build the OCCT side

`git submodule update --init third_party/OCCT`, then `Bindings/DotNet/OCCT/build/build-native.ps1` on Windows
or `build-native.sh` on Linux and macOS.

## Licence

Copyright (c) 2026-27 Argentron Technologies Private Limited.

GNU Lesser General Public License 2.1 ([LICENSE](LICENSE)). [NOTICE](NOTICE) names the work of others in here and
its licences; solidcore, which the binary packages contain, is under the Apache License 2.0.
