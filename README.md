<p align="center">
  <img src="docs/hero.png" width="100%" alt="MechFaber.CadKernel, part of MechFaber Community: one interface to CAD kernels. Beside the title, a bearing flange with four bolt holes, modelled and drawn by the library.">
</p>

<p align="center">
  <a href="https://github.com/Argentron-Technologies/MechFaber.CadKernel/actions/workflows/ci.yml"><img alt="CI" src="https://github.com/Argentron-Technologies/MechFaber.CadKernel/actions/workflows/ci.yml/badge.svg?branch=main"></a>
  <a href="LICENSE"><img alt="Licence: LGPL-2.1" src="https://img.shields.io/badge/licence-LGPL--2.1-c24a0b?style=flat-square"></a>
  <img alt=".NET 11" src="https://img.shields.io/badge/.NET-11-1a1c1f?style=flat-square">
  <img alt="Core in Rust" src="https://img.shields.io/badge/core-Rust-1a1c1f?style=flat-square">
  <img alt="Windows, Linux and macOS" src="https://img.shields.io/badge/runs_on-Windows_%7C_Linux_%7C_macOS-1a1c1f?style=flat-square">
</p>

<p align="center">
  <a href="#model-a-part">Model a part</a> ·
  <a href="#what-it-does">What it does</a> ·
  <a href="#how-it-fits-together">Architecture</a> ·
  <a href="#build-from-source">Build</a> ·
  <a href="#licence">Licence</a>
</p>

**MechFaber.CadKernel puts exact solid modelling behind one interface.** Write your code once, keep the CAD kernel
replaceable, and get an error instead of an empty part.

It is part of the **MechFaber Community** project, the open-source side of [MechFaber](https://mechfaber.com), and the
geometry layer MechFaber itself is built on.

## Model a part

This is the flange in the picture above, before its edges are rounded and chamfered:

```csharp
using MechFaber.CadKernel.SolidCore;

// An 80 mm bearing flange: a rounded plate, a boss, a bore and four bolt holes.
Shape plate = Shape.Box(new Point3d(-40, -40, 0), 80, 80, 10);
plate = plate.Fillet(12, plate.GetEdgeProperties().Where(e => e.Middle.Z == 5).Select(e => e.Index));

Shape flange = (plate | Shape.Cylinder(24, 34)) - Shape.Cylinder(new Point3d(0, 0, -1), 15, 36);
foreach (var (x, y) in new[] { (28, 28), (-28, 28), (-28, -28), (28, -28) })
    flange -= Shape.Cylinder(new Point3d(x, y, -1), 3.3, 12);

Console.WriteLine($"{flange.GetVolume():F3} mm³, valid: {flange.IsValid}");
flange.SaveStep("flange.step", "Bearing flange");
GltfExporter.Write(flange, "flange.glb");
```

```text
80791.609 mm³, valid: True
```

The same volume worked out by hand is 80791.609 mm³.

## Why build on it

- **Real surfaces, not triangles.** Parts are boundary representations: planes, cylinders, cones, spheres, tori and
  splines. Volumes are integrated on those surfaces, not on a mesh.
- **It fails out loud.** When the kernel refuses an operation, you get an error with its reason. An operation a kernel
  does not support is reported as unsupported, and never swapped for something else.
- **Safe to share between threads.** On solidcore, shapes never change after they are made, so any number of threads can
  read or build from the same one.
- **Your code outlives the kernel.** A new kernel is one adapter, and it has to pass the same conformance tests as the
  first.

## What it does

| | |
|---|---|
| **Model** | Primitives, booleans, extrude, revolve, sweep, loft, shell, draft, offset, thicken, fillets and chamfers, catalogue threads |
| **Inspect** | Volume, area, inertia, bounds, distances, sections, bores, ray hits, validity |
| **Exchange** | STEP, IGES, STL, and glTF with Draco compression |
| **Mesh and draw** | Display meshes, analysis meshes for FEM, hidden-line drawings |
| **Assemble** | Interference, clearance and motion sweeps between placed parts |

This is the solidcore package. [Its guide](Bindings/DotNet/SolidCore/README.md) lists what it adds to the Open CASCADE
package and where the two differ.

## Packages

| Package | Kernel | For | Licence |
|---|---|---|---|
| `MechFaber.CadKernel.SolidCore` | [solidcore](https://github.com/Argentron-Technologies/solidcore) | .NET 11 | LGPL-2.1 |
| `MechFaber.CadKernel.OCCT` | Open CASCADE Technology 8 | .NET 10 | LGPL-2.1 |
| `mechfaber-cad-solidcore` | solidcore | Python 3.10 and later | LGPL-2.1, and Apache-2.0 for the solidcore in it |

```sh
dotnet add package MechFaber.CadKernel.SolidCore
```

The solidcore package keeps the public names of the Open CASCADE one, so much of your code moves over by changing the
namespace. The platforms are Windows x64, Linux x64 and macOS on Apple silicon. The Open CASCADE package is not on NuGet
yet: [build it from source](#build-from-source).

**Python?** Use `mechfaber-build123d`, a kernel-independent implementation of build123d. It lives in its own repository.
The compiled module it runs on, `mechfaber-cad-solidcore`, comes from here, in the same build as the .NET package. Its
wheels are on each [release](https://github.com/Argentron-Technologies/MechFaber.CadKernel/releases) from 0.3.9 on.

## How it fits together

```mermaid
flowchart TB
    net[".NET<br/>MechFaber.CadKernel.SolidCore"] --> adapter
    c["C<br/>Bindings/CABI"] --> contract
    py["Python<br/>mechfaber-build123d"] --> contract
    contract["ICadKernel<br/>the contract and its conformance tests"] --> adapter
    contract -.-> next["your kernel's adapter"]
    adapter["solidcore adapter"] --> solidcore["solidcore"]
    netocct[".NET<br/>MechFaber.CadKernel.OCCT"] --> occt["Open CASCADE Technology"]
```

solidcore is the kernel behind the contract today. The Open CASCADE package binds that kernel directly.

| Folder | What is there |
|---|---|
| `Abstraction` | `ICadKernel`, the contract a kernel adapter implements, and the conformance tests every adapter must pass |
| `Adapters/SolidCore` | The contract on solidcore, with glTF, STL and IGES exchange, Draco compression and the interference scene |
| `Bindings/DotNet/SolidCore` | `MechFaber.CadKernel.SolidCore` and its native library |
| `Bindings/DotNet/OCCT` | `MechFaber.CadKernel.OCCT` and its native library, over OCCT itself |
| `Bindings/Python` | The compiled Python module over the contract, and `mechfaber-cad-solidcore`, its package on solidcore |
| `Bindings/CABI` | A small C interface to the contract |
| `third_party` | The C++ libraries, as submodules: Draco, and the OCCT fork that `MechFaber.CadKernel.OCCT` is built from. solidcore is Rust, so Cargo fetches it, at the commit `Cargo.toml` pins |

## Build from source

You need Rust, a C++ compiler and the .NET 11 SDK.

```sh
git submodule update --init third_party/draco
cargo build --release -p solidcore-ffi -p mfcad-ffi
cargo test --release -p mfcad-kernel -p mfcad-solidcore -p solidcore-ffi -p mfcad-ffi
dotnet test Bindings/DotNet/SolidCore/MechFaber.CadKernel.SolidCore.slnx -c Release
```

`bash .github/build.sh` makes what a release ships: the .NET library and the Python wheel, from one compile of the
kernel. It needs [uv](https://docs.astral.sh/uv/), and Docker on Linux.

Builds go into the `artifacts` folder. To delete them: `git clean -xdf artifacts`.

<details>
<summary><b>Build the Open CASCADE package</b></summary>

<br>

```sh
git submodule update --init third_party/OCCT
```

Then run `Bindings/DotNet/OCCT/build/build-native.ps1` on Windows, or `build-native.sh` on Linux and macOS.

</details>

<details>
<summary><b>Work on solidcore at the same time</b></summary>

<br>

This builds on [our solidcore](https://github.com/Argentron-Technologies/solidcore):
[the original](https://github.com/tangency-labs/solidcore) with the fixes and speed-ups its `kernel-fixes.md` lists. To
build on another copy of it, name that copy in `.cargo/local.toml`, which git ignores:

```toml
[patch."https://github.com/Argentron-Technologies/solidcore"]
solidcore = { path = "/path/to/solidcore/crates/solidcore" }
# the same for solidcore-ops, -record, -tess, -step and -convert
```

Then give that file to every cargo command: `cargo --config .cargo/local.toml build --release -p solidcore-ffi`.

</details>

## Support the project

MechFaber Community is built and maintained by Argentron Technologies. If it is useful to you or your company,
[sponsor it on GitHub](https://github.com/sponsors/Argentron-Technologies): sponsorship pays for work on the kernel, the
tests and the three platforms. A clear bug report from a real part helps just as much.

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

The MechFaber name and logo are the property of Argentron Technologies Private Limited. The licence above covers the
code, not the name or the logo.
