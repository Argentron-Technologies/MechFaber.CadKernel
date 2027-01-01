![MechFaber](https://raw.githubusercontent.com/Argentron-Technologies/MechFaber.CadKernel/main/docs/icon-96.png)

# MechFaber.CadKernel.SolidCore

Exact solid modelling for .NET, on the solidcore CAD kernel. Part of the
[MechFaber](https://mechfaber.com) Community project.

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

- **Model**: primitives, booleans, extrude, revolve, sweep, loft, shell, draft, offset, fillets, chamfers, threads
- **Inspect**: volume, area, inertia, bounds, distances, sections, bores, ray hits, validity
- **Exchange**: STEP, IGES, STL, and glTF with Draco compression
- **Mesh and draw**: display meshes, analysis meshes for FEM, hidden-line drawings
- **Assemble**: interference, clearance and motion sweeps between placed parts

## Platforms

.NET 11 on Windows x64, Linux x64 and macOS on Apple silicon. The native libraries are in the package.

## Licence

LGPL-2.1. The package contains solidcore, which is under the Apache License 2.0. The `licenses` folder in the package has
the full texts and notices. The MechFaber name and logo are the property of Argentron Technologies Private Limited and
are not covered by these licences.
