// The README's example, run on the packed package, with its volume checked against the closed form.
using MechFaber.CadKernel.SolidCore;

Shape plate = Shape.Box(new Point3d(-40, -40, 0), 80, 80, 10);
plate = plate.Fillet(12, plate.GetEdgeProperties().Where(e => e.Middle.Z == 5).Select(e => e.Index));

Shape flange = (plate | Shape.Cylinder(24, 34)) - Shape.Cylinder(new Point3d(0, 0, -1), 15, 36);
foreach (var (x, y) in new[] { (28, 28), (-28, 28), (-28, -28), (28, -28) })
    flange -= Shape.Cylinder(new Point3d(x, y, -1), 3.3, 12);

double expected = (((80 * 80) - ((4 - Math.PI) * 12 * 12)) * 10)
    + (Math.PI * 24 * 24 * 24) - (Math.PI * 15 * 15 * 34) - (4 * Math.PI * 3.3 * 3.3 * 10);

string dir = Directory.CreateTempSubdirectory("cadkernel-package-").FullName;
string step = Path.Combine(dir, "flange.step"), glb = Path.Combine(dir, "flange.glb");
flange.SaveStep(step, "Bearing flange");
GltfExporter.Write(flange, glb);
using Shape back = Shape.LoadStep(step);

bool ok = Check("volume", flange.GetVolume(), expected)
    & Check("volume after STEP", back.GetVolume(), expected)
    & Check("valid", flange.IsValid && back.IsValid ? 1 : 0, 1)
    & Check("glTF magic", BitConverter.ToUInt32(File.ReadAllBytes(glb)), 0x46546C67);
Directory.Delete(dir, recursive: true);
return ok ? 0 : 1;

static bool Check(string what, double got, double want)
{
    bool ok = Math.Abs(got - want) <= 1e-9 * Math.Abs(want);
    Console.WriteLine($"{(ok ? "ok  " : "FAIL")} {what}: {got:R}, expected {want:R}");
    return ok;
}
