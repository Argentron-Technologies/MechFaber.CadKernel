// Threads that come and go, then the README's example, run on the packed package, with its volume checked against the
// closed form.
using MechFaber.CadKernel.SolidCore;

// The thread that loads the kernel ends, and later ones get its place in memory: up to 0.3.9 the first of those crashed
// the process. It has to come first, while nothing has loaded the kernel yet.
for (int i = 0; i < 200; i++)
{
    double volume = 0;
    var thread = new Thread(() => volume = Shape.Box(new Point3d(0, 0, 0), 10, 20, 30).GetVolume());
    thread.Start();
    thread.Join();
    if (!Check($"volume on thread {i + 1}", volume, 6000, quiet: i < 199)) return 1;
}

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

static bool Check(string what, double got, double want, bool quiet = false)
{
    bool ok = Math.Abs(got - want) <= 1e-9 * Math.Abs(want);
    if (!ok || !quiet) Console.WriteLine($"{(ok ? "ok  " : "FAIL")} {what}: {got:R}, expected {want:R}");
    return ok;
}
