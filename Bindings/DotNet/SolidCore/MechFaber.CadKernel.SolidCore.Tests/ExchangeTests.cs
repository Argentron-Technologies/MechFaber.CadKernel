using System.Text;
namespace MechFaber.CadKernel.SolidCore.Tests;

/// <summary>glTF/GLB (with and without Draco), STL and IGES.</summary>
public sealed class ExchangeTests : IDisposable
{
    private readonly string _dir = Path.Combine(Path.GetTempPath(), $"solidcore-net-{Guid.NewGuid():N}");

    public ExchangeTests() => Directory.CreateDirectory(_dir);

    public void Dispose()
    {
        foreach (string f in Directory.EnumerateFiles(_dir))
        {
            File.Delete(f);
        }

        Directory.Delete(_dir);
    }

    private static readonly MeshingOptions Fine = MeshingOptions.Absolute(0.005, 0.05);

    [Fact]
    public void GlbRoundTripWithAndWithoutDraco()
    {
        Assert.True(GltfExporter.IsDracoAvailable);
        Assert.True(GltfImporter.IsAvailable);

        using var block = Shape.Box(new Point3d(-30, -30, 0), 60, 60, 10);
        using var rod = Shape.Cylinder(new Point3d(0, 0, 10), 20, 40);
        var orange = new ShapeColour(1.0, 0.5, 0.25, 1.0);
        NamedShape[] scene = [new(block, "Grundplatte ü", orange), new(rod, "rod")];

        string plain = Path.Combine(_dir, "plain.glb");
        string squeezed = Path.Combine(_dir, "draco.glb");
        GltfExporter.Write(scene, plain, Fine);
        GltfExporter.Write(scene, squeezed, Fine, compression: GltfCompression.Default);

        Assert.False(GltfImporter.IsDracoCompressed(plain));
        Assert.True(GltfImporter.IsDracoCompressed(squeezed));
        Assert.True(new FileInfo(squeezed).Length < new FileInfo(plain).Length, $"{new FileInfo(squeezed).Length} >= {new FileInfo(plain).Length}");

        GltfScene a = GltfImporter.Read(plain);
        GltfScene b = GltfImporter.Read(squeezed);
        Assert.Equal(2, a.Parts.Count);
        Assert.Equal(2, b.Parts.Count);
        Assert.True(a.TriangleCount > 1000);
        Assert.Equal(a.TriangleCount, b.TriangleCount);
        for (int i = 0; i < 2; i++)
        {
            Assert.Equal(a.Parts[i].TriangleCount, b.Parts[i].TriangleCount);
            foreach (GltfPart p in new[] { a.Parts[i], b.Parts[i] })
            {
                Assert.All(p.Indices, x => Assert.InRange(x, 0u, (uint)p.VertexCount - 1));
            }
        }

        foreach (GltfScene s in new[] { a, b })
        {
            Assert.Equal("Grundplatte ü", s.Parts[0].Name);
            Assert.Equal("rod", s.Parts[1].Name);
            float[] c = Assert.IsType<float[]>(s.Parts[0].ColorRgba);
            Assert.Equal(orange.R, c[0], 3);
            Assert.Equal(orange.G, c[1], 3);
            Assert.Equal(orange.B, c[2], 3);
            Assert.Equal(orange.A, c[3], 3);
            Assert.Null(s.Parts[1].ColorRgba);
        }

        // Plain buffers carry the positions exactly (as floats): the plate's box comes back.
        float[] xyz = a.Parts[0].Positions;
        Assert.Equal(-30f, Enumerable.Range(0, xyz.Length / 3).Min(k => xyz[3 * k]));
        Assert.Equal(10f, Enumerable.Range(0, xyz.Length / 3).Max(k => xyz[(3 * k) + 2]));
    }

    [Fact]
    public void GlbInMemoryAndGltfWithItsBuffer()
    {
        using var ball = Shape.Sphere(5);
        byte[] glb = GltfExporter.Encode([new NamedShape(ball, "ball")]);
        GltfScene fromBytes = GltfImporter.Read(glb);
        Assert.Equal("ball", Assert.Single(fromBytes.Parts).Name);

        string path = Path.Combine(_dir, "ball.gltf");
        GltfExporter.Write(ball, path, binary: false);
        Assert.True(File.Exists(Path.Combine(_dir, "ball.bin")));
        GltfScene fromFile = GltfImporter.Read(path);
        Assert.Equal(fromBytes.TriangleCount, fromFile.TriangleCount);
    }

    [Fact]
    public void DracoSettingsAreChecked()
    {
        using var box = Shape.Box(1, 1, 1);
        SolidCoreException e = Assert.Throws<SolidCoreException>(
            () => GltfExporter.Encode([new NamedShape(box, null)], compression: new GltfCompression { QuantizePositionBits = 0 }));
        Assert.Equal(SolidCoreErrorKind.InvalidArgument, e.Kind);
    }

    [Fact]
    public void BinaryStlIs84PlusFiftyBytesPerTriangle()
    {
        using var rod = Shape.Cylinder(10, 30);
        string path = Path.Combine(_dir, "rod.stl");
        rod.SaveStl(path, Fine);
        byte[] bytes = File.ReadAllBytes(path);
        uint triangles = BitConverter.ToUInt32(bytes, 80);
        Assert.True(triangles > 100);
        Assert.Equal(84L + (50L * triangles), bytes.LongLength);

        // Same tessellation as the GLB writer at the same settings.
        GltfScene scene = GltfImporter.Read(GltfExporter.Encode([new NamedShape(rod, "rod")], Fine));
        Assert.Equal((int)triangles, scene.TriangleCount);

        Assert.Equal(bytes, rod.ToStlBytes(Fine));
        string ascii = System.Text.Encoding.ASCII.GetString(rod.ToStlBytes(Fine, ascii: true));
        Assert.StartsWith("solid", ascii, StringComparison.Ordinal);

        string coarse = Path.Combine(_dir, "default.stl");
        rod.SaveStl(coarse);
        long n = BitConverter.ToUInt32(File.ReadAllBytes(coarse), 80);
        Assert.Equal(84L + (50L * n), new FileInfo(coarse).Length);
    }

    [Fact]
    public void IgesRoundTripKeepsTheVolume()
    {
        using var box = Shape.Box(new Point3d(-10, -10, 0), 20, 20, 10);
        using var cylinder = Shape.Cylinder(new Point3d(0, 0, -1), 5, 12);
        using var holed = box - cylinder;
        string path = Path.Combine(_dir, "plate.igs");
        holed.SaveIges(path, "plate");
        using var back = Shape.LoadIges(path);
        double expected = 4000.0 - (250.0 * Math.PI);
        Assert.True(Math.Abs(back.GetVolume() - expected) <= 1e-9 * expected, $"{back.GetVolume()} vs {expected}");
        Assert.Equal(holed.Counts().Faces, back.Counts().Faces);

        using ImportResult all = Shape.LoadIgesAll(path);
        Assert.Equal(1, all.Count);
        Assert.Equal("plate", all.Names[0]);
    }

    [Fact]
    public void IgesTextOfSeveralColouredBodies()
    {
        using var a = Shape.Box(10, 10, 10);
        using var b = Shape.Sphere(new Point3d(30, 0, 0), 4);
        string text = Shape.WriteIges([new NamedShape(a, "block", new ShapeColour(1, 0, 0)), new NamedShape(b, "ball")]);
        using ImportResult read = Shape.ReadIges(text);
        Assert.Equal(2, read.Count);
        double total = Enumerable.Range(0, read.Count).Sum(i => read[i].GetVolume());
        double expected = 1000.0 + (4.0 / 3.0 * Math.PI * 64.0);
        Assert.True(Math.Abs(total - expected) <= 1e-9 * expected, $"{total} vs {expected}");
    }

    private static byte[] Tagged(string kernelId, string version, byte[] payload)
    {
        byte[] head = Encoding.UTF8.GetBytes($"{kernelId}\n{version}\n");
        byte[] len = BitConverter.GetBytes((uint)head.Length);          // little-endian on every supported RID
        return [.. "CADKNB1\n"u8.ToArray(), .. len, .. head, .. payload];
    }

    /// <summary>The kernel-neutral handoff: build123d's export_native writes cadkernel's tagged envelope around
    /// solidcore's own bytes; LoadBrep reads it (the fixture was written by the build123d fork: Box(10, 20, 30)
    /// minus a through Cylinder(r=3)).</summary>
    [Fact]
    public void LoadBrepReadsTheCadkernelTaggedNativeFile()
    {
        string path = Path.Combine(AppContext.BaseDirectory, "Fixtures", "tagged_box_hole.scbrep");
        Assert.Equal(BrepFormat.Native, Shape.DetectBrepFormat(path));
        using var s = Shape.LoadBrep(path);
        double expected = 6000.0 - (Math.PI * 9.0 * 30.0);
        Assert.True(Math.Abs(s.GetVolume() - expected) <= 1e-9 * expected, $"{s.GetVolume()} vs {expected}");
    }

    /// <summary>Tagged bytes round-trip, and a file another kernel wrote is refused by name, not misread.</summary>
    [Fact]
    public void TaggedNativeBytesFromSolidcoreReadAndOtherKernelsAreRefused()
    {
        using var box = Shape.Box(new Point3d(0, 0, 0), 10, 20, 30);
        byte[] own = Tagged("solidcore", "cadkernel-solidcore 1.0.0 (native test)", box.ToBrepBytes());
        using (var back = Shape.FromBrepBytes(own))
        {
            Assert.Equal(6000.0, back.GetVolume(), 9);
        }

        byte[] foreign = Tagged("occt", "cadkernel-occt 1.0.0", box.ToBrepBytes());
        Assert.Equal(BrepFormat.ForeignKernel, Shape.DetectBrepFormat(foreign));
        var e = Assert.Throws<SolidCoreException>(() => Shape.FromBrepBytes(foreign));
        Assert.Equal(("ForeignKernel", SolidCoreErrorKind.Io), (e.Code, e.Kind));
        Assert.Contains("'occt'", e.Message, StringComparison.Ordinal);

        string path = Path.Combine(Path.GetTempPath(), $"foreign-{Guid.NewGuid():N}.tmp");
        File.WriteAllBytes(path, foreign);
        try
        {
            var e2 = Assert.Throws<SolidCoreException>(() => Shape.LoadBrep(path));
            Assert.Equal("ForeignKernel", e2.Code);
        }
        finally
        {
            File.Delete(path);
        }
    }

    /// <summary>A missing STEP file is an Io failure like an unreadable one (MechFaber catches SolidCoreException).</summary>
    [Fact]
    public void LoadStepOfAMissingFileIsAnIoFailure()
    {
        string missing = Path.Combine(Path.GetTempPath(), $"no-such-{Guid.NewGuid():N}.step");
        var e = Assert.Throws<SolidCoreException>(() => Shape.LoadStep(missing));
        Assert.Equal(SolidCoreErrorKind.Io, e.Kind);
        Assert.IsAssignableFrom<IOException>(e.InnerException);
    }
}
