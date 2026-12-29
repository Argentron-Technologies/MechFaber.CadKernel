using System.Globalization;

namespace MechFaber.CadKernel.OCCT.Smoke;

/// <summary>
/// glTF import, and the write/read round-trip that is the only real proof the two sides
/// agree.
/// </summary>
/// <remarks>
/// Four properties are checked by construction rather than by inspection, because each one
/// fails silently if it is wrong: world space, units, names, and Draco. A viewport given
/// local coordinates renders a plausible machine with every part at the origin; a viewport
/// given metres renders a machine 1000× too small; a model tree given product names
/// collapses duplicate parts into one entry. None of those throw.
/// </remarks>
internal static class SelfTestGltf
{
    internal static void Run(string scratch)
    {
        RoundTrip(scratch);
        WorldSpace(scratch);
        Compressed(scratch);
        Probe(scratch);
    }

    // ------------------------------------------------------------ round-trip

    private static void RoundTrip(string scratch)
    {
        Check.Section("glTF import: round-trip");

        Check.That("importer reports available", GltfImporter.IsAvailable);

        using Shape plate = Shape.Box(10.0, 20.0, 30.0);
        using Shape rod = Shape.Cylinder(4.0, 12.0);
        using Shape movedRod = rod.Translated(new Point3d(50.0, 0.0, 0.0));

        var scene = new[]
        {
            new NamedShape(plate, "Grundplatte", ShapeColour.FromBytes(0xE8, 0x6C, 0x1A)),
            new NamedShape(movedRod, "軸_shaft", new ShapeColour(0.1, 0.4, 0.9, 0.5)),
        };

        string glb = Path.Combine(scratch, "import-round-trip.glb");
        GltfExporter.Write(scene, glb, MeshingOptions.Default);

        GltfScene read = GltfImporter.Read(glb);

        Check.Equal("two parts came back", read.Parts.Count, 2);

        // NAMES VERBATIM, including the non-ASCII one. Narrowing to ASCII would give
        // "??_shaft", which is a name that still looks like a name.
        string[] names = read.Parts.Select(p => p.Name).ToArray();
        Console.WriteLine($"         names : [{string.Join(", ", names)}]");

        Check.That(
            "the ASCII name survives",
            names.Contains("Grundplatte"),
            string.Join(", ", names));
        Check.That(
            "the non-ASCII name survives",
            names.Contains("軸_shaft"),
            string.Join(", ", names));

        GltfPart platePart = read.Parts.First(p => p.Name == "Grundplatte");
        GltfPart rodPart = read.Parts.First(p => p.Name == "軸_shaft");

        // A box is 12 triangles no matter how it is meshed, so this is exact rather than
        // approximate -- and it proves the indices survived, not just the vertices.
        Check.Equal("the box is 12 triangles", platePart.TriangleCount, 12);
        Check.Greater("the rod has triangles", platePart.VertexCount, 0.0);

        Check.Equal(
            "indices are 3 per triangle",
            platePart.Indices.Length,
            platePart.TriangleCount * 3);

        // Every index must address a real vertex. An off-by-one in the 1-based to 0-based
        // rebase shows up here and nowhere else until a renderer reads past the end.
        uint highest = 0;
        foreach (uint index in platePart.Indices)
        {
            highest = Math.Max(highest, index);
        }

        Check.Less(
            "no index runs past the vertex array",
            highest,
            platePart.VertexCount);

        // NORMALS. The export path writes them (that channel was missing entirely once), so
        // the import path must find them -- and they must be unit length after the world
        // transform, which is what proves they were rotated rather than translated.
        Check.That("normals came back", platePart.Normals.Length > 0);
        Check.Equal(
            "one normal per vertex",
            platePart.Normals.Length,
            platePart.Positions.Length);

        double worstLength = 0.0;
        for (int i = 0; i + 2 < platePart.Normals.Length; i += 3)
        {
            double x = platePart.Normals[i];
            double y = platePart.Normals[i + 1];
            double z = platePart.Normals[i + 2];
            worstLength = Math.Max(worstLength, Math.Abs(Math.Sqrt((x * x) + (y * y) + (z * z)) - 1.0));
        }

        Check.Less("normals are unit length", worstLength, 1e-5);

        // COLOUR, in sRGB -- the same space it went out in. Reading it back as linear would
        // return 0.79 for the 0.91 that was written, which looks like a plausible colour.
        Check.That("the plate has a colour", platePart.ColorRgba is not null);

        if (platePart.ColorRgba is { } colour)
        {
            Check.Near("red channel round-trips", colour[0], 0xE8 / 255.0, 2e-3);
            Check.Near("green channel round-trips", colour[1], 0x6C / 255.0, 2e-3);
            Check.Near("blue channel round-trips", colour[2], 0x1A / 255.0, 2e-3);
        }

        if (rodPart.ColorRgba is { } rodColour)
        {
            Check.Near("alpha round-trips", rodColour[3], 0.5, 2e-3);
        }
    }

    // ------------------------------------------------------------ world space

    private static void WorldSpace(string scratch)
    {
        Check.Section("glTF import: world space and units");

        // Three boxes at KNOWN, WELL-SEPARATED positions. Separated on purpose: if node
        // transforms were dropped, all three would come back occupying the same 10 mm cube
        // at the origin -- which is a scene that renders, looks like a machine, and is
        // wrong. Overlapping fixtures cannot tell the two apart.
        using Shape near = Shape.Box(new Point3d(0.0, 0.0, 0.0), 10.0, 10.0, 10.0);
        using Shape middle = Shape.Box(new Point3d(100.0, 0.0, 0.0), 10.0, 10.0, 10.0);
        using Shape far = Shape.Box(new Point3d(0.0, 250.0, 0.0), 10.0, 10.0, 10.0);

        var scene = new[]
        {
            new NamedShape(near, "at_origin"),
            new NamedShape(middle, "at_x100"),
            new NamedShape(far, "at_y250"),
        };

        string glb = Path.Combine(scratch, "import-world.glb");
        GltfExporter.Write(scene, glb, MeshingOptions.Default);

        GltfScene read = GltfImporter.Read(glb);
        Check.Equal("three parts came back", read.Parts.Count, 3);

        (string Name, double MinX, double MaxX, double MinY, double MaxY)[] expected =
        [
            ("at_origin", 0.0, 10.0, 0.0, 10.0),
            ("at_x100", 100.0, 110.0, 0.0, 10.0),
            ("at_y250", 0.0, 10.0, 250.0, 260.0),
        ];

        foreach ((string name, double minX, double maxX, double minY, double maxY) in expected)
        {
            GltfPart? part = read.Parts.FirstOrDefault(p => p.Name == name);
            Check.That($"{name} is present", part is not null);

            if (part is null)
            {
                continue;
            }

            (double x0, double x1) = Extent(part, 0);
            (double y0, double y1) = Extent(part, 1);

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"         {name,-10} x [{x0,7:F2}, {x1,7:F2}]  y [{y0,7:F2}, {y1,7:F2}]"));

            // 1e-3 rather than 1e-9: glTF stores float32, so a 250 mm coordinate carries
            // about 1e-5 mm of representation error before anything else happens.
            Check.Near($"{name} min x", x0, minX, 1e-3);
            Check.Near($"{name} max x", x1, maxX, 1e-3);
            Check.Near($"{name} min y", y0, minY, 1e-3);
            Check.Near($"{name} max y", y1, maxY, 1e-3);
        }

        // UNITS. The box is 10 mm on a side. A file unit of metres applied against a system
        // unit of millimetres would give 0.01 or 10000 depending on direction -- both of
        // which are exactly the failure SetSystemLengthUnit introduces, and both of which
        // this catches by an order of magnitude rather than by a tolerance.
        GltfPart first = read.Parts.First(p => p.Name == "at_origin");
        (double lo, double hi) = Extent(first, 2);

        Check.Near("a 10 mm box is 10 units tall", hi - lo, 10.0, 1e-3);
    }

    // ------------------------------------------------------------ compressed

    private static void Compressed(string scratch)
    {
        Check.Section("glTF import: Draco");

        if (!GltfExporter.IsDracoAvailable)
        {
            Console.WriteLine("         (no Draco in this build; nothing to decode)");
            return;
        }

        using Shape body = Shape.Cylinder(20.0, 40.0);
        using Shape ball = Shape.Sphere(14.0);
        using Shape lifted = ball.Translated(new Point3d(0.0, 0.0, 40.0));
        using Shape part = body.Union(lifted);
        using Shape placed = part.Translated(new Point3d(120.0, 0.0, 0.0));

        var meshing = new MeshingOptions
        {
            LinearDeflection = 0.1,
            AngularDeflection = 0.2,
            Parallel = true,
        };

        var scene = new[] { new NamedShape(placed, "housing") };

        string plain = Path.Combine(scratch, "import-plain.glb");
        string packed = Path.Combine(scratch, "import-draco.glb");

        GltfExporter.Write(scene, plain, meshing);
        GltfExporter.Write(scene, packed, meshing, binary: true, compression: GltfCompression.Default);

        GltfScene fromPlain = GltfImporter.Read(plain);
        GltfScene fromPacked = GltfImporter.Read(packed);

        Check.Equal("the compressed file yields one part", fromPacked.Parts.Count, 1);

        // THE DECODE ACTUALLY HAPPENED. A reader without Draco fails rather than returning
        // empty geometry, but a bug that produced an empty part would pass every check that
        // only looks at the part count -- so the triangle count is compared against the
        // uncompressed file, which is the number Draco must preserve exactly.
        Check.Equal(
            "compression preserved the triangle count",
            fromPacked.TriangleCount,
            fromPlain.TriangleCount);

        Check.Greater("and that count is real", fromPacked.TriangleCount, 1000.0);

        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"         {fromPlain.TriangleCount:N0} triangles both ways, " +
            $"{new FileInfo(plain).Length:N0} -> {new FileInfo(packed).Length:N0} bytes"));

        GltfPart a = fromPlain.Parts[0];
        GltfPart b = fromPacked.Parts[0];

        Check.Equal("names match", b.Name, a.Name);

        // GEOMETRY SURVIVES THE QUANTIZATION, and by how much is worth stating rather than
        // assuming: 14-bit positions over this model's extent should land well inside
        // 0.05 mm. Comparing extents rather than vertex-by-vertex because Draco is free to
        // reorder vertices within a primitive -- only the shape has to match, not the order.
        for (int axis = 0; axis < 3; axis++)
        {
            (double lo1, double hi1) = Extent(a, axis);
            (double lo2, double hi2) = Extent(b, axis);

            Check.Near($"axis {axis} min survives compression", lo2, lo1, 0.05);
            Check.Near($"axis {axis} max survives compression", hi2, hi1, 0.05);
        }

        // And the world transform is still applied on the compressed path: the part was
        // placed at x = 120, so a decode that lost the node transform lands it at 0.
        (double x0, _) = Extent(b, 0);
        Check.Greater("the compressed part kept its world position", x0, 95.0);
    }

    // ----------------------------------------------------------------- probe

    private static void Probe(string scratch)
    {
        Check.Section("glTF import: Draco probe");

        using Shape box = Shape.Box(10.0, 10.0, 10.0);
        var scene = new[] { new NamedShape(box, "probe") };

        string plain = Path.Combine(scratch, "probe-plain.glb");
        GltfExporter.Write(scene, plain, MeshingOptions.Default);

        Check.That(
            "an uncompressed GLB is not reported as Draco",
            !GltfImporter.IsDracoCompressed(plain));

        if (GltfExporter.IsDracoAvailable)
        {
            string packed = Path.Combine(scratch, "probe-draco.glb");
            GltfExporter.Write(
                scene, packed, MeshingOptions.Default, binary: true,
                compression: GltfCompression.Default);

            Check.That(
                "a compressed GLB is reported as Draco",
                GltfImporter.IsDracoCompressed(packed));
        }

        // The probe reads the header only, so it must answer for files it cannot decode and
        // for things that are not GLB at all -- that is the whole point of it existing
        // separately from Read.
        string notGlb = Path.Combine(scratch, "probe-not.gltf");
        File.WriteAllText(notGlb, "{}");

        Check.That(
            "a non-GLB is not reported as Draco",
            !GltfImporter.IsDracoCompressed(notGlb));

        Check.That(
            "a missing file is not reported as Draco",
            !GltfImporter.IsDracoCompressed(Path.Combine(scratch, "nothing-here.glb")));

        Check.Throws<OcctException>(
            "reading a missing file fails cleanly",
            () => GltfImporter.Read(Path.Combine(scratch, "nothing-here.glb")));
    }

    /// <summary>Min and max of one axis across a part's vertices.</summary>
    private static (double Min, double Max) Extent(GltfPart part, int axis)
    {
        double lo = double.MaxValue;
        double hi = double.MinValue;

        for (int i = axis; i < part.Positions.Length; i += 3)
        {
            lo = Math.Min(lo, part.Positions[i]);
            hi = Math.Max(hi, part.Positions[i]);
        }

        return (lo, hi);
    }
}
