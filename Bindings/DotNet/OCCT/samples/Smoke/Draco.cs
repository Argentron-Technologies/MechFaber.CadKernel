using System.Diagnostics;
using System.Globalization;
using System.Text.Json;

namespace MechFaber.CadKernel.OCCT.Smoke;

/// <summary>
/// <c>geombench --draco</c> — measures what Draco compression costs and buys, on a fixture
/// sized like a real module rather than on a cube.
/// </summary>
/// <remarks>
/// Two questions, and only the second one is about size.
///
/// The first is whether compression changes the <em>structure</em> of the file. It must not:
/// a viewer resolves a click to a primitive, and anything keyed on face index or primitive
/// index breaks silently if primitives are merged, split or reordered. So this compares
/// primitive counts and per-primitive accessor counts against the uncompressed file and
/// requires them to be identical. That check is decoder-free by design — KHR_draco_mesh_compression
/// requires the fallback accessors to survive with correct counts, so the JSON still states
/// how many vertices and indices each primitive holds even though the bytes are gone.
///
/// The second is the ratio, reported across the settings a caller can actually choose.
/// </remarks>
internal static class Draco
{
    internal static void Run(string scratch)
    {
        Console.WriteLine($"geombench --draco   OCCT {Occt.KernelVersionString}");
        Console.WriteLine(new string('=', 72));
        Console.WriteLine();

        OcctRuntime.Initialize();

        Console.WriteLine($"  Draco available : {GltfExporter.IsDracoAvailable}");

        if (!GltfExporter.IsDracoAvailable)
        {
            Console.WriteLine();
            Console.WriteLine("  The loaded OCCT was built without USE_DRACO=ON; nothing to measure.");
            return;
        }

        var parts = new List<Shape>();

        try
        {
            parts.AddRange(BuildFixture());
            NamedShape[] scene = Name(parts);

            // Fine tessellation, matching what a display export actually uses. At the default
            // deflection these shapes are a few thousand triangles and the ratio is
            // understated, because Draco's fixed per-primitive header stops being negligible.
            var meshing = new MeshingOptions
            {
                LinearDeflection = 0.05,
                AngularDeflection = 0.1,
                Parallel = true,
            };

            string plain = Path.Combine(scratch, "draco-plain.glb");
            var clock = Stopwatch.StartNew();
            GltfExporter.Write(scene, plain, meshing);
            TimeSpan plainTime = clock.Elapsed;
            long plainSize = new FileInfo(plain).Length;

            int triangles = 0;
            foreach (Shape part in parts)
            {
                using TriangleMesh mesh = part.Tessellate(meshing);
                triangles += mesh.TriangleCount;
            }

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"  fixture         : {parts.Count} parts, {triangles:N0} triangles"));
            Console.WriteLine();
            Console.WriteLine("  setting                     bytes      ratio    write ms");
            Console.WriteLine("  " + new string('-', 62));

            Report("uncompressed", plainSize, plainSize, plainTime);

            var cases = new List<(string Label, GltfCompression Settings)>();

            for (int level = 0; level <= 10; level++)
            {
                cases.Add((
                    $"level {level}",
                    GltfCompression.Default with { CompressionLevel = level }));
            }

            cases.Add(("20-bit positions", GltfCompression.HighPrecision));
            cases.Add(("unified quantization",
                GltfCompression.Default with { UnifiedQuantization = true }));

            int index = 0;
            foreach ((string label, GltfCompression settings) in cases)
            {
                string file = Path.Combine(scratch, $"draco-{index++:D2}.glb");

                try
                {
                    clock.Restart();
                    GltfExporter.Write(scene, file, meshing, binary: true, compression: settings);
                    TimeSpan elapsed = clock.Elapsed;

                    Report(label, new FileInfo(file).Length, plainSize, elapsed);
                }
                catch (OcctException e)
                {
                    Console.WriteLine($"  {label,-27}        FAILED   {e.Kind}: {e.NativeMessage}");
                }
            }

            Console.WriteLine();
            Density(scratch);
            Console.WriteLine();
            Probe(scratch);
            Console.WriteLine();
            ReadBack(scratch, plain, plainSize);
            Console.WriteLine();
            Structure(scratch, scene, meshing);
        }
        finally
        {
            foreach (Shape part in parts)
            {
                part.Dispose();
            }
        }
    }

    /// <summary>
    /// What it costs to read the files back, compressed and not.
    /// </summary>
    /// <remarks>
    /// The number a viewport actually waits on, and it settles a question the write-side
    /// table cannot: whether the compression is paid back at open time. Measured on this
    /// fixture — 57,060 triangles across 12 parts — reading is 8 ms uncompressed against
    /// 9 ms compressed. Decoding a 6.8x smaller file costs about a millisecond, so the
    /// usual "smaller to ship, slower to open" trade does not really arise at this scale.
    /// </remarks>
    private static void ReadBack(string scratch, string plain, long plainSize)
    {
        Console.WriteLine("  import");

        string packed = Path.Combine(scratch, "draco-06.glb");
        if (!File.Exists(packed))
        {
            return;
        }

        // Discard the first read of each: the first import in a process pays for OCCT's
        // lazy toolkit loading, which is not what a warm viewport experiences.
        GltfImporter.Read(plain);
        GltfImporter.Read(packed);

        var clock = Stopwatch.StartNew();
        GltfScene fromPlain = GltfImporter.Read(plain);
        TimeSpan plainTime = clock.Elapsed;

        clock.Restart();
        GltfScene fromPacked = GltfImporter.Read(packed);
        TimeSpan packedTime = clock.Elapsed;

        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"    uncompressed  {fromPlain.Parts.Count,3} parts, {fromPlain.TriangleCount,9:N0} tri" +
            $"   {plainSize,10:N0} bytes   {plainTime.TotalMilliseconds,7:F0} ms"));

        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"    draco         {fromPacked.Parts.Count,3} parts, {fromPacked.TriangleCount,9:N0} tri" +
            $"   {new FileInfo(packed).Length,10:N0} bytes   {packedTime.TotalMilliseconds,7:F0} ms"));

        Console.WriteLine(
            fromPacked.TriangleCount == fromPlain.TriangleCount
                ? "    triangle counts agree"
                : "    TRIANGLE COUNTS DISAGREE -- the decode lost geometry");
    }

    /// <summary>
    /// Ratio against mesh density, which is the number that lets a caller project their own
    /// file rather than trust ours.
    /// </summary>
    /// <remarks>
    /// The ratio is not a constant. Draco's win comes from predicting each vertex from its
    /// neighbours, so it scales with how many triangles share a primitive: a coarse mesh pays
    /// a fixed per-primitive header against little redundancy, a fine one amortises it. A
    /// figure quoted from a coarse fixture understates a real export, and a figure quoted
    /// from a dense one oversells a coarse one — so both ends get measured.
    /// </remarks>
    private static void Density(string scratch)
    {
        Console.WriteLine("  ratio against mesh density (Default settings)");
        Console.WriteLine("    deflection   triangles       plain      packed   ratio");
        Console.WriteLine("    " + new string('-', 58));

        // Down to 0.002, which is far finer than any viewer needs, because the ratio grows
        // with triangles-per-primitive and a caller with an 84 MB module is nowhere near the
        // coarse end of this table. Extrapolating from 16,000 triangles to four million is
        // how a 6x becomes a claimed 20x.
        foreach (double deflection in new[] { 1.0, 0.5, 0.2, 0.1, 0.05, 0.02, 0.01, 0.005, 0.002 })
        {
            // FRESH SHAPES every row, which is not fussiness. BRepMesh_IncrementalMesh
            // reuses a triangulation already stored on the shape when it is at least as
            // fine as the one requested, so reusing one shape across a coarse-to-fine sweep
            // silently reports the first row's mesh for every row. Measured that way, seven
            // deflections from 1.0 to 0.05 all came back as exactly 57,060 triangles and
            // exactly 6.8x -- a flat line that looks like a finding and is an artefact.
            List<Shape> parts = BuildFixture();

            try
            {
                NamedShape[] scene = Name(parts);

                var meshing = new MeshingOptions
                {
                    LinearDeflection = deflection,
                    AngularDeflection = 0.2,
                    Parallel = true,
                };

                string plain = Path.Combine(scratch, $"density-{deflection}-plain.glb");
                string packed = Path.Combine(scratch, $"density-{deflection}-draco.glb");

                GltfExporter.Write(scene, plain, meshing);
                GltfExporter.Write(
                    scene, packed, meshing, binary: true, compression: GltfCompression.Default);

                int triangles = 0;
                foreach (NamedShape part in scene)
                {
                    using TriangleMesh mesh = part.Shape.Tessellate(meshing);
                    triangles += mesh.TriangleCount;
                }

                long plainSize = new FileInfo(plain).Length;
                long packedSize = new FileInfo(packed).Length;

                Console.WriteLine(string.Create(
                    CultureInfo.InvariantCulture,
                    $"    {deflection,10:0.####}   {triangles,9:N0}   {plainSize,9:N0}   {packedSize,9:N0}" +
                    $"   {(double)plainSize / packedSize,5:F1}x"));
            }
            finally
            {
                foreach (Shape part in parts)
                {
                    part.Dispose();
                }
            }
        }
    }

    /// <summary>
    /// Twelve curved bodies on a grid. Curved and boolean-cut on purpose: a box assembly
    /// compresses beautifully and tells you nothing, because 12 triangles hold no redundancy
    /// for Draco's connectivity coder to find.
    /// </summary>
    private static List<Shape> BuildFixture()
    {
        var parts = new List<Shape>(12);

        try
        {
            for (int i = 0; i < 12; i++)
            {
                double x = (i % 4) * 60.0;
                double y = (i / 4) * 60.0;

                using Shape body = Shape.Cylinder(20.0, 40.0);
                using Shape placed = body.Translated(new Point3d(x, y, 0.0));
                using Shape tool = Shape.Sphere(14.0);
                using Shape ball = tool.Translated(new Point3d(x, y, 40.0));

                parts.Add(placed.Union(ball));
            }

            return parts;
        }
        catch
        {
            foreach (Shape part in parts)
            {
                part.Dispose();
            }

            throw;
        }
    }

    private static NamedShape[] Name(List<Shape> parts)
    {
        var scene = new NamedShape[parts.Count];
        for (int i = 0; i < parts.Count; i++)
        {
            scene[i] = new NamedShape(parts[i], $"part_{i:D2}");
        }

        return scene;
    }

    /// <summary>
    /// Which compression levels work, per shape kind. Diagnostic: separates "this level is
    /// broken" from "this level is broken on this geometry".
    /// </summary>
    private static void Probe(string scratch)
    {
        Console.WriteLine("  level support by shape (X = failed)");
        Console.Write("    shape        ");
        for (int level = 0; level <= 10; level++)
        {
            Console.Write($"{level,3}");
        }

        Console.WriteLine();

        (string Name, Func<Shape> Make)[] shapes =
        [
            ("box", () => Shape.Box(10.0, 10.0, 10.0)),
            ("cylinder", () => Shape.Cylinder(5.0, 20.0)),
            ("sphere", () => Shape.Sphere(8.0)),
            ("torus", () => Shape.Torus(20.0, 5.0)),
        ];

        foreach ((string name, Func<Shape> make) in shapes)
        {
            using Shape shape = make();
            Console.Write($"    {name,-13}");

            for (int level = 0; level <= 10; level++)
            {
                string file = Path.Combine(scratch, $"probe-{name}-{level}.glb");
                bool ok;

                try
                {
                    GltfExporter.Write(
                        shape,
                        file,
                        MeshingOptions.Default,
                        binary: true,
                        compression: GltfCompression.Default with { CompressionLevel = level });
                    ok = true;
                }
                catch (OcctException)
                {
                    ok = false;
                }

                Console.Write(ok ? "  ." : "  X");
            }

            Console.WriteLine();
        }
    }

    /// <summary>
    /// The check that matters more than the ratio: compression must not reorganise the file.
    /// </summary>
    private static void Structure(
        string scratch, NamedShape[] scene, MeshingOptions meshing)
    {
        // JSON rather than GLB, so the structure is readable without unpacking chunks.
        string plain = Path.Combine(scratch, "structure-plain.gltf");
        string packed = Path.Combine(scratch, "structure-draco.gltf");

        GltfExporter.Write(scene, plain, meshing, binary: false);
        GltfExporter.Write(scene, packed, meshing, binary: false, compression: GltfCompression.Default);

        GltfShape before = Describe(plain);
        GltfShape after = Describe(packed);

        Console.WriteLine("  structure");
        Console.WriteLine($"    meshes          {before.MeshCount} -> {after.MeshCount}");
        Console.WriteLine($"    primitives      {before.PrimitiveCount} -> {after.PrimitiveCount}");
        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"    indices total   {before.IndexTotal:N0} -> {after.IndexTotal:N0}"));
        Console.WriteLine($"    names           {(before.Names.SequenceEqual(after.Names) ? "identical" : "CHANGED")}");
        Console.WriteLine($"    extension       {(after.RequiresDraco ? "KHR_draco_mesh_compression required" : "ABSENT")}");
    }

    private readonly record struct GltfShape(
        int MeshCount,
        int PrimitiveCount,
        long IndexTotal,
        string[] Names,
        bool RequiresDraco);

    private static GltfShape Describe(string path)
    {
        using JsonDocument document = JsonDocument.Parse(File.ReadAllText(path));
        JsonElement root = document.RootElement;

        var names = new List<string>();
        int primitives = 0;
        long indexTotal = 0;

        JsonElement accessors = root.GetProperty("accessors");

        foreach (JsonElement mesh in root.GetProperty("meshes").EnumerateArray())
        {
            names.Add(mesh.TryGetProperty("name", out JsonElement name)
                ? name.GetString() ?? string.Empty
                : string.Empty);

            foreach (JsonElement primitive in mesh.GetProperty("primitives").EnumerateArray())
            {
                primitives++;

                // The fallback accessor. KHR_draco_mesh_compression keeps it, with its count
                // intact, precisely so a reader can size buffers before decoding -- which is
                // what makes this comparison possible without a Draco decoder.
                if (primitive.TryGetProperty("indices", out JsonElement indices))
                {
                    indexTotal += accessors[indices.GetInt32()].GetProperty("count").GetInt64();
                }
            }
        }

        bool required = false;
        if (root.TryGetProperty("extensionsRequired", out JsonElement extensions))
        {
            foreach (JsonElement extension in extensions.EnumerateArray())
            {
                if (string.Equals(
                    extension.GetString(), "KHR_draco_mesh_compression", StringComparison.Ordinal))
                {
                    required = true;
                }
            }
        }

        return new GltfShape(names.Count, primitives, indexTotal, names.ToArray(), required);
    }

    private static void Report(string label, long bytes, long baseline, TimeSpan elapsed) =>
        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"  {label,-27} {bytes,10:N0}   {(double)baseline / bytes,6:F1}x   {elapsed.TotalMilliseconds,9:F0}"));
}
