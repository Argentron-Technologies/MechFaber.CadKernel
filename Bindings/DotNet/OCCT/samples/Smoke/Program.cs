using System.Diagnostics;
using System.Globalization;

namespace MechFaber.CadKernel.OCCT.Smoke;

/// <summary>
/// <c>geombench</c> — the verification and timing harness for the native shim.
/// </summary>
/// <remarks>
/// <list type="bullet">
///   <item><description><c>geombench</c> — smoke test: prove the native library loaded.</description></item>
///   <item><description><c>geombench --selftest</c> — every known-answer check.</description></item>
///   <item><description><c>geombench --bench</c> — timings for the pipeline's hot paths.</description></item>
///   <item><description><c>geombench --draco</c> — glTF compression: size, cost, and structural fidelity.</description></item>
///   <item><description><c>geombench --inspect &lt;file&gt;</c> — measure a real STEP file.</description></item>
/// </list>
/// </remarks>
internal static class Program
{
    private static int Main(string[] args)
    {
        try
        {
            if (args.Contains("--selftest", StringComparer.Ordinal))
            {
                return SelfTestMode();
            }

            if (args.Contains("--bench", StringComparer.Ordinal))
            {
                Bench();
                return 0;
            }

            if (args.Contains("--accuracy", StringComparer.Ordinal))
            {
                Accuracy.Run();
                return Check.Report();
            }

            if (args.Contains("--perf-scene", StringComparer.Ordinal))
            {
                Performance.RunScene();
                return 0;
            }

            if (args.Contains("--perf", StringComparer.Ordinal))
            {
                Performance.Run();
                return 0;
            }

            if (args.Contains("--draco", StringComparer.Ordinal))
            {
                return DracoMode();
            }

            int at = Array.IndexOf(args, "--inspect");
            if (at >= 0)
            {
                if (at + 1 >= args.Length)
                {
                    Console.Error.WriteLine("--inspect needs a file path.");
                    return 2;
                }

                Inspect(args[at + 1]);
                return 0;
            }

            Smoke();
            return 0;
        }
        catch (DllNotFoundException e)
        {
            // By far the most common first failure, and the message names nothing useful:
            // 0x8007007E is "a dependency is missing", not "occt_shim is missing". Say so.
            Console.Error.WriteLine($"The native library could not be loaded: {e.Message}");
            Console.Error.WriteLine();
            Console.Error.WriteLine("Either the package's runtimes/<rid>/native/ is not being");
            Console.Error.WriteLine("resolved, or one of OCCT's own toolkits is missing from it.");
            Console.Error.WriteLine("Rebuild and stage with:");
            Console.Error.WriteLine("  ./dotnet/build/build-native.ps1 -Rid win-x64 -BuildOcct");
            Console.Error.WriteLine("then run with -p:OcctLocalNativeDir=<repo>/artifacts/native/win-x64");
            return 3;
        }
        catch (OcctException e)
        {
            Console.Error.WriteLine($"OCCT failed ({e.Kind}) in {e.Operation}: {e.NativeMessage}");
            return 4;
        }
    }

    // ------------------------------------------------------------------- smoke

    private static void Smoke()
    {
        Console.WriteLine($"OCCT {Occt.KernelVersionString} via MechFaber.CadKernel.OCCT");
        Console.WriteLine();

        OcctRuntime.Initialize();

        using Shape box = Shape.Box(10.0, 20.0, 30.0);
        Measurement m = box.Measure();

        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"  box 10x20x30   volume {m.Volume:F3}  area {m.Area:F3}  faces {m.FaceCount}"));

        using TriangleMesh mesh = box.Tessellate(MeshingOptions.Default);
        Console.WriteLine(
            $"  tessellated    {mesh.TriangleCount} triangles, {mesh.VertexCount} vertices");

        Console.WriteLine();
        Console.WriteLine("Native library loaded and answering. Run --selftest for the full suite.");
    }

    // ---------------------------------------------------------------- selftest

    private static int SelfTestMode()
    {
        Console.WriteLine($"geombench --selftest   OCCT {Occt.KernelVersionString}");
        Console.WriteLine(new string('═', 72));

        // A GUID directory, created fresh. Files are removed individually afterwards and
        // the directory non-recursively: a recursive delete driven by a computed path is
        // exactly the shape of command that once destroyed a working tree, and nothing here
        // needs one.
        string scratch = Path.Combine(
            Path.GetTempPath(), "occt-selftest-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(scratch);

        var clock = Stopwatch.StartNew();

        try
        {
            SelfTest.Run(scratch);
            SelfTestScene.Run(scratch);
            SelfTestPatterns.Run();
            SelfTestGltf.Run(scratch);
        }
        finally
        {
            clock.Stop();
            CleanUp(scratch);
        }

        int code = Check.Report();
        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture, $"      in {clock.Elapsed.TotalSeconds:F2} s"));

        return code;
    }

    // ------------------------------------------------------------------- draco

    private static int DracoMode()
    {
        string scratch = Path.Combine(
            Path.GetTempPath(), "occt-draco-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(scratch);

        try
        {
            Draco.Run(scratch);
        }
        finally
        {
            CleanUp(scratch);
        }

        return 0;
    }

    /// <summary>
    /// Removes the scratch directory. Files only, one level at a time, and never with a
    /// recursive flag.
    /// </summary>
    private static void CleanUp(string scratch)
    {
        try
        {
            foreach (string file in Directory.GetFiles(scratch, "*", SearchOption.AllDirectories))
            {
                File.Delete(file);
            }

            // Deepest first, so each directory is empty by the time it is removed. Delete
            // without recurse throws rather than taking anything unexpected with it.
            foreach (string directory in Directory
                .GetDirectories(scratch, "*", SearchOption.AllDirectories)
                .OrderByDescending(d => d.Length))
            {
                Directory.Delete(directory, recursive: false);
            }

            Directory.Delete(scratch, recursive: false);
        }
        catch (IOException e)
        {
            Console.WriteLine($"      (left {scratch} in place: {e.Message})");
        }
        catch (UnauthorizedAccessException e)
        {
            Console.WriteLine($"      (left {scratch} in place: {e.Message})");
        }
    }

    // ------------------------------------------------------------------- bench

    private static void Bench()
    {
        Console.WriteLine($"geombench --bench   OCCT {Occt.KernelVersionString}");
        Console.WriteLine();

        // Warm-up is not optional and not cosmetic. OCCT's meshing libraries load lazily,
        // and several threads racing that first load stalls for about 20 seconds -- the
        // same duration every time. Meshing one small box first costs ~80 ms.
        var clock = Stopwatch.StartNew();
        OcctRuntime.Initialize();
        Report("warm-up", clock.Elapsed, "once per process, before any parallel work");

        using Shape part = Fixture();

        // The cheap-looking queries, timed explicitly. A caller reasonably assumes a "what
        // kind of shape is this" call is free; two of these are not, and which is which is
        // not guessable from the name.
        Time("Type (enum only)", () => _ = part.Type);
        Time("IsNull", () => _ = part.IsNull);
        Time("IsValid (BRepCheck)", () => _ = part.IsValid);
        Time("Count(Face)", () => part.Count(ShapeType.Face));
        Time("Count(Solid)", () => part.Count(ShapeType.Solid));
        Time("GetSubShapes(Face)", () =>
        {
            Shape[] faces = part.GetSubShapes(ShapeType.Face);
            foreach (Shape face in faces)
            {
                face.Dispose();
            }
        });

        Time("measure (one call)", () => part.Measure());
        Time("bounding box, surfaces", () => part.GetOptimalBoundingBox(false));
        Time("bounding box, triangulation", () => part.GetOptimalBoundingBox(true));
        Time("face map", () => part.GetFaceMap());
        Time("edge map", () => part.GetEdgeMap());
        Time("face-edge map (1 crossing)", () => part.GetFaceEdgeMap());

        // What it replaces: GetSubShapes(Face) then GetEdgeMap per face. Two crossings per
        // face plus one, and every per-face call re-walks that face's topology.
        Time("...built per-face instead", () =>
        {
            Shape[] faces = part.GetSubShapes(ShapeType.Face);
            try
            {
                foreach (Shape face in faces)
                {
                    face.GetEdgeMap();
                }
            }
            finally
            {
                foreach (Shape face in faces)
                {
                    face.Dispose();
                }
            }
        });
        Time("topology check", () => part.CheckTopology());
        Time("bores", () => part.GetBores());
        Time("feature extraction", () => FeatureExtractor.Extract(part));
        Time("tessellate (default)", () => part.Tessellate(MeshingOptions.Default).Dispose());

        // After tessellating, not before: the meshed section path needs a triangulation,
        // and ordering these the other way round is what surfaced the masked diagnostic.
        Time("weakest section x9, meshed",
            () => part.GetWeakestSection(new Vector3d(0.0, 0.0, 1.0), 9, SectionMethod.Tessellation));
        Time("weakest section x9, exact",
            () => part.GetWeakestSection(new Vector3d(0.0, 0.0, 1.0), 9, SectionMethod.Exact));

        Console.WriteLine();
        Console.WriteLine(OcctRuntime.ThreadingGuidance);

        Assembly();
    }

    /// <summary>
    /// A 33-part assembly, sized to match the machine the pipeline timings came from, so
    /// interference and sections can be compared against their measured costs directly.
    /// </summary>
    private static void Assembly()
    {
        const int partCount = 33;

        Console.WriteLine();
        Console.WriteLine($"--- {partCount}-part assembly ---");

        var parts = new List<Shape>(partCount);

        try
        {
            var clock = Stopwatch.StartNew();

            for (int i = 0; i < partCount; i++)
            {
                // Laid out in a 6-wide grid at 90 mm pitch with 100 mm plates, so
                // neighbours OVERLAP and diagonals do not. That gives a realistic mix
                // rather than a best case where the broad phase rejects everything.
                double x = (i % 6) * 90.0;
                double y = (i / 6) * 90.0;

                using Shape plate = Shape.Box(new Point3d(x, y, 0.0), 100.0, 100.0, 12.0);
                parts.Add(Bore(plate, x + 50.0, y + 50.0));
            }

            Report("build 33 parts (booleans)", clock.Elapsed, "one bore each");

            clock.Restart();
            foreach (Shape part in parts)
            {
                using (part.Tessellate(MeshingOptions.Default))
                {
                }
            }

            Report("tessellate all", clock.Elapsed, "irreducible; input to everything below");

            clock.Restart();
            using Scene scene = Scene.Create();
            scene.AddRange(parts, options: null);
            Report("scene build (33 BVHs)", clock.Elapsed, "once per part, not per pair");

            clock.Restart();
            (Interference[] hits, SceneStats overlapStats) = scene.FindOverlaps(tolerance: 0.0);
            Report("interference sweep", clock.Elapsed, $"{hits.Length} clashes");
            Console.WriteLine($"      {overlapStats}");

            // Volume for every detected clash. This is what replaces the exact boolean,
            // which cost 59,706 ms over 32 calls on the real machine -- 59,700 ms of it on
            // one pathological pair.
            foreach (int resolution in new[] { 32, 64, 128 })
            {
                clock.Restart();
                double worst = 0.0;
                double worstSkip = 0.0;

                foreach (Interference hit in hits)
                {
                    OverlapVolume overlap =
                        scene.OverlapVolume(hit.FirstPart, hit.SecondPart, resolution);

                    worst = Math.Max(worst, overlap.Volume);
                    worstSkip = Math.Max(worstSkip, overlap.SkippedFraction);
                }

                Report(
                    $"overlap volume x{hits.Length}, grid {resolution}",
                    clock.Elapsed,
                    string.Create(
                        CultureInfo.InvariantCulture,
                        $"largest {worst:F1} mm3, {worstSkip:P1} skipped"));
            }

            clock.Restart();
            (Clearance[] gaps, SceneStats gapStats) = scene.FindClearances(maxDistance: 25.0);
            Report("clearance sweep (25 mm)", clock.Elapsed, $"{gaps.Length} gaps");
            Console.WriteLine($"      {gapStats}");

            // The comparison that matters for sections: same answer, two costs.
            clock.Restart();
            int meshed = 0;
            foreach (Shape part in parts)
            {
                if (TryWeakest(part, SectionMethod.Tessellation))
                {
                    meshed++;
                }
            }

            TimeSpan meshTime = clock.Elapsed;
            Report("weakest section x33, meshed", meshTime, $"{meshed}/{partCount} succeeded");

            clock.Restart();
            int exact = 0;
            foreach (Shape part in parts)
            {
                if (TryWeakest(part, SectionMethod.Exact))
                {
                    exact++;
                }
            }

            TimeSpan exactTime = clock.Elapsed;
            Report("weakest section x33, exact", exactTime, $"{exact}/{partCount} succeeded");

            if (meshTime.TotalMilliseconds > 0.0)
            {
                Console.WriteLine(string.Create(
                    CultureInfo.InvariantCulture,
                    $"      speedup {exactTime.TotalMilliseconds / meshTime.TotalMilliseconds:F0}x"));
            }
        }
        finally
        {
            foreach (Shape part in parts)
            {
                part.Dispose();
            }
        }
    }

    private static bool TryWeakest(Shape shape, SectionMethod method)
    {
        try
        {
            shape.GetWeakestSection(new Vector3d(0.0, 0.0, 1.0), samples: 5, method);
            return true;
        }
        catch (OcctException)
        {
            return false;
        }
    }

    private static Shape Bore(Shape plate, double x, double y)
    {
        using Shape tool = Shape.Cylinder(6.0, 20.0);
        using Shape moved = tool.Translated(new Point3d(x, y, -4.0));
        return plate.Subtract(moved);
    }

    private static void Time(string label, Action action)
    {
        action();   // discard the first, which pays for any lazy load

        var clock = Stopwatch.StartNew();
        const int iterations = 5;

        for (int i = 0; i < iterations; i++)
        {
            action();
        }

        clock.Stop();
        Report(label, clock.Elapsed / iterations, null);
    }

    private static void Report(string label, TimeSpan elapsed, string? note) =>
        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"  {label,-32} {elapsed.TotalMilliseconds,9:F2} ms{(note is null ? "" : $"   ({note})")}"));

    // ----------------------------------------------------------------- inspect

    private static void Inspect(string path)
    {
        OcctRuntime.Initialize();

        var clock = Stopwatch.StartNew();
        using Shape shape = Path.GetExtension(path).ToLowerInvariant() switch
        {
            ".brep" => Shape.LoadBrep(path),
            ".igs" or ".iges" => Shape.LoadIges(path),
            _ => Shape.LoadStep(path),
        };
        TimeSpan load = clock.Elapsed;

        Measurement m = shape.Measure();
        BoundingBox bounds = shape.GetOptimalBoundingBox(useTriangulation: false);
        Point3d size = bounds.Size;

        Console.WriteLine($"{Path.GetFileName(path)}");
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture, $"""
              loaded in     {load.TotalMilliseconds:F0} ms
              envelope      {size.X:F3} x {size.Y:F3} x {size.Z:F3}
              volume        {m.Volume:F3}
              area          {m.Area:F3}
              centroid      {m.Centroid}
              solids        {m.SolidCount}
              faces         {m.FaceCount}
              edges         {m.EdgeCount}
            """));

        TopologyReport topology = shape.CheckTopology();
        Console.WriteLine(topology.IsClean
            ? "  topology      closed and manifold"
            : $"  topology      {topology.OpenEdgeCount} open, {topology.NonManifoldEdgeCount} non-manifold");

        foreach (TopologyDefect defect in topology.Defects)
        {
            Console.WriteLine($"                {defect}");
        }

        FeatureSet features = FeatureExtractor.Extract(shape);
        Console.WriteLine(
            $"  features      {features.Features.Count} from {features.FacesScanned} faces" +
            (features.DroppedCount > 0 ? $" ({features.DroppedCount} not listed)" : ""));

        foreach (Feature feature in features.Features)
        {
            Console.WriteLine($"                {feature}");
        }
    }

    /// <summary>
    /// A part with enough variety to be worth timing: a bored and filleted plate carrying a
    /// bolt circle.
    /// </summary>
    private static Shape Fixture()
    {
        using Shape plate = Shape.Box(120.0, 80.0, 12.0);

        Shape result = plate.Clone();

        try
        {
            for (int i = 0; i < 6; i++)
            {
                double angle = i * Math.PI / 3.0;

                using Shape tool = Shape.Cylinder(3.0, 16.0);
                using Shape moved = tool.Translated(new Point3d(
                    60.0 + (35.0 * Math.Cos(angle)),
                    40.0 + (35.0 * Math.Sin(angle)),
                    -2.0));

                Shape next = result.Subtract(moved);
                result.Dispose();
                result = next;
            }

            return result;
        }
        catch
        {
            result.Dispose();
            throw;
        }
    }
}
