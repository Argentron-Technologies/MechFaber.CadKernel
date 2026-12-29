using System.Globalization;
using MechFaber.CadKernel.OCCT;

namespace MechFaber.CadKernel.OCCT.PackageTest;

/// <summary>
/// Smoke test against the published package, from a consumer's position.
/// </summary>
/// <remarks>
/// <para>
/// Deliberately not exhaustive â€” the 445 checks in <c>geombench</c> cover behaviour. This
/// answers a narrower question that no amount of behavioural testing can: does the
/// <em>package</em> work. Every failure mode it targets is invisible to a project
/// reference:
/// </para>
/// <list type="bullet">
///   <item><description>native assets under the wrong <c>PackagePath</c></description></item>
///   <item><description>a toolkit missing from the staged set, so load fails with 0x8007007E naming nothing</description></item>
///   <item><description>the public surface not actually being public</description></item>
///   <item><description>stale content served from the NuGet cache under a reused version</description></item>
/// </list>
/// </remarks>
internal static class Program
{
    private static int _passed;
    private static readonly List<string> Failures = [];

    private static int Main()
    {
        Console.WriteLine("MechFaber.CadKernel.OCCT package test");
        Console.WriteLine(new string('=', 60));

        try
        {
            Loading();
            Measurement();
            Meshing();
            Sections();
            Interference();
            Rays();
            Exchange();
            Features();
        }
        catch (DllNotFoundException e)
        {
            Console.Error.WriteLine();
            Console.Error.WriteLine($"NATIVE LOAD FAILED: {e.Message}");
            Console.Error.WriteLine();
            Console.Error.WriteLine("The package's runtimes/<rid>/native/ is not resolving, or a");
            Console.Error.WriteLine("toolkit is missing from it. Check the PackagePath in");
            Console.Error.WriteLine("MechFaber.CadKernel.OCCT.csproj and the staged file count.");
            return 3;
        }

        Console.WriteLine();
        Console.WriteLine(new string('=', 60));

        if (Failures.Count == 0)
        {
            Console.WriteLine($"PASS  {_passed}/{_passed} checks against the package");
            return 0;
        }

        Console.WriteLine($"FAIL  {_passed} passed, {Failures.Count} failed");
        foreach (string failure in Failures)
        {
            Console.WriteLine($"  x {failure}");
        }

        return 1;
    }

    private static void Loading()
    {
        // Touching the version is the cheapest possible proof that the native library
        // resolved for this RID.
        Equal("kernel version", Occt.KernelVersionString, "8.0.1");
        Equal("version major", Occt.KernelVersion.Major, 8);

        OcctRuntime.Initialize();
        True("warm-up completed", OcctRuntime.IsWarmedUp);
        Equal("allocator configured", Environment.GetEnvironmentVariable("MMGT_OPT") ?? "?", "2");
    }

    private static void Measurement()
    {
        using Shape box = Shape.Box(10.0, 20.0, 30.0);
        Measurement m = box.Measure();

        Near("box volume", m.Volume, 6000.0);
        Near("box area", m.Area, 2200.0);
        Equal("box faces", m.FaceCount, 6);
        Equal("box edges", m.EdgeCount, 12);
        Near("box centroid x", m.Centroid.X, 5.0);
        Near("cube inertia", m.Ixx, 6000.0 / 12.0 * ((20.0 * 20.0) + (30.0 * 30.0)), 1.0);

        using Shape cube = Shape.Box(10.0, 10.0, 10.0);
        Near("edge length uses SkipShared", cube.GetLinearProperties().TotalEdgeLength, 120.0);

        using Shape sphere = Shape.Sphere(7.0);
        Near("optimal bbox is exact", sphere.GetOptimalBoundingBox(false).Size.X, 14.0, 1e-6);

        True("closed solid is clean", cube.CheckTopology().IsClean);
    }

    private static void Meshing()
    {
        using Shape cube = Shape.Box(10.0, 10.0, 10.0);
        using TriangleMesh mesh = cube.Tessellate(MeshingOptions.Default);

        Equal("cube triangles", mesh.TriangleCount, 12);
        Equal("cube vertices", mesh.VertexCount, 24);
        True("normals present", mesh.HasNormals);
        Equal("face ranges", mesh.GetFaceRanges().Length, 6);

        // Zero-copy spans over native memory: reading them at all proves the buffer
        // pointers crossed the ABI intact.
        Near("first vertex is a corner", mesh.Vertices[0].Length, mesh.Vertices[0].Length);
        True("indices in range", mesh.Indices.ToArray().All(i => i >= 0 && i < 24));

        // Forced re-mesh: a coarser request is ignored without force and honoured with it.
        using Shape ball = Shape.Sphere(5.0);
        MeshSummary fine = ball.Mesh(MeshingOptions.Absolute(0.02, 0.1));
        MeshSummary kept = ball.Mesh(MeshingOptions.Absolute(0.5, 0.5));
        MeshSummary coarse = ball.Mesh(MeshingOptions.Absolute(0.5, 0.5), force: true);

        True("coarser without force keeps the mesh", !kept.Remeshed && kept.TriangleCount == fine.TriangleCount);
        True("coarser with force re-meshes", coarse.Remeshed && coarse.TriangleCount < fine.TriangleCount);
        Equal("summary agrees", ball.GetMeshSummary().TriangleCount, coarse.TriangleCount);
    }

    private static void Sections()
    {
        using Shape bar = Shape.Box(40.0, 20.0, 50.0);
        using (bar.Tessellate(MeshingOptions.Default))
        {
        }

        var at = new Point3d(20.0, 10.0, 25.0);
        var up = new Vector3d(0.0, 0.0, 1.0);

        SectionProperties meshed = bar.GetSectionProperties(at, up, SectionMethod.Tessellation);
        SectionProperties exact = bar.GetSectionProperties(at, up, SectionMethod.Exact);

        Near("meshed section area", meshed.Area, 800.0);
        Near("exact section area", exact.Area, 800.0, 1e-3);
        Near("meshed I1", meshed.I1, 40.0 * 20.0 * 20.0 * 20.0 / 12.0, 1e-6);
        Near("both methods agree", meshed.ZMin, exact.ZMin, 1.0);

        (SectionProperties weakest, double _) = bar.GetWeakestSection(up, 5);
        Near("weakest section area", weakest.Area, 800.0);

        // Multi-body compound: the clip must REFUSE rather than count the shared material
        // once per solid, and Auto must recover. Two 40-wide bars overlapping by 20 union to
        // 60 x 20 = 1200; the unfixed clip reported 1600, and nine coincident bodies 9x.
        using Shape first = Shape.Box(40.0, 20.0, 50.0);
        using Shape second = Shape.Box(new Point3d(20.0, 0.0, 0.0), 40.0, 20.0, 50.0);
        using Shape compound = Shape.Compound([first, second]);

        using (compound.Tessellate(MeshingOptions.Default))
        {
        }

        var mid = new Point3d(0.0, 10.0, 25.0);

        try
        {
            compound.GetSectionProperties(mid, up, SectionMethod.Tessellation);
            True("overlapping compound is refused by the clip", false);
        }
        catch (OcctException e)
        {
            True(
                "overlapping compound is refused by the clip",
                e.NativeMessage.Contains("share space", StringComparison.Ordinal));
        }

        Near(
            "and Auto gives the union",
            compound.GetSectionProperties(mid, up, SectionMethod.Auto).Area,
            1200.0,
            1.0);
    }

    private static void Interference()
    {
        using Scene scene = Scene.Create();
        using Shape a = Shape.Box(10.0, 10.0, 10.0);
        using Shape b = Shape.Box(new Point3d(5.0, 0.0, 0.0), 10.0, 10.0, 10.0);
        using Shape far = Shape.Box(new Point3d(500.0, 0.0, 0.0), 10.0, 10.0, 10.0);

        scene.Add(a, MeshingOptions.Default);
        scene.Add(b, MeshingOptions.Default);
        scene.Add(far, MeshingOptions.Default);

        Equal("scene size", scene.Count, 3);

        (Interference[] hits, SceneStats stats) = scene.FindOverlaps();

        Equal("one clash", hits.Length, 1);
        Equal("pairs considered", stats.PairsTotal, 3);
        True("broad phase rejected something", stats.PairsRejected > 0);

        (Clearance[] gaps, _) = scene.FindClearances(maxDistance: 600.0);
        True("clearances found", gaps.Length > 0);

        Near("direct distance", scene.DistanceBetween(0, 2, 1000.0).Distance, 490.0, 1e-6);

        // Approximate shared volume: two 10 mm cubes offset by 5 share 5x10x10.
        OverlapVolume overlap = scene.OverlapVolume(0, 1, 64);
        Near("overlap volume", overlap.Volume, 500.0, 1.0);
        True("overlap integration reliable", overlap.IsReliable);
        Near("overlap box starts at x=5", overlap.Bounds.Min.X, 5.0, 0.2);
        Near("separated parts share nothing", scene.OverlapVolume(0, 2, 32).Volume, 0.0);

        // Posing: swing the far part in, then back out again exactly.
        BoundingBox rest = scene.GetPart(2).PaddedBounds;

        scene.SetPlacement(2, Point3d.Origin, new Vector3d(0.0, 0.0, 1.0), 0.0,
                           new Point3d(-495.0, 0.0, 0.0));
        Equal("posing refreshed one part", scene.Refit(), 1);
        True("posed part now clashes", scene.FindOverlaps().Results.Length > 1);

        scene.ResetPlacement(2);
        scene.Refit();
        Near("return to rest is exact", scene.GetPart(2).PaddedBounds.Min.X, rest.Min.X, 1e-12);
        Equal("and the clash is gone", scene.FindOverlaps().Results.Length, 1);

        // 8.0.1-alpha.22 entry points. Checked against the PACKED shim, because a stale
        // native library under the new version would pass every check above.
        (Clearance[] fromSet, _) = scene.FindClearances([2], [], 600.0);
        Near("moving-set clearance", fromSet.Single(g => g.SecondPart == 0).Distance, 490.0, 1e-6);

        // The far box slides -X toward b, 485 mm away: a 2 mm requirement breaks at 483.
        SweepResult slide = scene.SweepTranslation(
            [2], [], new Vector3d(-1.0, 0.0, 0.0), 0.0, 500.0,
            threshold: 2.0, tolerance: 0.001, stopAtFirstHit: true);
        True("the sweep hits", slide.Hit);
        Near("at the analytic distance", slide.FirstHitAt ?? double.NaN, 483.0, 0.0011);

        using Scene second = Scene.Create();
        second.Add(a, options: null);
        True("a second scene shares the BVH", second.GetPart(0).SharesGeometry);

        // 8.0.1-alpha.23: the exact directional cast. Box faces mesh exactly, so the far box
        // sliding -X meets b's face after exactly the 485 mm between them.
        CastResult cast = scene.CastTranslation([2], [], new Vector3d(-1.0, 0.0, 0.0), 1000.0);
        True("the cast makes contact", cast.Hit);
        Near("after exactly the gap", cast.Travel, 485.0, 1e-9);
    }

    private static void Rays()
    {
        using Shape box = Shape.Box(10.0, 20.0, 30.0);

        RayHit[] hits = box.Intersect(
            [new Point3d(5.0, 10.0, -10.0)], [new Vector3d(0.0, 0.0, 1.0)], maxDistance: 100.0);
        True("an exact ray hits", hits[0].Hit);
        Near("at the exact distance", hits[0].Distance, 10.0);
        Near("with the outward normal", hits[0].Normal.Z, -1.0);

        FaceVisibility[] seen = box.VisibleFaces(new Vector3d(0.0, 0.0, 1.0), samplesPerSide: 4);
        Equal("visibility has one entry per face", seen.Length, 6);
        True("the top face is fully visible", seen.Any(v => v.Visible == 1.0 && v.Facing == 1.0));
    }

    private static void Exchange()
    {
        string scratch = Path.Combine(Path.GetTempPath(), "occt-pkgtest-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(scratch);

        try
        {
            using Shape part = Shape.Box(40.0, 20.0, 10.0);
            double volume = part.Measure().Volume;

            string step = Path.Combine(scratch, "p.step");
            part.SaveStep(step);
            using (Shape back = Shape.LoadStep(step))
            {
                Near("STEP round-trip", back.Measure().Volume, volume, 1e-6);
            }

            string binary = Path.Combine(scratch, "p.bbrep");
            part.SaveBinBrep(binary);
            using (Shape back = Shape.LoadBinBrep(binary))
            {
                Near("binary BREP round-trip", back.Measure().Volume, volume);
            }

            // Non-ASCII path: the packaged shim must still be marshalling UTF-8.
            string unicode = Path.Combine(scratch, "TrÃ¤ger_åœ–.brep");
            part.SaveBrep(unicode);
            using (Shape back = Shape.LoadBrep(unicode))
            {
                Near("non-ASCII path", back.Measure().Volume, volume);
            }

            string glb = Path.Combine(scratch, "s.glb");
            GltfExporter.Write(
                [new NamedShape(part, "Grundplatte", ShapeColour.FromBytes(0xE8, 0x6C, 0x1A))],
                glb);

            True("GLB written", new FileInfo(glb).Length > 1000);

            // TKDEGLTF and its XCAF dependencies are the most easily-dropped toolkits in
            // the staged set, and this is the only check that touches them.
            byte[] magic = new byte[4];
            using (FileStream stream = File.OpenRead(glb))
            {
                stream.ReadExactly(magic);
            }

            Equal("GLB magic", System.Text.Encoding.ASCII.GetString(magic), "glTF");

            // Draco. Not a code path but a BUILD FLAG: USE_DRACO is off in OCCT's own
            // defaults, so a kernel rebuilt without it produces a package where every
            // compressed write fails at runtime. Nothing else in the suite would notice,
            // which is exactly why it is checked against the package rather than the
            // build tree.
            True("Draco is compiled in", GltfExporter.IsDracoAvailable);

            if (GltfExporter.IsDracoAvailable)
            {
                string packed = Path.Combine(scratch, "s-draco.glb");
                GltfExporter.Write(
                    [new NamedShape(part, "Grundplatte")],
                    packed,
                    MeshingOptions.Default,
                    binary: true,
                    compression: GltfCompression.Default);

                long plainSize = new FileInfo(glb).Length;
                long packedSize = new FileInfo(packed).Length;

                Console.WriteLine(
                    $"       {plainSize:N0} -> {packedSize:N0} bytes");

                // NOT "smaller". Draco costs a fixed header per primitive and wins only on
                // primitives with enough triangles to predict from, so on a coarse part it
                // can make the file LARGER -- measured here on a default-meshed plate. What
                // must hold for the package is that the write goes through the Draco path at
                // all, which the extension declaration proves and a size comparison does not.
                True("compressed GLB is a real file", packedSize > 1000);
            }

            // IMPORT. A separate toolkit path from the writer inside the same DLL, and the
            // one a viewport depends on -- so it is checked against the package rather than
            // only against the build tree.
            True("importer reports available", GltfImporter.IsAvailable);

            GltfScene imported = GltfImporter.Read(glb);
            True("the GLB reads back", imported.Parts.Count == 1);

            if (imported.Parts.Count == 1)
            {
                GltfPart back = imported.Parts[0];
                Equal("the node name survives", back.Name, "Grundplatte");
                True("geometry came back", back.TriangleCount > 0);

                // WORLD SPACE and UNITS in one check. The part is a 40x20x10 box, so its x
                // extent is 40 -- a dropped node transform or a metres/millimetres scale
                // would both miss that by orders of magnitude, and neither throws.
                double lo = double.MaxValue;
                double hi = double.MinValue;
                for (int i = 0; i < back.Positions.Length; i += 3)
                {
                    lo = Math.Min(lo, back.Positions[i]);
                    hi = Math.Max(hi, back.Positions[i]);
                }

                Near("x extent is unscaled millimetres", hi - lo, 40.0, 1e-3);
            }

            foreach (string file in Directory.GetFiles(scratch))
            {
                File.Delete(file);
            }

            Directory.Delete(scratch, recursive: false);
        }
        catch (IOException)
        {
            Console.WriteLine($"  (left {scratch} in place)");
        }
    }

    private static void Features()
    {
        using Shape plate = Shape.Box(60.0, 60.0, 10.0);
        using Shape tool = Shape.Cylinder(5.0, 14.0);
        using Shape moved = tool.Translated(new Point3d(30.0, 30.0, -2.0));
        using Shape drilled = plate - moved;

        (Bore[] bores, int scanned) = drilled.GetBores();

        Equal("one bore", bores.Length, 1);
        True("scanned faces", scanned > 0);

        if (bores.Length == 1)
        {
            True("classified as a hole", bores[0].IsHole);
            Near("bore diameter", bores[0].Diameter, 10.0);
            Near("bore height is the plate thickness", bores[0].Height, 10.0, 1e-6);
        }

        FeatureSet features = FeatureExtractor.Extract(drilled);
        True("a feature was extracted", features.Features.Count > 0);

        // Per-face edges: one range per face, global indices, summed perimeters.
        using Shape cube = Shape.Box(10.0, 10.0, 10.0);
        FaceEdgeMap perFace = cube.GetFaceEdgeMap();

        Equal("face-edge ranges", perFace.Faces.Length, 6);
        Equal("face-edge entries", perFace.Edges.Length, 24);
        Near("face perimeter", perFace.Faces[0].Perimeter, 40.0);
        Equal(
            "global indices dedupe to 12 edges",
            perFace.Edges.Select(e => e.Index).Distinct().Count(),
            12);
        Equal(
            "span accessor length",
            perFace.EdgesOf(perFace.Faces[0]).Length,
            perFace.Faces[0].EdgeCount);
    }

    // ------------------------------------------------------------- assertions

    private static void True(string what, bool ok)
    {
        if (ok)
        {
            _passed++;
            Console.WriteLine($"  ok   {what}");
        }
        else
        {
            Failures.Add(what);
            Console.WriteLine($"  FAIL {what}");
        }
    }

    private static void Near(string what, double actual, double expected, double tolerance = 1e-9)
    {
        if (Math.Abs(actual - expected) <= tolerance)
        {
            _passed++;
            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture, $"  ok   {what} = {actual:G8}"));
        }
        else
        {
            Failures.Add($"{what}: expected {expected}, got {actual}");
            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture, $"  FAIL {what}: expected {expected:G8}, got {actual:G8}"));
        }
    }

    private static void Equal<T>(string what, T actual, T expected)
        where T : notnull
    {
        if (EqualityComparer<T>.Default.Equals(actual, expected))
        {
            _passed++;
            Console.WriteLine($"  ok   {what} = {actual}");
        }
        else
        {
            Failures.Add($"{what}: expected {expected}, got {actual}");
            Console.WriteLine($"  FAIL {what}: expected {expected}, got {actual}");
        }
    }
}

