using System.Diagnostics;
using System.Globalization;

namespace MechFaber.CadKernel.OCCT.Smoke;

/// <summary>
/// Scaling studies. Answers what a single-point benchmark cannot: how each cost grows with
/// part count and with triangle count, so a measurement taken on one assembly can be
/// extrapolated to another instead of guessed at.
/// </summary>
internal static class Performance
{
    internal static void Run()
    {
        Console.WriteLine($"geombench --perf   OCCT {Occt.KernelVersionString}");
        Console.WriteLine($"   {Environment.ProcessorCount} logical processors");
        Console.WriteLine(new string('═', 78));

        OcctRuntime.Initialize();

        PartCountScaling();
        SweepCost();
        MotionCost();
        CastsAndRays();
        TriangleCountScaling();
        SectionScaling();
        FaceEdgeMapScaling();
        OptimalBoundsScaling();
        MixedBatchSections();
        ExchangeFormats();
        ThreadingShape();
    }

    /// <summary>The scene sections only: <c>geombench --perf-scene</c>.</summary>
    internal static void RunScene()
    {
        Console.WriteLine($"geombench --perf-scene   OCCT {Occt.KernelVersionString}");
        Console.WriteLine($"   {Environment.ProcessorCount} logical processors");
        Console.WriteLine(new string('═', 78));

        OcctRuntime.Initialize();

        PartCountScaling();
        SweepCost();
        MotionCost();
        CastsAndRays();
    }

    // ------------------------------------------------- P1 scaling with parts

    private static void PartCountScaling()
    {
        Heading("P1. Interference vs PART count (fixed mesh, ~520 triangles/part)");

        Console.WriteLine("      N    pairs   tested   rejected    build ms   overlap ms   clear ms   us/pair");
        Console.WriteLine("   " + new string('-', 84));

        foreach (int n in new[] { 4, 8, 16, 32, 64, 128 })
        {
            var parts = new List<Shape>(n);

            try
            {
                for (int i = 0; i < n; i++)
                {
                    parts.Add(GridPart(i, pitch: 90.0, plate: 100.0));
                }

                foreach (Shape part in parts)
                {
                    using (part.Tessellate(MeshingOptions.Default))
                    {
                    }
                }

                var clock = Stopwatch.StartNew();
                using Scene scene = Scene.Create();
                scene.AddRange(parts, options: null);
                double build = clock.Elapsed.TotalMilliseconds;

                clock.Restart();
                (Interference[] hits, SceneStats stats) = scene.FindOverlaps();
                double overlap = clock.Elapsed.TotalMilliseconds;

                clock.Restart();
                scene.FindClearances(maxDistance: 25.0);
                double clear = clock.Elapsed.TotalMilliseconds;

                double perPair = stats.PairsTotal > 0 ? overlap * 1000.0 / stats.PairsTotal : 0.0;

                Console.WriteLine(string.Create(
                    CultureInfo.InvariantCulture,
                    $"   {n,4}   {stats.PairsTotal,6}   {stats.PairsTested,6}   {stats.PairsRejected,8}   {build,9:F2}   {overlap,10:F2}   {clear,8:F2}   {perPair,7:F2}"));

                _ = hits;
            }
            finally
            {
                foreach (Shape part in parts)
                {
                    part.Dispose();
                }
            }
        }

        Console.WriteLine();
        Console.WriteLine("   Pairs grow quadratically; the broad phase keeps TESTED pairs linear in N");
        Console.WriteLine("   for a laid-out assembly, so us/pair falls as N rises. BVH construction");
        Console.WriteLine("   is per PART, not per pair -- that is the whole change.");
    }

    // ------------------------------------------------- P1b swept-range cost

    /// <summary>
    /// What a swept-range clearance check costs: poses per second, against the number of
    /// parts each pose moves.
    /// </summary>
    private static void SweepCost()
    {
        Heading("P1b. Swept range: 33 parts, poses of an N-part subtree");

        Console.WriteLine("   moved   refit ms   overlap ms   total/pose   poses/s   30-deg sweep");
        Console.WriteLine("   " + new string('-', 74));

        var parts = new List<Shape>(33);

        try
        {
            for (int i = 0; i < 33; i++)
            {
                parts.Add(GridPart(i, pitch: 90.0, plate: 100.0));
            }

            foreach (Shape part in parts)
            {
                using (part.Tessellate(MeshingOptions.Default))
                {
                }
            }

            using Scene scene = Scene.Create();
            scene.AddRange(parts, options: null);

            // A revolute at the origin, posed through its range. The subtree size is what
            // varies: a joint near the base moves everything downstream of it, one near the
            // wrist moves almost nothing.
            foreach (int moved in new[] { 1, 2, 4, 8, 16, 33 })
            {
                // Warm the caches with one pose before timing.
                Pose(scene, moved, 0.1);
                scene.Refit();

                var clock = Stopwatch.StartNew();
                int rebuilt = 0;
                const int poses = 7;   // 0..90 in 15-degree steps

                double refitMs = 0.0;
                double overlapMs = 0.0;

                for (int step = 0; step < poses; step++)
                {
                    double angle = step * Math.PI / 12.0;

                    Pose(scene, moved, angle);

                    var inner = Stopwatch.StartNew();
                    rebuilt += scene.Refit();
                    refitMs += inner.Elapsed.TotalMilliseconds;

                    inner.Restart();
                    scene.FindOverlaps();
                    overlapMs += inner.Elapsed.TotalMilliseconds;
                }

                clock.Stop();

                double perPose = clock.Elapsed.TotalMilliseconds / poses;

                // A real sweep: every revolute through its range at 30-degree steps. Take
                // 8 joints x 7 poses as a representative budget.
                double sweep = perPose * 8 * 7;

                Console.WriteLine(string.Create(
                    CultureInfo.InvariantCulture,
                    $"   {moved,5}   {refitMs / poses,8:F2}   {overlapMs / poses,10:F2}   {perPose,10:F2}   {1000.0 / Math.Max(perPose, 1e-9),7:F0}   {sweep,10:F0} ms"));

                _ = rebuilt;
                for (int i = 0; i < moved; i++)
                {
                    scene.ResetPlacement(i);
                }

                scene.Refit();
            }

            Console.WriteLine();
            Console.WriteLine("   Refit rebuilds nothing: a pose is a rigid transform applied during");
            Console.WriteLine("   traversal, so the refit column is a matrix product and at most 32 box");
            Console.WriteLine("   transforms per moved part, whatever the triangle count. Before");
            Console.WriteLine("   8.0.1-alpha.22 it was a BVH build, ~0.12 us per triangle per moved part.");
            Console.WriteLine();

            ScenePart sample = scene.GetPart(0);
            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   These parts are {sample.TriangleCount} triangles each; P1c repeats this on"));
            Console.WriteLine("   curved parts at a realistic deflection.");
        }
        finally
        {
            foreach (Shape part in parts)
            {
                part.Dispose();
            }
        }
    }

    // ------------------------------------------- P1c motion without rebuilds

    /// <summary>
    /// The costs an assembly motion gate actually pays: a pose, a pose on several scenes at
    /// once, a second scene of the same parts, a moving-set clearance, and a swept range.
    /// Runs against an older native build too -- the calls that build lacks are skipped --
    /// so the columns can be compared before and after.
    /// </summary>
    private static void MotionCost()
    {
        Heading("P1c. Motion: poses, shared scenes, set clearance, native sweep (33 curved parts)");

        var up = new Vector3d(0.0, 0.0, 1.0);
        var parts = new List<Shape>(33);

        try
        {
            // 70 mm pitch on radius-30 bodies: 10 mm gaps between neighbours, so a clearance
            // query has real work and a swung part really collides.
            for (int i = 0; i < 33; i++)
            {
                parts.Add(CurvedPart(i, pitch: 70.0));
            }

            foreach (Shape part in parts)
            {
                using (part.Tessellate(MeshingOptions.Absolute(0.05, 0.1)))
                {
                }
            }

            var clock = Stopwatch.StartNew();
            using Scene scene = Scene.Create();
            scene.AddRange(parts, options: null);
            double firstAdd = clock.Elapsed.TotalMilliseconds;

            clock.Restart();
            using Scene again = Scene.Create();
            again.AddRange(parts, options: null);
            double secondAdd = clock.Elapsed.TotalMilliseconds;

            int triangles = scene.GetPart(0).TriangleCount;

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   {triangles} triangles/part, {triangles * 33} in the scene"));
            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   add 33 parts: first scene {firstAdd,8:F1} ms   second scene {secondAdd,8:F1} ms"));

            // THE GATE: an 8-part subtree posed about a revolute, refit, repeatedly.
            const int moved = 8;
            const int poses = 340;

            clock.Restart();
            for (int p = 0; p < poses; p++)
            {
                double angle = (p % 90) * Math.PI / 180.0;
                for (int i = 0; i < moved; i++)
                {
                    scene.SetPlacement(i, Point3d.Origin, up, angle);
                }

                scene.Refit();
            }

            double perPose = clock.Elapsed.TotalMilliseconds / poses;

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   pose {moved} parts + refit: {perPose * 1000.0,10:F1} us/pose   {perPose * 1000.0 / moved,8:F1} us/part"));

            // Several scenes posed on several threads. If anything serialises, the per-call
            // time rises with the thread count instead of staying flat.
            int threads = Math.Min(8, Environment.ProcessorCount);
            var scenes = new Scene[threads];

            try
            {
                for (int t = 0; t < threads; t++)
                {
                    scenes[t] = Scene.Create();
                    scenes[t].AddRange(parts, options: null);
                }

                double single = TimePoses(scenes[0], moved, poses, up);

                var perThread = new double[threads];
                Parallel.For(0, threads, new ParallelOptions { MaxDegreeOfParallelism = threads }, t =>
                {
                    perThread[t] = TimePoses(scenes[t], moved, poses, up);
                });

                Console.WriteLine(string.Create(
                    CultureInfo.InvariantCulture,
                    $"   posing on {threads} threads: {perThread.Average() * 1000.0,8:F1} us/pose vs {single * 1000.0,8:F1} single ({perThread.Average() / single,4:F2}x)"));
            }
            finally
            {
                foreach (Scene s in scenes)
                {
                    s?.Dispose();
                }
            }

            foreach (int i in Enumerable.Range(0, moved))
            {
                scene.ResetPlacement(i);
            }

            // Moving set against stationary set, per pose.
            int[] moving = Enumerable.Range(0, moved).ToArray();
            int[] stationary = Enumerable.Range(moved, 33 - moved).ToArray();
            const int clearancePoses = 30;

            clock.Restart();
            double loopMin = double.PositiveInfinity;
            for (int p = 0; p < clearancePoses; p++)
            {
                Pose(scene, moved, p * Math.PI / 180.0);
                foreach (int m in moving)
                {
                    foreach (int s in stationary)
                    {
                        loopMin = Math.Min(loopMin, scene.DistanceBetween(m, s, maxDistance: 20.0).Distance);
                    }
                }
            }

            double loopMs = clock.Elapsed.TotalMilliseconds / clearancePoses;

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   {moving.Length}x{stationary.Length} clearance by DistanceBetween loop: {loopMs,8:F2} ms/pose"));

            try
            {
                clock.Restart();
                double setMin = double.PositiveInfinity;
                for (int p = 0; p < clearancePoses; p++)
                {
                    Pose(scene, moved, p * Math.PI / 180.0);
                    (Clearance[] gaps, _) = scene.FindClearances(moving, stationary, 20.0);
                    foreach (Clearance g in gaps)
                    {
                        setMin = Math.Min(setMin, g.Distance);
                    }
                }

                double setMs = clock.Elapsed.TotalMilliseconds / clearancePoses;

                Console.WriteLine(string.Create(
                    CultureInfo.InvariantCulture,
                    $"   {moving.Length}x{stationary.Length} clearance in one call:          {setMs,8:F2} ms/pose  ({loopMs / setMs,5:F1}x, min {setMin:F4} vs {loopMin:F4})"));
            }
            catch (EntryPointNotFoundException)
            {
                Console.WriteLine("   (set clearance not in this native build)");
            }

            foreach (int i in Enumerable.Range(0, moved))
            {
                scene.ResetPlacement(i);
            }

            // A swept range. Part 1 swings about part 0's axis through 180 degrees and meets
            // part 8 at 90. The pose loop is how the sweep was done: 1-degree steps, each a
            // pose and a DistanceBetween per stationary part.
            const double threshold = 2.0;
            int[] swinging = [1];

            clock.Restart();
            double sampledMin = double.PositiveInfinity;
            double sampledHit = double.NaN;
            for (int step = 0; step <= 180; step++)
            {
                double angle = step * Math.PI / 180.0;
                scene.SetPlacement(1, Point3d.Origin, up, angle);

                for (int s = 0; s < 33; s++)
                {
                    if (s == 1)
                    {
                        continue;
                    }

                    double d = scene.DistanceBetween(1, s, maxDistance: 1.0e6).Distance;
                    sampledMin = Math.Min(sampledMin, d);

                    if (d <= threshold && double.IsNaN(sampledHit))
                    {
                        sampledHit = angle;
                    }
                }
            }

            double sampledMs = clock.Elapsed.TotalMilliseconds;
            scene.ResetPlacement(1);

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   sweep by 1-degree pose loop:  {sampledMs,9:F1} ms   181 poses   first hit {sampledHit * 180.0 / Math.PI,7:F3} deg   min {sampledMin:F4}"));

            try
            {
                clock.Restart();
                SweepResult sweep = scene.SweepRotation(
                    swinging, [], Point3d.Origin, up, 0.0, Math.PI, threshold, tolerance: 0.01);
                double sweepMs = clock.Elapsed.TotalMilliseconds;

                Console.WriteLine(string.Create(
                    CultureInfo.InvariantCulture,
                    $"   native sweep:                 {sweepMs,9:F1} ms   {sweep.Steps,3} poses   first hit {(sweep.FirstHitAt ?? double.NaN) * 180.0 / Math.PI,7:F3} deg   min {sweep.MinDistance:F4}  ({sampledMs / sweepMs:F0}x)"));

                clock.Restart();
                SweepResult stopped = scene.SweepRotation(
                    swinging, [], Point3d.Origin, up, 0.0, Math.PI, threshold, tolerance: 0.01, stopAtFirstHit: true);
                double stoppedMs = clock.Elapsed.TotalMilliseconds;

                Console.WriteLine(string.Create(
                    CultureInfo.InvariantCulture,
                    $"   native sweep, stop at hit:    {stoppedMs,9:F1} ms   {stopped.Steps,3} poses"));

                clock.Restart();
                SweepResult refined = scene.SweepRotation(
                    swinging, [], Point3d.Origin, up, 0.0, Math.PI / 3.0, threshold, tolerance: 0.01, refineMinimum: true);
                double refinedMs = clock.Elapsed.TotalMilliseconds;

                Console.WriteLine(string.Create(
                    CultureInfo.InvariantCulture,
                    $"   native sweep 0-60, refined:   {refinedMs,9:F1} ms   {refined.Steps,3} poses   min in [{refined.MinDistanceLowerBound:F4}, {refined.MinDistance:F4}]"));
            }
            catch (EntryPointNotFoundException)
            {
                Console.WriteLine("   (native sweep not in this build)");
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

    // --------------------------------------- P1d casts, rays and visibility

    /// <summary>
    /// What the exact queries cost: a directional cast against the stepping sweep it
    /// replaces for translations, a batch of B-rep rays, and per-face visibility.
    /// </summary>
    private static void CastsAndRays()
    {
        Heading("P1d. Directional cast, exact rays, per-face visibility");

        var parts = new List<Shape>(33);

        try
        {
            for (int i = 0; i < 33; i++)
            {
                parts.Add(CurvedPart(i, pitch: 70.0));
            }

            foreach (Shape part in parts)
            {
                part.Mesh(MeshingOptions.Absolute(0.05, 0.1));
            }

            using Scene scene = Scene.Create();
            scene.AddRange(parts, options: null);

            // Part 1 slides -X into part 0, 10 mm away: one closing contact at the end of a
            // straight run past its other neighbours.
            var left = new Vector3d(-1.0, 0.0, 0.0);

            var clock = Stopwatch.StartNew();
            CastResult cast = scene.CastTranslation([1], [], left, 200.0);
            double castMs = clock.Elapsed.TotalMilliseconds;

            clock.Restart();
            SweepResult stepped = scene.SweepTranslation(
                [1], [], left, 0.0, 200.0, threshold: 0.0, tolerance: 0.01, stopAtFirstHit: true);
            double stepMs = clock.Elapsed.TotalMilliseconds;

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   cast:            {castMs,8:F2} ms   travel {cast.Travel:F4}   {cast.PairsTested} pairs   {cast.Feature}"));
            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   stepping sweep:  {stepMs,8:F2} ms   first hit {stepped.FirstHitAt ?? double.NaN:F4}   {stepped.Steps} poses"));

            // Exact rays: a 100 x 100 grid dropped onto one curved part.
            Shape target = parts[0];
            const int side = 100;
            var origins = new Point3d[side * side];
            var directions = new Vector3d[side * side];

            for (int i = 0; i < side; i++)
            {
                for (int j = 0; j < side; j++)
                {
                    origins[(i * side) + j] = new Point3d(-35.0 + (70.0 * i / side), -35.0 + (70.0 * j / side), 80.0);
                    directions[(i * side) + j] = new Vector3d(0.0, 0.0, -1.0);
                }
            }

            clock.Restart();
            RayHit[] hits = target.Intersect(origins, directions, 200.0);
            double rayMs = clock.Elapsed.TotalMilliseconds;

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   {origins.Length} exact rays: {rayMs,8:F1} ms   {origins.Length / (rayMs / 1000.0),9:F0} rays/s   {hits.Count(h => h.Hit)} hits   ({target.Count(ShapeType.Face)} faces)"));

            using Shape heavy = HeavyPart();
            int faceCount = heavy.Count(ShapeType.Face);

            clock.Restart();
            FaceVisibility[] allCores = heavy.VisibleFaces(new Vector3d(0.0, 0.0, 1.0), samplesPerSide: 12);
            double visibleMs = clock.Elapsed.TotalMilliseconds;

            clock.Restart();
            heavy.VisibleFaces(new Vector3d(0.0, 0.0, 1.0), samplesPerSide: 12, maxThreads: 1);
            double serialMs = clock.Elapsed.TotalMilliseconds;

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   visibility, {faceCount} faces x 144 samples: {visibleMs,8:F1} ms all cores, {serialMs,8:F1} ms one thread   ({allCores.Count(v => v.Visible == 0.0)} hidden)"));
        }
        finally
        {
            foreach (Shape part in parts)
            {
                part.Dispose();
            }
        }
    }

    private static double TimePoses(Scene scene, int moved, int poses, Vector3d up)
    {
        var clock = Stopwatch.StartNew();

        for (int p = 0; p < poses; p++)
        {
            double angle = (p % 90) * Math.PI / 180.0;
            for (int i = 0; i < moved; i++)
            {
                scene.SetPlacement(i, Point3d.Origin, up, angle);
            }

            scene.Refit();
        }

        return clock.Elapsed.TotalMilliseconds / poses;
    }

    private static void Pose(Scene scene, int count, double radians)
    {
        for (int i = 0; i < count; i++)
        {
            scene.SetPlacement(i, Point3d.Origin, new Vector3d(0.0, 0.0, 1.0), radians);
        }
    }

    // --------------------------------------------- P2 scaling with triangles

    private static void TriangleCountScaling()
    {
        Heading("P2. Interference vs TRIANGLE count (fixed 16 parts, curved geometry)");

        Console.WriteLine("   deflection    tris/part      total    build ms   overlap ms   clear ms");
        Console.WriteLine("   " + new string('-', 76));

        foreach (double deflection in new[] { 2.0, 1.0, 0.5, 0.2, 0.1, 0.05 })
        {
            var parts = new List<Shape>(16);

            try
            {
                int trianglesPerPart = 0;

                for (int i = 0; i < 16; i++)
                {
                    Shape part = CurvedPart(i);
                    parts.Add(part);

                    using TriangleMesh mesh =
                        part.Tessellate(MeshingOptions.Absolute(deflection, angular: 0.3));

                    if (i == 0)
                    {
                        trianglesPerPart = mesh.TriangleCount;
                    }
                }

                var clock = Stopwatch.StartNew();
                using Scene scene = Scene.Create();
                scene.AddRange(parts, options: null);
                double build = clock.Elapsed.TotalMilliseconds;

                clock.Restart();
                (_, SceneStats stats) = scene.FindOverlaps();
                double overlap = clock.Elapsed.TotalMilliseconds;

                clock.Restart();
                scene.FindClearances(maxDistance: 20.0);
                double clear = clock.Elapsed.TotalMilliseconds;

                Console.WriteLine(string.Create(
                    CultureInfo.InvariantCulture,
                    $"   {deflection,10:F3}   {trianglesPerPart,10}   {stats.Triangles,9}   {build,9:F2}   {overlap,10:F2}   {clear,8:F2}"));
            }
            finally
            {
                foreach (Shape part in parts)
                {
                    part.Dispose();
                }
            }
        }

        Console.WriteLine();
        Console.WriteLine("   This is the line to extrapolate from. BVH construction is roughly");
        Console.WriteLine("   O(T log T) and traversal far better than O(T); read the growth rate off");
        Console.WriteLine("   the table rather than assuming, then scale to your own triangle counts.");
    }

    // ----------------------------------------------------- P3 section cost

    private static void SectionScaling()
    {
        Heading("P3. Weakest section, 5 samples: meshed vs exact, vs triangle count");

        Console.WriteLine("   deflection      tris    meshed ms    exact ms    speedup   |dZ|/Z");
        Console.WriteLine("   " + new string('-', 72));

        foreach (double deflection in new[] { 2.0, 0.5, 0.1, 0.05 })
        {
            using Shape part = CurvedPart(0);

            int triangles;
            using (TriangleMesh mesh = part.Tessellate(MeshingOptions.Absolute(deflection, 0.3)))
            {
                triangles = mesh.TriangleCount;
            }

            double meshed = Median(
                () => part.GetWeakestSection(
                    new Vector3d(0.0, 0.0, 1.0), 5, SectionMethod.Tessellation),
                iterations: 7);

            double exact = Median(
                () => part.GetWeakestSection(
                    new Vector3d(0.0, 0.0, 1.0), 5, SectionMethod.Exact),
                iterations: 3);

            // At a FIXED plane, not via the weakest-section search. On a filleted body the
            // section changes fast through the fillet, so two searches landing on slightly
            // different planes produce a large difference that is positional, not a method
            // error -- reporting that as accuracy would be wrong.
            BoundingBox bounds = part.GetOptimalBoundingBox(useTriangulation: true);
            var at = new Point3d(bounds.Center.X, bounds.Center.Y, bounds.Center.Z);

            SectionProperties m = part.GetSectionProperties(
                at, new Vector3d(0.0, 0.0, 1.0), SectionMethod.Tessellation);
            SectionProperties e = part.GetSectionProperties(
                at, new Vector3d(0.0, 0.0, 1.0), SectionMethod.Exact);

            double deviation = e.ZMin != 0.0 ? Math.Abs(m.ZMin - e.ZMin) / e.ZMin : 0.0;

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   {deflection,10:F3}   {triangles,7}   {meshed,10:F3}   {exact,9:F2}   {exact / Math.Max(meshed, 1e-9),8:F0}x   {deviation,7:E1}"));
        }

        Console.WriteLine();
        Console.WriteLine("   The meshed path is O(T) per plane and the exact path is a constant");
        Console.WriteLine("   boolean per plane, so the speedup SHRINKS as the mesh gets finer while");
        Console.WriteLine("   accuracy improves. The last column is that trade, measured at a FIXED");
        Console.WriteLine("   plane so it is a method comparison and not a positional one.");
    }

    // ------------------------------------------------- P3b per-face edges

    /// <summary>
    /// One bulk call against a per-face loop, across face counts.
    /// </summary>
    /// <remarks>
    /// Worth measuring rather than assuming. The bulk call was added to collapse "two
    /// crossings per face" into one, but a source-generated <c>LibraryImport</c> crossing is
    /// only a few nanoseconds — so the crossing count may not be what dominates, and on a
    /// small part the bulk call can lose because it walks the edge topology twice (once for
    /// the global index map, once per face).
    /// </remarks>
    private static void FaceEdgeMapScaling()
    {
        Heading("P3b. Per-face edges: one bulk call vs a per-face loop");

        Console.WriteLine("   faces    edges     bulk ms    per-face ms     ratio");
        Console.WriteLine("   " + new string('-', 58));

        foreach (int bores in new[] { 1, 4, 12, 32, 64 })
        {
            using Shape part = BoredPlate(bores);

            int faces = part.Count(ShapeType.Face);
            FaceEdgeMap map = part.GetFaceEdgeMap();

            double bulk = Median(() => part.GetFaceEdgeMap(), 7);

            double loop = Median(
                () =>
                {
                    Shape[] subs = part.GetSubShapes(ShapeType.Face);
                    try
                    {
                        foreach (Shape face in subs)
                        {
                            face.GetEdgeMap();
                        }
                    }
                    finally
                    {
                        foreach (Shape face in subs)
                        {
                            face.Dispose();
                        }
                    }
                },
                5);

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   {faces,5}   {map.Edges.Length,6}   {bulk,9:F3}   {loop,12:F3}   {loop / Math.Max(bulk, 1e-9),8:F2}x"));
        }

        Console.WriteLine();
        Console.WriteLine("   MEASURED CONCLUSION: the bulk call is SLOWER, ~0.7x, and flat across");
        Console.WriteLine("   7 to 72 faces. It is not a performance win and should not be sold as one.");
        Console.WriteLine();
        Console.WriteLine("   The premise was that 167 ABI crossings cost something. They do not -- a");
        Console.WriteLine("   source-generated LibraryImport crossing is nanoseconds. Meanwhile the");
        Console.WriteLine("   bulk call builds one EXTRA global edge map and does a hash lookup per");
        Console.WriteLine("   face-edge entry to resolve the global index, and that outweighs the");
        Console.WriteLine("   saving from computing each edge's arc length once instead of once per");
        Console.WriteLine("   owning face. Caching the lengths moved it from 0.55x to 0.70x and no");
        Console.WriteLine("   further.");
        Console.WriteLine();
        Console.WriteLine("   So take GetFaceEdgeMap for what it actually gives: ONE call, per-face");
        Console.WriteLine("   perimeters already summed, and a GLOBAL edge index so a shared edge is");
        Console.WriteLine("   identifiable across the two faces that own it. If you do not need the");
        Console.WriteLine("   join, the per-face loop is the faster code.");
    }

    /// <summary>A plate with <paramref name="bores"/> holes, so face count scales.</summary>
    private static Shape BoredPlate(int bores)
    {
        Shape result = Shape.Box(400.0, 400.0, 12.0);

        try
        {
            for (int i = 0; i < bores; i++)
            {
                double angle = 2.0 * Math.PI * i / Math.Max(bores, 1);
                double radius = 60.0 + (110.0 * (i % 3) / 3.0);

                using Shape tool = Shape.Cylinder(6.0, 20.0);
                using Shape moved = tool.Translated(new Point3d(
                    200.0 + (radius * Math.Cos(angle)),
                    200.0 + (radius * Math.Sin(angle)),
                    -4.0));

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

    // --------------------------------------- P3d optimal bounds, culled

    /// <summary>
    /// The 78 % of an inspect: <c>AddOptimal</c> against the culled parallel search, as face
    /// count grows.
    /// </summary>
    private static void OptimalBoundsScaling()
    {
        Heading("P3d. Optimal bounding box: full solver vs culled + parallel");

        Console.WriteLine("   faces   full ms   fast ms   serial ms   speedup   solved   culled");
        Console.WriteLine("   " + new string('-', 74));

        foreach (int bores in new[] { 10, 40, 120, 300 })
        {
            using Shape part = BoredPlate(bores);

            int faces = part.Count(ShapeType.Face);

            double full = Median(() => part.GetOptimalBoundingBox(useTriangulation: false), 3);
            double fast = Median(() => part.GetOptimalBoundingBoxFast(), 5);
            double serial = Median(() => part.GetOptimalBoundingBoxFast(maxThreads: 1), 3);

            (_, BoundsSearch search) = part.GetOptimalBoundingBoxFast();

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   {faces,5}   {full,7:F2}   {fast,7:F2}   {serial,9:F2}   {full / Math.Max(fast, 1e-9),6:F1}x   {search.FacesEvaluated,6}   {search.CullRate,6:P1}"));
        }

        Console.WriteLine();
        Console.WriteLine("   Two effects, and the serial column separates them: culling alone is the");
        Console.WriteLine("   serial figure, and the rest is threading. The cull is the larger of the");
        Console.WriteLine("   two on a part with interior detail, and it is the one that does not care");
        Console.WriteLine("   how many cores are free.");
        Console.WriteLine();
        Console.WriteLine("   Bounds are bit-identical to the full solver -- see --accuracy A11, which");
        Console.WriteLine("   asserts a deviation of exactly zero on a sphere and a torus, where no");
        Console.WriteLine("   vertex lies near an extreme and the seed cannot help.");
    }

    // ------------------------------------------- P3c mixed batch, by method

    /// <summary>
    /// A batch of single-solid parts plus one multi-body part, swept by each method.
    /// </summary>
    /// <remarks>
    /// This is the decision the section method actually feeds: one awkward part in a batch
    /// should not put the whole batch on the boolean path.
    /// </remarks>
    private static void MixedBatchSections()
    {
        Heading("P3c. Weakest section over 33 parts, one of them multi-body");

        var parts = new List<Shape>(33);

        try
        {
            for (int i = 0; i < 32; i++)
            {
                parts.Add(GridPart(i, pitch: 90.0, plate: 100.0));
            }

            // The awkward one: a compound whose solids share space, which the clip refuses.
            using Shape a = Shape.Box(40.0, 20.0, 50.0);
            using Shape b = Shape.Box(new Point3d(20.0, 0.0, 0.0), 40.0, 20.0, 50.0);
            parts.Add(Shape.Compound([a, b]));

            foreach (Shape part in parts)
            {
                using (part.Tessellate(MeshingOptions.Default))
                {
                }
            }

            Console.WriteLine("   method          wall ms   ok   refused   what happened");
            Console.WriteLine("   " + new string('-', 68));

            foreach (SectionMethod method in
                     new[] { SectionMethod.Exact, SectionMethod.Tessellation, SectionMethod.Auto })
            {
                var clock = Stopwatch.StartNew();
                int ok = 0;
                int refused = 0;

                foreach (Shape part in parts)
                {
                    try
                    {
                        part.GetWeakestSection(new Vector3d(0.0, 0.0, 1.0), 5, method);
                        ok++;
                    }
                    catch (OcctException)
                    {
                        refused++;
                    }
                }

                clock.Stop();

                string note = method switch
                {
                    SectionMethod.Exact => "boolean for all 33",
                    SectionMethod.Tessellation => "clip; refuses the multi-body part",
                    _ => "clip for 32, boolean for 1",
                };

                Console.WriteLine(string.Create(
                    CultureInfo.InvariantCulture,
                    $"   {method,-14} {clock.Elapsed.TotalMilliseconds,8:F1}   {ok,2}   {refused,7}   {note}"));
            }

            Console.WriteLine();
            Console.WriteLine("   Auto is the one to use on a mixed batch: it pays the boolean only for");
            Console.WriteLine("   the shape that needs it. Tessellation alone is fastest but leaves one");
            Console.WriteLine("   part unmeasured, and Exact measures everything at ~11x the cost.");
            Console.WriteLine();
            Console.WriteLine("   Note Exact's own refused column: a compound whose solids overlap only");
            Console.WriteLine("   PARTIALLY is not valid BOPAlgo input, so the boolean declines it too.");
            Console.WriteLine("   Auto covers that by fusing the bodies first -- one fuse per shape, not");
            Console.WriteLine("   per plane -- which is why it is the only column with 33 measured.");
        }
        finally
        {
            foreach (Shape part in parts)
            {
                part.Dispose();
            }
        }
    }

    // --------------------------------------------------- P4 exchange formats

    private static void ExchangeFormats()
    {
        Heading("P4. BREP exchange: ASCII vs binary");

        string scratch = Path.Combine(
            Path.GetTempPath(), "occt-perf-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(scratch);

        try
        {
            // One part with enough geometry to make parsing measurable.
            using Shape part = HeavyPart();
            using (part.Tessellate(MeshingOptions.Absolute(0.2, 0.3)))
            {
            }

            string ascii = Path.Combine(scratch, "part.brep");
            string binary = Path.Combine(scratch, "part.bbrep");
            string binaryMesh = Path.Combine(scratch, "part-mesh.bbrep");

            double writeAscii = Median(() => part.SaveBrep(ascii), 5);
            double writeBinary = Median(() => part.SaveBinBrep(binary, withTriangles: false), 5);
            double writeBinaryMesh = Median(() => part.SaveBinBrep(binaryMesh, withTriangles: true), 5);

            double readAscii = Median(() => Shape.LoadBrep(ascii).Dispose(), 5);
            double readBinary = Median(() => Shape.LoadBinBrep(binary).Dispose(), 5);
            double readBinaryMesh = Median(() => Shape.LoadBinBrep(binaryMesh).Dispose(), 5);

            Console.WriteLine("   format                    bytes    write ms     read ms");
            Console.WriteLine("   " + new string('-', 58));

            Row("ASCII", new FileInfo(ascii).Length, writeAscii, readAscii);
            Row("binary", new FileInfo(binary).Length, writeBinary, readBinary);
            Row("binary + triangles", new FileInfo(binaryMesh).Length, writeBinaryMesh, readBinaryMesh);

            Console.WriteLine();
            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   read speedup, binary vs ASCII: {readAscii / Math.Max(readBinary, 1e-9):F2}x"));

            // Meshing the part on read, versus getting the triangles from the file.
            double meshCost = Median(
                () =>
                {
                    using Shape fresh = Shape.LoadBinBrep(binary);
                    using (fresh.Tessellate(MeshingOptions.Absolute(0.2, 0.3)))
                    {
                    }
                },
                3);

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   read + mesh:                   {meshCost:F2} ms"));
            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   read with triangles in file:   {readBinaryMesh:F2} ms   " +
                $"({meshCost / Math.Max(readBinaryMesh, 1e-9):F1}x cheaper)"));

            Console.WriteLine();
            Console.WriteLine("   Binary wins on BOTH counts here. The size win is B-spline poles: this");
            Console.WriteLine("   part is filleted, and ASCII spends ~20 characters per pole where binary");
            Console.WriteLine("   spends 8 bytes. A trivial analytic shape with round coordinates can go");
            Console.WriteLine("   slightly the other way (3,574 vs 5,802 bytes on a plain drilled plate),");
            Console.WriteLine("   so the size claim is geometry-dependent -- but real parts are filleted.");
            Console.WriteLine();
            Console.WriteLine("   Carrying the triangulation removes meshing from the reader entirely,");
            Console.WriteLine("   which is the one cost that is otherwise irreducible.");
        }
        finally
        {
            CleanUp(scratch);
        }
    }

    private static void Row(string label, long bytes, double write, double read) =>
        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"   {label,-20} {bytes,10}   {write,9:F2}   {read,9:F2}"));

    // ------------------------------------------------------ P5 threading

    private static void ThreadingShape()
    {
        Heading("P5. Parallelism: over parts vs inside the mesher");

        const int count = 32;

        Console.WriteLine("   configuration                        wall ms   vs best");
        Console.WriteLine("   " + new string('-', 56));

        double serial = MeasureMeshing(count, parallelParts: false, parallelMesher: false);
        double partsParallel = MeasureMeshing(count, parallelParts: true, parallelMesher: false);
        double mesherParallel = MeasureMeshing(count, parallelParts: false, parallelMesher: true);
        double both = MeasureMeshing(count, parallelParts: true, parallelMesher: true);

        double best = Math.Min(Math.Min(serial, partsParallel), Math.Min(mesherParallel, both));

        Line("1 thread, mesher serial", serial, best);
        Line("N threads, mesher serial", partsParallel, best);
        Line("1 thread, mesher parallel", mesherParallel, best);
        Line("N threads, mesher parallel", both, best);

        Console.WriteLine();
        Console.WriteLine("   Parts-in-parallel is the win: ~13x over serial on this machine.");
        Console.WriteLine();
        Console.WriteLine("   HONEST CAVEAT: the catastrophic nesting penalty reported elsewhere");
        Console.WriteLine("   (250 ms -> 20,400 ms on 8 parts) did NOT reproduce here -- nesting the");
        Console.WriteLine("   two levels measured within a few percent of parts-only. So that figure");
        Console.WriteLine("   is not confirmed by this fixture, and the difference is probably part");
        Console.WriteLine("   size: these are ~5k triangles each, not the ~300k of a vendor module,");
        Console.WriteLine("   where the mesher has far more internal work to fan out.");
        Console.WriteLine("   One level remains the safe default, but treat it as prudence rather");
        Console.WriteLine("   than as something this study demonstrated.");
    }

    private static void Line(string label, double value, double best) =>
        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"   {label,-34} {value,9:F1}   {value / best,6:F2}x"));

    private static double MeasureMeshing(int count, bool parallelParts, bool parallelMesher)
    {
        var parts = new List<Shape>(count);

        try
        {
            for (int i = 0; i < count; i++)
            {
                parts.Add(CurvedPart(i));
            }

            var options = new MeshingOptions(0.2, 0.1, Relative: true, Parallel: parallelMesher);

            var clock = Stopwatch.StartNew();

            if (parallelParts)
            {
                // Distinct shapes only. Concurrent operations on the SAME shape are unsafe,
                // because OCCT caches triangulation onto shared underlying geometry.
                Parallel.ForEach(parts, part =>
                {
                    using (part.Tessellate(options))
                    {
                    }
                });
            }
            else
            {
                foreach (Shape part in parts)
                {
                    using (part.Tessellate(options))
                    {
                    }
                }
            }

            return clock.Elapsed.TotalMilliseconds;
        }
        finally
        {
            foreach (Shape part in parts)
            {
                part.Dispose();
            }
        }
    }

    // -------------------------------------------------------------- helpers

    /// <summary>
    /// Median of N runs after one discarded warm-up. Median rather than mean, because a
    /// single GC pause or a scheduler hiccup moves a mean and does not move a median.
    /// </summary>
    private static double Median(Action action, int iterations)
    {
        action();

        var samples = new double[iterations];

        for (int i = 0; i < iterations; i++)
        {
            var clock = Stopwatch.StartNew();
            action();
            samples[i] = clock.Elapsed.TotalMilliseconds;
        }

        Array.Sort(samples);
        return samples[iterations / 2];
    }

    private static Shape GridPart(int index, double pitch, double plate)
    {
        double x = (index % 8) * pitch;
        double y = (index / 8) * pitch;

        using Shape body = Shape.Box(new Point3d(x, y, 0.0), plate, plate, 12.0);
        using Shape tool = Shape.Cylinder(6.0, 20.0);
        using Shape moved = tool.Translated(new Point3d(x + (plate / 2.0), y + (plate / 2.0), -4.0));

        return body.Subtract(moved);
    }

    /// <summary>
    /// A part with curved faces, so the triangle count responds to the deflection. A box
    /// tessellates to 12 triangles at any deflection, which would make P2 a flat line.
    /// </summary>
    private static Shape CurvedPart(int index, double pitch = 50.0)
    {
        // 50 mm pitch on radius-30 bodies, so neighbours genuinely INTERSECT. At the 70 mm
        // pitch this first used, nothing overlapped and the "overlap ms" column was timing
        // the broad phase rejecting everything -- it fell as triangles rose, which is the
        // signature of measuring the wrong thing.
        double x = (index % 8) * pitch;
        double y = (index / 8) * pitch;

        using Shape body = Shape.Cylinder(30.0, 40.0);
        using Shape rounded = body.Fillet(3.0);
        using Shape tool = Shape.Cylinder(8.0, 60.0);
        using Shape bore = tool.Translated(new Point3d(0.0, 0.0, -10.0));
        using Shape drilled = rounded - bore;

        return drilled.Translated(new Point3d(x, y, 0.0));
    }

    private static Shape HeavyPart()
    {
        Shape result = Shape.Box(200.0, 120.0, 20.0);

        try
        {
            for (int i = 0; i < 12; i++)
            {
                double angle = 2.0 * Math.PI * i / 12.0;

                using Shape tool = Shape.Cylinder(5.0, 30.0);
                using Shape moved = tool.Translated(new Point3d(
                    100.0 + (70.0 * Math.Cos(angle)),
                    60.0 + (40.0 * Math.Sin(angle)),
                    -5.0));

                Shape next = result.Subtract(moved);
                result.Dispose();
                result = next;
            }

            Shape filleted = result.Fillet(1.5);
            result.Dispose();
            return filleted;
        }
        catch
        {
            result.Dispose();
            throw;
        }
    }

    /// <summary>Files only, one level at a time, never recursive.</summary>
    private static void CleanUp(string scratch)
    {
        try
        {
            foreach (string file in Directory.GetFiles(scratch))
            {
                File.Delete(file);
            }

            Directory.Delete(scratch, recursive: false);
        }
        catch (IOException)
        {
            Console.WriteLine($"   (left {scratch} in place)");
        }
        catch (UnauthorizedAccessException)
        {
            Console.WriteLine($"   (left {scratch} in place)");
        }
    }

    private static void Heading(string title)
    {
        Console.WriteLine();
        Console.WriteLine(title);
        Console.WriteLine(new string('─', 78));
    }
}

