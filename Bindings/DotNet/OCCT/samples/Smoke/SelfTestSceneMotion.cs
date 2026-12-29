namespace MechFaber.CadKernel.OCCT.Smoke;

/// <summary>
/// Scene motion: poses applied during traversal rather than by rebuilding, geometry shared
/// across scenes, set-to-set clearance, the native continuous sweep, and forced re-meshing.
/// </summary>
internal static class SelfTestSceneMotion
{
    private static readonly Vector3d Up = new(0.0, 0.0, 1.0);

    internal static void Run()
    {
        PiercingClearance();
        PosedMatchesExact();
        SharedGeometry();
        ClearancesBetweenSets();
        TranslationSweep();
        RotationSweep();
        ForcedMeshing();
        FlushContactIsDeterministic();
        DirectionalCast();
        SlidingFitSweep();
    }

    // ------------------------------------------------------ flush contact

    // Faces made flush through ROTATED placements carry rounding in their coordinates, and
    // contact decided by exact signs flips with it: measured on these 40, alpha.21 missed 2
    // and alpha.22 missed 2 others. Contact now means within Precision::Confusion(), so
    // every one of them must read as touching, every time.
    private static void FlushContactIsDeterministic()
    {
        Check.Section("scene: flush contact through rotated placements");

        int touching = 0;
        int total = 0;

        for (int deg = 0; deg < 90; deg += 9)
        {
            double a = deg * Math.PI / 180.0;

            foreach (Func<(Shape, Shape)> make in FlushPairs(a))
            {
                (Shape first, Shape second) = make();

                using (first)
                using (second)
                using (Scene scene = Scene.Create())
                {
                    scene.Add(first, MeshingOptions.Default);
                    scene.Add(second, MeshingOptions.Default);

                    total++;
                    touching += scene.FindOverlaps(0.0).Results.Length;
                }
            }
        }

        Check.Equal("every flush contact is reported, at every angle", touching, total);
    }

    private static IEnumerable<Func<(Shape, Shape)>> FlushPairs(double a)
    {
        yield return () => Turned(
            Shape.Box(10, 10, 10), Shape.Box(new Point3d(10, 0, 0), 10, 10, 10), Point3d.Origin, Point3d.UnitZ, a);
        yield return () => Turned(
            Shape.Box(10, 10, 10), Shape.Box(new Point3d(10, 10, 0), 10, 10, 10), Point3d.Origin, Point3d.UnitZ, a);
        yield return () => Turned(
            Shape.Box(20, 20, 5), Shape.Box(new Point3d(3, 3, 5), 10, 10, 5), Point3d.Origin, Point3d.UnitX, a);
        yield return () =>
        {
            // Two instances of ONE TShape, each carrying its own located placement.
            Shape cube = Shape.Box(10, 10, 10);
            using Shape moved = cube.Translated(new Point3d(10, 0, 0));
            return Turned(cube, moved.Translated(Point3d.Origin), new Point3d(3, 7, 0), Point3d.UnitZ, a);
        };
    }

    private static (Shape, Shape) Turned(Shape first, Shape second, Point3d origin, Point3d axis, double a)
    {
        using (first)
        using (second)
        {
            return (first.Rotated(origin, axis, a), second.Rotated(origin, axis, a));
        }
    }

    // --------------------------------------------------- directional cast

    private static void DirectionalCast()
    {
        Check.Section("scene: exact directional distance");

        var plusX = new Vector3d(1.0, 0.0, 0.0);
        var down = new Vector3d(0.0, 0.0, -1.0);

        // Parallel faces 20 mm apart. Planar faces mesh exactly, so this is an equality.
        using (Scene scene = Scene.Create())
        using (Shape a = Shape.Box(10.0, 10.0, 10.0))
        using (Shape b = Shape.Box(new Point3d(30.0, 3.0, 2.0), 10.0, 10.0, 10.0))
        {
            scene.AddRange([a, b], MeshingOptions.Default);

            CastResult r = scene.CastTranslation([0], [], plusX, 100.0);
            Check.That("a face-to-face approach makes contact", r.Hit, r.ToString());
            Check.Near("after exactly the gap", r.Travel, 20.0, 1e-9);
            Check.Near("the normal opposes the travel", r.Normal.X, -1.0, 1e-9);
            Check.Near("the contact point is on the struck face", r.ContactPoint.X, 30.0, 1e-9);
            Check.Equal("the struck part", r.StationaryPart, 1);

            CastResult away = scene.CastTranslation([0], [], new Vector3d(-1.0, 0.0, 0.0), 100.0);
            Check.That("moving away strikes nothing", !away.Hit);
            Check.Near("and reports the full travel", away.Travel, 100.0, 0.0);
        }

        // Flush: into the face is blocked at once; along it and away from it are free.
        using (Scene scene = Scene.Create())
        using (Shape a = Shape.Box(10.0, 10.0, 10.0))
        using (Shape b = Shape.Box(new Point3d(10.0, 0.0, 0.0), 10.0, 10.0, 10.0))
        {
            scene.AddRange([a, b], MeshingOptions.Default);

            CastResult into = scene.CastTranslation([0], [], plusX, 5.0);
            Check.That("pushing into a flush face is blocked", into.Hit, into.ToString());
            Check.Near("at once", into.Travel, 0.0, 1e-9);
            Check.That(
                "sliding along a flush face is free",
                !scene.CastTranslation([0], [], new Vector3d(0.0, 1.0, 0.0), 5.0).Hit);
            Check.That(
                "backing off a flush face is free",
                !scene.CastTranslation([0], [], new Vector3d(-1.0, 0.0, 0.0), 5.0).Hit);
        }

        // A pin in a bore, line to line. Its side runs along the travel and cannot stop it,
        // so the only contact is the plate below -- one call, where the stepping sweep can
        // only see distance zero from the first pose.
        using (Scene scene = Scene.Create())
        using (Shape block = Shape.Box(new Point3d(-15.0, -15.0, -20.0), 30.0, 30.0, 20.0))
        using (Shape tool = Shape.Cylinder(5.0, 40.0))
        using (Shape bore = tool.Translated(new Point3d(0.0, 0.0, -30.0)))
        using (Shape housing = block - bore)
        using (Shape rod = Shape.Cylinder(5.0, 30.0))
        using (Shape pin = rod.Translated(new Point3d(0.0, 0.0, -20.0)))
        using (Shape plate = Shape.Box(new Point3d(-20.0, -20.0, -35.0), 40.0, 40.0, 5.0))
        {
            scene.AddRange([housing, pin, plate], MeshingOptions.Default);

            CastResult free = scene.CastTranslation([1], [0], down, 50.0);
            Check.That("a line-to-line pin slides freely in its bore", !free.Hit, free.ToString());

            CastResult stop = scene.CastTranslation([1], [], down, 50.0);
            Check.That("and stops on the plate", stop.Hit, stop.ToString());
            Check.Near("after exactly the gap", stop.Travel, 10.0, 1e-9);
            Check.Equal("the plate is what it struck", stop.StationaryPart, 2);

            SweepResult crawl = scene.SweepTranslation(
                [1], [0], down, 0.0, 5.0, threshold: 0.0, tolerance: 0.01, stopAtFirstHit: true);
            Check.Near(
                "while the stepping sweep calls the fit a collision at once",
                crawl.FirstHitAt ?? double.NaN,
                0.0,
                1e-12);
        }

        // Crossed ridges: two square bars turned 45 degrees about their own axes, one above
        // the other and at right angles. The first contact is their ridge EDGES crossing.
        using (Scene scene = Scene.Create())
        using (Shape barA = Shape.Box(new Point3d(-20.0, -5.0, -5.0), 40.0, 10.0, 10.0))
        using (Shape ridgeA = barA.Rotated(Point3d.Origin, Point3d.UnitX, Math.PI / 4.0))
        using (Shape upper = ridgeA.Translated(new Point3d(0.0, 0.0, 20.0)))
        using (Shape barB = Shape.Box(new Point3d(-5.0, -20.0, -5.0), 10.0, 40.0, 10.0))
        using (Shape lower = barB.Rotated(Point3d.Origin, Point3d.UnitY, Math.PI / 4.0))
        {
            scene.AddRange([upper, lower], MeshingOptions.Default);

            CastResult r = scene.CastTranslation([0], [], down, 50.0);
            double gap = 20.0 - (2.0 * 5.0 * Math.Sqrt(2.0));

            Check.Near("crossed ridges meet after the vertical gap", r.Travel, gap, 1e-9);
            Check.Equal("edge on edge", r.Feature, ContactFeature.EdgeOnEdge);
            Check.Near("where the ridges cross, x", r.ContactPoint.X, 0.0, 1e-9);
            Check.Near("and y", r.ContactPoint.Y, 0.0, 1e-9);
        }

        // Posed, curved and oblique. Whatever travel comes back, moving the part that far
        // must bring the meshes into contact, and stopping short must not.
        using (Scene scene = Scene.Create())
        using (Shape ball = Shape.Sphere(8.0))
        using (Shape target = Shape.Box(new Point3d(20.0, -15.0, -15.0), 30.0, 30.0, 30.0))
        {
            scene.AddRange([ball, target], MeshingOptions.Absolute(0.05, 0.1));

            var pivot = new Point3d(1.0, 2.0, 3.0);
            var axis = new Vector3d(0.3, 0.5, 0.8);
            const double turn = 0.7;
            var skew = new Vector3d(1.0, 0.3, -0.2);
            double length = Math.Sqrt((skew.X * skew.X) + (skew.Y * skew.Y) + (skew.Z * skew.Z));

            scene.SetPlacement(0, pivot, axis, turn);

            CastResult r = scene.CastTranslation([0], [], skew, 100.0);
            Check.That("a posed ball reaches the block", r.Hit, r.ToString());
            Check.Greater("but not at once", r.Travel, 1.0);

            Point3d Along(double t) => new(skew.X * t / length, skew.Y * t / length, skew.Z * t / length);

            scene.SetPlacement(0, pivot, axis, turn, Along(r.Travel));
            Check.Less("moved that far, the meshes touch", scene.DistanceBetween(0, 1).Distance, 1e-6);

            scene.SetPlacement(0, pivot, axis, turn, Along(r.Travel - 0.01));
            Check.Greater("stopping 0.01 short, they do not", scene.DistanceBetween(0, 1).Distance, 0.005);

            scene.SetPlacement(0, pivot, axis, turn);
            SweepResult stepped = scene.SweepTranslation(
                [0], [], skew, 0.0, 100.0, threshold: 0.0, tolerance: 0.001, stopAtFirstHit: true);
            Check.Near(
                "the stepping sweep agrees to its tolerance",
                stepped.FirstHitAt ?? double.NaN,
                r.Travel,
                0.002);
        }

        using (Scene scene = Scene.Create())
        using (Shape a = Shape.Box(10.0, 10.0, 10.0))
        using (Shape b = Shape.Box(new Point3d(30.0, 0.0, 0.0), 10.0, 10.0, 10.0))
        {
            scene.AddRange([a, b], MeshingOptions.Default);

            Check.Throws<OcctException>(
                "a zero direction is rejected", () => scene.CastTranslation([0], [], default, 10.0));
            Check.Throws<ArgumentOutOfRangeException>(
                "a zero travel is rejected", () => scene.CastTranslation([0], [], plusX, 0.0));
        }
    }

    // ------------------------------------------------ sweep through a fit

    // A shaft turning in a line-to-line bore, with an arm that swings into a post. By
    // distance alone the shaft is in collision at every angle; the floor stops the walk
    // crawling through that, and the contact volume tells the shaft's mesh sliver from the
    // arm being driven into the post. Arm meets post where 40 cos(a) - 5 = 5: a = acos(0.25).
    private static void SlidingFitSweep()
    {
        Check.Section("scene: sweep through a sliding fit");

        using Shape block = Shape.Box(new Point3d(-15.0, -15.0, -20.0), 30.0, 30.0, 20.0);
        using Shape tool = Shape.Cylinder(5.0, 40.0);
        using Shape bore = tool.Translated(new Point3d(0.0, 0.0, -30.0));
        using Shape housing = block - bore;
        using Shape rod = Shape.Cylinder(5.0, 30.0);
        using Shape shaft = rod.Translated(new Point3d(0.0, 0.0, -20.0));
        using Shape arm = Shape.Box(new Point3d(5.0, -5.0, 2.0), 55.0, 10.0, 8.0);
        using Shape column = Shape.Cylinder(5.0, 12.0);
        using Shape post = column.Translated(new Point3d(0.0, 40.0, 0.0));
        using Scene scene = Scene.Create();

        scene.AddRange([housing, shaft, arm, post], MeshingOptions.Absolute(0.02, 0.1));

        double contact = Math.Acos(0.25);

        SweepResult naive = scene.SweepRotation(
            [1, 2], [], Point3d.Origin, Up, 0.0, Math.PI / 2.0, threshold: 0.0, tolerance: 0.001,
            stopAtFirstHit: true);
        Check.Near("by distance alone the fit is a collision at once", naive.FirstHitAt ?? double.NaN, 0.0, 1e-12);

        SweepResult judged = scene.SweepRotation(
            [1, 2], [], Point3d.Origin, Up, 0.0, Math.PI / 2.0, threshold: 0.0, tolerance: 0.001,
            stopAtFirstHit: true, minStep: 0.01, contactVolume: 50.0);

        Check.That("with a contact volume the arm's collision is found", judged.Hit, judged.ToString());
        Check.Greater("not before the arm reaches the post", judged.FirstHitAt ?? double.NaN, contact - 1e-3);
        Check.Less("and soon after", judged.FirstHitAt ?? double.NaN, contact + 0.06);
        Check.Greater("the fit was walked through as contact", judged.ContactPoses, 0.0);
        Check.Greater("on floored strides", judged.FlooredSteps, 0.0);
        Check.Less("in at most range / min step poses", judged.Steps, (contact / 0.01) + 20.0);
        Check.Near("first touch is the fit, at the start", judged.FirstTouchAt ?? double.NaN, 0.0, 1e-12);
    }

    // ------------------------------------------------------------ piercing

    // A pin through a plate. Every side triangle of the pin PIERCES the plate's top and
    // bottom faces, and the pin stands away from the diagonal those faces are split along,
    // so no edge-edge or vertex-face pair is anywhere near the contact. Those fifteen terms
    // were the whole triangle-triangle distance before 8.0.1-alpha.22, and they measured
    // this interpenetrating pair as about 7 mm apart.
    private static void PiercingClearance()
    {
        Check.Section("scene: clearance of interpenetrating parts");

        using Shape plate = Shape.Box(50.0, 50.0, 5.0);
        using Shape rod = Shape.Cylinder(2.0, 40.0);
        using Shape pin = rod.Translated(new Point3d(12.0, 25.0, -17.5));
        using Scene scene = Scene.Create();

        scene.Add(plate, MeshingOptions.Default);
        scene.Add(pin, MeshingOptions.Default);

        (Clearance[] gaps, _) = scene.FindClearances(maxDistance: 1.0);
        Check.Equal("the pierced pair is within 1 mm", gaps.Length, 1);

        if (gaps.Length == 1)
        {
            Check.Near("and reads zero", gaps[0].Distance, 0.0, 1e-12);

            // The witness is where a pin edge crosses a plate face: on z = 0 or z = 5, and
            // within the pin's radius of its axis.
            Point3d at = gaps[0].OnFirst;
            double offPlane = Math.Min(Math.Abs(at.Z), Math.Abs(at.Z - 5.0));
            double radial = Math.Sqrt(((at.X - 12.0) * (at.X - 12.0)) + ((at.Y - 25.0) * (at.Y - 25.0)));

            Check.Less("the witness lies on a plate face", offPlane, 1e-9);
            Check.Less("and on the pin", radial, 2.0 + 1e-9);
            Check.Near(
                "and both witnesses coincide", gaps[0].OnFirst.DistanceTo(gaps[0].OnSecond), 0.0, 1e-12);
        }

        Check.Near("DistanceBetween agrees", scene.DistanceBetween(0, 1).Distance, 0.0, 1e-12);
        Check.Equal("and it is an overlap", scene.FindOverlaps().Results.Length, 1);
    }

    // -------------------------------------------------------------- posing

    // A pose is now a transform applied during traversal. Checked against the exact B-rep
    // distance at angles that do NOT permute axes, which is where a re-boxed node really
    // is looser than its contents and where a frame mix-up would hide best.
    private static void PosedMatchesExact()
    {
        Check.Section("scene: a pose is applied during traversal");

        using Shape arm = Shape.Box(new Point3d(0.0, -5.0, -5.0), 100.0, 10.0, 10.0);
        using Shape rod = Shape.Cylinder(8.0, 40.0);
        using Shape post = rod.Translated(new Point3d(40.0, 55.0, -20.0));

        arm.Mesh(MeshingOptions.Default);
        post.Mesh(MeshingOptions.Absolute(0.01, 0.05));

        using Scene scene = Scene.Create();
        scene.Add(arm, options: null);
        scene.Add(post, options: null);

        foreach (double angle in new[] { 0.2, 0.45, 0.61, 1.0 })
        {
            string label = $"{angle:F2} rad";

            scene.SetPlacement(0, Point3d.Origin, Up, angle);

            using Shape turned = arm.Rotated(Point3d.Origin, Point3d.UnitZ, angle);
            double exact = turned.DistanceTo(post).Distance;

            (Clearance[] gaps, _) = scene.FindClearances(maxDistance: 1000.0);
            Check.Equal($"{label}: one pair", gaps.Length, 1);

            if (gaps.Length != 1)
            {
                continue;
            }

            Clearance gap = gaps[0];

            if (exact > 1e-6)
            {
                // The cylinder's mesh is inscribed and the box's is exact, so the mesh gap
                // can only be LARGER than the B-rep gap, and by no more than the deflection.
                Check.Greater($"{label}: posed gap is not under the exact gap", gap.Distance, exact - 1e-9);
                Check.Less($"{label}: and within the deflection", gap.Distance, exact + 0.011);
            }
            else
            {
                Check.Near($"{label}: an overlapping pose reads zero", gap.Distance, 0.0, 1e-12);
                Check.Equal($"{label}: and overlaps", scene.FindOverlaps().Results.Length, 1);
            }

            // The witness on the arm must be ON the posed arm: rotated back, it lies in the
            // rest box. This is what catches a witness reported in the wrong frame.
            Point3d w = gap.OnFirst;
            double x = (w.X * Math.Cos(angle)) + (w.Y * Math.Sin(angle));
            double y = (-w.X * Math.Sin(angle)) + (w.Y * Math.Cos(angle));

            Check.That(
                $"{label}: the arm witness is on the posed arm",
                x > -1e-9 && x < 100.0 + 1e-9 && Math.Abs(y) < 5.0 + 1e-9 && Math.Abs(w.Z) < 5.0 + 1e-9,
                $"({x:F6}, {y:F6}, {w.Z:F6}) at rest");

            double radial = Math.Sqrt(
                ((gap.OnSecond.X - 40.0) * (gap.OnSecond.X - 40.0)) +
                ((gap.OnSecond.Y - 55.0) * (gap.OnSecond.Y - 55.0)));
            Check.Less($"{label}: the post witness is on the post", radial, 8.0 + 1e-9);

            // A shape carrying the same rotation in its LOCATION is the same part: its root
            // location is folded into the part's transform, and it shares the arm's BVH.
            using Scene located = Scene.Create();
            located.Add(turned, options: null);
            located.Add(post, options: null);

            Check.That($"{label}: the located instance shares the arm's BVH", located.GetPart(0).SharesGeometry);
            Check.Near(
                $"{label}: and measures the same",
                located.DistanceBetween(0, 1).Distance,
                scene.DistanceBetween(0, 1).Distance,
                1e-9);
        }

        // Posing costs nothing to rebuild, so a pose that returns to zero is exactly the
        // rest pose -- bit for bit, because an identity pose keeps the exact rest box.
        scene.ResetPlacement(0);
        BoundingBox rest = scene.GetPart(0).PaddedBounds;
        scene.SetPlacement(0, Point3d.Origin, Up, 0.9);
        scene.SetPlacement(0, Point3d.Origin, Up, 0.0);
        BoundingBox back = scene.GetPart(0).PaddedBounds;

        Check.That("returning to rest restores the exact box", rest.Min == back.Min && rest.Max == back.Max);
    }

    // ------------------------------------------------------------- sharing

    private static void SharedGeometry()
    {
        Check.Section("scene: geometry shared across scenes");

        using Shape ball = Shape.Sphere(10.0);
        using Shape block = Shape.Box(new Point3d(30.0, -10.0, -10.0), 20.0, 20.0, 20.0);

        ball.Mesh(MeshingOptions.Absolute(0.05, 0.1));
        block.Mesh(MeshingOptions.Default);

        using Scene first = Scene.Create();
        first.Add(ball, options: null);
        first.Add(block, options: null);

        Check.That("a first scene builds its own BVH", !first.GetPart(0).SharesGeometry);

        using Scene second = Scene.Create();
        second.Add(ball, options: null);
        second.Add(block, options: null);

        Check.That("a second scene shares the ball's BVH", second.GetPart(0).SharesGeometry);
        Check.That("and the block's", second.GetPart(1).SharesGeometry);
        Check.Equal(
            "with the same triangles", second.GetPart(0).TriangleCount, first.GetPart(0).TriangleCount);
        Check.Near(
            "and the same answer",
            second.DistanceBetween(0, 1).Distance,
            first.DistanceBetween(0, 1).Distance,
            0.0);

        // Passing mesh options that the existing triangulation already satisfies keeps that
        // triangulation, and so still finds its geometry.
        using (Scene third = Scene.Create())
        {
            third.Add(ball, MeshingOptions.Absolute(0.05, 0.1));
            Check.That("options the mesh already meets still share", third.GetPart(0).SharesGeometry);
        }

        // A located instance of the same TShape shares too, and measures at its own place.
        using Shape lifted = ball.Translated(new Point3d(0.0, 0.0, 50.0));
        int index = second.Add(lifted, options: null);

        Check.That("a translated instance shares the BVH", second.GetPart(index).SharesGeometry);

        double exact = lifted.DistanceTo(block).Distance;
        double meshed = second.DistanceBetween(index, 1).Distance;
        Check.Greater("and its gap is not under the exact gap", meshed, exact - 1e-9);
        Check.Less("and is within the deflection", meshed, exact + 0.06);

        // Re-meshing replaces the triangulation, so the cache must NOT hand back the old
        // BVH -- and the scenes built on it keep the mesh they were built from.
        int before = first.GetPart(0).TriangleCount;
        MeshSummary coarse = ball.Mesh(MeshingOptions.Absolute(1.0, 0.5), force: true);
        Check.That("a forced coarser mesh re-meshes", coarse.Remeshed);

        using (Scene fourth = Scene.Create())
        {
            fourth.Add(ball, options: null);
            Check.That("a re-meshed shape builds a new BVH", !fourth.GetPart(0).SharesGeometry);
            Check.Equal("from the new triangulation", fourth.GetPart(0).TriangleCount, coarse.TriangleCount);
        }

        Check.Equal("an existing scene keeps its mesh", first.GetPart(0).TriangleCount, before);
        Check.Less("which was the finer one", coarse.TriangleCount, before);
    }

    // -------------------------------------------------- moving vs stationary

    private static void ClearancesBetweenSets()
    {
        Check.Section("scene: clearance between a moving and a stationary set");

        using Shape a = Shape.Box(10.0, 10.0, 10.0);
        using Shape b = Shape.Box(new Point3d(20.0, 0.0, 0.0), 10.0, 10.0, 10.0);
        using Shape c = Shape.Box(new Point3d(35.0, 0.0, 0.0), 10.0, 10.0, 10.0);
        using Shape d = Shape.Box(new Point3d(500.0, 0.0, 0.0), 10.0, 10.0, 10.0);
        using Scene scene = Scene.Create();

        scene.AddRange([a, b, c, d], MeshingOptions.Default);

        (Clearance[] others, SceneStats stats) = scene.FindClearances([0], [], 100.0);

        Check.Equal("an empty stationary set means every other part", stats.PairsTotal, 3);
        Check.Equal("the far part is rejected by boxes", stats.PairsRejected, 1);
        Check.Equal("two pairs within 100 mm", others.Length, 2);
        Check.That("the moving part is always first", others.All(g => g.FirstPart == 0));

        if (others.Length == 2)
        {
            Check.Near("gap to b", others.Single(g => g.SecondPart == 1).Distance, 10.0, 1e-9);
            Check.Near("gap to c", others.Single(g => g.SecondPart == 2).Distance, 25.0, 1e-9);
        }

        (Clearance[] listed, _) = scene.FindClearances([0], [1, 2, 3], 100.0);
        Check.Equal("an explicit list gives the same pairs", listed.Length, 2);

        // Part 1 is in both lists, so it counts as moving: the pairs are (0,2) and (1,2).
        (Clearance[] both, SceneStats bothStats) = scene.FindClearances([0, 1], [1, 2], 100.0);
        Check.Equal("a part in both sets is treated as moving", bothStats.PairsTotal, 2);
        Check.Equal("so two pairs are found", both.Length, 2);

        if (both.Length == 2)
        {
            Check.Near("(1, 2)", both.Single(g => g.FirstPart == 1).Distance, 5.0, 1e-9);
            Check.Near(
                "and it agrees with DistanceBetween",
                both.Single(g => g.FirstPart == 0).Distance,
                scene.DistanceBetween(0, 2).Distance,
                1e-12);
        }

        // Posed, the query uses the pose.
        scene.SetPlacement(0, Point3d.Origin, Up, 0.0, new Point3d(5.0, 0.0, 0.0));
        (Clearance[] posed, _) = scene.FindClearances([0], [1], 100.0);
        Check.Equal("a posed moving part", posed.Length, 1);

        if (posed.Length == 1)
        {
            Check.Near("measures at its pose", posed[0].Distance, 5.0, 1e-9);
        }

        scene.ResetPlacement(0);

        Check.Throws<ArgumentException>(
            "an empty moving set is rejected", () => scene.FindClearances([], [1], 10.0));
        Check.Throws<OcctException>(
            "an out-of-range index is rejected", () => scene.FindClearances([0], [9], 10.0));
        Check.Throws<OcctException>(
            "nothing left stationary is rejected", () => scene.FindClearances([0, 1, 2, 3], [], 10.0));
    }

    // ------------------------------------------------------------- sweeps

    private static void TranslationSweep()
    {
        Check.Section("scene: continuous sweep, translation");

        // A 10 mm cube slides +X toward a stop at x = 30: the gap is 20 - s, so a 2 mm
        // clearance requirement is first broken at s = 18. Planar faces tessellate exactly,
        // so every number here is exact.
        using Shape slider = Shape.Box(10.0, 10.0, 10.0);
        using Shape stop = Shape.Box(new Point3d(30.0, 0.0, 0.0), 10.0, 10.0, 10.0);
        using Shape far = Shape.Box(new Point3d(0.0, 200.0, 0.0), 10.0, 10.0, 10.0);
        using Scene scene = Scene.Create();

        scene.AddRange([slider, stop, far], MeshingOptions.Default);

        var plusX = new Vector3d(1.0, 0.0, 0.0);
        BoundingBox before = scene.GetPart(0).PaddedBounds;

        SweepResult run = scene.SweepTranslation([0], [], plusX, 0.0, 25.0, threshold: 2.0, tolerance: 0.001);

        Check.That("the requirement is broken", run.Hit, run.ToString());
        Check.Greater("not before s = 18", run.FirstHitAt ?? double.NaN, 18.0 - 1e-9);
        Check.Less("and within the tolerance of it", run.FirstHitAt ?? double.NaN, 18.0 + 0.0011);
        Check.Near("the parts end up touching", run.MinDistance, 0.0, 1e-12);
        Check.Equal("between the slider", run.MovingPart, 0);
        Check.Equal("and the stop", run.StationaryPart, 1);
        Check.Less("in a few dozen poses", run.Steps, 60.0);

        BoundingBox after = scene.GetPart(0).PaddedBounds;
        Check.That("the sweep leaves the placement alone", before.Min == after.Min && before.Max == after.Max);

        SweepResult first = scene.SweepTranslation(
            [0], [], plusX, 0.0, 25.0, threshold: 2.0, tolerance: 0.001, stopAtFirstHit: true);
        Check.Equal("stopping at the first hit takes two poses", first.Steps, 2);
        Check.Near("the first hit is within tolerance of the requirement", first.MinDistance, 1.999, 1e-9);

        SweepResult clear = scene.SweepTranslation(
            [0], [], plusX, 0.0, 10.0, threshold: 2.0, tolerance: 0.001, refineMinimum: true);
        Check.That("a short slide stays clear", !clear.Hit);
        Check.That("so there is no first hit", clear.FirstHitAt is null);
        Check.Near("its closest approach is 10 mm", clear.MinDistance, 10.0, 1e-9);
        Check.Near("at the end of the range", clear.MinAt, 10.0, 1e-9);
        Check.Less(
            "and the minimum is bracketed to the tolerance",
            clear.MinDistance - clear.MinDistanceLowerBound,
            0.001 + 1e-12);

        SweepResult backwards = scene.SweepTranslation([0], [], plusX, 25.0, 0.0, threshold: 2.0, tolerance: 0.001);
        Check.Near("a backward sweep starts in contact", backwards.FirstHitAt ?? double.NaN, 25.0, 1e-12);

        // The sweep is relative to the current pose.
        scene.SetPlacement(0, Point3d.Origin, Up, 0.0, new Point3d(5.0, 0.0, 0.0));
        SweepResult posed = scene.SweepTranslation([0], [], plusX, 0.0, 25.0, threshold: 2.0, tolerance: 0.001);
        Check.Greater("from a posed start the hit comes 5 mm sooner", posed.FirstHitAt ?? double.NaN, 13.0 - 1e-9);
        Check.Less("to within the tolerance", posed.FirstHitAt ?? double.NaN, 13.0 + 0.0011);
        scene.ResetPlacement(0);

        Check.Throws<ArgumentOutOfRangeException>(
            "a zero tolerance is rejected",
            () => scene.SweepTranslation([0], [], plusX, 0.0, 1.0, threshold: 0.0, tolerance: 0.0));
        Check.Throws<OcctException>(
            "a zero direction is rejected",
            () => scene.SweepTranslation([0], [], default, 0.0, 1.0, threshold: 0.0));
    }

    private static void RotationSweep()
    {
        Check.Section("scene: continuous sweep, rotation");

        // A ball on a 50 mm arm swings about Z toward a ball at 60 degrees. Centres 50 mm
        // from the axis, radius 5: they touch when the chord between them is 10 mm, at
        // 60 degrees - 2 asin(0.1) = 48.52 degrees.
        using Shape ball = Shape.Sphere(5.0);
        ball.Mesh(MeshingOptions.Absolute(0.01, 0.05));

        using Shape swinging = ball.Translated(new Point3d(50.0, 0.0, 0.0));
        using Shape target = ball.Translated(
            new Point3d(50.0 * Math.Cos(Math.PI / 3.0), 50.0 * Math.Sin(Math.PI / 3.0), 0.0));
        using Scene scene = Scene.Create();

        scene.Add(swinging, options: null);
        scene.Add(target, options: null);

        double contact = (Math.PI / 3.0) - (2.0 * Math.Asin(0.1));

        SweepResult hit = scene.SweepRotation(
            [0], [], Point3d.Origin, Up, 0.0, Math.PI / 2.0, threshold: 0.0, tolerance: 0.001, stopAtFirstHit: true);

        // The mesh is inscribed, so meshed contact can only come LATER than exact contact --
        // by at most the deflection of both balls over the closing speed, ~4e-4 rad.
        Check.That("the balls collide", hit.Hit, hit.ToString());
        Check.Greater("not before exact contact", hit.FirstHitAt ?? double.NaN, contact - 1e-4);
        Check.Less("and within the mesh error of it", hit.FirstHitAt ?? double.NaN, contact + 2e-3);
        Check.Less("in a few dozen poses", hit.Steps, 100.0);

        double end = 40.0 * Math.PI / 180.0;
        double exact = (2.0 * 50.0 * Math.Sin(((Math.PI / 3.0) - end) / 2.0)) - 10.0;

        SweepResult clear = scene.SweepRotation(
            [0], [], Point3d.Origin, Up, 0.0, end, threshold: 0.0, tolerance: 0.001, refineMinimum: true);

        Check.That("stopping at 40 degrees stays clear", !clear.Hit);
        Check.Greater("the closest approach is not under the exact one", clear.MinDistance, exact - 1e-9);
        Check.Less("and within the mesh error of it", clear.MinDistance, exact + 0.03);
        Check.Near("at the end of the swing", clear.MinAt, end, 1e-3);
        Check.Less(
            "bracketed to the tolerance", clear.MinDistance - clear.MinDistanceLowerBound, 0.001 + 1e-12);
        Check.Less("in a few dozen poses", clear.Steps, 200.0);

        // Against brute force: no sampled pose can beat the certified floor, and the sweep's
        // minimum can be no worse than sampling's by more than the tolerance.
        double brute = double.PositiveInfinity;
        for (int i = 0; i <= 400; i++)
        {
            scene.SetPlacement(0, Point3d.Origin, Up, end * i / 400.0);
            brute = Math.Min(brute, scene.DistanceBetween(0, 1).Distance);
        }

        scene.ResetPlacement(0);

        Check.Greater("no sampled pose beats the certified floor", brute, clear.MinDistanceLowerBound - 1e-9);
        Check.Less("and sampling finds nothing lower", clear.MinDistance, brute + 0.001 + 1e-9);
    }

    // ------------------------------------------------------------- meshing

    private static void ForcedMeshing()
    {
        Check.Section("meshing: force and a cheap summary");

        using Shape ball = Shape.Sphere(10.0);

        MeshSummary none = ball.GetMeshSummary();
        Check.Equal("an unmeshed shape has no triangles", none.TriangleCount, 0);
        Check.Equal("and no meshed faces", none.FacesMeshed, 0);
        Check.Greater("but does have faces", none.FacesTotal, 0.0);

        MeshSummary fine = ball.Mesh(MeshingOptions.Absolute(0.02, 0.1));
        Check.That("meshing reports that it meshed", fine.Remeshed);
        Check.That("every face", fine.IsComplete);
        Check.Greater("with triangles", fine.TriangleCount, 0.0);

        MeshSummary kept = ball.Mesh(MeshingOptions.Absolute(0.5, 0.5));
        Check.That("a coarser request without force changes nothing", !kept.Remeshed);
        Check.Equal("and keeps the fine mesh", kept.TriangleCount, fine.TriangleCount);

        MeshSummary coarse = ball.Mesh(MeshingOptions.Absolute(0.5, 0.5), force: true);
        Check.That("with force it re-meshes", coarse.Remeshed);
        Check.Less("to fewer triangles", coarse.TriangleCount, fine.TriangleCount);
        Check.Greater("at a larger deflection", coarse.MaxDeflection, fine.MaxDeflection);

        Check.Equal("the summary reads the same mesh", ball.GetMeshSummary().TriangleCount, coarse.TriangleCount);
        Check.Equal("as Measure does", ball.Measure().TriangleCount, coarse.TriangleCount);

        using (TriangleMesh finer = ball.Tessellate(MeshingOptions.Absolute(0.02, 0.1), force: true))
        {
            Check.Greater("Tessellate with force goes back to fine", finer.TriangleCount, coarse.TriangleCount);
        }
    }
}
