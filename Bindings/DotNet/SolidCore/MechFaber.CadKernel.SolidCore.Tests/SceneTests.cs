namespace MechFaber.CadKernel.SolidCore.Tests;

/// <summary>
/// The assembly scene, ported from MechFaber.CadKernel.OCCT's samples/Smoke/SelfTestScene.cs and
/// SelfTestSceneMotion.cs where they apply (face indices 0-based), plus the overlap-volume
/// watertightness check on kernel-meshed solids.
/// </summary>
public sealed class SceneTests(ITestOutputHelper output)
{
    private static readonly Vector3d Up = Vector3d.UnitZ;

    private static void Near(double expected, double actual, double tolerance) =>
        Assert.True(Math.Abs(expected - actual) <= tolerance, $"expected {expected:R} ± {tolerance:G3}, got {actual:R}");

    [Fact]
    public void Interference()
    {
        using var scene = Scene.Create();
        using var a = Shape.Box(10, 10, 10);
        using var b = Shape.Box(new Point3d(5, 0, 0), 10, 10, 10);
        using var far = Shape.Box(new Point3d(500, 0, 0), 10, 10, 10);
        Assert.Equal(0, scene.Add(a, MeshingOptions.Default));
        Assert.Equal(1, scene.Add(b, MeshingOptions.Default));
        Assert.Equal(2, scene.Add(far, MeshingOptions.Default));
        Assert.Equal(3, scene.Count);

        ScenePart part = scene.GetPart(0);
        Assert.Equal(6, part.FaceCount);
        Assert.Equal(12, part.TriangleCount);
        Assert.InRange(part.PaddedBounds.Size.X, 10.0 + 1e-12, 11.0);

        (Interference[] hits, SceneStats stats) = scene.FindOverlaps();
        Interference hit = Assert.Single(hits);
        Assert.Equal(1, stats.ResultsFound);
        Assert.Equal(3, stats.PairsTotal);
        Assert.Equal(36, stats.Triangles);
        Assert.Equal(0, hit.FirstPart);
        Assert.Equal(1, hit.SecondPart);
        Assert.True(hit.FirstFacesHit > 0 && hit.SecondFacesHit > 0);
        Assert.Contains(a.GetFaceMap(), f => f.Index == hit.FirstFace);
        Assert.InRange(hit.At.X, 5.0 - 1e-6, 10.0 + 1e-6);
    }

    [Fact]
    public void FaceIndicesStayWithinTheirOwnPart()
    {
        // Ten separated boxes as one compound, the overlapping one last (faces 54..59, 0-based),
        // against a 12-triangle box: a face index must never be read as a triangle index.
        using var scene = Scene.Create();
        using var small = Shape.Box(new Point3d(175, 0, 0), 10, 10, 10);
        var boxes = Enumerable.Range(0, 10).Select(i => Shape.Box(new Point3d(i * 20.0, 0, 0), 10, 10, 10)).ToList();
        try
        {
            using var many = Shape.Compound(boxes);
            int first = scene.Add(small, MeshingOptions.Default);
            int second = scene.Add(many, MeshingOptions.Default);
            Assert.Equal(12, scene.GetPart(first).TriangleCount);
            Assert.Equal(60, scene.GetPart(second).FaceCount);

            Interference hit = Assert.Single(scene.FindOverlaps().Results);
            Assert.InRange(hit.FirstFace, 0, 5);
            Assert.InRange(hit.SecondFace, 0, 59);
            Assert.InRange(hit.At.X, 180.0 - 1e-6, 185.0 + 1e-6);

            // The named face belongs to the overlapping (last) box.
            FaceInfo named = many.GetFaceMap()[hit.SecondFace];
            Assert.InRange(named.Centroid.X, 180.0 - 1e-9, 190.0 + 1e-9);
        }
        finally
        {
            boxes.ForEach(b => b.Dispose());
        }
    }

    [Fact]
    public void ToleranceSemantics()
    {
        using var scene = Scene.Create();
        using var a = Shape.Box(10, 10, 10);
        using var b = Shape.Box(new Point3d(10.05, 0, 0), 10, 10, 10);
        scene.AddRange([a, b]);
        Assert.Empty(scene.FindOverlaps(0.0).Results);
        Assert.Single(scene.FindOverlaps(0.2).Results);
    }

    [Fact]
    public void BroadPhaseRejectsScatteredParts()
    {
        using var scene = Scene.Create();
        var parts = Enumerable.Range(0, 8).Select(i => Shape.Box(new Point3d(i * 100.0, 0, 0), 10, 10, 10)).ToList();
        try
        {
            scene.AddRange(parts, MeshingOptions.Default);
            (Interference[] hits, SceneStats stats) = scene.FindOverlaps();
            Assert.Empty(hits);
            Assert.Equal(28, stats.PairsTotal);
            Assert.Equal(28, stats.PairsRejected);
            Assert.Equal(0, stats.PairsTested);
            Assert.Equal(1.0, stats.RejectionRate);

            (Clearance[] gaps, SceneStats gapStats) = scene.FindClearances(maxDistance: 5.0);
            Assert.Empty(gaps);
            Assert.Equal(0, gapStats.PairsTested);

            (Clearance[] near, SceneStats nearStats) = scene.FindClearances(maxDistance: 95.0);
            Assert.Equal(7, near.Length);
            Assert.InRange(nearStats.PairsTested, 1, 27);
            Assert.All(near, g => Near(90.0, g.Distance, 1e-9));
        }
        finally
        {
            parts.ForEach(p => p.Dispose());
        }
    }

    [Fact]
    public void Placement()
    {
        using var scene = Scene.Create();
        using var arm = Shape.Box(new Point3d(0, -5, -5), 100, 10, 10);
        using var post = Shape.Box(new Point3d(-10, 40, -20), 20, 20, 40);
        scene.Add(arm, MeshingOptions.Default);
        scene.Add(post, MeshingOptions.Default);
        Assert.Empty(scene.FindOverlaps().Results);
        BoundingBox rest = scene.GetPart(0).PaddedBounds;
        Assert.True(rest.Size.X > 90.0);

        scene.SetPlacement(0, Point3d.Origin, Up, Math.PI / 2.0);
        Assert.Equal(1, scene.Refit());
        Assert.Equal(0, scene.Refit());
        BoundingBox swung = scene.GetPart(0).PaddedBounds;
        Assert.True(swung.Size.Y > 90.0 && swung.Size.X < 20.0);
        Assert.Single(scene.FindOverlaps().Results);

        OverlapVolume buried = scene.OverlapVolume(0, 1, 64);
        Assert.True(buried.Volume > 100.0);
        Assert.True(buried.IsReliable);

        scene.SetPlacement(0, Point3d.Origin, Up, 0.0);
        scene.Refit();
        Assert.Equal(rest, scene.GetPart(0).PaddedBounds);
        Assert.Empty(scene.FindOverlaps().Results);

        int Sweep()
        {
            int clashes = 0;
            for (int step = 0; step <= 6; step++)
            {
                scene.SetPlacement(0, Point3d.Origin, Up, step * Math.PI / 12.0);
                clashes += scene.FindOverlaps().Results.Length > 0 ? 1 : 0;
            }

            return clashes;
        }

        int posesWithClash = Sweep();
        Assert.InRange(posesWithClash, 1, 6);
        Assert.Equal(posesWithClash, Sweep());

        scene.ResetPlacement(0);
        scene.SetPlacement(0, Point3d.Origin, Up, 0.0, new Point3d(0, 45, 0));
        Assert.Single(scene.FindOverlaps().Results);
        scene.ResetPlacement(0);
        Assert.Empty(scene.FindOverlaps().Results);

        Assert.Throws<SolidCoreException>(() => scene.SetPlacement(9, Point3d.Origin, Up, 1.0));
        Assert.Throws<SolidCoreException>(() => scene.SetPlacement(0, Point3d.Origin, default, 1.0));
    }

    [Fact]
    public void Clearances()
    {
        using (var scene = Scene.Create())
        using (var a = Shape.Box(10, 10, 10))
        using (var b = Shape.Box(new Point3d(20, 0, 0), 10, 10, 10))
        {
            scene.AddRange([a, b], MeshingOptions.Default);
            Clearance gap = Assert.Single(scene.FindClearances(maxDistance: 50.0).Results);
            Near(10.0, gap.Distance, 1e-9);
            Near(10.0, gap.OnFirst.X, 1e-9);
            Near(20.0, gap.OnSecond.X, 1e-9);
            Near(10.0, scene.DistanceBetween(0, 1, maxDistance: 50.0).Distance, 1e-9);
            Near(4.0, scene.DistanceBetween(0, 1, maxDistance: 4.0).Distance, 1e-12);
            Assert.Throws<SolidCoreException>(() => scene.DistanceBetween(0, 0));
            Assert.Throws<SolidCoreException>(() => scene.DistanceBetween(0, 9));
        }

        using (var scene = Scene.Create())
        using (var a = Shape.Box(10, 10, 10))
        using (var b = Shape.Box(new Point3d(5, 0, 0), 10, 10, 10))
        {
            scene.AddRange([a, b], MeshingOptions.Default);
            Near(0.0, Assert.Single(scene.FindClearances(maxDistance: 5.0).Results).Distance, 1e-12);
        }

        // Spheres: the mesh is inscribed, so the mesh gap is never under the true gap.
        using (var scene = Scene.Create())
        using (var a = Shape.Sphere(5.0))
        using (var moved = Shape.Sphere(new Point3d(20, 0, 0), 5.0))
        {
            scene.AddRange([a, moved], MeshingOptions.Fine);
            double d = Assert.Single(scene.FindClearances(maxDistance: 30.0).Results).Distance;
            Assert.InRange(d, 10.0 - 1e-9, 10.05);
        }
    }

    [Fact]
    public void PiercingClearanceReadsZero()
    {
        using var plate = Shape.Box(50, 50, 5);
        using var pin = Shape.Cylinder(new Point3d(12, 25, -17.5), 2, 40);
        using var scene = Scene.Create();
        scene.AddRange([plate, pin], MeshingOptions.Default);
        Clearance gap = Assert.Single(scene.FindClearances(maxDistance: 1.0).Results);
        Near(0.0, gap.Distance, 1e-12);
        Point3d at = gap.OnFirst;
        Assert.True(Math.Min(Math.Abs(at.Z), Math.Abs(at.Z - 5.0)) < 1e-9);
        Assert.True(Math.Sqrt(((at.X - 12) * (at.X - 12)) + ((at.Y - 25) * (at.Y - 25))) < 2.0 + 1e-9);
        Near(0.0, scene.DistanceBetween(0, 1).Distance, 1e-12);
        Assert.Single(scene.FindOverlaps().Results);
    }

    [Fact]
    public void PosedGapMatchesTheExactGap()
    {
        using var arm = Shape.Box(new Point3d(0, -5, -5), 100, 10, 10);
        using var post = Shape.Cylinder(new Point3d(40, 55, -20), 8, 40);
        using var scene = Scene.Create();
        scene.Add(arm, MeshingOptions.Default);
        scene.Add(post, MeshingOptions.Absolute(0.01));
        foreach (double angle in new[] { 0.2, 0.45, 0.61, 1.0 })
        {
            scene.SetPlacement(0, Point3d.Origin, Up, angle);
            using var turned = arm.Rotated(Point3d.Origin, Up, angle);
            DistanceResult exact = turned.DistanceTo(post);
            Clearance gap = Assert.Single(scene.FindClearances(maxDistance: 1000.0).Results);
            if (exact.Distance > 1e-6)
            {
                Assert.InRange(gap.Distance, exact.Lower - 1e-9, exact.Upper + 0.011);
            }
            else
            {
                Near(0.0, gap.Distance, 1e-12);
            }

            Point3d w = gap.OnFirst;
            double x = (w.X * Math.Cos(angle)) + (w.Y * Math.Sin(angle));
            double y = (-w.X * Math.Sin(angle)) + (w.Y * Math.Cos(angle));
            Assert.True(x > -1e-9 && x < 100 + 1e-9 && Math.Abs(y) < 5 + 1e-9 && Math.Abs(w.Z) < 5 + 1e-9);
        }

        scene.ResetPlacement(0);
        BoundingBox rest = scene.GetPart(0).PaddedBounds;
        scene.SetPlacement(0, Point3d.Origin, Up, 0.9);
        scene.SetPlacement(0, Point3d.Origin, Up, 0.0);
        Assert.Equal(rest, scene.GetPart(0).PaddedBounds);
    }

    [Fact]
    public void SharedGeometryAndInstances()
    {
        using var ball = Shape.Sphere(10.0);
        using var block = Shape.Box(new Point3d(30, -10, -10), 20, 20, 20);
        MeshingOptions fine = MeshingOptions.Absolute(0.05);

        using var first = Scene.Create();
        first.Add(ball, fine);
        first.Add(block, MeshingOptions.Default);
        Assert.False(first.GetPart(0).SharesGeometry);

        using var second = Scene.Create();
        second.Add(ball, fine);
        second.Add(block, MeshingOptions.Default);
        Assert.True(second.GetPart(0).SharesGeometry);
        Assert.True(second.GetPart(1).SharesGeometry);
        Assert.Equal(first.GetPart(0).TriangleCount, second.GetPart(0).TriangleCount);
        Assert.Equal(first.DistanceBetween(0, 1).Distance, second.DistanceBetween(0, 1).Distance);

        // The same shape again: an instance of its first part, posed independently.
        int again = second.Add(ball, fine);
        Assert.True(second.GetPart(again).SharesGeometry);
        second.SetPlacement(again, Point3d.Origin, default, 0.0, new Vector3d(0, 0, 50));
        using var lifted = ball.Translated(new Vector3d(0, 0, 50));
        double exact = lifted.DistanceTo(block).Distance;
        double meshed = second.DistanceBetween(again, 1).Distance;
        Assert.InRange(meshed, exact - 1e-9, exact + 0.06);

        int placed = second.AddInstance(0, Point3d.Origin, Up, Math.PI, new Vector3d(-100, 0, 0));
        Assert.True(second.GetPart(placed).SharesGeometry);
        Near(-110.0, second.GetPart(placed).PaddedBounds.Min.X, 0.1);

        // A coarser mesh of the same body is different geometry: a new BVH.
        using var coarse = Scene.Create();
        coarse.Add(ball, MeshingOptions.Absolute(1.0));
        Assert.False(coarse.GetPart(0).SharesGeometry);
        Assert.True(coarse.GetPart(0).TriangleCount < first.GetPart(0).TriangleCount);
    }

    [Fact]
    public void ClearancesBetweenSets()
    {
        using var a = Shape.Box(10, 10, 10);
        using var b = Shape.Box(new Point3d(20, 0, 0), 10, 10, 10);
        using var c = Shape.Box(new Point3d(35, 0, 0), 10, 10, 10);
        using var d = Shape.Box(new Point3d(500, 0, 0), 10, 10, 10);
        using var scene = Scene.Create();
        scene.AddRange([a, b, c, d], MeshingOptions.Default);

        (Clearance[] others, SceneStats stats) = scene.FindClearances([0], [], 100.0);
        Assert.Equal(3, stats.PairsTotal);
        Assert.Equal(1, stats.PairsRejected);
        Assert.Equal(2, others.Length);
        Assert.All(others, g => Assert.Equal(0, g.FirstPart));
        Near(10.0, others.Single(g => g.SecondPart == 1).Distance, 1e-9);
        Near(25.0, others.Single(g => g.SecondPart == 2).Distance, 1e-9);

        Assert.Equal(2, scene.FindClearances([0], [1, 2, 3], 100.0).Results.Length);

        (Clearance[] both, SceneStats bothStats) = scene.FindClearances([0, 1], [1, 2], 100.0);
        Assert.Equal(2, bothStats.PairsTotal);
        Assert.Equal(2, both.Length);
        Near(5.0, both.Single(g => g.FirstPart == 1).Distance, 1e-9);
        Near(scene.DistanceBetween(0, 2).Distance, both.Single(g => g.FirstPart == 0).Distance, 1e-12);

        scene.SetPlacement(0, Point3d.Origin, Up, 0.0, new Point3d(5, 0, 0));
        Near(5.0, Assert.Single(scene.FindClearances([0], [1], 100.0).Results).Distance, 1e-9);
        scene.ResetPlacement(0);

        Assert.Throws<ArgumentException>(() => scene.FindClearances([], [1], 10.0));
        Assert.Throws<SolidCoreException>(() => scene.FindClearances([0], [9], 10.0));
        Assert.Throws<SolidCoreException>(() => scene.FindClearances([0, 1, 2, 3], [], 10.0));
    }

    [Fact]
    public void DirectionalCast()
    {
        var plusX = Vector3d.UnitX;
        var down = -Vector3d.UnitZ;

        using (var scene = Scene.Create())
        using (var a = Shape.Box(10, 10, 10))
        using (var b = Shape.Box(new Point3d(30, 3, 2), 10, 10, 10))
        {
            scene.AddRange([a, b], MeshingOptions.Default);
            CastResult r = scene.CastTranslation([0], [], plusX, 100.0);
            Assert.True(r.Hit);
            Near(20.0, r.Travel, 1e-9);
            Near(-1.0, r.Normal.X, 1e-9);
            Near(30.0, r.ContactPoint.X, 1e-9);
            Assert.Equal(1, r.StationaryPart);
            Assert.Equal(0, r.MovingPart);
            CastResult away = scene.CastTranslation([0], [], -plusX, 100.0);
            Assert.False(away.Hit);
            Assert.Equal(100.0, away.Travel);
            Assert.Equal(ContactFeature.None, away.Feature);
            Assert.Equal(-1, away.StationaryPart);

            Assert.Throws<SolidCoreException>(() => scene.CastTranslation([0], [], default, 10.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => scene.CastTranslation([0], [], plusX, 0.0));
        }

        using (var scene = Scene.Create())
        using (var a = Shape.Box(10, 10, 10))
        using (var b = Shape.Box(new Point3d(10, 0, 0), 10, 10, 10))
        {
            scene.AddRange([a, b], MeshingOptions.Default);
            CastResult into = scene.CastTranslation([0], [], plusX, 5.0);
            Assert.True(into.Hit);
            Near(0.0, into.Travel, 1e-9);
            Assert.False(scene.CastTranslation([0], [], Vector3d.UnitY, 5.0).Hit);
            Assert.False(scene.CastTranslation([0], [], -plusX, 5.0).Hit);
        }

        // A pin line to line in a bore slides freely; it stops on the plate below.
        using (var scene = Scene.Create())
        using (var block = Shape.Box(new Point3d(-15, -15, -20), 30, 30, 20))
        using (var bore = Shape.Cylinder(new Point3d(0, 0, -30), 5, 40))
        using (var housing = block - bore)
        using (var pin = Shape.Cylinder(new Point3d(0, 0, -20), 5, 30))
        using (var plate = Shape.Box(new Point3d(-20, -20, -35), 40, 40, 5))
        {
            scene.AddRange([housing, pin, plate], MeshingOptions.Default);
            Assert.False(scene.CastTranslation([1], [0], down, 50.0).Hit);
            CastResult stop = scene.CastTranslation([1], [], down, 50.0);
            Assert.True(stop.Hit);
            Near(10.0, stop.Travel, 1e-9);
            Assert.Equal(2, stop.StationaryPart);
            SweepResult crawl = scene.SweepTranslation([1], [0], down, 0.0, 5.0, threshold: 0.0, tolerance: 0.01, stopAtFirstHit: true);
            Near(0.0, crawl.FirstHitAt ?? double.NaN, 1e-12);
        }

        // Crossed ridges meet edge on edge.
        using (var scene = Scene.Create())
        using (var barA = Shape.Box(new Point3d(-20, -5, -5), 40, 10, 10))
        using (var ridgeA = barA.Rotated(Point3d.Origin, Point3d.UnitX, Math.PI / 4.0))
        using (var upper = ridgeA.Translated(new Point3d(0, 0, 20)))
        using (var barB = Shape.Box(new Point3d(-5, -20, -5), 10, 40, 10))
        using (var lower = barB.Rotated(Point3d.Origin, Point3d.UnitY, Math.PI / 4.0))
        {
            scene.AddRange([upper, lower], MeshingOptions.Default);
            CastResult r = scene.CastTranslation([0], [], down, 50.0);
            Near(20.0 - (10.0 * Math.Sqrt(2.0)), r.Travel, 1e-9);
            Assert.Equal(ContactFeature.EdgeOnEdge, r.Feature);
            Near(0.0, r.ContactPoint.X, 1e-9);
            Near(0.0, r.ContactPoint.Y, 1e-9);
        }

        // Posed, curved and oblique: moving the travel brings the meshes into contact.
        using (var scene = Scene.Create())
        using (var ball = Shape.Sphere(8.0))
        using (var target = Shape.Box(new Point3d(20, -15, -15), 30, 30, 30))
        {
            scene.AddRange([ball, target], MeshingOptions.Absolute(0.05));
            var pivot = new Point3d(1, 2, 3);
            var axis = new Vector3d(0.3, 0.5, 0.8);
            const double turn = 0.7;
            var skew = new Vector3d(1.0, 0.3, -0.2);
            Vector3d unit = skew.Normalized();
            scene.SetPlacement(0, pivot, axis, turn);
            CastResult r = scene.CastTranslation([0], [], skew, 100.0);
            Assert.True(r.Hit);
            Assert.True(r.Travel > 1.0);
            scene.SetPlacement(0, pivot, axis, turn, unit * r.Travel);
            Assert.True(scene.DistanceBetween(0, 1).Distance < 1e-6);
            scene.SetPlacement(0, pivot, axis, turn, unit * (r.Travel - 0.01));
            Assert.True(scene.DistanceBetween(0, 1).Distance > 0.005);
            scene.SetPlacement(0, pivot, axis, turn);
            SweepResult stepped = scene.SweepTranslation([0], [], skew, 0.0, 100.0, threshold: 0.0, tolerance: 0.001, stopAtFirstHit: true);
            Near(r.Travel, stepped.FirstHitAt ?? double.NaN, 0.002);
        }
    }

    [Fact]
    public void SlidingFitSweep()
    {
        using var block = Shape.Box(new Point3d(-15, -15, -20), 30, 30, 20);
        using var bore = Shape.Cylinder(new Point3d(0, 0, -30), 5, 40);
        using var housing = block - bore;
        using var shaft = Shape.Cylinder(new Point3d(0, 0, -20), 5, 30);
        using var arm = Shape.Box(new Point3d(5, -5, 2), 55, 10, 8);
        using var post = Shape.Cylinder(new Point3d(0, 40, 0), 5, 12);
        using var scene = Scene.Create();
        scene.AddRange([housing, shaft, arm, post], MeshingOptions.Absolute(0.02));
        double contact = Math.Acos(0.25);

        SweepResult naive = scene.SweepRotation([1, 2], [], Point3d.Origin, Up, 0.0, Math.PI / 2.0, threshold: 0.0, tolerance: 0.001, stopAtFirstHit: true);
        Near(0.0, naive.FirstHitAt ?? double.NaN, 1e-12);

        SweepResult judged = scene.SweepRotation(
            [1, 2], [], Point3d.Origin, Up, 0.0, Math.PI / 2.0, threshold: 0.0, tolerance: 0.001,
            stopAtFirstHit: true, minStep: 0.01, contactVolume: 50.0);
        Assert.True(judged.Hit, judged.ToString());
        Assert.InRange(judged.FirstHitAt ?? double.NaN, contact - 1e-3, contact + 0.06);
        Assert.True(judged.ContactPoses > 0);
        Assert.True(judged.FlooredSteps > 0);
        Assert.True(judged.Steps < (contact / 0.01) + 20.0);
        Near(0.0, judged.FirstTouchAt ?? double.NaN, 1e-12);

        SweepResult clear = scene.SweepRotation([2], [3], Point3d.Origin, Up, 0.0, -0.5, threshold: 0.0, refineMinimum: true);
        Assert.False(clear.Hit);
        Assert.Null(clear.FirstHitAt);
        Assert.True(clear.MinDistanceLowerBound <= clear.MinDistance);
        Assert.Equal(2, clear.MovingPart);
        Assert.Equal(3, clear.StationaryPart);
    }

    /// <summary>
    /// OverlapVolume on kernel-meshed solids against the exact boolean volume: a mesh that is not
    /// watertight across face boundaries shows as skipped scanlines and a low volume.
    /// </summary>
    [Theory]
    [InlineData("parallel cylinders")]
    [InlineData("crossed cylinders")]
    [InlineData("box and sphere")]
    [InlineData("filleted block")]
    [InlineData("two boxes")]
    public void OverlapVolumeOfKernelMeshesMatchesTheBoolean(string name)
    {
        (Shape a, Shape b) = name switch
        {
            "parallel cylinders" => (Shape.Cylinder(10, 40), Shape.Cylinder(new Point3d(8, 0, 0), 10, 40)),
            "crossed cylinders" => (Shape.Cylinder(new Point3d(0, 0, -20), 10, 40), Rotate(Shape.Cylinder(new Point3d(0, 0, -20), 10, 40))),
            "box and sphere" => (Shape.Box(20, 20, 20), Shape.Sphere(new Point3d(20, 10, 10), 10)),
            "two boxes" => (Shape.Box(30, 30, 30), Shape.Box(new Point3d(20, 20, 20), 30, 30, 30)),
            _ => (Filleted(), Shape.Box(new Point3d(20, 20, 20), 30, 30, 30)),
        };

        using (a)
        using (b)
        using (var common = a.Intersect(b))
        using (var scene = Scene.Create())
        {
            double exact = common.GetVolume();
            scene.AddRange([a, b], MeshingOptions.Default);
            foreach (int resolution in new[] { 64, 128 })
            {
                OverlapVolume v = scene.OverlapVolume(0, 1, resolution);
                double error = (v.Volume - exact) / exact;
                output.WriteLine(
                    $"{name}, resolution {resolution}: mesh {v.Volume:F3} vs exact {exact:F3} ({error:P3}); rays {v.Rays}, skipped {v.RaysSkipped} ({v.SkippedFraction:P2}); triangles {scene.GetPart(0).TriangleCount}+{scene.GetPart(1).TriangleCount}");
                Assert.True(v.RaysSkipped == 0, $"{name}: {v.RaysSkipped} scanlines skipped");
                if (name == "two boxes")
                {
                    Assert.Equal(exact, v.Volume, 9);   // planar overlap: exact, no lost row
                }
                Assert.True(Math.Abs(error) < 0.02, $"{name}: {v.Volume} vs {exact} ({error:P3})");
            }
        }

        static Shape Rotate(Shape s)
        {
            using (s)
            {
                return s.Rotated(Point3d.Origin, Vector3d.UnitX, Math.PI / 2.0);
            }
        }

        static Shape Filleted()
        {
            using var block = Shape.Box(30, 30, 30);
            return block.Fillet(3.0);
        }
    }

    [Fact]
    public void DisposedSceneRefusesUse()
    {
        var scene = Scene.Create();
        scene.Dispose();
        scene.Dispose();
        Assert.Throws<ObjectDisposedException>(() => scene.Count);
    }
}
