namespace MechFaber.CadKernel.SolidCore.Tests;

/// <summary>
/// The MechFaber.CadKernel.OCCT members added last (Slab, ToNurbs, Revolved, the mesh summary,
/// GetOptimalBoundingBoxFast, OcctRuntime), each against a closed form or an exact count.
/// </summary>
public sealed class CompatibilityTests
{
    private static void Close(double expected, double actual, double relative)
    {
        double scale = Math.Max(1.0, Math.Abs(expected));
        Assert.True(
            Math.Abs(expected - actual) <= relative * scale,
            $"expected {expected:R}, got {actual:R} (difference {actual - expected:G3})");
    }

    private static void SameBox(BoundingBox expected, BoundingBox actual, double tolerance)
    {
        Close(expected.Min.X, actual.Min.X, tolerance);
        Close(expected.Min.Y, actual.Min.Y, tolerance);
        Close(expected.Min.Z, actual.Min.Z, tolerance);
        Close(expected.Max.X, actual.Max.X, tolerance);
        Close(expected.Max.Y, actual.Max.Y, tolerance);
        Close(expected.Max.Z, actual.Max.Z, tolerance);
    }

    // ------------------------------------------------------------------ Slab

    [Fact]
    public void SlabAlongZIsACentredSquarePlate()
    {
        using var slab = Shape.Slab(new Point3d(1, 2, 3), new Vector3d(0, 0, 1), 10, 0.5);
        MassProperties m = slab.GetMassProperties();
        Close(10 * 10 * 0.5, m.Volume, 1e-12);
        Close((2 * 100) + (4 * 10 * 0.5), m.Area, 1e-12);
        Close(1, m.Centroid.X, 1e-12);
        Close(2, m.Centroid.Y, 1e-12);
        Close(3, m.Centroid.Z, 1e-12);
        BoundingBox box = slab.GetBoundingBox();
        Close(2.75, box.Min.Z, 1e-12);
        Close(3.25, box.Max.Z, 1e-12);
        Assert.True(slab.IsSolid);
        Assert.Equal(6, slab.Count(ShapeType.Face));
    }

    [Fact]
    public void SlabOnASkewAxisHasItsThicknessAlongTheAxis()
    {
        var point = new Point3d(5, -3, 2);
        var axis = new Vector3d(1, 2, 2); // |axis| = 3
        using var slab = Shape.Slab(point, axis, 8, 2);
        Close(8 * 8 * 2, slab.GetVolume(), 1e-12);
        Close((2 * 64) + (4 * 8 * 2), slab.GetSurfaceArea(), 1e-12);

        Vector3d n = axis.Normalized();
        Assert.Equal(PointClass.Inside, slab.Classify(point + (n * 0.9)));
        Assert.Equal(PointClass.Inside, slab.Classify(point + (n * -0.9)));
        Assert.Equal(PointClass.Outside, slab.Classify(point + (n * 1.1)));
        Assert.Equal(PointClass.Outside, slab.Classify(point + (n * -1.1)));
        Assert.Equal(PointClass.OnBoundary, slab.Classify(point + n));

        // across the plate the slab reaches the square's half side, 4
        Vector3d u = n.AnyPerpendicular();
        Assert.Equal(PointClass.Inside, slab.Classify(point + (u * 3.9)));
        Assert.Equal(PointClass.Outside, slab.Classify(point + (u * 4.1)));
    }

    [Fact]
    public void SlabDefaultThicknessIsHalfAUnit()
    {
        using var slab = Shape.Slab(Point3d.Origin, new Vector3d(1, 0, 0), 4);
        Close(4 * 4 * 0.5, slab.GetVolume(), 1e-12);
        BoundingBox box = slab.GetBoundingBox();
        SameBox(new BoundingBox(new Point3d(-0.25, -2, -2), new Point3d(0.25, 2, 2)), box, 1e-12);
    }

    [Fact]
    public void SlabRejectsBadArguments()
    {
        Assert.Throws<ArgumentException>(() => Shape.Slab(Point3d.Origin, default, 1));
        Assert.Throws<ArgumentOutOfRangeException>(() => Shape.Slab(Point3d.Origin, new Vector3d(0, 0, 1), 0));
        Assert.Throws<ArgumentOutOfRangeException>(() => Shape.Slab(Point3d.Origin, new Vector3d(0, 0, 1), 1, -1));
    }

    // ------------------------------------------------------------------ ToNurbs

    [Fact]
    public void ToNurbsKeepsABoxAndLeavesNoPlane()
    {
        using var box = Shape.Box(new Point3d(1, 2, 3), 20, 10, 5);
        using var nurbs = box.ToNurbs();
        Close(1000, nurbs.GetVolume(), 1e-12);
        Close(2 * (200 + 100 + 50), nurbs.GetSurfaceArea(), 1e-12);
        SameBox(new BoundingBox(new Point3d(1, 2, 3), new Point3d(21, 12, 8)), nurbs.GetBoundingBox(), 1e-12);
        FaceInfo[] faces = nurbs.GetFaceMap();
        Assert.Equal(6, faces.Length);
        Assert.All(faces, f => Assert.Equal(SurfaceType.BSpline, f.SurfaceType));
        Assert.True(nurbs.IsValid);
    }

    [Fact]
    public void ToNurbsKeepsACylinderExactly()
    {
        using var cylinder = Shape.Cylinder(5, 10);
        using var nurbs = cylinder.ToNurbs();
        Close(Math.PI * 25 * 10, nurbs.GetVolume(), 1e-9);
        // the kernel integrates a rational-spline face's area to about 3e-7 (the volume to 1e-9)
        Close((2 * Math.PI * 5 * 10) + (2 * Math.PI * 25), nurbs.GetSurfaceArea(), 1e-6);
        SameBox(new BoundingBox(new Point3d(-5, -5, 0), new Point3d(5, 5, 10)), nurbs.GetBoundingBox(), 1e-9);
        Assert.All(nurbs.GetFaceMap(), f => Assert.False(f.IsAnalytic, f.ToString()));
    }

    [Fact]
    public void ToNurbsKeepsASphereExactly()
    {
        using var sphere = Shape.Sphere(7);
        using var nurbs = sphere.ToNurbs();
        Close(4.0 / 3.0 * Math.PI * 343, nurbs.GetVolume(), 1e-9);
        Close(4 * Math.PI * 49, nurbs.GetSurfaceArea(), 1e-6);
        SameBox(new BoundingBox(new Point3d(-7, -7, -7), new Point3d(7, 7, 7)), nurbs.GetBoundingBox(), 1e-9);
    }

    // ------------------------------------------------------------------ Revolved

    private static Shape Disc() =>
        Shape.PlanarFace([Curve.Circle(new Point3d(10, 0, 0), new Vector3d(0, 1, 0), 2)]);

    private static Shape Rectangle() =>
        Shape.PlanarFace(Curve.Polygon(new Point3d(3, 0, 0), new Point3d(5, 0, 0), new Point3d(5, 0, 4), new Point3d(3, 0, 4)));

    [Fact]
    public void RevolvingADiscGivesPappusTorus()
    {
        using var disc = Disc();
        using var torus = disc.Revolved(Point3d.Origin, new Vector3d(0, 0, 1), 2 * Math.PI);

        // Pappus: V = 2π d A, S = 2π d L, d = 10, r = 2
        Close(2 * Math.PI * 10 * Math.PI * 4, torus.GetVolume(), 1e-9);
        Close(2 * Math.PI * 10 * 2 * Math.PI * 2, torus.GetSurfaceArea(), 1e-9);
        SameBox(new BoundingBox(new Point3d(-12, -12, -2), new Point3d(12, 12, 2)), torus.GetBoundingBox(), 1e-9);
        Assert.True(torus.IsSolid);
    }

    [Fact]
    public void RevolvingByZeroIsAFullTurn()
    {
        using var disc = Disc();
        using var torus = disc.Revolved(Point3d.Origin, new Vector3d(0, 0, 1), 0);
        Close(8 * Math.PI * Math.PI * 10, torus.GetVolume(), 1e-9);
    }

    [Fact]
    public void RevolvingARectangleAQuarterTurnEitherWay()
    {
        using var face = Rectangle();

        // a quarter of the tube 3 <= r <= 5, 0 <= z <= 4: (π/4)(5² - 3²)·4 = 16π
        using var ccw = face.Revolved(Point3d.Origin, new Vector3d(0, 0, 1), Math.PI / 2);
        Close(16 * Math.PI, ccw.GetVolume(), 1e-9);
        Close((2 * 8) + (Math.PI / 4 * 16 * 2) + (Math.PI / 2 * (5 + 3) * 4), ccw.GetSurfaceArea(), 1e-9);
        SameBox(new BoundingBox(new Point3d(0, 0, 0), new Point3d(5, 5, 4)), ccw.GetBoundingBox(), 1e-9);

        using var cw = face.Revolved(Point3d.Origin, new Vector3d(0, 0, 1), -Math.PI / 2);
        Close(16 * Math.PI, cw.GetVolume(), 1e-9);
        SameBox(new BoundingBox(new Point3d(0, -5, 0), new Point3d(5, 0, 4)), cw.GetBoundingBox(), 1e-9);
    }

    [Fact]
    public void RevolvingASolidIsRefused()
    {
        using var box = Shape.Box(new Point3d(1, 0, 0), 1, 1, 1);
        var e = Assert.Throws<SolidCoreException>(() => box.Revolved(Point3d.Origin, new Vector3d(0, 0, 1), Math.PI));
        Assert.Equal(SolidCoreErrorKind.InvalidArgument, e.Kind);
        Assert.Throws<ArgumentException>(() => box.Revolved(Point3d.Origin, default, Math.PI));
    }

    // ------------------------------------------------------------------ mesh summary

    [Fact]
    public void MeshOfABoxCountsTwoTrianglesAndFourNodesPerFace()
    {
        using var box = Shape.Box(10, 20, 30);
        MeshSummary before = box.GetMeshSummary();
        Assert.Equal(0, before.TriangleCount);
        Assert.Equal(0, before.NodeCount);
        Assert.Equal(6, before.FacesTotal);
        Assert.Equal(0.0, before.MaxDeflection);
        Assert.False(before.IsComplete);
        Assert.Equal(0, box.Measure().TriangleCount);

        MeshSummary s = box.Mesh();
        Assert.Equal(12, s.TriangleCount);
        Assert.Equal(24, s.NodeCount);
        Assert.Equal(6, s.FacesMeshed);
        Assert.Equal(6, s.FacesTotal);
        Assert.True(s.IsComplete);
        Assert.True(s.Remeshed);

        // Default is 0.4 % of the box diagonal √(10² + 20² + 30²)
        Close(0.004 * Math.Sqrt(1400), s.MaxDeflection, 1e-12);

        Assert.Equal(12, box.Measure().TriangleCount);
        MeshSummary after = box.GetMeshSummary();
        Assert.Equal(s.TriangleCount, after.TriangleCount);
        Assert.False(after.Remeshed);
    }

    [Fact]
    public void MeshKeepsAFineEnoughMeshUnlessForced()
    {
        using var sphere = Shape.Sphere(7);
        MeshSummary fine = sphere.Mesh(MeshingOptions.Absolute(0.05));
        Assert.True(fine.Remeshed);
        Assert.Equal(0.05, fine.MaxDeflection);
        Assert.True(fine.IsComplete);

        // the summary is the snapshot's
        using TriangleMesh snapshot = sphere.Tessellate(MeshingOptions.Absolute(0.05));
        Assert.Equal(snapshot.TriangleCount, fine.TriangleCount);
        Assert.Equal(snapshot.VertexCount, fine.NodeCount);

        // the same request again, and a coarser one unforced: kept
        MeshSummary same = sphere.Mesh(MeshingOptions.Absolute(0.05));
        Assert.False(same.Remeshed);
        Assert.Equal(fine.TriangleCount, same.TriangleCount);
        MeshSummary coarseKept = sphere.Mesh(MeshingOptions.Absolute(0.5));
        Assert.False(coarseKept.Remeshed);
        Assert.Equal(0.05, coarseKept.MaxDeflection);
        Assert.Equal(fine.TriangleCount, coarseKept.TriangleCount);

        // forced, the coarser one replaces it
        MeshSummary coarse = sphere.Mesh(MeshingOptions.Absolute(0.5), force: true);
        Assert.True(coarse.Remeshed);
        Assert.Equal(0.5, coarse.MaxDeflection);
        Assert.True(coarse.TriangleCount < fine.TriangleCount, $"{coarse} vs {fine}");
        Assert.Equal(coarse.TriangleCount, sphere.Measure().TriangleCount);

        // within 10 % either way counts as the same even when forced
        Assert.False(sphere.Mesh(MeshingOptions.Absolute(0.52), force: true).Remeshed);

        // a finer request always meshes
        MeshSummary finer = sphere.Mesh(MeshingOptions.Absolute(0.1));
        Assert.True(finer.Remeshed);
        Assert.Equal(0.1, finer.MaxDeflection);
        MeshSummary held = sphere.GetMeshSummary();
        Assert.False(held.Remeshed);
        Assert.Equal(finer.TriangleCount, held.TriangleCount);
        Assert.Equal(finer.NodeCount, held.NodeCount);
        Assert.Equal(0.1, held.MaxDeflection);
    }

    [Fact]
    public void SceneAddWithoutOptionsReusesTheShapesMesh()
    {
        using var sphere = Shape.Sphere(7);
        MeshSummary meshed = sphere.Mesh(MeshingOptions.Absolute(0.02), force: true);
        using var scene = Scene.Create();
        int part = scene.Add(sphere);
        Assert.Equal(meshed.TriangleCount, scene.GetPart(part).TriangleCount);

        // an unmeshed shape still gets the default
        using var other = Shape.Sphere(7);
        int fresh = scene.Add(other);
        using TriangleMesh expected = other.Tessellate(MeshingOptions.Default);
        Assert.Equal(expected.TriangleCount, scene.GetPart(fresh).TriangleCount);
        Assert.NotEqual(meshed.TriangleCount, expected.TriangleCount);
    }

    [Fact]
    public void NullOptionsReuseTheLastMesh()
    {
        using var sphere = Shape.Sphere(7);
        using (TriangleMesh fresh = sphere.Tessellate(null))
        using (TriangleMesh byDefault = Shape.Sphere(7).Tessellate(MeshingOptions.Default))
        {
            Assert.Equal(byDefault.TriangleCount, fresh.TriangleCount);
        }

        MeshSummary meshed = sphere.Mesh(MeshingOptions.Absolute(0.5), force: true);
        using TriangleMesh again = sphere.Tessellate(null);
        Assert.Equal(meshed.TriangleCount, again.TriangleCount);
        Assert.Equal(meshed.NodeCount, again.VertexCount);

        // STL and GLB writers with null options write the last mesh's own triangles
        byte[] stl = sphere.ToStlBytes();
        Assert.Equal(84 + 50 * meshed.TriangleCount, stl.Length);
        Assert.Equal(meshed.TriangleCount, BitConverter.ToInt32(stl, 80));
        byte[] glb = GltfExporter.Encode([new NamedShape(sphere, "s")]);
        GltfPart part = Assert.Single(GltfImporter.Read(glb).Parts);
        Assert.Equal(meshed.TriangleCount, part.Indices.Length / 3);

        // an unmeshed shape still gets the display tolerance
        using var plain = Shape.Sphere(7);
        Assert.Equal(GltfExporter.Encode([new NamedShape(plain, "s")], null), GltfExporter.Encode([new NamedShape(Shape.Sphere(7), "s")]));
    }

    [Fact]
    public void WritersKeepEachShapesOwnMeshTolerance()
    {
        using var coarse = Shape.Sphere(7);
        using var fine = Shape.Cylinder(new Point3d(30, 0, 0), 5, 12);
        using var never = Shape.Torus(new Point3d(-30, 0, 0), 6, 1.5);
        using TriangleMesh a = coarse.Tessellate(MeshingOptions.Absolute(0.5));
        using TriangleMesh b = fine.Tessellate(MeshingOptions.Absolute(0.002));
        using TriangleMesh c = Shape.Torus(new Point3d(-30, 0, 0), 6, 1.5).Tessellate(null);
        Assert.True(b.TriangleCount > a.TriangleCount);

        // null options: every shape exactly as Tessellate meshed it (the unmeshed one as Tessellate(null))
        GltfScene scene = GltfImporter.Read(GltfExporter.Encode(
            [new NamedShape(coarse, "coarse"), new NamedShape(fine, "fine"), new NamedShape(never, "never")]));
        Assert.Equal([a.TriangleCount, b.TriangleCount, c.TriangleCount], scene.Parts.Select(p => p.Indices.Length / 3));
        Assert.Equal([a.VertexCount, b.VertexCount, c.VertexCount], scene.Parts.Select(p => p.Positions.Length / 3));
        Assert.Equal(84 + 50 * b.TriangleCount, fine.ToStlBytes().Length);

        string path = Path.Combine(Path.GetTempPath(), $"solidcore-net-{Guid.NewGuid():N}.stl");
        try
        {
            coarse.SaveStl(path);
            Assert.Equal(84 + 50 * a.TriangleCount, new FileInfo(path).Length);
        }
        finally
        {
            File.Delete(path);
        }
    }

    [Fact]
    public void SetPlacementWithADefaultTranslationResolves()
    {
        using var box = Shape.Box(1, 1, 1);
        using var scene = Scene.Create();
        int part = scene.Add(box, MeshingOptions.Default);
        scene.SetPlacement(part, Point3d.Origin, new Vector3d(0, 0, 1), Math.PI / 2, default);
        scene.SetPlacement(part, Point3d.Origin, new Vector3d(0, 0, 1), Math.PI / 2);
    }

    [Fact]
    public void OcctVersionShimReportsTheLibrary()
    {
        Assert.Equal(SolidCoreRuntime.Version, Occt.KernelVersionString);
        Assert.Equal(Version.Parse(SolidCoreRuntime.Version), Occt.KernelVersion);
        Occt.ReleaseThreadState();
    }

    // ------------------------------------------------------------------ bounds

    [Fact]
    public void OptimalBoundingBoxFastIsTheExactBox()
    {
        using var box = Shape.Box(new Point3d(1, 2, 3), 10, 20, 30);
        (BoundingBox bounds, BoundsSearch search) = box.GetOptimalBoundingBoxFast(0, BoundsStrategy.Auto);
        Assert.Equal(new BoundingBox(new Point3d(1, 2, 3), new Point3d(11, 22, 33)), bounds);
        Assert.Equal(6, search.FacesTotal);
        Assert.Equal(6, search.FacesEvaluated);
        Assert.Equal(0.0, search.CullRate);
        Assert.Equal(BoundsStrategy.Flat, search.StrategyUsed);
        Assert.Equal(1, search.ThreadsUsed);
        Assert.Throws<ArgumentOutOfRangeException>(() => box.GetOptimalBoundingBoxFast(-1));

        using var sphere = Shape.Sphere(new Point3d(1, 1, 1), 7);
        SameBox(new BoundingBox(new Point3d(-6, -6, -6), new Point3d(8, 8, 8)), sphere.GetOptimalBoundingBoxFast(1, BoundsStrategy.Cull).Bounds, 1e-12);
    }

    // ------------------------------------------------------------------ runtime

    [Fact]
    public void RuntimeReportsTheLibrary()
    {
        SolidCoreRuntime.Initialize();
        SolidCoreRuntime.Initialize();
        Assert.True(SolidCoreRuntime.IsInitialized);
        Assert.Matches(@"^\d+\.\d+\.\d+$", SolidCoreRuntime.Version);
        Assert.Equal(SolidCoreRuntime.ExpectedAbiVersion, SolidCoreRuntime.AbiVersion);
        Assert.True(SolidCoreRuntime.HasDraco);
        Assert.Equal(GltfExporter.IsDracoAvailable, SolidCoreRuntime.HasDraco);
    }

    [Fact]
    public void OcctRuntimeShimForwards()
    {
        OcctRuntime.Initialize();
        Assert.True(OcctRuntime.IsWarmedUp);
        OcctVerbosity was = OcctRuntime.Verbosity;
        try
        {
            OcctRuntime.SetVerbosity(OcctVerbosity.Failures);
            Assert.Equal(OcctVerbosity.Failures, OcctRuntime.Verbosity);
        }
        finally
        {
            OcctRuntime.SetVerbosity(was);
        }

        Assert.Throws<ArgumentOutOfRangeException>(() => OcctRuntime.SetVerbosity((OcctVerbosity)9));
        Assert.False(string.IsNullOrEmpty(OcctRuntime.ThreadingGuidance));
    }
}
