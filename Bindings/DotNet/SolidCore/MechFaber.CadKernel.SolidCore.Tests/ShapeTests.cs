namespace MechFaber.CadKernel.SolidCore.Tests;

public sealed class ShapeTests
{
    private static void Close(double expected, double actual, double relative)
    {
        double scale = Math.Max(1.0, Math.Abs(expected));
        Assert.True(
            Math.Abs(expected - actual) <= relative * scale,
            $"expected {expected:R}, got {actual:R} (difference {actual - expected:G3}, allowed {relative * scale:G3})");
    }

    private static void Close(Point3d expected, Point3d actual, double tolerance)
    {
        Assert.True(expected.DistanceTo(actual) <= tolerance, $"expected {expected}, got {actual}");
    }

    [Fact]
    public void NativeLibraryLoadsWithTheExpectedAbi()
    {
        Assert.Equal(SolidCoreNative.ExpectedAbiVersion, SolidCoreNative.AbiVersion);
    }

    [Fact]
    public void BoxVolumeAndBoundingBox()
    {
        using var box = Shape.Box(10, 20, 30);
        Close(6000.0, box.GetVolume(), 1e-12);
        Measurement m = box.Measure();
        Close(6000.0, m.Volume, 1e-12);
        Close(2.0 * ((10 * 20) + (20 * 30) + (10 * 30)), m.Area, 1e-12);
        Close(new Point3d(5, 10, 15), m.Centroid, 1e-9);
        Assert.Equal(new BoundingBox(new Point3d(0, 0, 0), new Point3d(10, 20, 30)), box.GetBoundingBox());
        Assert.Equal(box.GetBoundingBox(), m.Bounds);
        Assert.Equal((6, 12, 8), box.Counts());
        Assert.Equal(1, box.Count(ShapeType.Solid));
        Assert.Equal(1, box.Count(ShapeType.Shell));
        Assert.Equal(6, box.Count(ShapeType.Wire));
        Assert.True(box.IsSolid);
        Assert.True(box.IsValid);
        Assert.Null(box.Check());
        Assert.Equal(ShapeType.Solid, box.Type);

        // Box inertia about the centroid, unit density: m (b² + c²) / 12.
        Close(6000.0 * ((20 * 20) + (30 * 30)) / 12.0, m.Ixx, 1e-9);
        Close(6000.0 * ((10 * 10) + (30 * 30)) / 12.0, m.Iyy, 1e-9);
        Close(6000.0 * ((10 * 10) + (20 * 20)) / 12.0, m.Izz, 1e-9);
    }

    [Fact]
    public void BoxAtACornerHasItsExactBounds()
    {
        using var box = Shape.Box(new Point3d(-1, 2, -3), 4, 5, 6);
        Assert.Equal(new BoundingBox(new Point3d(-1, 2, -3), new Point3d(3, 7, 3)), box.GetBoundingBox());
    }

    [Fact]
    public void CylinderVolumeIsExact()
    {
        using var cylinder = Shape.Cylinder(5, 10);
        Close(250.0 * Math.PI, cylinder.GetVolume(), 1e-9);
        BoundingBox b = cylinder.GetOptimalBoundingBox();
        Close(new Point3d(-5, -5, 0), b.Min, 1e-9);
        Close(new Point3d(5, 5, 10), b.Max, 1e-9);
    }

    [Fact]
    public void SphereConeTorusVolumes()
    {
        using var sphere = Shape.Sphere(3);
        Close(4.0 / 3.0 * Math.PI * 27.0, sphere.GetVolume(), 1e-9);
        using var cone = Shape.Cone(3, 1, 6);
        Close(Math.PI * 6.0 / 3.0 * (9 + 3 + 1), cone.GetVolume(), 1e-9);
        using var torus = Shape.Torus(5, 1);
        Close(2.0 * Math.PI * Math.PI * 5.0 * 1.0, torus.GetVolume(), 1e-9);
    }

    [Fact]
    public void BoxMinusCylinderVolume()
    {
        using var box = Shape.Box(new Point3d(-10, -10, 0), 20, 20, 10);
        using var cylinder = Shape.Cylinder(new Point3d(0, 0, -1), 5, 12);
        using var holed = box - cylinder;
        Close(4000.0 - (250.0 * Math.PI), holed.GetVolume(), 1e-9);
        Assert.True(holed.IsSolid);
        Assert.Null(holed.CheckValid());
        Assert.Equal(PointClass.Outside, holed.Classify(new Point3d(0, 0, 5)));
        Assert.Equal(PointClass.Inside, holed.Classify(new Point3d(8, 8, 5)));
    }

    [Fact]
    public void UnionOfDisjointBoxesKeepsBothLumps()
    {
        using var a = Shape.Box(10, 10, 10);
        using var b = Shape.Box(new Point3d(20, 0, 0), 10, 10, 10);
        using var both = a | b;
        Close(2000.0, both.GetVolume(), 1e-12);
        Assert.Equal(2, both.SolidCount);
        Assert.Equal(new BoundingBox(new Point3d(0, 0, 0), new Point3d(30, 10, 10)), both.GetBoundingBox());

        using var all = Shape.UnionAll([a, b]);
        Close(2000.0, all.GetVolume(), 1e-12);
    }

    [Fact]
    public void OverlappingUnionAndIntersection()
    {
        using var a = Shape.Box(10, 10, 10);
        using var b = Shape.Box(new Point3d(5, 5, 5), 10, 10, 10);
        using var u = a.Union(b);
        Close(2000.0 - 125.0, u.GetVolume(), 1e-12);
        using var i = a & b;
        Close(125.0, i.GetVolume(), 1e-12);
        using Shape? t = a.TryIntersect(b);
        Assert.NotNull(t);
    }

    [Fact]
    public void IntersectionOfDisjointBoxesIsEmptyResult()
    {
        using var a = Shape.Box(10, 10, 10);
        using var b = Shape.Box(new Point3d(20, 0, 0), 10, 10, 10);
        SolidCoreException e = Assert.Throws<SolidCoreException>(() => a.Intersect(b));
        Assert.Equal(SolidCoreErrorKind.EmptyResult, e.Kind);
        Assert.Equal("EmptyResult", e.Code);
        Assert.Equal(1, e.Status);
        Assert.Null(a.TryIntersect(b));
    }

    [Fact]
    public void InvalidArgumentsMapToInvalidArgument()
    {
        SolidCoreException e = Assert.Throws<SolidCoreException>(() => Shape.Box(-1, 2, 3));
        Assert.NotEqual(SolidCoreErrorKind.Unknown, e.Kind);
        Assert.False(string.IsNullOrEmpty(e.Code));
        Assert.False(string.IsNullOrEmpty(e.NativeMessage));
    }

    [Fact]
    public void FilletOfEveryCubeEdgeHasTheClosedFormVolume()
    {
        // Cube of side a, every edge rounded with radius r, spherical corners: the core cube
        // b = a - 2r, six face slabs b²r, twelve quarter cylinders, eight eighth spheres:
        // V = b³ + 6b²r + 3πbr² + (4/3)πr³ = a³ - 3(4 - π)r²(a - 2r) - (8 - 4π/3)r³.
        const double a = 10.0;
        const double r = 1.0;
        double expected = (a * a * a) - (3.0 * (4.0 - Math.PI) * r * r * (a - (2.0 * r))) - ((8.0 - (4.0 * Math.PI / 3.0)) * r * r * r);
        using var cube = Shape.Box(a, a, a);
        using var rounded = cube.Fillet(r);
        Close(expected, rounded.GetVolume(), 1e-7);
        Assert.Equal(new BoundingBox(new Point3d(0, 0, 0), new Point3d(a, a, a)), rounded.GetBoundingBox());
        Assert.Equal(26, rounded.Counts().Faces);
    }

    [Fact]
    public void ChamferVolumes()
    {
        using var cube = Shape.Box(10, 10, 10);

        // One edge: a prism of triangle d²/2 along the edge's length.
        using var one = cube.Chamfer(1.0, [0]);
        Close(1000.0 - (10.0 * 0.5), one.GetVolume(), 1e-9);

        // Every edge, each corner cut by one planar triangle: a³ - 6ad² + 16d³/3
        // (abc - 2d²(a + b + c) + 16d³/3 for a cube).
        using var all = cube.Chamfer(1.0);
        Close(1000.0 - 60.0 + 16.0 / 3.0, all.GetVolume(), 1e-9);
    }

    [Fact]
    public void ChamferEveryEdgeOfABoxCutsEachCornerWithOneTriangle()
    {
        // abc - 2d²(a + b + c) + 16d³/3 = 24000 - 1620 + 144 = 22524; 6 + 12 + 8 faces.
        using var box = Shape.Box(40, 30, 20);
        using var all = box.Chamfer(3.0);
        Close(40.0 * 30.0 * 20.0 - 2.0 * 9.0 * (40.0 + 30.0 + 20.0) + 16.0 * 27.0 / 3.0, all.GetVolume(), 1e-9);
        Assert.Equal(26, all.Counts().Faces);
    }

    [Fact]
    public void ShellVolume()
    {
        using var box = Shape.Box(10, 20, 30);
        int top = box.GetFaceProperties().MaxBy(f => f.Centroid.Z).Index;
        using var hollow = box.Shell(1.0, [top]);
        Close(6000.0 - (8.0 * 18.0 * 29.0), hollow.GetVolume(), 1e-9);
    }

    [Fact]
    public void SplitByAMidPlaneGivesTwoHalves()
    {
        using var box = Shape.Box(10, 20, 30);
        (Shape Behind, Shape Front)? halves = box.Split(new Point3d(0, 0, 15), Vector3d.UnitZ);
        Assert.NotNull(halves);
        (Shape behind, Shape front) = halves.Value;
        using (behind)
        using (front)
        {
            Close(3000.0, behind.GetVolume(), 1e-12);
            Close(3000.0, front.GetVolume(), 1e-12);
            BoundingBox below = behind.GetBoundingBox().Max.Z <= 15.0 ? behind.GetBoundingBox() : front.GetBoundingBox();
            Close(15.0, below.Max.Z, 1e-12);
        }

        Assert.Null(box.Split(new Point3d(0, 0, 100), Vector3d.UnitZ));
    }

    [Fact]
    public void TessellationIsWellFormed()
    {
        using var box = Shape.Box(new Point3d(-10, -10, 0), 20, 20, 10);
        using var cylinder = Shape.Cylinder(new Point3d(0, 0, -1), 5, 12);
        using var holed = box - cylinder;
        using TriangleMesh mesh = holed.Tessellate();
        Assert.True(mesh.TriangleCount > 0);
        Assert.Equal(3 * mesh.TriangleCount, mesh.Indices.Length);
        Assert.Equal(3 * mesh.VertexCount, mesh.VertexCoordinates.Length);
        foreach (int i in mesh.Indices)
        {
            Assert.InRange(i, 0, mesh.VertexCount - 1);
        }

        BoundingBox b = holed.GetBoundingBox();
        foreach (Point3d p in mesh.Vertices)
        {
            Assert.InRange(p.X, b.Min.X - 1e-9, b.Max.X + 1e-9);
            Assert.InRange(p.Z, b.Min.Z - 1e-9, b.Max.Z + 1e-9);
        }

        using TriangleMesh fine = holed.Tessellate(MeshingOptions.Absolute(0.01));
        Assert.True(fine.TriangleCount > mesh.TriangleCount);
    }

    [Fact]
    public void AnalysisMeshIsClosedWellShapedAndHonestAboutTheRest()
    {
        using var box = Shape.Box(new Point3d(-10, -10, 0), 20, 20, 10);
        using var cylinder = Shape.Cylinder(new Point3d(0, 0, -1), 5, 12);
        using var holed = box - cylinder;
        AnalysisMesh mesh = holed.MeshForAnalysis(new AnalysisMeshOptions(0.02));
        Assert.Empty(mesh.Shortfalls);
        Assert.Equal(mesh.TriangleCount, mesh.TriangleFaces.Length);
        Assert.Equal(holed.GetFaceMap().Length, mesh.TriangleFaces.ToArray().Distinct().Count());

        // Faces share their edges' vertices: every directed edge once, its reverse once.
        var directed = new HashSet<(int, int)>();
        double volume = 0;
        double smallest = 180;
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            int[] v = mesh.Indices.Slice(3 * t, 3).ToArray();
            Point3d[] p = [mesh.Vertices[v[0]], mesh.Vertices[v[1]], mesh.Vertices[v[2]]];
            volume += ((p[0].X * ((p[1].Y * p[2].Z) - (p[1].Z * p[2].Y))) - (p[0].Y * ((p[1].X * p[2].Z) - (p[1].Z * p[2].X)))
                + (p[0].Z * ((p[1].X * p[2].Y) - (p[1].Y * p[2].X)))) / 6;
            for (int i = 0; i < 3; i++)
            {
                Assert.True(directed.Add((v[i], v[(i + 1) % 3])));
                Point3d o = p[i], a = p[(i + 1) % 3], b = p[(i + 2) % 3];
                double ax = a.X - o.X, ay = a.Y - o.Y, az = a.Z - o.Z, bx = b.X - o.X, by = b.Y - o.Y, bz = b.Z - o.Z;
                double cos = ((ax * bx) + (ay * by) + (az * bz)) / Math.Sqrt(((ax * ax) + (ay * ay) + (az * az)) * ((bx * bx) + (by * by) + (bz * bz)));
                smallest = Math.Min(smallest, Math.Acos(Math.Clamp(cos, -1, 1)) * 180 / Math.PI);
            }
        }

        Assert.All(directed, e => Assert.Contains((e.Item2, e.Item1), directed));
        Assert.True(smallest >= 24.999, $"smallest angle {smallest}");
        Assert.Equal(4000 - (250 * Math.PI), volume, 4000 * 0.005);

        // Options reach the kernel as given: out of range is refused, not adjusted.
        Assert.Throws<SolidCoreException>(() => holed.MeshForAnalysis(new AnalysisMeshOptions(0.02, MinAngle: 40)));
        Assert.Throws<SolidCoreException>(() => holed.MeshForAnalysis(new AnalysisMeshOptions(0)));
        Assert.True(holed.MeshForAnalysis(new AnalysisMeshOptions(0.02, Size: 1)).TriangleCount > mesh.TriangleCount);

        // A wedge sharper than the angle asked is meshed and named.
        using var tool = Shape.Box(new Point3d(-20, 0, 0), 40, 40, 20).Rotated(Point3d.Origin, Vector3d.UnitX, -5 * Math.PI / 180);
        using var block = Shape.Box(new Point3d(-5, 0, -10), 10, 20, 10);
        using var sharp = block.Intersect(tool);
        Assert.NotEmpty(sharp.MeshForAnalysis(new AnalysisMeshOptions(0.02)).Shortfalls);
    }

    [Fact]
    public void StepRoundTripKeepsTheVolume()
    {
        using var box = Shape.Box(new Point3d(-10, -10, 0), 20, 20, 10);
        using var cylinder = Shape.Cylinder(new Point3d(0, 0, -1), 5, 12);
        using var holed = box - cylinder;
        string path = Path.Combine(Path.GetTempPath(), $"solidcore-net-{Guid.NewGuid():N}.step");
        try
        {
            holed.SaveStep(path, "plate");
            using var back = Shape.LoadStep(path);
            Close(holed.GetVolume(), back.GetVolume(), 1e-9);
            Assert.Equal(holed.Counts(), back.Counts());

            using ImportResult all = Shape.LoadStepAll(path);
            Assert.Equal(1, all.Count);
            Assert.Equal("plate", all.Names[0]);
        }
        finally
        {
            File.Delete(path);
        }
    }

    [Fact]
    public void StepExportOfSeveralNamedShapes()
    {
        using var a = Shape.Box(10, 10, 10);
        using var b = Shape.Sphere(new Point3d(30, 0, 0), 4);
        string text = Shape.WriteStep([new NamedShape(a, "block"), new NamedShape(b, "ball")], "two.step");
        Assert.StartsWith("ISO-10303-21;", text, StringComparison.Ordinal);
        using ImportResult read = Shape.ReadStep(text);
        Assert.Equal(2, read.Count);
        Assert.Contains("block", read.Names);
        Assert.Contains("ball", read.Names);
        double total = Enumerable.Range(0, read.Count).Sum(i => read[i].GetVolume());
        Close(1000.0 + (4.0 / 3.0 * Math.PI * 64.0), total, 1e-9);
    }

    [Fact]
    public void NativeBrepRoundTripIsLossless()
    {
        using var cube = Shape.Box(10, 10, 10);
        using var rounded = cube.Fillet(1.0, [0, 1, 2]);
        byte[] bytes = rounded.ToBrepBytes();
        Assert.NotEmpty(bytes);
        using var back = Shape.FromBrepBytes(bytes);
        Close(rounded.GetVolume(), back.GetVolume(), 1e-12);
        Assert.Equal(rounded.Counts(), back.Counts());
        Assert.Equal(rounded.GetBoundingBox(), back.GetBoundingBox());

        string path = Path.Combine(Path.GetTempPath(), $"solidcore-net-{Guid.NewGuid():N}.scb");
        try
        {
            rounded.SaveBrep(path);
            using var loaded = Shape.LoadBinBrep(path);
            Close(rounded.GetVolume(), loaded.GetVolume(), 1e-12);
        }
        finally
        {
            File.Delete(path);
        }
    }

    [Fact]
    public void NativeBrepFilesStandInForOcctBrepFiles()
    {
        Assert.Equal(".scbrep", Shape.NativeBrepExtension);
        using var plate = Shape.Box(40, 20, 10);
        using var bore = Shape.Cylinder(new Point3d(10, 10, -1), 3, 12);
        using var part = plate.Subtract(bore);
        byte[] bytes = part.ToBrepBytes();
        Assert.Equal(BrepFormat.Native, Shape.DetectBrepFormat(bytes));
        using (var back = Shape.FromBrepBytes(bytes))
        {
            // bit for bit: the decoded body encodes to the same bytes
            Assert.Equal(bytes, back.ToBrepBytes());
        }

        string dir = Path.Combine(Path.GetTempPath(), $"solidcore-net-{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        try
        {
            // every MechFaber.CadKernel.OCCT name writes and reads the one native format, under any extension
            string native = Path.Combine(dir, "part" + Shape.NativeBrepExtension);
            string legacy = Path.Combine(dir, "part.bbrep");
            string text = Path.Combine(dir, "part.brep");
            part.SaveBrep(native);
            part.SaveBinBrep(legacy, withTriangles: true);
            part.SaveBrep(text);
            Assert.Equal(bytes, File.ReadAllBytes(native));
            Assert.Equal(bytes, File.ReadAllBytes(legacy));
            Assert.Equal(BrepFormat.Native, Shape.DetectBrepFormat(text));
            foreach (string f in new[] { native, legacy, text })
            {
                using var a = Shape.LoadBrep(f);
                using var b = Shape.LoadBinBrep(f);
                Assert.Equal(bytes, a.ToBrepBytes());
                Assert.Equal(bytes, b.ToBrepBytes());
            }

            // OpenCascade's own files are recognised and refused (catchable, Kind Io, Code OcctBrep)
            string occtBinary = Path.Combine(dir, "occt.bbrep");
            File.WriteAllBytes(occtBinary, "\nOpen CASCADE Topology V4, (c) Open Cascade\nLocations 0\n"u8.ToArray());
            string occtText = Path.Combine(dir, "occt.brep");
            File.WriteAllText(occtText, "DBRep_DrawableShape\n\nCASCADE Topology V1, (c) Matra-Datavision\nLocations 0\n");
            Assert.Equal(BrepFormat.OcctBinary, Shape.DetectBrepFormat(occtBinary));
            Assert.Equal(BrepFormat.OcctText, Shape.DetectBrepFormat(occtText));
            var e1 = Assert.Throws<SolidCoreException>(() => Shape.LoadBinBrep(occtBinary));
            Assert.Equal(("OcctBrep", SolidCoreErrorKind.Io), (e1.Code, e1.Kind));
            var e2 = Assert.Throws<SolidCoreException>(() => Shape.LoadBrep(occtText));
            Assert.Equal(("OcctBrep", SolidCoreErrorKind.Io), (e2.Code, e2.Kind));

            // a missing file and garbage are SolidCoreExceptions too, as OcctException was
            var missing = Assert.Throws<SolidCoreException>(() => Shape.LoadBrep(Path.Combine(dir, "gone.scbrep")));
            Assert.Equal(SolidCoreErrorKind.Io, missing.Kind);
            string junk = Path.Combine(dir, "junk.scbrep");
            File.WriteAllBytes(junk, [1, 2, 3, 4]);
            Assert.Equal(BrepFormat.Unknown, Shape.DetectBrepFormat(junk));
            Assert.Equal(SolidCoreErrorKind.Io, Assert.Throws<SolidCoreException>(() => Shape.LoadBinBrep(junk)).Kind);
        }
        finally
        {
            foreach (string f in Directory.EnumerateFiles(dir))
            {
                File.Delete(f);
            }

            Directory.Delete(dir);
        }
    }

    [Fact]
    public void MeshImportOfATetrahedron()
    {
        Point3d[] p = [new(0, 0, 0), new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)];
        int[] t = [0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3];
        using var tet = Shape.FromMesh(p, t);
        Close(1.0 / 6.0, tet.GetVolume(), 1e-12);
        Assert.Equal(4, tet.Counts().Faces);
        Assert.True(tet.IsSolid);
    }

    [Fact]
    public void DistanceBetweenBoxesFiveApartIsBracketed()
    {
        using var a = Shape.Box(10, 10, 10);
        using var b = Shape.Box(new Point3d(15, 0, 0), 10, 10, 10);
        DistanceResult d = a.DistanceTo(b);
        Assert.True(d.Lower <= 5.0 + 1e-12 && 5.0 - 1e-12 <= d.Upper, $"[{d.Lower}, {d.Upper}]");
        Assert.True(d.Upper - d.Lower <= 1e-5);
        Close(5.0, d.Distance, 1e-6);
        Assert.False(d.IsTouching);
        Assert.Equal(ContactVerdict.No, a.Meets(b, 1e-6).Verdict);
        Assert.Equal(ContactVerdict.Yes, a.InteriorsDisjoint(b));
    }

    [Fact]
    public void ADistanceWithNoUpperEndIsRefused()
    {
        // what the kernel answers when its search ends early: a lower end only
        var open = new ContactResult(ContactVerdict.Undecided, 0.0, double.PositiveInfinity, default, default);
        SolidCoreException e = Assert.Throws<SolidCoreException>(() => Shape.Decided(open, 1e-6));
        Assert.Equal("ContactUndecided", e.Code);
        Assert.Contains("between 0 and Infinity", e.Message, StringComparison.Ordinal);
        var closed = new ContactResult(ContactVerdict.Undecided, 5.0, 5.0005, default, default);
        Assert.Equal(closed, Shape.Decided(closed, 1e-6));
    }

    [Fact]
    public void ATurnedBodySavesWithItsPlacementAndReadsBackInPlace()
    {
        using var block = Shape.Box(10, 20, 30);
        using var turned = block.Rotated(new Point3d(1, 2, 3), new Vector3d(1, 1, 0), 0.7);
        using var again = turned.Translated(new Vector3d(4, 5, 6));
        byte[] bytes = again.ToBrepBytes();
        Assert.Equal(BrepFormat.Native, Shape.DetectBrepFormat(bytes));
        Assert.Equal(block.ToBrepBytes(), bytes[..^136]);
        using var back = Shape.FromBrepBytes(bytes);
        Assert.Equal(bytes, back.ToBrepBytes());
        (BoundingBox a, BoundingBox b) = (again.GetBoundingBox(), back.GetBoundingBox());
        Close(a.Min.X, b.Min.X, 1e-9);
        Close(a.Max.Z, b.Max.Z, 1e-9);
        Close(6000.0, back.GetVolume(), 1e-9);
    }

    [Fact]
    public void TransformsMoveTheBody()
    {
        using var box = Shape.Box(10, 20, 30);
        using var moved = box.Translated(new Point3d(1, 2, 3));
        Assert.Equal(new BoundingBox(new Point3d(1, 2, 3), new Point3d(11, 22, 33)), moved.GetBoundingBox());

        using var turned = box.Rotated(Point3d.Origin, Point3d.UnitZ, Math.PI / 2);
        BoundingBox b = turned.GetBoundingBox();
        Close(new Point3d(-20, 0, 0), b.Min, 1e-9);
        Close(new Point3d(0, 10, 30), b.Max, 1e-9);
        Close(6000.0, turned.GetVolume(), 1e-12);

        using var copy = box.Clone();
        Close(6000.0, copy.GetVolume(), 1e-12);
    }

    [Fact]
    public void RaysHitTheExactSurfaceWithOutwardNormals()
    {
        using var box = Shape.Box(10, 10, 10);
        RayHit[] hits = box.Intersect(
            [new Point3d(-5, 5, 5), new Point3d(5, 5, 50), new Point3d(-5, 50, 5)],
            [new Vector3d(2, 0, 0), new Vector3d(0, 0, -1), new Vector3d(1, 0, 0)],
            100.0);
        Assert.True(hits[0].Hit);
        Close(5.0, hits[0].Distance, 1e-9);
        Close(new Point3d(0, 5, 5), hits[0].Point, 1e-9);
        Close(new Point3d(-1, 0, 0), new Point3d(hits[0].Normal.X, hits[0].Normal.Y, hits[0].Normal.Z), 1e-6);
        Assert.True(hits[1].Hit);
        Close(40.0, hits[1].Distance, 1e-9);
        Close(new Point3d(0, 0, 1), new Point3d(hits[1].Normal.X, hits[1].Normal.Y, hits[1].Normal.Z), 1e-6);
        Assert.False(hits[2].Hit);
        Assert.Equal(-1, hits[2].FaceIndex);

        FaceHit[] through = box.RayHits(new Point3d(-5, 5, 5), Vector3d.UnitX);
        Assert.Equal(2, through.Length);
        Close(15.0, through[1].Distance, 1e-9);
    }

    [Fact]
    public void ExtrudeAndRevolveFromCurves()
    {
        using var prism = Shape.Extrude(Curve.Rectangle(0, 0, 10, 20), Vector3d.UnitZ, 30);
        Close(6000.0, prism.GetVolume(), 1e-12);

        using var disc = Shape.Extrude([Curve.Circle(Point3d.Origin, Vector3d.UnitZ, 5)], Vector3d.UnitZ, 10);
        Close(250.0 * Math.PI, disc.GetVolume(), 1e-9);

        // A 2 x 4 rectangle at radius 10..12 revolved fully about Z (Pappus: 2π·11·8).
        Curve[] profile = Curve.Polygon(new Point3d(10, 0, 0), new Point3d(12, 0, 0), new Point3d(12, 0, 4), new Point3d(10, 0, 4));
        using var ring = Shape.Revolve(profile, Point3d.Origin, Vector3d.UnitZ, 2.0 * Math.PI);
        Close(2.0 * Math.PI * 11.0 * 8.0, ring.GetVolume(), 1e-9);

        using var sheet = Shape.PlanarFace(Curve.Rectangle(0, 0, 3, 4));
        Assert.False(sheet.IsSolid);
        Close(12.0, sheet.GetSurfaceArea(), 1e-12);
        using var slab = sheet.Thicken(2.0);
        Close(24.0, slab.GetVolume(), 1e-9);
    }

    [Fact]
    public void ArcNurbsConversionIsExact()
    {
        var arc = new Arc(Point3d.Origin, Vector3d.UnitZ, Vector3d.UnitX, 2.0, 0.0, 1.5 * Math.PI);
        Nurbs n = arc.ToNurbs();
        Assert.Equal(7, n.ControlPoints.Count);
        Assert.Equal(n.ControlPoints.Count + n.Degree + 1, n.Knots.Count);
        Close(new Point3d(2, 0, 0), n.ControlPoints[0], 1e-12);
        Close(new Point3d(0, -2, 0), n.ControlPoints[^1], 1e-12);
    }

    [Fact]
    public void EdgeCurvesAndRecord()
    {
        using var box = Shape.Box(10, 20, 30);
        Curve[][] edges = box.EdgeCurves();
        Assert.Equal(12, edges.Length);
        Assert.All(edges, e => Assert.IsType<Line>(Assert.Single(e)));
        double total = box.GetEdgeProperties().Sum(e => e.Length);
        Close(4.0 * (10 + 20 + 30), total, 1e-12);
        Assert.Contains("\"faces\"", box.RecordJson(), StringComparison.Ordinal);
        FaceProperties[] faces = box.GetFaceProperties();
        Assert.Equal(6, faces.Length);
        Close(2.0 * ((10 * 20) + (20 * 30) + (10 * 30)), faces.Sum(f => f.Area), 1e-12);
    }

    [Fact]
    public void SectionOfABoxIsItsCrossSection()
    {
        using var box = Shape.Box(10, 20, 30);
        using var cut = box.SectionAt(new Point3d(0, 0, 10), Vector3d.UnitZ);
        Close(200.0, cut.GetSurfaceArea(), 1e-9);
        SolidCoreException e = Assert.Throws<SolidCoreException>(() => box.SectionAt(new Point3d(0, 0, 100), Vector3d.UnitZ));
        Assert.Equal(SolidCoreErrorKind.EmptyResult, e.Kind);
    }

    [Fact]
    public void HiddenLinesAreJson()
    {
        using var box = Shape.Box(10, 20, 30);
        string json = box.HiddenLines(new Vector3d(-1, -1, -1), Vector3d.UnitZ);
        using var doc = System.Text.Json.JsonDocument.Parse(json);
        Assert.NotEqual(System.Text.Json.JsonValueKind.Undefined, doc.RootElement.ValueKind);
    }

    [Fact]
    public void HiddenLinesOfSeveralShapesHideAcrossThem()
    {
        // Two 10 mm boxes side by side, the right one hidden in part behind the left one along -X.
        using var left = Shape.Box(new Point3d(0, 0, 0), 10, 10, 10);
        using var right = Shape.Box(new Point3d(10, 2, 2), 10, 6, 6);
        string json = Shape.HiddenLines([left, right], new Vector3d(1, 0, 0), Vector3d.UnitZ);
        using var doc = System.Text.Json.JsonDocument.Parse(json);
        var lines = doc.RootElement.GetProperty("lines").EnumerateArray().ToList();
        Assert.Contains(lines, l => l.GetProperty("placement").GetInt32() == 1);
        // Seen end-on along +X, the right box lies wholly behind the left one: none of its lines is visible.
        Assert.DoesNotContain(lines, l => l.GetProperty("placement").GetInt32() == 1
            && l.GetProperty("pieces").EnumerateArray().Any(p => p.GetProperty("visibility").GetString() == "visible"));
    }

    [Fact]
    public void ThreadSectionsComeFromTheCatalogue()
    {
        ((double Radius, double Axial)[] section, double pitch) = ThreadSection.Find("M6", internalThread: false, faceRadius: 3.0);
        Close(1.0, pitch, 1e-12);
        Assert.True(section.Length >= 3);
        SolidCoreException e = Assert.Throws<SolidCoreException>(() => ThreadSection.Find("Q99", false, 3.0));
        Assert.Equal(SolidCoreErrorKind.UnknownThread, e.Kind);
    }

    [Fact]
    public void DisposedShapesRefuseUse()
    {
        var box = Shape.Box(1, 1, 1);
        box.Dispose();
        box.Dispose();
        Assert.Throws<ObjectDisposedException>(() => box.GetVolume());
    }

    [Fact]
    public void EightThreadsBuildAndMeasureConcurrently()
    {
        using var shared = Shape.Box(new Point3d(-10, -10, 0), 20, 20, 10);
        var errors = new System.Collections.Concurrent.ConcurrentBag<string>();
        var threads = new Thread[8];
        for (int t = 0; t < threads.Length; t++)
        {
            int seed = t;
            threads[t] = new Thread(() =>
            {
                try
                {
                    for (int i = 0; i < 4; i++)
                    {
                        double r = 2.0 + (0.25 * seed) + (0.1 * i);
                        using var cylinder = Shape.Cylinder(new Point3d(0, 0, -1), r, 12);
                        using var part = shared - cylinder;
                        double expected = 4000.0 - (Math.PI * r * r * 10.0);
                        double v = part.Measure().Volume;
                        if (Math.Abs(v - expected) > 1e-9 * expected)
                        {
                            errors.Add($"thread {seed}: {v} != {expected}");
                        }

                        using var moved = part.Translated(new Point3d(seed, 0, 0));
                        if (Math.Abs(moved.GetBoundingBox().Min.X - (seed - 10)) > 1e-9)
                        {
                            errors.Add($"thread {seed}: bad bounds");
                        }

                        using TriangleMesh mesh = shared.Tessellate();
                        if (mesh.TriangleCount == 0)
                        {
                            errors.Add($"thread {seed}: empty mesh");
                        }
                    }
                }
                catch (Exception e)
                {
                    errors.Add($"thread {seed}: {e}");
                }
            });
        }

        foreach (Thread t in threads)
        {
            t.Start();
        }

        foreach (Thread t in threads)
        {
            t.Join();
        }

        Assert.Empty(errors);
    }
}
