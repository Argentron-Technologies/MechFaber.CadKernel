namespace MechFaber.CadKernel.SolidCore.Tests;

/// <summary>The inspection queries, against closed forms.</summary>
public sealed class InspectionTests
{
    private static void Close(double expected, double actual, double relative = 1e-9)
    {
        double scale = Math.Max(1.0, Math.Abs(expected));
        Assert.True(Math.Abs(expected - actual) <= relative * scale, $"expected {expected:R}, got {actual:R}");
    }

    private static Vector3d V(Point3d p) => new(p.X, p.Y, p.Z);

    /// <summary>A 100 x 60 x 10 plate with a through hole Ø8 at (20, 30) and a blind hole Ø6,
    /// 4 deep from the top, at (70, 30).</summary>
    private static Shape Plate()
    {
        using var plate = Shape.Box(100, 60, 10);
        using var through = Shape.Cylinder(new Point3d(20, 30, -1), 4, 12);
        using var blind = Shape.Cylinder(new Point3d(70, 30, 6), 3, 5);
        using var once = plate - through;
        return once - blind;
    }

    [Fact]
    public void FaceMapOfABox()
    {
        using var box = Shape.Box(10, 20, 30);
        FaceInfo[] faces = box.GetFaceMap();
        Assert.Equal(6, faces.Length);
        var centre = new Point3d(5, 10, 15);
        for (int i = 0; i < faces.Length; i++)
        {
            FaceInfo f = faces[i];
            Assert.Equal(i, f.Index);
            Assert.Equal(SurfaceType.Plane, f.SurfaceType);
            Assert.True(f.IsAnalytic);
            Close(1.0, f.Normal.Length);
            Assert.True(f.Normal.Dot(V(f.Centroid - centre)) > 0, $"face {i} normal {f.Normal} points inward");
            Close(1.0, Math.Abs(f.Normal.Dot(f.AxisDirection.Normalized())));
            Close(f.Area, (f.UMax - f.UMin) * (f.VMax - f.VMin));
        }

        Assert.Equal([200.0, 200.0, 300.0, 300.0, 600.0, 600.0], faces.Select(f => f.Area).Order().Select(a => Math.Round(a, 9)));
    }

    [Fact]
    public void CylinderFaceMapCarriesAxisAndRadius()
    {
        using var rod = Shape.Cylinder(new Point3d(1, 2, 3), 5, 10);
        FaceInfo side = Assert.Single(rod.GetFaceMap(), f => f.SurfaceType == SurfaceType.Cylinder);
        Close(5.0, side.Radius);
        Close(1.0, Math.Abs(side.AxisDirection.Z));
        Close(100.0 * Math.PI, side.Area);
        Close(10.0, side.VMax - side.VMin);
        Close(2.0 * Math.PI, side.UMax - side.UMin);
    }

    [Fact]
    public void EdgeAndFaceEdgeMaps()
    {
        using var box = Shape.Box(10, 20, 30);
        EdgeInfo[] edges = box.GetEdgeMap();
        Assert.Equal(12, edges.Length);
        Assert.All(edges, e => Assert.Equal(CurveType.Line, e.CurveType));
        Close(240.0, edges.Sum(e => e.Length));

        FaceEdgeMap map = box.GetFaceEdgeMap();
        Assert.Equal(6, map.Faces.Length);
        Assert.Equal(24, map.Edges.Length);
        foreach (FaceEdgeRange r in map.Faces)
        {
            Assert.Equal(4, r.EdgeCount);
            Close(map.EdgesOf(r).ToArray().Sum(e => e.Length), r.Perimeter);
        }

        Assert.Equal([60.0, 60.0, 80.0, 80.0, 100.0, 100.0], map.Faces.Select(r => Math.Round(r.Perimeter, 9)).Order());
        Assert.All(map.Edges.GroupBy(e => e.Index), g => Assert.Equal(2, g.Count()));

        LinearProperties lin = box.GetLinearProperties();
        Close(240.0, lin.TotalEdgeLength);
        Assert.True(lin.Centroid.DistanceTo(new Point3d(5, 10, 15)) < 1e-9);
    }

    [Fact]
    public void PlateBoresThroughAndBlind()
    {
        using var plate = Plate();
        (Bore[] bores, int scanned) = plate.GetBores(1.0, 14.0, 0);
        Assert.Equal(plate.Counts().Faces, scanned);
        Assert.All(bores, b => Assert.True(b.IsHole));

        Bore[] through = [.. bores.Where(b => Math.Abs(b.Diameter - 8.0) < 1e-9)];
        Bore[] blind = [.. bores.Where(b => Math.Abs(b.Diameter - 6.0) < 1e-9)];
        Assert.NotEmpty(through);
        Assert.NotEmpty(blind);
        Assert.Equal(through.Length + blind.Length, bores.Length);
        Assert.All(through, b =>
        {
            Assert.True(b.IsThrough);
            Close(10.0, b.Height);
            Assert.True(new Point3d(b.OnAxis.X, b.OnAxis.Y, 0).DistanceTo(new Point3d(20, 30, 0)) < 1e-9);
            Close(5.0, b.OnAxis.Z);
            Close(1.0, Math.Abs(b.Axis.Z));
        });
        Assert.All(blind, b =>
        {
            Assert.False(b.IsThrough);
            Close(4.0, b.Height);
            Close(8.0, b.OnAxis.Z);
        });

        Assert.Empty(plate.GetBores(10.0, 14.0).Bores);

        FeatureSet features = FeatureExtractor.Extract(plate, new FeatureOptions { MinDiameter = 1.0 });
        Assert.Equal(2, features.Features.Count);
        Feature hole8 = Assert.Single(features.Features, f => Math.Abs(f.Diameter - 8.0) < 1e-9);
        Assert.Equal(FeatureKind.Hole, hole8.Kind);
        Assert.True(hole8.IsThrough);
        Feature hole6 = Assert.Single(features.Features, f => Math.Abs(f.Diameter - 6.0) < 1e-9);
        Close(4.0, hole6.Depth);
        Assert.False(hole6.IsThrough);
    }

    [Fact]
    public void ABossIsNotAHole()
    {
        using var rod = Shape.Cylinder(5, 10);
        Bore b = Assert.Single(rod.GetBores(1.0, 14.0).Bores);
        Assert.False(b.IsHole);
        Assert.True(b.IsFull);
        Close(10.0, b.Diameter);
    }

    [Fact]
    public void BoltCircleAndBoltLines()
    {
        // Six Ø6 through holes on a Ø60 circle in a 100 x 100 x 8 plate centred on the origin.
        using var plate = Shape.Box(new Point3d(-50, -50, 0), 100, 100, 8);
        var holes = Enumerable.Range(0, 6)
            .Select(k => Shape.Cylinder(new Point3d(30 * Math.Cos(k * Math.PI / 3), 30 * Math.Sin(k * Math.PI / 3), -1), 3, 10))
            .ToList();
        try
        {
            using var drilled = plate - Shape.UnionAll(holes);
            FeatureSet set = FeatureExtractor.Extract(drilled);
            Feature circle = Assert.Single(set.Features);
            Assert.Equal(FeatureKind.BoltCircle, circle.Kind);
            Assert.Equal(6, circle.Count);
            Close(60.0, circle.PatternDiameter, 1e-6);
            Close(6.0, circle.Diameter);

            // A second plate stacked on top, drilled the same: six bolt lines.
            using var upper = drilled.Translated(new Vector3d(0, 0, 8));
            IReadOnlyList<BoltLine> lines = FastenerDetector.FindBoltLines(drilled, upper);
            Assert.Equal(6, lines.Count);
            Assert.All(lines, l =>
            {
                Assert.True(l.PerpendicularOffset < 1e-6);
                Close(8.0, l.AxialGap, 1e-6);
            });
        }
        finally
        {
            holes.ForEach(h => h.Dispose());
        }
    }

    [Fact]
    public void RectangleSectionModuli()
    {
        // b = 20 along x, h = 40 along y, cut across z.
        using var bar = Shape.Box(new Point3d(-10, -20, 0), 20, 40, 100);
        SectionProperties s = bar.GetSectionProperties(new Point3d(0, 0, 50), Vector3d.UnitZ);
        Close(800.0, s.Area);
        Close(40.0 * 8000.0 / 12.0, s.I1);
        Close(20.0 * 64000.0 / 12.0, s.I2);
        Close(10.0, s.C1);
        Close(20.0, s.C2);
        Close(40.0 * 8000.0 / 12.0 / 10.0, s.Z1);
        Close(20.0 * 64000.0 / 12.0 / 20.0, s.Z2);
        Close(s.I1 + s.I2, s.Polar);
        Assert.True(s.Centroid.DistanceTo(new Point3d(0, 0, 50)) < 1e-9);

        (SectionProperties weakest, double position) = bar.GetWeakestSection(Vector3d.UnitZ, 5);
        Close(s.ZMin, weakest.ZMin);
        Assert.InRange(position, 8.0 - 1e-9, 92.0 + 1e-9);

        SolidCoreException e = Assert.Throws<SolidCoreException>(() => bar.GetSectionProperties(new Point3d(0, 0, 500), Vector3d.UnitZ));
        Assert.Equal(SolidCoreErrorKind.EmptyResult, e.Kind);
    }

    [Fact]
    public void TubeSectionModulus()
    {
        using var outer = Shape.Cylinder(10, 50);
        using var inner = Shape.Cylinder(new Point3d(0, 0, -1), 8, 52);
        using var tube = outer - inner;
        SectionProperties s = tube.GetSectionProperties(new Point3d(0, 0, 25), Vector3d.UnitZ);
        Close(Math.PI * (100.0 - 64.0), s.Area);
        double i = Math.PI / 4.0 * (10000.0 - 4096.0);
        Close(i, s.I1);
        Close(i, s.I2);
        Close(10.0, s.C1);
        Close(i / 10.0, s.Z1);
        Close(2.0 * i, s.Polar);
    }

    [Fact]
    public void OpenSheetHasOpenEdges()
    {
        using var box = Shape.Box(10, 10, 10);
        Assert.True(box.CheckTopology().IsClean);

        int top = box.GetFaceMap().MaxBy(f => f.Centroid.Z).Index;
        using var open = box.RemoveFaces([top]);
        TopologyReport report = open.CheckTopology();
        Assert.Equal(4, report.OpenEdgeCount);
        Assert.Equal(0, report.NonManifoldEdgeCount);
        Assert.Equal(4, report.Defects.Count);
        Assert.All(report.Defects, d =>
        {
            Assert.True(d.IsOpenBoundary);
            Close(10.0, d.At.Z);
        });
        Assert.Equal(2, open.CheckTopology(maxDefects: 2).Defects.Count);
    }

    [Fact]
    public void FaceRangesCoverEveryTriangle()
    {
        using var plate = Plate();
        using TriangleMesh mesh = plate.Tessellate();
        MeshFaceRange[] ranges = mesh.GetFaceRanges();
        Assert.Equal(plate.Counts().Faces, ranges.Length);
        Assert.True(mesh.HasNormals);
        Assert.Equal(mesh.VertexCount, mesh.Normals.Length);

        int nextTriangle = 0;
        int nextVertex = 0;
        for (int i = 0; i < ranges.Length; i++)
        {
            MeshFaceRange r = ranges[i];
            Assert.Equal(i, r.FaceIndex);
            Assert.Equal(nextTriangle, r.TriangleStart);
            Assert.Equal(nextVertex, r.VertexStart);
            Assert.True(r.TriangleCount > 0);
            nextTriangle += r.TriangleCount;
            nextVertex += r.VertexCount;
            for (int t = 3 * r.TriangleStart; t < 3 * (r.TriangleStart + r.TriangleCount); t++)
            {
                Assert.InRange(mesh.Indices[t], r.VertexStart, r.VertexStart + r.VertexCount - 1);
            }
        }

        Assert.Equal(mesh.TriangleCount, nextTriangle);
        Assert.Equal(mesh.VertexCount, nextVertex);

        // A plane's vertex normals are its face normal.
        FaceInfo[] faces = plate.GetFaceMap();
        foreach (MeshFaceRange r in ranges.Where(r => faces[r.FaceIndex].SurfaceType == SurfaceType.Plane))
        {
            for (int v = r.VertexStart; v < r.VertexStart + r.VertexCount; v++)
            {
                Close(1.0, mesh.Normals[v].Dot(faces[r.FaceIndex].Normal), 1e-9);
            }
        }
    }

    [Fact]
    public void VisibleFacesOfABox()
    {
        using var box = Shape.Box(10, 20, 30);
        FaceInfo[] faces = box.GetFaceMap();
        FaceVisibility[] seen = box.VisibleFaces(Vector3d.UnitZ, 8);
        Assert.Equal(6, seen.Length);
        foreach (FaceVisibility v in seen)
        {
            Assert.True(v.Samples > 0);
            double nz = faces[v.FaceIndex].Normal.Z;
            if (nz > 0.5)
            {
                Close(1.0, v.Visible);
                Close(1.0, v.Facing);
            }
            else if (nz < -0.5)
            {
                Close(0.0, v.Visible);
                Close(0.0, v.Facing);
            }
            else
            {
                Close(0.0, v.Facing);
                Close(1.0, v.Visible);
            }
        }
    }

    [Fact]
    public void RayNormalsAreExact()
    {
        using var rod = Shape.Cylinder(5, 10);
        RayHit[] hits = rod.Intersect(
            [new Point3d(20, 0, 5), new Point3d(20, 20, 5)],
            [new Vector3d(-1, 0, 0), new Vector3d(-1, 0, 0)],
            100.0);
        Assert.True(hits[0].Hit);
        Close(15.0, hits[0].Distance);
        Assert.True(hits[0].Point.DistanceTo(new Point3d(5, 0, 5)) < 1e-9);
        Assert.True((hits[0].Normal - Vector3d.UnitX).Length < 1e-9);
        Assert.Equal(SurfaceType.Cylinder, rod.GetFaceMap()[hits[0].FaceIndex].SurfaceType);
        Assert.False(hits[1].Hit);
        Assert.Equal(-1, hits[1].FaceIndex);
    }

    [Fact]
    public void SolidsCompoundSameAndHash()
    {
        using var a = Shape.Box(10, 10, 10);
        using var b = Shape.Box(new Point3d(5, 5, 5), 10, 10, 10);
        using var both = Shape.Compound([a, b]);
        Close(2000.0, both.GetVolume());
        Shape[] solids = both.GetSubShapes(ShapeType.Solid);
        try
        {
            Assert.Equal(2, solids.Length);
            Assert.All(solids, s => Close(1000.0, s.GetVolume()));
        }
        finally
        {
            Array.ForEach(solids, s => s.Dispose());
        }

        using var sheet = Shape.PlanarFace(Curve.Rectangle(0, 0, 1, 1));
        Assert.Empty(sheet.GetSubShapes(ShapeType.Solid));
        var refused = Assert.Throws<SolidCoreException>(() => a.GetSubShapes(ShapeType.Edge));
        Assert.Equal(SolidCoreErrorKind.InvalidArgument, refused.Kind);

        using var again = Shape.Box(10, 10, 10);
        using var moved = a.Translated(new Vector3d(1, 0, 0));
        Assert.True(a.IsSameAs(a));
        Assert.True(a.IsSameAs(again));
        Assert.False(a.IsSameAs(moved));
        Assert.Equal(a.ContentHash(), again.ContentHash());
        Assert.NotEqual(a.ContentHash(), moved.ContentHash());
        Assert.Equal(a.GetHashCode(), again.GetHashCode());
        Assert.False(a.Equals(again));
    }

    [Fact]
    public void FacesOfABoxAsShapes()
    {
        using var box = Shape.Box(10, 20, 30);
        Shape[] faces = box.GetSubShapes(ShapeType.Face);
        try
        {
            Assert.Equal(6, faces.Length);
            Assert.Equal(box.Count(ShapeType.Face), faces.Length);
            FaceInfo[] map = box.GetFaceMap();
            double total = 0;
            for (int i = 0; i < faces.Length; i++)
            {
                Assert.Equal(1, faces[i].Count(ShapeType.Face));
                Assert.Equal(0, faces[i].Count(ShapeType.Solid));
                Close(map[i].Area, faces[i].GetSurfaceArea());
                EdgeInfo[] edges = faces[i].GetEdgeMap();
                Assert.Equal(4, edges.Length);
                Close(2 * (map[i].UMax - map[i].UMin + map[i].VMax - map[i].VMin), edges.Sum(e => e.Length));
                total += faces[i].GetSurfaceArea();
            }

            Close(2200.0, total);
            Close(2200.0, box.GetSurfaceArea());
        }
        finally
        {
            Array.ForEach(faces, f => f.Dispose());
        }
    }

    [Fact]
    public void FacesOfAPlateWithAHoleSumToItsArea()
    {
        using var plate = Shape.Box(40, 20, 10);
        using var bore = Shape.Cylinder(new Point3d(10, 10, -1), 3, 12);
        using var part = plate.Subtract(bore);
        Shape[] faces = part.GetSubShapes(ShapeType.Face);
        try
        {
            Assert.Equal(part.GetFaceMap().Length, faces.Length);
            // 2 (40x20 - pi 9) + 2 (40x10) + 2 (20x10) + 2 pi 3 x 10
            double expected = 2 * (800 - Math.PI * 9) + 800 + 400 + 60 * Math.PI;
            Close(expected, part.GetSurfaceArea());
            Close(expected, faces.Sum(f => f.GetSurfaceArea()));
            int wall = Array.FindIndex(part.GetFaceMap(), f => f.SurfaceType == SurfaceType.Cylinder);
            // the bore wall's perimeter: its two circles (a seam counts once)
            Close(2 * 2 * Math.PI * 3 + 10, faces[wall].GetEdgeMap().Sum(e => e.Length));
        }
        finally
        {
            Array.ForEach(faces, f => f.Dispose());
        }
    }

    [Fact]
    public void ShellsOfABoxAndOfAHollowBox()
    {
        using var box = Shape.Box(10, 20, 30);
        Shape[] shells = box.GetSubShapes(ShapeType.Shell);
        try
        {
            Assert.Single(shells);
            Assert.Equal(box.Count(ShapeType.Shell), shells.Length);
            Assert.Equal(6, shells[0].Count(ShapeType.Face));
            Assert.Equal(12, shells[0].Count(ShapeType.Edge));
            // a closed shell is returned as the solid it bounds (the kernel has no closed sheet)
            Close(2200.0, shells[0].GetSurfaceArea());
            Close(6000.0, shells[0].GetVolume());
        }
        finally
        {
            Array.ForEach(shells, s => s.Dispose());
        }

        using var cavity = Shape.Box(new Point3d(2, 2, 2), 6, 16, 26);
        using var hollow = box.Subtract(cavity);
        Shape[] two = hollow.GetSubShapes(ShapeType.Shell);
        try
        {
            Assert.Equal(2, two.Length);
            Assert.Equal(hollow.Count(ShapeType.Shell), two.Length);
            double[] areas = two.Select(s => s.GetSurfaceArea()).Order().ToArray();
            Close(2 * (96.0 + 156.0 + 416.0), areas[0]);
            Close(2200.0, areas[1]);
            // the cavity's wall comes back filled (outward), the outer boundary without the cavity
            double[] volumes = two.Select(s => s.GetVolume()).Order().ToArray();
            Close(6.0 * 16 * 26, volumes[0]);
            Close(6000.0, volumes[1]);
            Assert.Equal(2, hollow.Count(ShapeType.Shell));
        }
        finally
        {
            Array.ForEach(two, s => s.Dispose());
        }
    }

    /// <summary>The kernel builds a constant-radius round between two planes as a cone of zero half-angle; the
    /// face map and the bore search report it as the cylinder it is (OCCT does). MechFaber's milled-part repro:
    /// a pocketed block rounded R3 on every edge, a pin hole through it.</summary>
    [Fact]
    public void RoundsBetweenPlanesAreCylinders()
    {
        using var block = Shape.Box(new Point3d(-30, -20, -20), 60, 40, 40);
        using var pocket = Shape.Box(new Point3d(-15, -10, -16), 30, 20, 36.5);
        using var cut = block.Subtract(pocket);
        using var rounded = cut.Fillet(3.0);
        using var pin0 = Shape.Cylinder(4, 80);
        using var pin1 = pin0.Rotated(new Point3d(0, 0, 0), new Vector3d(1, 0, 0), Math.PI / 2);
        using var pin = pin1.Translated(new Vector3d(22, 40, -12));
        using var part = rounded.Subtract(pin);
        Close(71605.807, part.GetVolume(), 1e-7);
        FaceInfo[] faces = part.GetFaceMap();
        Assert.Equal(52, faces.Length);
        Assert.DoesNotContain(faces, f => f.SurfaceType == SurfaceType.Cone);
        FaceInfo[] r3 = faces.Where(f => f.SurfaceType == SurfaceType.Cylinder && Math.Abs(f.Radius - 3.0) < 1e-9).ToArray();
        Assert.Equal(24, r3.Length);
        Assert.Single(faces, f => f.SurfaceType == SurfaceType.Cylinder && Math.Abs(f.Radius - 4.0) < 1e-9);
        // the bore search sees the rounds too (as OCCT does), not only the pin
        var (bores, _) = part.GetBores(1.4, 14.0);
        Assert.Contains(bores, b => Math.Abs(b.Diameter - 6.0) < 1e-9);
        Assert.Contains(bores, b => Math.Abs(b.Diameter - 8.0) < 1e-9);
    }

    /// <summary>The circles of a shape and, per circle, its plane face (a chamfer's first face).</summary>
    private static (int[] Circles, int[] Planes) RimCircles(Shape s)
    {
        int[] circles = s.GetEdgeMap().Where(e => e.CurveType == CurveType.Circle).Select(e => e.Index).ToArray();
        FaceInfo[] faces = s.GetFaceMap();
        FaceEdgeMap map = s.GetFaceEdgeMap();
        int[] planes = circles.Select(c => map.Faces.First(r =>
            faces[r.FaceIndex].SurfaceType == SurfaceType.Plane && map.EdgesOf(r).ToArray().Any(e => e.Index == c)).FaceIndex).ToArray();
        return (circles, planes);
    }

    /// <summary>A cone's radius at height z: <c>Radius + v tan(RadiusMinor)</c>, v along its axis from its axis point.</summary>
    private static double ConeRadiusAt(FaceInfo f, double z) =>
        f.Radius + (z - f.AxisLocation.Z) * f.AxisDirection.Z / f.AxisDirection.Length * Math.Tan(f.RadiusMinor);

    /// <summary>MechFaber: chamfers and rounds of the circle between a plane and a coaxial cylinder (a bore's rim,
    /// a boss's top and foot) are exact cones and tori, as OCCT builds them, not B-splines; each ring a blend takes
    /// off or puts on is its section turned about the axis (Pappus).</summary>
    [Fact]
    public void RimBlendsBetweenAPlaneAndACylinderAreConesAndTori()
    {
        const double r = 10.0;
        using var plate = Shape.Box(new Point3d(-30, -30, 0), 60, 60, 10);
        using var pin = Shape.Cylinder(new Point3d(0, 0, 0), r, 10);
        using var top = Shape.Cylinder(new Point3d(0, 0, 10), r, 10);
        using var bore = plate.Subtract(pin);
        using var boss = plate.Union(top);
        double vBore = 36000 - 1000 * Math.PI, vBoss = 36000 + 1000 * Math.PI;
        // a ring of section area a at centroid radius c
        static double Ring(double c, double a) => 2 * Math.PI * c * a;

        // equal chamfer 1 of both bore rims: two cones through r + 1 on the plane and r one down the bore
        var (bc, _) = RimCircles(bore);
        using (var ch = bore.Chamfer(1.0, bc))
        {
            Assert.True(ch.CheckTopology().IsClean);
            Close(vBore - 2 * Ring(r + 1.0 / 3, 0.5), ch.GetVolume());
            FaceInfo[] faces = ch.GetFaceMap();
            Assert.Equal(9, faces.Length);
            Assert.All(faces, f => Assert.Contains(f.SurfaceType, new[] { SurfaceType.Plane, SurfaceType.Cylinder, SurfaceType.Cone }));
            FaceInfo[] cones = faces.Where(f => f.SurfaceType == SurfaceType.Cone).ToArray();
            Assert.Equal(2, cones.Length);
            foreach (FaceInfo c in cones)
            {
                Close(1.0, Math.Abs(Math.Tan(c.RadiusMinor)));
                // its rim: the plate's top (the bore below it) or bottom (above it)
                double z = Math.Abs(ConeRadiusAt(c, 10) - (r + 1)) < 1e-9 ? 10 : 0;
                Close(r + 1, ConeRadiusAt(c, z));
                Close(r, ConeRadiusAt(c, z == 10 ? 9 : 1));
            }
        }

        // 1 along the plane and 2 down the boss / up to it: its top's ring off, its foot's ring on
        var (sc, sp) = RimCircles(boss);
        using (var ch = boss.Chamfer(1.0, 2.0, sc, sp))
        {
            Assert.True(ch.CheckTopology().IsClean);
            Close(vBoss - Ring(r - 1.0 / 3, 1.0) + Ring(r + 1.0 / 3, 1.0), ch.GetVolume());
            FaceInfo[] cones = ch.GetFaceMap().Where(f => f.SurfaceType == SurfaceType.Cone).ToArray();
            Assert.Equal(2, cones.Length);
            Assert.All(cones, c => Close(0.5, Math.Abs(Math.Tan(c.RadiusMinor))));
            Assert.Contains(cones, c => Math.Abs(ConeRadiusAt(c, 20) - (r - 1)) < 1e-9 && Math.Abs(ConeRadiusAt(c, 18) - r) < 1e-9);
            Assert.Contains(cones, c => Math.Abs(ConeRadiusAt(c, 10) - (r + 1)) < 1e-9 && Math.Abs(ConeRadiusAt(c, 12) - r) < 1e-9);
        }

        // 1 along the plane at 30 degrees to it: tan 30 down the bore
        var (_, bp) = RimCircles(bore);
        using (var ch = bore.ChamferAngle(1.0, Math.PI / 6, bc, bp))
        {
            double t = Math.Tan(Math.PI / 6);
            Close(vBore - 2 * Ring(r + 1.0 / 3, t / 2), ch.GetVolume());
            FaceInfo[] cones = ch.GetFaceMap().Where(f => f.SurfaceType == SurfaceType.Cone).ToArray();
            Assert.Equal(2, cones.Length);
            Assert.All(cones, c => Close(1 / t, Math.Abs(Math.Tan(c.RadiusMinor))));
        }

        // round 1 of the boss's rims: tori of tube 1 about the ball's centre circles, (r - 1, z 19) and (r + 1, z 11)
        using (var fi = boss.Fillet(1.0, sc))
        {
            Assert.True(fi.CheckTopology().IsClean);
            double spandrel = 1 - Math.PI / 4, c = (10 - 3 * Math.PI) / (12 - 3 * Math.PI);
            Close(vBoss - Ring(r - c, spandrel) + Ring(r + c, spandrel), fi.GetVolume());
            FaceInfo[] faces = fi.GetFaceMap();
            Assert.Equal(10, faces.Length);
            Assert.All(faces, f => Assert.Contains(f.SurfaceType, new[] { SurfaceType.Plane, SurfaceType.Cylinder, SurfaceType.Torus }));
            FaceInfo[] tori = faces.Where(f => f.SurfaceType == SurfaceType.Torus).ToArray();
            Assert.Equal(2, tori.Length);
            Assert.All(tori, f => Close(1.0, f.RadiusMinor));
            Assert.Contains(tori, f => Math.Abs(f.Radius - (r - 1)) < 1e-9 && Math.Abs(f.AxisLocation.Z - 19) < 1e-9);
            Assert.Contains(tori, f => Math.Abs(f.Radius - (r + 1)) < 1e-9 && Math.Abs(f.AxisLocation.Z - 11) < 1e-9);
        }
    }
}
