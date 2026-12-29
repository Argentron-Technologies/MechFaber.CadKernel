namespace MechFaber.CadKernel.SolidCore.Tests;

/// <summary>The operations solidcore adds over MechFaber.CadKernel.OCCT, each against a closed form.</summary>
public sealed class ModellingTests
{
    private static void Close(double expected, double actual, double relative)
    {
        double scale = Math.Max(1.0, Math.Abs(expected));
        Assert.True(
            Math.Abs(expected - actual) <= relative * scale,
            $"expected {expected:R}, got {actual:R} (difference {actual - expected:G3})");
    }

    [Fact]
    public void RoundedOffsetOfABoxIsItsMinkowskiSum()
    {
        // abc + 2(ab + bc + ca)d + πd²(a + b + c) + (4/3)πd³.
        using var box = Shape.Box(10, 20, 30);
        using var grown = box.Offset(1.0, roundConvexEdges: true);
        double expected = 6000.0 + (2.0 * 1100.0) + (Math.PI * 60.0) + (4.0 / 3.0 * Math.PI);
        Close(expected, grown.GetVolume(), 1e-7);
    }

    [Fact]
    public void SharpOffsetOfABoxIsALargerBox()
    {
        using var box = Shape.Box(10, 20, 30);
        using var grown = box.Offset(1.0);
        Close(12.0 * 22.0 * 32.0, grown.GetVolume(), 1e-9);
    }

    [Fact]
    public void OffsetJoinIsTheMinkowskiSumOrTheLargerBox()
    {
        using var box = Shape.Box(10, 20, 30);
        using var arc = box.Offset(1.0, JoinType.Arc);
        Close(6000.0 + (2.0 * 1100.0) + (Math.PI * 60.0) + (4.0 / 3.0 * Math.PI), arc.GetVolume(), 1e-9);
        using var mitre = box.Offset(1.0, JoinType.Intersection);
        Close(12.0 * 22.0 * 32.0, mitre.GetVolume(), 1e-9);
    }

    [Fact]
    public void ArcShellRoundsAnLShapesConcaveEdge()
    {
        // An L section (20 x 20 less the 10 x 10 corner) 10 deep, shelled 1 inward and closed: the
        // cavity is the section eroded by a disc of radius 1 (its reflex corner a quarter circle,
        // its area that of the mitred inset plus 1 - π/4) over a depth of 8.
        using var block = Shape.Box(20, 20, 10);
        using var corner = Shape.Box(new Point3d(10, 10, -1), 11, 11, 12);
        using var l = block.Subtract(corner);
        // mitred inset: [1, 19]² less the corner grown to [9, 19]²
        double mitred = 300.0 * 10.0 - ((18.0 * 18.0) - (10.0 * 10.0)) * 8.0;
        using var sharp = l.Shell(1.0, [], JoinType.Intersection);
        Close(mitred, sharp.GetVolume(), 1e-9);
        using var round = l.Shell(1.0, [], JoinType.Arc);
        Close(mitred - ((1.0 - (Math.PI / 4.0)) * 8.0), round.GetVolume(), 1e-9);
    }

    [Fact]
    public void SweepOfARectangleAlongALineIsAPrism()
    {
        using var prism = Shape.Sweep(
            Curve.Rectangle(0, 0, 2, 3),
            [new Line(new Point3d(0, 0, 0), new Point3d(0, 0, 7))],
            SweepFrame.Translate);
        Close(42.0, prism.GetVolume(), 1e-9);
    }

    [Fact]
    public void RuledLoftBetweenSquaresIsAFrustum()
    {
        // Square frustum: h/3 (A1 + A2 + √(A1 A2)).
        using var frustum = Shape.Loft([Curve.Rectangle(-2, -2, 2, 2, 0), Curve.Rectangle(-1, -1, 1, 1, 3)], degree: 1);
        Close(3.0 / 3.0 * (16.0 + 4.0 + 8.0), frustum.GetVolume(), 1e-9);
    }

    [Fact]
    public void WedgeVolume()
    {
        // Base 10 x 10 at y = 0, top face at y = 5 spanning x in [0, 10], z in [0, 0] (a ridge):
        // a triangular prism, half the box.
        using var wedge = Shape.Wedge(Point3d.Origin, 10, 5, 10, (0, 10), (0, 0));
        Close(250.0, wedge.GetVolume(), 1e-9);
    }

    [Fact]
    public void SewingSixSquaresClosesACube()
    {
        Point3d[] c =
        [
            new(0, 0, 0), new(10, 0, 0), new(10, 10, 0), new(0, 10, 0),
            new(0, 0, 10), new(10, 0, 10), new(10, 10, 10), new(0, 10, 10),
        ];
        int[][] quads = [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];
        var sheets = quads.Select(q => Shape.PlanarFace(Curve.Polygon(c[q[0]], c[q[1]], c[q[2]], c[q[3]]))).ToList();
        try
        {
            (Shape cube, bool closed) = Shape.Sew(sheets);
            using (cube)
            {
                Assert.True(closed);
                Close(1000.0, Math.Abs(cube.GetVolume()), 1e-9);
            }
        }
        finally
        {
            sheets.ForEach(s => s.Dispose());
        }
    }

    [Fact]
    public void SurfacesFromCurves()
    {
        using var ruled = Shape.Ruled(new Line(new Point3d(0, 0, 0), new Point3d(4, 0, 0)), new Line(new Point3d(0, 3, 0), new Point3d(4, 3, 0)));
        Close(12.0, ruled.GetSurfaceArea(), 1e-9);

        using var fill = Shape.Fill(Curve.Rectangle(0, 0, 2, 5));
        Close(10.0, fill.GetSurfaceArea(), 1e-9);

        // A planar 4 x 4 control net evenly spaced over [0, 3] x [0, 6]: the cubic patch is the
        // rectangle itself.
        var grid = new Point3d[4, 4];
        for (int i = 0; i < 4; i++)
        {
            for (int j = 0; j < 4; j++)
            {
                grid[i, j] = new Point3d(i, 2 * j, 0);
            }
        }

        using var patch = Shape.GridSurface(grid);
        Close(18.0, patch.GetSurfaceArea(), 1e-9);
    }

    [Fact]
    public void SplineThroughPointsPassesThroughThem()
    {
        Point3d[] pts = [new(0, 0, 0), new(1, 1, 0), new(2, 0, 0), new(3, 1, 0)];
        Nurbs n = Curve.SplineThrough(pts);
        Assert.Equal(3, n.Degree);
        Assert.Equal(n.ControlPoints.Count + n.Degree + 1, n.Knots.Count);
        Assert.Equal(pts[0], n.ControlPoints[0]);
        Assert.Equal(pts[^1], n.ControlPoints[^1]);
    }

    [Fact]
    public void OffsetOfAnArcInItsPlane()
    {
        var arc = new Arc(Point3d.Origin, Vector3d.UnitZ, Vector3d.UnitX, 5.0, 0.0, Math.PI / 2);
        (Curve[] pieces, Vector3d normal) = arc.ToNurbs().OffsetInPlane(1.0, left: true);
        Assert.NotEmpty(pieces);
        Assert.Equal(1.0, Math.Abs(normal.Z), 12);
    }

    [Fact]
    public void ProjectAndImprintOnAFace()
    {
        using var box = Shape.Box(10, 10, 10);
        int top = box.GetFaceProperties().MaxBy(f => f.Centroid.Z).Index;
        Curve[] projected = box.ProjectCurves(top, [new Line(new Point3d(5, 0, 20), new Point3d(5, 10, 20))], -Vector3d.UnitZ);
        Curve piece = Assert.Single(projected);
        Point3d start = piece switch
        {
            Line l => l.Start,
            Nurbs n => n.ControlPoints[0],
            _ => throw new InvalidOperationException(piece.ToString()),
        };
        Assert.Equal(10.0, start.Z, 9);

        using var split = box.SplitFace(top, projected);
        Assert.Equal(7, split.Counts().Faces);
        Close(1000.0, split.GetVolume(), 1e-12);
    }

    [Fact]
    public void RemovingAFaceLeavesAnOpenSheet()
    {
        using var box = Shape.Box(10, 10, 10);
        int top = box.GetFaceProperties().MaxBy(f => f.Centroid.Z).Index;
        using var open = box.RemoveFaces([top]);
        Assert.False(open.IsSolid);
        Assert.Equal(5, open.Counts().Faces);
        Close(500.0, open.GetSurfaceArea(), 1e-12);
    }

    [Fact]
    public void ExtrudeToNextStopsAtTheTarget()
    {
        using var target = Shape.Box(new Point3d(-10, -10, 20), 20, 20, 5);
        using var prism = Shape.Extrude(Curve.Rectangle(-1, -1, 1, 1), Vector3d.UnitZ, 100);
        using var stopped = prism.ExtrudeToNext([target], Vector3d.UnitZ);
        Close(4.0 * 20.0, stopped.GetVolume(), 1e-9);
    }

    [Fact]
    public void DraftTiltsSideFaces()
    {
        using var box = Shape.Box(new Point3d(-5, -5, 0), 10, 10, 10);
        int[] sides = [.. box.GetFaceProperties().Where(f => f.Centroid.Z > 1 && f.Centroid.Z < 9).Select(f => f.Index)];
        using var drafted = box.Draft(sides, Point3d.Origin, Vector3d.UnitZ, Vector3d.UnitZ, 3.0 * Math.PI / 180.0);
        Assert.True(drafted.GetVolume() < 1000.0);
        Assert.Null(drafted.CheckValid());
    }

    [Fact]
    public void ScrewSweepOfACatalogueSection()
    {
        ((double Radius, double Axial)[] section, double pitch) = ThreadSection.Find("M6", internalThread: false, faceRadius: 3.0);
        using var thread = Shape.Screw(section, Point3d.Origin, Vector3d.UnitZ, Vector3d.UnitX, pitch, 2.0);
        Assert.True(thread.GetVolume() > 0.0);
        BoundingBox b = thread.GetBoundingBox();
        Assert.True(b.Max.Z - b.Min.Z >= 2.0 * pitch);
    }

    [Fact]
    public void InertiaOfACube()
    {
        using var cube = Shape.Box(2, 2, 2);
        double[,] t = cube.GetInertia();
        Close(8.0 * 8.0 / 12.0, t[0, 0], 1e-9);
        Assert.Equal(0.0, t[0, 1], 9);
    }
}
