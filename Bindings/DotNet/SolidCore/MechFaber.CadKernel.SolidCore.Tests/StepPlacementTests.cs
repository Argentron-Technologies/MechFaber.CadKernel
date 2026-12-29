namespace MechFaber.CadKernel.SolidCore.Tests;

/// <summary>
/// STEP import places each solid where the file's assembly puts it (product placements:
/// NEXT_ASSEMBLY_USAGE_OCCURRENCE / CONTEXT_DEPENDENT_SHAPE_REPRESENTATION / ITEM_DEFINED_TRANSFORMATION),
/// as OCCT and faber read the files. Fixtures written by build123d 0.14 (OCCT/XCAF export_step);
/// expected values are OCCT's reading of each (build123d import_step).
/// </summary>
public sealed class StepPlacementTests
{
    private static string Fixture(string name) => Path.Combine(AppContext.BaseDirectory, "Fixtures", name);

    private static void Check(Shape s, double volume, Point3d min, Point3d max, Point3d centre)
    {
        Assert.True(Math.Abs(s.GetVolume() - volume) <= 1e-9 * volume, $"volume {s.GetVolume()} vs {volume}");
        BoundingBox b = s.GetBoundingBox();
        Near(min, b.Min);
        Near(max, b.Max);
        Near(centre, s.GetMassProperties().Centroid);
    }

    private static void Near(Point3d want, Point3d got)
    {
        Assert.True(Math.Abs(want.X - got.X) < 1e-6 && Math.Abs(want.Y - got.Y) < 1e-6 && Math.Abs(want.Z - got.Z) < 1e-6,
            $"{got} vs {want}");
    }

    /// <summary>build123d <c>Box(20, 20, 6).moved(Location((5, 7, -18)))</c>: MechFaber's repro.</summary>
    [Fact]
    public void LoadStepPlacesAProductByItsAssemblyUsage()
    {
        using Shape s = Shape.LoadStep(Fixture("placed_box.step"));
        Check(s, 2400, new Point3d(-5, -3, -21), new Point3d(15, 17, -15), new Point3d(5, 7, -18));

        using ImportResult all = Shape.LoadStepAll(Fixture("placed_box.step"));
        Assert.Equal(1, all.Count);
        Assert.Equal("pad", all.Names[0]);
        Check(all[0], 2400, new Point3d(-5, -3, -21), new Point3d(15, 17, -15), new Point3d(5, 7, -18));
    }

    /// <summary>Box(20, 10, 4) placed 120 degrees about (1, 1, 1) (x to y to z) at (10, -5, 3).</summary>
    [Fact]
    public void ARotatedPlacementIsKept()
    {
        using ImportResult r = Shape.ReadStep(File.ReadAllText(Fixture("rotated.step")));
        Assert.Equal(1, r.Count);
        Assert.Equal("wedge_block", r.Names[0]);
        Check(r[0], 800, new Point3d(10, -5, 3), new Point3d(14, 15, 13), new Point3d(12, 5, 8));
    }

    /// <summary>A sub-assembly (cube and pin) turned 90 degrees about z at z = 50 inside the top assembly.</summary>
    [Fact]
    public void ANestedAssemblyComposesItsPlacements()
    {
        using ImportResult r = Shape.LoadStepAll(Fixture("nested.step"));
        Assert.Equal(3, r.Count);
        Assert.Empty(r.Messages);
        Assert.Equal(["cube", "pin", "base"], r.Names);
        Check(r[0], 1000, new Point3d(-10, 100, 50), new Point3d(0, 110, 60), new Point3d(-5, 105, 55));
        Check(r[1], 2 * Math.PI * 9 * 4, new Point3d(-23, -3, 46), new Point3d(-17, 3, 54), new Point3d(-20, 0, 50));
        Check(r[2], 125, new Point3d(0, 0, 0), new Point3d(5, 5, 5), new Point3d(2.5, 2.5, 2.5));
    }

    /// <summary>One product (one solid in the file) used three times: three solids, each named after it.</summary>
    [Fact]
    public void EachInstanceOfAProductIsItsOwnSolid()
    {
        using ImportResult r = Shape.LoadStepAll(Fixture("instanced.step"));
        Assert.Equal(3, r.Count);
        Assert.Equal(["peg", "peg", "peg"], r.Names);
        Check(r[0], 192, new Point3d(0, 0, 0), new Point3d(8, 6, 4), new Point3d(4, 3, 2));
        Check(r[1], 192, new Point3d(24, 0, 0), new Point3d(30, 8, 4), new Point3d(27, 4, 2));
        Check(r[2], 192, new Point3d(0, 34, 6), new Point3d(8, 40, 10), new Point3d(4, 37, 8));

        using Shape one = Shape.LoadStep(Fixture("instanced.step"));
        Assert.True(Math.Abs(one.GetVolume() - (3 * 192)) <= 1e-9 * 576, $"{one.GetVolume()}");
    }

    [Fact]
    public void AnUnplacedPartIsUnchanged()
    {
        using ImportResult r = Shape.LoadStepAll(Fixture("unplaced.step"));
        Assert.Equal(1, r.Count);
        Assert.Equal("plain", r.Names[0]);
        Check(r[0], 480, new Point3d(0, 0, 0), new Point3d(12, 8, 5), new Point3d(6, 4, 2.5));
    }
}
