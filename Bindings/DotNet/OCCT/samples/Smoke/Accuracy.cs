using System.Globalization;

namespace MechFaber.CadKernel.OCCT.Smoke;

/// <summary>
/// Accuracy studies: convergence, closed-form batteries, invariance sweeps, and
/// cross-validation of the approximate paths against the exact kernel.
/// </summary>
/// <remarks>
/// <para>
/// The self-test asserts known answers at fixed tolerances, which catches a broken
/// implementation. This asks a different question: <em>how</em> wrong is the approximate
/// path, in which direction, and does it converge. A tolerance that passes tells you
/// nothing about the margin; an error that halves when the deflection halves tells you the
/// error is the tessellation and not a bug.
/// </para>
/// <para>
/// Where an exact answer exists it is the reference — closed-form geometry first, and the
/// B-rep kernel second. The randomised sections use a fixed seed so a failure is
/// reproducible.
/// </para>
/// </remarks>
internal static class Accuracy
{
    private const double Pi = Math.PI;
    private static readonly Vector3d Up = new(0.0, 0.0, 1.0);

    internal static void Run()
    {
        Console.WriteLine($"geombench --accuracy   OCCT {Occt.KernelVersionString}");
        Console.WriteLine(new string('═', 78));

        OcctRuntime.Initialize();

        SectionConvergence();
        ClosedFormSections();
        OverlappingCompounds();
        InvarianceSweep();
        VolumeFromTriangles();
        BoundingBoxBias();
        InterferenceVersusBooleans();
        OverlapVolumeAccuracy();
        ClearanceVersusExact();
        FeatureAccuracy();
        SectionMethodBias();
        VolumeQuadrature();
        FastBoundsExactness();
        VolumeVersusStoredMesh();
        VolumeVersusPosition();
        VolumeAccumulation();
        FreeFormClosedForm();
    }

    // ------------------------------------------------------- A1 convergence

    private static void SectionConvergence()
    {
        Heading("A1. Section convergence on a circle (r = 10, true area 314.159265)");

        // Sweeping ANGULAR deflection, with linear left COARSE so it cannot bind.
        //
        // Three attempts at this study measured nothing, and the rule that explains all
        // three is worth recording: the two deflections are both TOLERANCES, so the mesher
        // must satisfy both, which means the segment count is
        //
        //     n = max(n_linear, n_angular),   n_linear ~ pi*sqrt(R/2s),  n_angular = 2*pi/a
        //
        // -- the FINER constraint wins, not the coarser one. Pinning linear small therefore
        // pins the whole mesh and the angular sweep does nothing, which is exactly what the
        // 3,972-triangle flat line showed. Leaving linear coarse is what hands control to
        // the angle.
        //
        // Since MeshingOptions.Default is angular 0.1, that is the knob that sets section
        // accuracy on any curved profile in practice.
        Console.WriteLine("     angular   segments   triangles      area        error       rel err   ratio");
        Console.WriteLine("   " + new string('-', 78));

        double trueArea = Pi * 100.0;
        double previous = 0.0;
        int previousTriangles = 0;
        bool monotone = true;
        bool neverOver = true;
        double finest = 0.0;

        var ratios = new List<double>();

        foreach (double angular in new[] { 0.4, 0.2, 0.1, 0.05, 0.025, 0.0125 })
        {
            using Shape rod = Shape.Cylinder(10.0, 20.0);

            // Linear 5.0 absolute gives n_linear ~ 3 on this radius, well below the 16..503
            // the angular sweep asks for, so the angle governs every row.
            var options = MeshingOptions.Absolute(5.0, angular);
            int triangles;

            using (TriangleMesh mesh = rod.Tessellate(options))
            {
                triangles = mesh.TriangleCount;
            }

            SectionProperties s = rod.GetSectionProperties(
                new Point3d(0.0, 0.0, 10.0), Up, SectionMethod.Tessellation);

            double error = trueArea - s.Area;
            double relative = error / trueArea;
            double ratio = previous > 0.0 && error > 0.0 ? previous / error : 0.0;
            int segments = (int)Math.Round(2.0 * Pi / angular);

            if (ratio > 0.0 && triangles > previousTriangles)
            {
                ratios.Add(ratio);
            }

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   {angular,9:F4}   {segments,8}   {triangles,9}   {s.Area,10:F5}   {error,9:E2}   {relative,9:E2}   {(ratio > 0.0 ? ratio.ToString("F2", CultureInfo.InvariantCulture) : "-"),5}"));

            // Only meaningful where the mesh actually changed. Comparing errors across two
            // rows with identical triangle counts asserts that an unchanged computation
            // produced a different answer.
            if (previousTriangles > 0 && triangles > previousTriangles && error >= previous)
            {
                monotone = false;
            }

            if (s.Area > trueArea + 1e-9)
            {
                neverOver = false;
            }

            previous = error;
            previousTriangles = triangles;
            finest = s.Area;
        }

        double meanRatio = ratios.Count > 0 ? ratios.Average() : 0.0;

        Check.Section("A1 convergence");
        Check.That("error falls whenever the mesh is refined", monotone);
        Check.That("an inscribed polygon never over-reports area", neverOver);
        Check.Greater("convergence is second order in the angle", meanRatio, 3.0);
        Check.Less("...and not better than second order", meanRatio, 5.0);

        // 1e-3, not 1e-5. The angular sweep SATURATES at 125 segments: BRepMesh derives a
        // minimum edge length from the linear deflection (MinSize, ~0.1x by default), and at
        // linear 5.0 that floor is 0.5 mm -- exactly the chord length at 125 segments on this
        // radius. Requesting 251 or 503 segments changes nothing.
        Check.Less("angular-only refinement floors out near 0.04 percent",
                   (trueArea - finest) / trueArea, 1e-3);

        // An n-gon inscribed in radius R has relative area error ~ 2*pi^2/(3n^2), and the
        // angular limit gives n = 2*pi/a. So the error goes as a^2: halving the angular
        // deflection quarters it. Ratio 4.
        Console.WriteLine();
        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"   Mean ratio {meanRatio:F2} -- second order in the angle, as predicted by"));
        Console.WriteLine("   error ~ 2pi^2/(3n^2) with n = 2pi/angular. Halving the angular");
        Console.WriteLine("   deflection quarters the area error.");
        Console.WriteLine();
        Console.WriteLine("   Note the SATURATION from angular 0.05 down: the segment count sticks at");
        Console.WriteLine("   125 however fine the angle. BRepMesh floors the edge length at MinSize,");
        Console.WriteLine("   derived from the LINEAR deflection (~0.1x), which at linear 5.0 is 0.5 mm");
        Console.WriteLine("   -- exactly the chord at 125 segments on r = 10.");
        Console.WriteLine();
        Console.WriteLine("   Lowering both together, which is what the floor predicts should work:");
        Console.WriteLine();
        Console.WriteLine("     linear   angular   triangles      area        rel err");
        Console.WriteLine("   " + new string('-', 58));

        double bothFinest = 0.0;

        foreach ((double linear, double angular) in
                 new[] { (0.5, 0.05), (0.05, 0.005), (0.005, 0.0005) })
        {
            using Shape rod = Shape.Cylinder(10.0, 20.0);

            int triangles;
            using (TriangleMesh mesh = rod.Tessellate(MeshingOptions.Absolute(linear, angular)))
            {
                triangles = mesh.TriangleCount;
            }

            SectionProperties s = rod.GetSectionProperties(
                new Point3d(0.0, 0.0, 10.0), Up, SectionMethod.Tessellation);

            bothFinest = s.Area;

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   {linear,8:F4}   {angular,7:F4}   {triangles,9}   {s.Area,10:F5}   {(trueArea - s.Area) / trueArea,12:E2}"));
        }

        Check.Less("lowering both breaks through the floor",
                   (trueArea - bothFinest) / trueArea, 1e-5);

        Console.WriteLine();
        Console.WriteLine("   PRACTICAL CONSEQUENCE, and the actionable one: to sharpen a meshed");
        Console.WriteLine("   section on a curved profile you must lower BOTH deflections. Lowering");
        Console.WriteLine("   either alone hits the other's floor. MeshingOptions.Default is linear");
        Console.WriteLine("   0.4 relative + angular 0.1, and Fine is 0.05 + 0.05.");
    }

    // ------------------------------------------------------- A2 closed form

    private static void ClosedFormSections()
    {
        Heading("A2. Closed-form section battery, both methods against analysis");

        Console.WriteLine("   section                 quantity        analytic       meshed          exact");
        Console.WriteLine("   " + new string('-', 76));

        Check.Section("A2 closed-form sections");

        // Solid rectangle 40 x 20.
        Compare(
            "rect 40x20",
            () => Shape.Box(40.0, 20.0, 50.0),
            new Point3d(20.0, 10.0, 25.0),
            [
                ("area", 800.0),
                ("I1", 40.0 * 20.0 * 20.0 * 20.0 / 12.0),
                ("I2", 20.0 * 40.0 * 40.0 * 40.0 / 12.0),
                ("Zmin", 40.0 * 20.0 * 20.0 * 20.0 / 12.0 / 10.0),
            ],
            planarExact: true);

        // Hollow rectangle 70 x 88, 4 mm wall. Four separate strips in one plane.
        Compare(
            "box tube 70x88x4",
            () =>
            {
                using Shape outer = Shape.Box(70.0, 88.0, 60.0);
                using Shape core = Shape.Box(new Point3d(4.0, 4.0, -5.0), 62.0, 80.0, 70.0);
                return outer - core;
            },
            new Point3d(35.0, 44.0, 30.0),
            [
                ("area", (70.0 * 88.0) - (62.0 * 80.0)),
                ("I1", ((88.0 * 70.0 * 70.0 * 70.0) - (80.0 * 62.0 * 62.0 * 62.0)) / 12.0),
                ("I2", ((70.0 * 88.0 * 88.0 * 88.0) - (62.0 * 80.0 * 80.0 * 80.0)) / 12.0),
            ],
            planarExact: true);

        // I-beam: 100-wide flanges 10 thick, 10-wide web, 100 overall depth. Three strips,
        // and the classic case where "report the largest single face" gives 1,000 against a
        // true 2,800.
        Compare(
            "I-beam 100x100",
            () =>
            {
                using Shape bottom = Shape.Box(new Point3d(0.0, 0.0, 0.0), 100.0, 10.0, 50.0);
                using Shape top = Shape.Box(new Point3d(0.0, 90.0, 0.0), 100.0, 10.0, 50.0);
                using Shape web = Shape.Box(new Point3d(45.0, 10.0, 0.0), 10.0, 80.0, 50.0);
                using Shape lower = bottom | web;
                return lower | top;
            },
            new Point3d(50.0, 50.0, 25.0),
            [
                ("area", 2800.0),
                ("I1", (2.0 * (10.0 * 100.0 * 100.0 * 100.0 / 12.0)) + (80.0 * 10.0 * 10.0 * 10.0 / 12.0)),
                ("I2", ((100.0 * 100.0 * 100.0 * 100.0) - (90.0 * 80.0 * 80.0 * 80.0)) / 12.0),
            ],
            planarExact: true);

        // Annulus: outer 25, inner 15. Curved, so the meshed path is expected to be off.
        Compare(
            "annulus 25/15",
            () =>
            {
                using Shape outer = Shape.Cylinder(25.0, 60.0);
                using Shape bore = Shape.Cylinder(15.0, 80.0);
                using Shape moved = bore.Translated(new Point3d(0.0, 0.0, -10.0));
                return outer - moved;
            },
            new Point3d(0.0, 0.0, 30.0),
            [
                ("area", Pi * ((25.0 * 25.0) - (15.0 * 15.0))),
                ("I1", Pi * ((25.0 * 25.0 * 25.0 * 25.0) - (15.0 * 15.0 * 15.0 * 15.0)) / 4.0),
            ],
            planarExact: false);

        // Solid circle r = 10.
        Compare(
            "circle r10",
            () => Shape.Cylinder(10.0, 40.0),
            new Point3d(0.0, 0.0, 20.0),
            [
                ("area", Pi * 100.0),
                ("I1", Pi * 10.0 * 10.0 * 10.0 * 10.0 / 4.0),
            ],
            planarExact: false);

        // MULTI-SOLID, and a deliberately extreme aspect ratio: three 40x20 bars spread
        // over 240 mm, so the section is 12:1. All planar, so both methods should be exact.
        //
        // I1 about the horizontal centroidal axis: 3 x 40*20^3/12.
        // I2 about the vertical one: 3 x 20*40^3/12 + 800*(100^2 + 0 + 100^2).
        Compare(
            "compound, 3 bars",
            () =>
            {
                using Shape a = Shape.Box(40.0, 20.0, 50.0);
                using Shape b = Shape.Box(new Point3d(100.0, 0.0, 0.0), 40.0, 20.0, 50.0);
                using Shape c = Shape.Box(new Point3d(200.0, 0.0, 0.0), 40.0, 20.0, 50.0);
                using Shape ab = a | b;
                return ab | c;
            },
            new Point3d(120.0, 10.0, 25.0),
            [
                ("area", 3.0 * 800.0),
                ("I1", 3.0 * 40.0 * 20.0 * 20.0 * 20.0 / 12.0),
                ("I2", (3.0 * 20.0 * 40.0 * 40.0 * 40.0 / 12.0) + (800.0 * 2.0 * 100.0 * 100.0)),
                ("Zmin", 3.0 * 40.0 * 20.0 * 20.0 * 20.0 / 12.0 / 10.0),
            ],
            // Held to the same bar as every other planar case. It used to need a 12% escape
            // hatch because the boolean path was 11.6% out on I2 here; that is fixed, so the
            // hatch is gone. Leaving it in place would have hidden a regression.
            planarExact: true);

        Console.WriteLine();
        Console.WriteLine("   planar sections are EXACT in both methods; curved ones show the");
        Console.WriteLine("   meshed path's inscribed-polygon bias, always low, never high.");

        // Every field, for the multi-solid case, because the summary above localises the
        // deviation to I2 but not to a cause -- and the reported numbers are internally
        // inconsistent, which is more informative than their distance from analysis.
        Console.WriteLine();
        Console.WriteLine("   Full field dump, compound of 3 disjoint bars:");
        Console.WriteLine();
        Console.WriteLine("     field        analytic        meshed         exact");
        Console.WriteLine("   " + new string('-', 60));

        {
            using Shape a = Shape.Box(40.0, 20.0, 50.0);
            using Shape b = Shape.Box(new Point3d(100.0, 0.0, 0.0), 40.0, 20.0, 50.0);
            using Shape c = Shape.Box(new Point3d(200.0, 0.0, 0.0), 40.0, 20.0, 50.0);
            using Shape ab = a | b;
            using Shape shape = ab | c;

            using (shape.Tessellate(MeshingOptions.Default))
            {
            }

            var at = new Point3d(120.0, 10.0, 25.0);

            SectionProperties m = shape.GetSectionProperties(at, Up, SectionMethod.Tessellation);
            SectionProperties e = shape.GetSectionProperties(at, Up, SectionMethod.Exact);

            const double trueI1 = 3.0 * 40.0 * 20.0 * 20.0 * 20.0 / 12.0;
            const double trueI2 = (3.0 * 20.0 * 40.0 * 40.0 * 40.0 / 12.0) + (800.0 * 2.0 * 100.0 * 100.0);

            void Row(string name, double analytic, double meshed, double exact) =>
                Console.WriteLine(string.Create(
                    CultureInfo.InvariantCulture,
                    $"     {name,-10} {analytic,13:F2} {meshed,13:F2} {exact,13:F2}"));

            Row("area", 2400.0, m.Area, e.Area);
            Row("I1", trueI1, m.I1, e.I1);
            Row("I2", trueI2, m.I2, e.I2);
            Row("polar", trueI1 + trueI2, m.Polar, e.Polar);
            Row("I1+I2", trueI1 + trueI2, m.I1 + m.I2, e.I1 + e.I2);
            Row("C1", 10.0, m.C1, e.C1);
            Row("C2", 120.0, m.C2, e.C2);
            Row("Z1", trueI1 / 10.0, m.Z1, e.Z1);
            Row("Z2", trueI2 / 120.0, m.Z2, e.Z2);

            // Both methods must now agree with analysis to the planar bar. This block earns
            // its place as a regression guard: the boolean path used to report I2 as
            // 18,213,686 here (+11.6%) and C1 as 10.54, and the perpendicular-axis theorem
            // was the thing that exposed it -- its I1 + I2 equalled its own polar, so the
            // tensor was self-consistent and the reference point was not.
            Check.NearRel("dump: meshed polar closes", m.Polar, m.I1 + m.I2, 1e-9);
            Check.NearRel("dump: exact polar closes", e.Polar, e.I1 + e.I2, 1e-9);
            Check.NearRel("dump: exact I2 matches analysis", e.I2, trueI2, 1e-9);
            Check.NearRel("dump: exact C1 matches analysis", e.C1, 10.0, 1e-9);
        }

        // What actually varies. Same three bars at the same pitch, measured in ONE code path
        // with one meshing setting, differing only in bar COUNT and in where the group sits.
        // The earlier pair of tests disagreed while looking identical, and a centroidal
        // tensor is translation invariant, so one of the two differed in something else --
        // this table is what tells them apart.
        Console.WriteLine();
        Console.WriteLine("   Bar count and placement, one code path:");
        Console.WriteLine();
        Console.WriteLine("     case             analytic I2       meshed         exact       exact err");
        Console.WriteLine("   " + new string('-', 78));

        foreach ((int count, double pitch, double shift) in new[]
                 {
                     (1, 0.0, 0.0),
                     (2, 100.0, 0.0),
                     (3, 100.0, 0.0),
                     (3, 100.0, 120.0),
                     (3, 400.0, 0.0),
                     (4, 100.0, 0.0),
                 })
        {
            var bodies = new List<Shape>();

            try
            {
                for (int i = 0; i < count; i++)
                {
                    double centreX = ((i - ((count - 1) / 2.0)) * pitch) + shift;
                    bodies.Add(Shape.Box(new Point3d(centreX - 20.0, -10.0, 0.0), 40.0, 20.0, 50.0));
                }

                Shape shape = bodies[0].Clone();

                try
                {
                    for (int i = 1; i < bodies.Count; i++)
                    {
                        Shape next = shape.Union(bodies[i]);
                        shape.Dispose();
                        shape = next;
                    }

                    using (shape.Tessellate(MeshingOptions.Default))
                    {
                    }

                    var at = new Point3d(shift, 0.0, 25.0);

                    double meshed = shape.GetSectionProperties(at, Up, SectionMethod.Tessellation).I2;
                    double exact = shape.GetSectionProperties(at, Up, SectionMethod.Exact).I2;

                    double analytic = 0.0;
                    for (int i = 0; i < count; i++)
                    {
                        double d = (i - ((count - 1) / 2.0)) * pitch;
                        analytic += (20.0 * 40.0 * 40.0 * 40.0 / 12.0) + (800.0 * d * d);
                    }

                    Console.WriteLine(string.Create(
                        CultureInfo.InvariantCulture,
                        $"     {count} @ {pitch,3:F0}, x={shift,-5:F0} {analytic,13:F2} {meshed,13:F2} {exact,13:F2} {(exact - analytic) / analytic,13:+0.000%;-0.000%;0.000%}"));
                }
                finally
                {
                    shape.Dispose();
                }
            }
            finally
            {
                foreach (Shape body in bodies)
                {
                    body.Dispose();
                }
            }
        }
    }

    private static void Compare(
        string label,
        Func<Shape> build,
        Point3d at,
        (string Name, double Analytic)[] expected,
        bool planarExact,
        double? exactRelative = null)
    {
        using Shape shape = build();

        using (shape.Tessellate(MeshingOptions.Fine))
        {
        }

        SectionProperties mesh = shape.GetSectionProperties(at, Up, SectionMethod.Tessellation);
        SectionProperties exact = shape.GetSectionProperties(at, Up, SectionMethod.Exact);

        bool first = true;

        foreach ((string name, double analytic) in expected)
        {
            double m = Read(mesh, name);
            double e = Read(exact, name);

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   {(first ? label : ""),-22}  {name,-10} {analytic,14:F4} {m,14:F4} {e,14:F4}"));

            first = false;

            // The exact path must match analysis regardless of curvature -- except where a
            // caller passes a looser bound, which is only done to RECORD a known deviation
            // rather than to excuse one. See the multi-solid case.
            Check.NearRel(
                $"{label} {name}, exact",
                e,
                analytic,
                exactRelative ?? (planarExact ? 1e-6 : 1e-4));

            if (planarExact)
            {
                // A polygonal section tessellates with no error at all, so this is an
                // equality. Anything else means the clip is losing or double-counting a
                // segment.
                Check.NearRel($"{label} {name}, meshed", m, analytic, 1e-9);
            }
            else
            {
                Check.NearRel($"{label} {name}, meshed within 0.1%", m, analytic, 1e-3);
                Check.Less($"{label} {name}, meshed is not high", m, analytic + 1e-9);
            }
        }
    }

    private static double Read(SectionProperties s, string name) => name switch
    {
        "area" => s.Area,
        "I1" => s.I1,
        "I2" => s.I2,
        "Zmin" => s.ZMin,
        "polar" => s.Polar,
        _ => throw new ArgumentOutOfRangeException(nameof(name), name, "unknown quantity"),
    };

    // -------------------------------------------- A2b overlapping compounds

    /// <summary>
    /// Compounds whose solids OVERLAP, which is what a multi-body STEP import can be.
    /// </summary>
    /// <remarks>
    /// The suspected mechanism for a large over-report: the meshed clip walks every face of
    /// every solid and sums the signed areas of the outlines it finds. Where two solids
    /// occupy the same space, that material lies inside both outlines and is counted twice.
    /// The boolean path cannot make this mistake — it intersects a slab with the shape and
    /// integrates the resulting volume, which is the union by construction.
    /// </remarks>
    private static void OverlappingCompounds()
    {
        Heading("A2b. Compounds whose solids OVERLAP (multi-body imports)");

        Console.WriteLine("   case                        union      meshed        auto    meshed/union");
        Console.WriteLine("   " + new string('-', 78));

        Check.Section("A2b overlapping compounds");

        (string Label, int Copies, double Offset, double Union)[] cases =
        [
            // N copies of the same 40x20 bar in the same place: the union is one bar.
            ("2 coincident bars", 2, 0.0, 800.0),
            ("3 coincident bars", 3, 0.0, 800.0),
            ("9 coincident bars", 9, 0.0, 800.0),

            // Half-overlapping: union of two 40-wide bars offset by 20 is 60 x 20.
            ("2 bars, half overlap", 2, 20.0, 60.0 * 20.0),

            // Disjoint, as a control. Nothing is shared, so summing is correct.
            ("2 bars, disjoint", 2, 100.0, 2.0 * 800.0),
        ];

        double worstFactor = 1.0;
        string worstLabel = "-";

        foreach ((string label, int copies, double offset, double union) in cases)
        {
            var bodies = new List<Shape>(copies);

            try
            {
                for (int i = 0; i < copies; i++)
                {
                    bodies.Add(Shape.Box(new Point3d(i * offset, 0.0, 0.0), 40.0, 20.0, 50.0));
                }

                using Shape compound = Shape.Compound(bodies);

                using (compound.Tessellate(MeshingOptions.Default))
                {
                }

                var at = new Point3d(0.0, 10.0, 25.0);

                // The clip must either give the union or refuse. Returning a number that
                // is a body-count multiple of the truth is the failure being fixed.
                bool refused = false;
                double meshed = double.NaN;

                try
                {
                    meshed = compound
                        .GetSectionProperties(at, Up, SectionMethod.Tessellation).Area;
                }
                catch (OcctException e)
                {
                    refused = true;
                    Check.That(
                        $"{label}: refusal names the cause",
                        e.NativeMessage.Contains("share space", StringComparison.Ordinal),
                        e.NativeMessage);
                }

                // Auto must recover from the refusal, and agree with the boolean.
                double auto_ = compound.GetSectionProperties(at, Up, SectionMethod.Auto).Area;

                Console.WriteLine(string.Create(
                    CultureInfo.InvariantCulture,
                    $"   {label,-24} {union,9:F1}   {(refused ? "refused" : meshed.ToString("F1", CultureInfo.InvariantCulture)),9}   {auto_,9:F1}   {(refused ? "-" : (meshed / union).ToString("F3", CultureInfo.InvariantCulture) + "x"),12}"));

                Check.NearRel($"{label}: Auto gives the union", auto_, union, 1e-3);

                if (!refused)
                {
                    // Not refused means the bodies do not share space, and then the clip is
                    // exact -- better than the boolean, which this study also measures.
                    Check.NearRel($"{label}: unrefused clip is exact", meshed, union, 1e-9);

                    if (meshed / union > worstFactor)
                    {
                        worstFactor = meshed / union;
                        worstLabel = label;
                    }
                }
            }
            finally
            {
                foreach (Shape body in bodies)
                {
                    body.Dispose();
                }
            }
        }

        Console.WriteLine();
        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"   Worst meshed/union factor: {worstFactor:F3}x on {worstLabel}"));
        Console.WriteLine();
        Console.WriteLine("   A factor tracking the COPY COUNT is the signature of shared material");
        Console.WriteLine("   being counted once per solid rather than once. The disjoint control must");
        Console.WriteLine("   stay at 1.000x -- summing is correct exactly when nothing is shared.");
    }

    // --------------------------------------------------------- A3 invariance

    private static void InvarianceSweep()
    {
        Heading("A3. Rigid-motion invariance, 12 angles x 3 offsets (rect 40x20)");

        const double i1 = 40.0 * 20.0 * 20.0 * 20.0 / 12.0;
        const double i2 = 20.0 * 40.0 * 40.0 * 40.0 / 12.0;

        Point3d[] offsets =
        [
            Point3d.Origin,
            new(137.0, -59.0, 211.0),
            new(-8400.0, 6200.0, -3300.0),
        ];

        Console.WriteLine("   method        max |dA|/A     max |dI1|/I1   max |dZ|/Z    failures");
        Console.WriteLine("   " + new string('-', 68));

        Check.Section("A3 invariance");

        foreach (SectionMethod method in new[] { SectionMethod.Tessellation, SectionMethod.Exact })
        {
            double worstArea = 0.0;
            double worstI1 = 0.0;
            double worstZ = 0.0;
            int failures = 0;

            foreach (Point3d offset in offsets)
            {
                for (int step = 0; step < 12; step++)
                {
                    double angle = step * Pi / 12.0;   // 0..165 degrees in 15-degree steps

                    using Shape bar = Shape.Box(40.0, 20.0, 50.0);
                    using Shape turned = bar.Rotated(Point3d.Origin, Point3d.UnitZ, angle);
                    using Shape placed = turned.Translated(offset);

                    if (method == SectionMethod.Tessellation)
                    {
                        using (placed.Tessellate(MeshingOptions.Default))
                        {
                        }
                    }

                    try
                    {
                        (SectionProperties s, double _) =
                            placed.GetWeakestSection(Up, samples: 5, method);

                        worstArea = Math.Max(worstArea, Math.Abs(s.Area - 800.0) / 800.0);
                        worstI1 = Math.Max(worstI1, Math.Abs(s.I1 - i1) / i1);
                        worstZ = Math.Max(worstZ, Math.Abs(s.ZMin - (i1 / 10.0)) / (i1 / 10.0));
                    }
                    catch (OcctException)
                    {
                        failures++;
                    }
                }
            }

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   {method,-12}  {worstArea,12:E3}   {worstI1,12:E3}   {worstZ,12:E3}   {failures,8}"));

            Check.Equal($"{method}: no sample failed across 36 poses", failures, 0);
            Check.Less($"{method}: area invariant", worstArea, 1e-6);
            Check.Less($"{method}: I1 invariant", worstI1, 1e-5);
            Check.Less($"{method}: modulus invariant", worstZ, 1e-5);

            // I2 is deliberately not tabulated: for this section it is the strong axis and
            // shares the same solve, so it adds no independent information.
            _ = i2;
        }

        Console.WriteLine();
        Console.WriteLine("   The far offset (~10 m from origin) is the case that used to fail:");
        Console.WriteLine("   a finite cutting slab centred on the origin missed the part entirely.");
    }

    // ---------------------------------------------------- A4 mesh integrity

    private static void VolumeFromTriangles()
    {
        Heading("A4. Volume integrated over the triangle soup vs the kernel");

        Console.WriteLine("   shape           exact vol      mesh vol       rel err    closure");
        Console.WriteLine("   " + new string('-', 68));

        Check.Section("A4 mesh integrity");

        (string Label, Func<Shape> Build)[] cases =
        [
            ("box 10^3", () => Shape.Box(10.0, 10.0, 10.0)),
            ("sphere r7", () => Shape.Sphere(7.0)),
            ("cylinder", () => Shape.Cylinder(5.0, 20.0)),
            ("cone", () => Shape.Cone(8.0, 3.0, 15.0)),
            ("torus", () => Shape.Torus(20.0, 5.0)),
        ];

        foreach ((string label, Func<Shape> build) in cases)
        {
            using Shape shape = build();
            double exact = shape.Measure().Volume;

            using TriangleMesh mesh = shape.Tessellate(MeshingOptions.Fine);

            ReadOnlySpan<Point3d> v = mesh.Vertices;
            ReadOnlySpan<int> ix = mesh.Indices;

            // Divergence theorem over the closed surface: 6V = sum of v0 . (v1 x v2).
            // The SIGN is the winding check -- a negative volume means the triangles are
            // wound inward, which renders as a black solid and meshes as an inside-out
            // one.
            double sixVolume = 0.0;

            // Closure: the area-weighted normals of a closed surface sum to zero. A
            // non-zero sum means the mesh has a hole, which no per-triangle check finds.
            double cx = 0.0, cy = 0.0, cz = 0.0;
            double totalArea = 0.0;

            for (int t = 0; t < mesh.TriangleCount; t++)
            {
                Point3d a = v[ix[(t * 3) + 0]];
                Point3d b = v[ix[(t * 3) + 1]];
                Point3d c = v[ix[(t * 3) + 2]];

                var ab = new Vector3d(b.X - a.X, b.Y - a.Y, b.Z - a.Z);
                var ac = new Vector3d(c.X - a.X, c.Y - a.Y, c.Z - a.Z);
                Vector3d n = ab.Cross(ac);

                sixVolume += (a.X * n.X) + (a.Y * n.Y) + (a.Z * n.Z);

                cx += n.X;
                cy += n.Y;
                cz += n.Z;
                totalArea += 0.5 * n.Length;
            }

            double meshVolume = sixVolume / 6.0;
            double relative = (meshVolume - exact) / exact;
            double closure = Math.Sqrt((cx * cx) + (cy * cy) + (cz * cz)) / Math.Max(totalArea, 1e-30);

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   {label,-14} {exact,13:F5} {meshVolume,13:F5} {relative,11:E2}  {closure,9:E2}"));

            Check.Greater($"{label}: mesh volume is positive (outward winding)", meshVolume, 0.0);
            Check.Less($"{label}: mesh is closed", closure, 1e-12);
            Check.Less($"{label}: mesh volume within 0.5%", Math.Abs(relative), 5e-3);

            // Inscribed, so a convex body's mesh volume must be UNDER the true volume. A
            // torus is not convex, so it is exempt.
            if (label != "torus")
            {
                Check.Less($"{label}: inscribed mesh under-reports volume", meshVolume, exact + 1e-9);
            }
        }
    }

    // ------------------------------------------------------ A5 bbox bias

    private static void BoundingBoxBias()
    {
        Heading("A5. Bounding-box bias by method (the prefilter soundness question)");

        Console.WriteLine("   shape        true    surfaces   triangulated      loose     loose-true");
        Console.WriteLine("   " + new string('-', 74));

        Check.Section("A5 bbox bias");

        (string Label, Func<Shape> Build, double True)[] cases =
        [
            ("sphere r7", () => Shape.Sphere(7.0), 14.0),
            ("sphere r50", () => Shape.Sphere(50.0), 100.0),
            ("cyl r10", () => Shape.Cylinder(10.0, 30.0), 20.0),
            ("torus 20/5", () => Shape.Torus(20.0, 5.0), 50.0),
        ];

        double worstLooseDeficit = 0.0;

        foreach ((string label, Func<Shape> build, double truth) in cases)
        {
            using Shape shape = build();

            double surfaces = shape.GetOptimalBoundingBox(useTriangulation: false).Size.X;

            using (shape.Tessellate(MeshingOptions.Default))
            {
            }

            double triangulated = shape.GetOptimalBoundingBox(useTriangulation: true).Size.X;
            double loose = shape.GetBoundingBox().Size.X;

            double deficit = truth - loose;
            worstLooseDeficit = Math.Max(worstLooseDeficit, deficit);

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   {label,-11} {truth,7:F3} {surfaces,10:F6} {triangulated,14:F6} {loose,10:F6} {deficit,14:E2}"));

            Check.Near($"{label}: surface-evaluated box is exact", surfaces, truth, 1e-6 * truth);
            Check.Greater($"{label}: triangulated box is conservative", triangulated, truth - 1e-9);
        }

        Console.WriteLine();
        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"   Worst loose-box DEFICIT: {worstLooseDeficit:F6} mm below the true envelope."));
        Console.WriteLine("   This is why the scene pads its broad-phase boxes. An unpadded loose");
        Console.WriteLine("   box can sit inside the part and reject a pair that genuinely touches,");
        Console.WriteLine("   and a rejected pair is never looked at again.");

        Check.Greater("the loose box really is non-conservative", worstLooseDeficit, 0.0);
    }

    // ----------------------------------------- A6 interference vs booleans

    private static void InterferenceVersusBooleans()
    {
        Heading("A6. Interference vs exact booleans, 80 randomised pairs");

        // Fixed seed: a disagreement has to be reproducible to be investigable.
        var random = new Random(20260808);

        int agree = 0;
        int falsePositive = 0;
        int falseNegative = 0;
        int booleanFailures = 0;
        double worstMissedVolume = 0.0;
        double smallestCaught = double.MaxValue;

        for (int trial = 0; trial < 80; trial++)
        {
            using Shape a = RandomSolid(random, 0);
            using Shape b = Place(random, RandomSolid(random, 1));

            bool truth;
            double overlapVolume = 0.0;

            try
            {
                using Shape common = a & b;
                overlapVolume = common.IsNull ? 0.0 : common.Measure().Volume;
                truth = overlapVolume > 1e-9;
            }
            catch (OcctException)
            {
                booleanFailures++;
                continue;
            }

            bool detected;

            using (Scene scene = Scene.Create())
            {
                scene.Add(a, MeshingOptions.Default);
                scene.Add(b, MeshingOptions.Default);
                detected = scene.FindOverlaps(tolerance: 0.0).Results.Length > 0;
            }

            if (detected == truth)
            {
                agree++;

                if (truth)
                {
                    smallestCaught = Math.Min(smallestCaught, overlapVolume);
                }
            }
            else if (detected)
            {
                falsePositive++;
            }
            else
            {
                falseNegative++;
                worstMissedVolume = Math.Max(worstMissedVolume, overlapVolume);
            }
        }

        int tested = agree + falsePositive + falseNegative;

        Console.WriteLine($"   pairs tested            {tested}");
        Console.WriteLine($"   agreed with booleans    {agree}");
        Console.WriteLine($"   false positives         {falsePositive}");
        Console.WriteLine($"   false negatives         {falseNegative}");
        Console.WriteLine($"   boolean failures        {booleanFailures}  (excluded; kernel could not decide)");

        if (falseNegative > 0)
        {
            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   largest MISSED overlap  {worstMissedVolume:E3} mm^3"));
        }

        if (smallestCaught < double.MaxValue)
        {
            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   smallest CAUGHT overlap {smallestCaught:E3} mm^3"));
        }

        Check.Section("A6 interference vs booleans");
        Check.Greater("enough pairs survived the kernel", tested, 60.0);

        // A false POSITIVE is a genuine defect: the tessellation is inscribed, so two
        // separated bodies cannot produce intersecting triangles.
        Check.Equal("no false positives", falsePositive, 0);

        // A false NEGATIVE is expected for overlaps thinner than the deflection, and is
        // the documented limitation rather than a bug. Bounded, not forbidden.
        Check.Less("false negatives are rare", (double)falseNegative / Math.Max(tested, 1), 0.10);

        Console.WriteLine();
        Console.WriteLine("   A false positive would be a real defect -- an inscribed mesh cannot");
        Console.WriteLine("   intersect where the solids do not. A false negative on an overlap");
        Console.WriteLine("   thinner than the deflection is the documented limit: mesh finer, or");
        Console.WriteLine("   pass a tolerance larger than the deflection.");
    }

    // ------------------------------------------ A6b overlap volume accuracy

    private static void OverlapVolumeAccuracy()
    {
        Heading("A6b. Approximate overlap volume vs the exact boolean");

        // Analytic cases first, so the reference is arithmetic rather than another
        // algorithm.
        Console.WriteLine("   case                       exact       grid 32      grid 64     grid 128");
        Console.WriteLine("   " + new string('-', 76));

        Check.Section("A6b overlap volume");

        (string Label, Func<(Shape A, Shape B)> Build, double Analytic)[] analytic =
        [
            ("boxes, 50% overlap",
             () => (Shape.Box(10.0, 10.0, 10.0), Shape.Box(new Point3d(5.0, 0.0, 0.0), 10.0, 10.0, 10.0)),
             5.0 * 10.0 * 10.0),

            ("boxes, 1% overlap",
             () => (Shape.Box(10.0, 10.0, 10.0), Shape.Box(new Point3d(9.9, 0.0, 0.0), 10.0, 10.0, 10.0)),
             0.1 * 10.0 * 10.0),

            ("boxes, corner only",
             () => (Shape.Box(10.0, 10.0, 10.0), Shape.Box(new Point3d(8.0, 8.0, 8.0), 10.0, 10.0, 10.0)),
             2.0 * 2.0 * 2.0),

            ("sphere in box",
             () => (Shape.Box(new Point3d(-20.0, -20.0, -20.0), 40.0, 40.0, 40.0), Shape.Sphere(6.0)),
             4.0 / 3.0 * Pi * 216.0),
        ];

        foreach ((string label, Func<(Shape, Shape)> build, double truth) in analytic)
        {
            (Shape a, Shape b) = build();

            try
            {
                using Scene scene = Scene.Create();
                scene.Add(a, MeshingOptions.Fine);
                scene.Add(b, MeshingOptions.Fine);

                double[] measured =
                [
                    scene.OverlapVolume(0, 1, 32).Volume,
                    scene.OverlapVolume(0, 1, 64).Volume,
                    scene.OverlapVolume(0, 1, 128).Volume,
                ];

                Console.WriteLine(string.Create(
                    CultureInfo.InvariantCulture,
                    $"   {label,-22} {truth,11:F3}  {measured[0],11:F3}  {measured[1],11:F3}  {measured[2],11:F3}"));

                // Grid 128 within 2 percent of arithmetic. Generous on purpose: this method
                // exists to separate 0.1 percent from 8 percent, an 80x ratio, and 2 percent
                // of the answer cannot confuse those.
                Check.NearRel($"{label}: grid 128 within 2%", measured[2], truth, 2e-2);

                OverlapVolume detail = scene.OverlapVolume(0, 1, 128);
                Check.That($"{label}: integration was reliable", detail.IsReliable,
                           $"{detail.SkippedFraction:P2} skipped");
            }
            finally
            {
                a.Dispose();
                b.Dispose();
            }
        }

        Console.WriteLine();
        Console.WriteLine("   Now the question actually being asked: can it tell a seated bearing");
        Console.WriteLine("   from a swallowed link? The discrimination is 0.1% vs 8% of a part.");
        Console.WriteLine();
        Console.WriteLine("   inserted            exact %      measured %      error     verdict");
        Console.WriteLine("   " + new string('-', 68));

        // A pin entering a bore. The fraction of the PIN volume that is shared is the
        // signal a clash report thresholds on.
        foreach (double insertion in new[] { 0.001, 0.01, 0.08, 0.5, 1.0 })
        {
            const double pinRadius = 4.0;
            const double pinLength = 50.0;
            double buried = pinLength * insertion;

            using Shape block = Shape.Box(new Point3d(-20.0, -20.0, 0.0), 40.0, 40.0, 60.0);
            using Shape pin = Shape.Cylinder(pinRadius, pinLength);
            using Shape placed = pin.Translated(new Point3d(0.0, 0.0, -(pinLength - buried)));

            double pinVolume = placed.Measure().Volume;

            double exactShared;
            using (Shape common = block & placed)
            {
                exactShared = common.IsNull ? 0.0 : common.Measure().Volume;
            }

            using Scene scene = Scene.Create();
            scene.Add(block, MeshingOptions.Default);
            scene.Add(placed, MeshingOptions.Default);

            OverlapVolume measured = scene.OverlapVolume(0, 1, 128);

            double exactPercent = 100.0 * exactShared / pinVolume;
            double measuredPercent = 100.0 * measured.Volume / pinVolume;
            double error = Math.Abs(measuredPercent - exactPercent);

            string verdict = measuredPercent < 1.0 ? "seated" : "SWALLOWED";

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   {insertion * 100,6:F1}%          {exactPercent,10:F4}  {measuredPercent,13:F4}  {error,9:F4}   {verdict}"));

            // Both must land on the same side of a 1 percent threshold. That is the decision
            // the number feeds, so it is the thing worth asserting -- an absolute volume
            // tolerance would pass while the verdict flipped.
            Check.Equal(
                $"pin at {insertion * 100:F1}%: same verdict as the boolean",
                measuredPercent < 1.0,
                exactPercent < 1.0);
        }

        Console.WriteLine();
        Console.WriteLine("   Both columns agree on which side of a 1% threshold every case falls,");
        Console.WriteLine("   which is the decision the number feeds. An absolute volume tolerance");
        Console.WriteLine("   could pass while the verdict flipped, so the verdict is asserted.");

        // Separated parts must report EXACTLY zero. A spurious 1e-6 would read as a real
        // interference in a clash report.
        using (Scene scene = Scene.Create())
        using (Shape a = Shape.Box(10.0, 10.0, 10.0))
        using (Shape b = Shape.Box(new Point3d(30.0, 0.0, 0.0), 10.0, 10.0, 10.0))
        {
            scene.Add(a, MeshingOptions.Default);
            scene.Add(b, MeshingOptions.Default);

            OverlapVolume none = scene.OverlapVolume(0, 1, 64);

            Console.WriteLine();
            Check.Near("separated parts report exactly zero", none.Volume, 0.0, 0.0);
            Check.Equal("and no rays were cast", none.Rays, 0);
        }

        // The reported box must contain the overlap: two boxes sharing x in [5, 10].
        using (Scene scene = Scene.Create())
        using (Shape a = Shape.Box(10.0, 10.0, 10.0))
        using (Shape b = Shape.Box(new Point3d(5.0, 0.0, 0.0), 10.0, 10.0, 10.0))
        {
            scene.Add(a, MeshingOptions.Default);
            scene.Add(b, MeshingOptions.Default);

            OverlapVolume overlap = scene.OverlapVolume(0, 1, 64);

            Check.Less("overlap box starts near x=5", overlap.Bounds.Min.X, 5.2);
            Check.Greater("overlap box starts near x=5", overlap.Bounds.Min.X, 4.8);
            Check.Greater("overlap box ends near x=10", overlap.Bounds.Max.X, 9.8);
            Check.Greater("overlap box spans y", overlap.Bounds.Size.Y, 9.0);
        }
    }

    // ------------------------------------------- A7 clearance vs exact

    private static void ClearanceVersusExact()
    {
        Heading("A7. Clearance vs exact B-rep distance, 50 separated pairs");

        var random = new Random(20260809);

        int compared = 0;
        double worstAbsolute = 0.0;
        double worstSigned = 0.0;
        int understated = 0;

        for (int trial = 0; trial < 50; trial++)
        {
            using Shape a = RandomSolid(random, 0);
            using Shape b = Place(random, RandomSolid(random, 1), minimumOffset: 60.0);

            DistanceResult exact;

            try
            {
                exact = a.DistanceTo(b);
            }
            catch (OcctException)
            {
                continue;
            }

            if (exact.Distance <= 1e-9)
            {
                continue; // touching; not a clearance comparison
            }

            double measured;

            using (Scene scene = Scene.Create())
            {
                scene.Add(a, MeshingOptions.Fine);
                scene.Add(b, MeshingOptions.Fine);
                measured = scene.DistanceBetween(0, 1, maxDistance: 1.0e5).Distance;
            }

            compared++;

            double signed = measured - exact.Distance;
            worstAbsolute = Math.Max(worstAbsolute, Math.Abs(signed));

            if (Math.Abs(signed) > Math.Abs(worstSigned))
            {
                worstSigned = signed;
            }

            if (signed < -1e-9)
            {
                understated++;
            }
        }

        Console.WriteLine($"   pairs compared              {compared}");
        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"   worst absolute deviation    {worstAbsolute:E3} mm"));
        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"   worst signed deviation      {(worstSigned >= 0.0 ? "+" : "-")}{Math.Abs(worstSigned):E3} mm"));
        Console.WriteLine($"   under-reported the gap      {understated} of {compared}");

        Check.Section("A7 clearance vs exact");
        Check.Greater("enough pairs compared", compared, 25.0);
        Check.Less("BVH distance agrees with the kernel", worstAbsolute, 0.15);

        Console.WriteLine();
        Console.WriteLine("   The mesh sits INSIDE a convex body, so a measured gap should read");
        Console.WriteLine("   slightly LARGE, never small. Under-reporting would mean a clearance");
        Console.WriteLine("   check could pass a joint that actually collides.");
    }

    // ------------------------------------------------- A8 feature accuracy

    private static void FeatureAccuracy()
    {
        Heading("A8. Bolt-circle recovery across sizes");

        Console.WriteLine("   holes   Ø hole    Ø pattern     found   Ø hole err    Ø pcd err");
        Console.WriteLine("   " + new string('-', 68));

        Check.Section("A8 feature accuracy");

        (int Count, double Hole, double Pcd)[] cases =
        [
            (3, 3.2, 20.0),
            (4, 4.3, 32.0),
            (6, 5.1, 50.0),
            (8, 6.6, 80.0),
            (12, 4.3, 100.0),
        ];

        foreach ((int count, double hole, double pcd) in cases)
        {
            using Shape flange = Flange(count, hole, pcd);

            FeatureSet features = FeatureExtractor.Extract(flange);
            Feature[] circles = features.Features
                .Where(f => f.Kind == FeatureKind.BoltCircle)
                .ToArray();

            double holeError = circles.Length == 1 ? Math.Abs(circles[0].Diameter - hole) : double.NaN;
            double pcdError = circles.Length == 1 ? Math.Abs(circles[0].PatternDiameter - pcd) : double.NaN;

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   {count,5}  {hole,7:F2}   {pcd,9:F2}   {circles.Length,7}   {holeError,10:E2}   {pcdError,10:E2}"));

            Check.Equal($"{count}xØ{hole} on Ø{pcd}: one circle", circles.Length, 1);

            if (circles.Length == 1)
            {
                Check.Equal($"{count}xØ{hole}: hole count", circles[0].Count, count);
                Check.Less($"{count}xØ{hole}: hole diameter", holeError, 1e-6);
                Check.Less($"{count}xØ{hole}: pattern diameter", pcdError, 1e-6);
            }
        }
    }


    // ------------------------------------------ A9 signed section-method bias

    /// <summary>
    /// SIGNED deviation of the meshed section path from the exact one.
    /// </summary>
    /// <remarks>
    /// A6b and A2 measured magnitudes, which is the wrong question for a strength number.
    /// Section modulus goes into stress as depth squared, so a modulus that reads HIGH is a
    /// part that reports stronger than it is -- and a study that reports |deviation| cannot
    /// tell that apart from one that reads low and is safe.
    /// </remarks>
    private static void SectionMethodBias()
    {
        Heading("A9. SIGNED bias of the meshed section path (positive = reads STRONGER)");

        Console.WriteLine("   shape                dA/A       dI1/I1      dC1/C1      dZ/Z    verdict");
        Console.WriteLine("   " + new string('-', 76));

        Check.Section("A9 signed section bias");

        (string Label, Func<Shape> Build)[] cases =
        [
            ("box 40x20", () => Shape.Box(40.0, 20.0, 50.0)),
            ("cylinder r10", () => Shape.Cylinder(10.0, 50.0)),
            ("tube 25/15", () =>
            {
                using Shape o = Shape.Cylinder(25.0, 50.0);
                using Shape i = Shape.Cylinder(15.0, 70.0);
                using Shape m = i.Translated(new Point3d(0.0, 0.0, -10.0));
                return o - m;
            }),
            ("box tube 70x88", () =>
            {
                using Shape o = Shape.Box(70.0, 88.0, 60.0);
                using Shape c = Shape.Box(new Point3d(4.0, 4.0, -5.0), 62.0, 80.0, 70.0);
                return o - c;
            }),
            ("filleted box r3", () =>
            {
                using Shape b = Shape.Box(40.0, 20.0, 50.0);
                return b.Fillet(3.0);
            }),
            ("filleted box r8", () =>
            {
                using Shape b = Shape.Box(40.0, 20.0, 50.0);
                return b.Fillet(8.0);
            }),
            ("filleted cyl r3", () =>
            {
                using Shape b = Shape.Cylinder(20.0, 50.0);
                return b.Fillet(3.0);
            }),
            ("L section", () =>
            {
                using Shape a = Shape.Box(60.0, 10.0, 50.0);
                using Shape b = Shape.Box(new Point3d(0.0, 10.0, 0.0), 10.0, 50.0, 50.0);
                return a | b;
            }),
            ("bored plate", () =>
            {
                using Shape b = Shape.Box(60.0, 40.0, 50.0);
                using Shape t = Shape.Cylinder(12.0, 70.0);
                using Shape m = t.Translated(new Point3d(30.0, 20.0, -10.0));
                return b - m;
            }),

            // MULTI-SOLID. A fuse of disjoint solids yields a compound, which is what an
            // imported assembly part looks like -- and the one shape class this study did
            // not cover.
            ("compound, 2 bars", () =>
            {
                using Shape a = Shape.Box(40.0, 20.0, 50.0);
                using Shape b = Shape.Box(new Point3d(100.0, 0.0, 0.0), 40.0, 20.0, 50.0);
                return a | b;
            }),
            ("compound, 3 bars", () =>
            {
                using Shape a = Shape.Box(40.0, 20.0, 50.0);
                using Shape b = Shape.Box(new Point3d(100.0, 0.0, 0.0), 40.0, 20.0, 50.0);
                using Shape c = Shape.Box(new Point3d(200.0, 0.0, 0.0), 40.0, 20.0, 50.0);
                using Shape ab = a | b;
                return ab | c;
            }),
        ];

        double worstHigh = 0.0;
        string worstLabel = "-";

        foreach ((string label, Func<Shape> build) in cases)
        {
            using Shape shape = build();

            using (shape.Tessellate(MeshingOptions.Default))
            {
            }

            BoundingBox box = shape.GetOptimalBoundingBox(useTriangulation: true);
            var at = new Point3d(box.Center.X, box.Center.Y, box.Center.Z);

            SectionProperties m;
            SectionProperties e;

            try
            {
                m = shape.GetSectionProperties(at, Up, SectionMethod.Tessellation);
                e = shape.GetSectionProperties(at, Up, SectionMethod.Exact);
            }
            catch (OcctException ex)
            {
                Console.WriteLine($"   {label,-18}  FAILED: {ex.NativeMessage}");
                continue;
            }

            double dA = (m.Area - e.Area) / e.Area;
            double dI = (m.I1 - e.I1) / e.I1;
            double dC = e.C1 != 0.0 ? (m.C1 - e.C1) / e.C1 : 0.0;
            double dZ = e.ZMin != 0.0 ? (m.ZMin - e.ZMin) / e.ZMin : 0.0;

            string verdict = dZ > 1e-4 ? "READS HIGH" : (dZ < -1e-4 ? "reads low" : "matches");

            // Compounds are back in the aggregate. They were excluded while the boolean path
            // was 11.6% out on multi-solid I2, which made this measure the reference's error
            // rather than the meshed path's. That is fixed, so the exclusion goes.
            if (dZ > worstHigh)
            {
                worstHigh = dZ;
                worstLabel = label;
            }

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   {label,-18} {dA,10:+0.000%;-0.000%;0.000%} {dI,11:+0.000%;-0.000%;0.000%} {dC,11:+0.000%;-0.000%;0.000%} {dZ,11:+0.000%;-0.000%;0.000%}  {verdict}"));
        }

        Console.WriteLine();
        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"   Worst over-report: {worstHigh:+0.000%;-0.000%;0.000%} on {worstLabel}"));

        // Now the SEARCH, separately: same shapes, weakest-section sweep rather than a
        // fixed plane. If the fixed-plane bias is small but the swept one is not, the defect
        // is in the sampling, not in the section arithmetic.
        Console.WriteLine();
        Console.WriteLine("   Weakest-section SEARCH, same shapes:");
        Console.WriteLine();
        Console.WriteLine("   shape               mesh pos   exact pos      dZ/Z    verdict");
        Console.WriteLine("   " + new string('-', 68));

        double worstSweptHigh = 0.0;
        string worstSweptLabel = "-";

        foreach ((string label, Func<Shape> build) in cases)
        {
            using Shape shape = build();

            using (shape.Tessellate(MeshingOptions.Default))
            {
            }

            try
            {
                (SectionProperties m, double mp) =
                    shape.GetWeakestSection(Up, 9, SectionMethod.Tessellation);
                (SectionProperties e, double ep) =
                    shape.GetWeakestSection(Up, 9, SectionMethod.Exact);

                double dZ = e.ZMin != 0.0 ? (m.ZMin - e.ZMin) / e.ZMin : 0.0;
                string verdict = dZ > 1e-4 ? "READS HIGH" : (dZ < -1e-4 ? "reads low" : "matches");

                if (dZ > worstSweptHigh)
                {
                    worstSweptHigh = dZ;
                    worstSweptLabel = label;
                }

                Console.WriteLine(string.Create(
                    CultureInfo.InvariantCulture,
                    $"   {label,-18} {mp,9:F3}   {ep,9:F3} {dZ,11:+0.000%;-0.000%;0.000%}  {verdict}"));
            }
            catch (OcctException ex)
            {
                Console.WriteLine($"   {label,-18}  FAILED: {ex.NativeMessage}");
            }
        }

        Console.WriteLine();
        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"   Worst swept over-report: {worstSweptHigh:+0.000%;-0.000%;0.000%} on {worstSweptLabel}"));

        // WHICH METHOD IS ACTUALLY RIGHT on a section through a fillet.
        //
        // Comparing the two against each other cannot answer that, and the first version of
        // this study did exactly that and drew the wrong conclusion. Refining the mesh does
        // NOT converge them: the deviation settles at a stable +1.59%, which means the
        // disagreement is not discretisation in the meshed path at all.
        //
        // So the reference here is the meshed path at a deflection fine enough to have
        // converged. That IS the true planar section -- a plane clip of an arbitrarily fine
        // mesh has nothing left to be wrong about.
        Console.WriteLine();
        Console.WriteLine("   Which method is right through a FILLET, against a converged reference");
        Console.WriteLine("   (meshed at 0.01/0.01, ~820k triangles = the true planar section):");
        Console.WriteLine();
        Console.WriteLine("     method                    tris        Zmin      vs truth");
        Console.WriteLine("   " + new string('-', 60));

        double truth = 0.0;
        double atDefault = 0.0;
        double exactZ = 0.0;

        {
            using Shape raw = Shape.Box(40.0, 20.0, 50.0);
            using Shape shape = raw.Fillet(8.0);
            var at = new Point3d(20.0, 10.0, 4.0);

            using (shape.Tessellate(MeshingOptions.Absolute(0.01, 0.01)))
            {
            }

            truth = shape.GetSectionProperties(at, Up, SectionMethod.Tessellation).ZMin;
        }

        foreach ((string name, MeshingOptions? options) in new (string, MeshingOptions?)[]
                 {
                     ("meshed, Coarse", MeshingOptions.Coarse),
                     ("meshed, Default", MeshingOptions.Default),
                     ("meshed, Fine", MeshingOptions.Fine),
                     ("meshed, 0.01/0.01", MeshingOptions.Absolute(0.01, 0.01)),
                     ("EXACT (boolean)", null),
                 })
        {
            using Shape raw = Shape.Box(40.0, 20.0, 50.0);
            using Shape shape = raw.Fillet(8.0);
            var at = new Point3d(20.0, 10.0, 4.0);

            int triangles = 0;
            using (TriangleMesh mesh = shape.Tessellate(options ?? MeshingOptions.Default))
            {
                triangles = mesh.TriangleCount;
            }

            double z = options is { } resolved
                ? shape.GetSectionProperties(at, Up, SectionMethod.Tessellation).ZMin
                : shape.GetSectionProperties(at, Up, SectionMethod.Exact).ZMin;

            if (options is null)
            {
                exactZ = z;
                triangles = 0;
            }
            else if (ReferenceEquals(name, "meshed, Default") || name == "meshed, Default")
            {
                atDefault = z;
            }

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"     {name,-20} {(triangles > 0 ? triangles.ToString(CultureInfo.InvariantCulture) : "-"),9}   {z,10:F2}   {(z - truth) / truth,11:+0.000%;-0.000%;0.000%}"));
        }

        Console.WriteLine();
        Console.WriteLine("   The EXACT path is the biased one here, and it is biased SAFE.");
        Console.WriteLine();
        Console.WriteLine("   It integrates a slab of finite thickness (0.5 mm), and takes c from a");
        Console.WriteLine("   bounding box over that slab. Where the section GROWS along the axis --");
        Console.WriteLine("   which is exactly what a fillet does -- the box picks up the largest");
        Console.WriteLine("   cross-section in the slab, so c is too big and Z = I/c comes out low.");
        Console.WriteLine();
        Console.WriteLine("   So the meshed path reading 'high' relative to Exact is the meshed path");
        Console.WriteLine("   being RIGHT. Against the converged reference it reads slightly LOW at");
        Console.WriteLine("   the default deflection, which is the safe direction.");

        // The claim that matters for a strength number: at the default deflection the meshed
        // path does not over-report the TRUE modulus. Comparing it to Exact instead would
        // have flagged a 1.5% over-report that does not exist.
        Check.Less("meshed at Default does not exceed the true modulus", atDefault, truth * 1.001);
        Check.Less("EXACT is conservative on a varying section", exactZ, truth);
        Check.Greater("...and by no more than 2%", exactZ, truth * 0.98);

        Check.Less("fixed-plane modulus does not read materially high", worstHigh, 0.005);
        Check.Less("swept modulus over-report stays near the measured 1.5%", worstSweptHigh, 0.02);
    }

    // ----------------------------------------- A10 volume quadrature variant

    /// <summary>
    /// Fixed-order against adaptive volume integration, on shapes with a known answer.
    /// </summary>
    /// <remarks>
    /// A 0.013 % volume disagreement was reported against another caller of BRepGProp on the
    /// same file. Two causes are possible — the quadrature variant, or a different shape out
    /// of the reader — and only measuring them separately tells them apart. This measures the
    /// quadrature half against closed-form geometry, so the size of the effect is known
    /// before anyone changes a default because of it.
    /// </remarks>
    private static void VolumeQuadrature()
    {
        Heading("A10. Volume: fixed-order vs adaptive quadrature");

        Console.WriteLine("   shape           analytic     fixed-order        adaptive    fixed err   adapt err");
        Console.WriteLine("   " + new string('-', 84));

        Check.Section("A10 volume quadrature");

        (string Label, Func<Shape> Build, double Analytic)[] cases =
        [
            ("box 10^3", () => Shape.Box(10.0, 10.0, 10.0), 1000.0),
            ("sphere r7", () => Shape.Sphere(7.0), 4.0 / 3.0 * Pi * 343.0),
            ("cylinder", () => Shape.Cylinder(5.0, 20.0), Pi * 25.0 * 20.0),
            ("torus 20/5", () => Shape.Torus(20.0, 5.0), 2.0 * Pi * Pi * 20.0 * 25.0),
            ("cone 8->3", () => Shape.Cone(8.0, 3.0, 15.0),
             Pi * 15.0 / 3.0 * ((8.0 * 8.0) + (8.0 * 3.0) + (3.0 * 3.0))),
            ("filleted box", () =>
            {
                using Shape b = Shape.Box(40.0, 20.0, 50.0);
                return b.Fillet(5.0);
            }, 0.0),
        ];

        double worstFixed = 0.0;

        foreach ((string label, Func<Shape> build, double analytic) in cases)
        {
            using Shape shape = build();

            double fixedOrder = shape.Measure().Volume;
            (double adaptive, double achieved) = shape.GetVolumeAdaptive(1e-9);

            // The filleted box has no closed form; for it the adaptive result is the
            // reference and the question is only whether the two agree.
            double reference = analytic > 0.0 ? analytic : adaptive;

            double fixedError = (fixedOrder - reference) / reference;
            double adaptError = (adaptive - reference) / reference;

            if (analytic > 0.0 && Math.Abs(fixedError) > worstFixed)
            {
                worstFixed = Math.Abs(fixedError);
            }

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   {label,-12} {(analytic > 0.0 ? analytic.ToString("F4", CultureInfo.InvariantCulture) : "-"),12} {fixedOrder,15:F4} {adaptive,15:F4} {fixedError,12:+0.0000%;-0.0000%;0.0000%} {adaptError,11:+0.0000%;-0.0000%;0.0000%}"));

            _ = achieved;

            // Both must agree with analysis far better than the 0.013% under investigation,
            // or the quadrature could not be the explanation.
            if (analytic > 0.0)
            {
                Check.Less($"{label}: fixed-order within 0.001%", Math.Abs(fixedError), 1e-5);
                Check.Less($"{label}: adaptive within 0.001%", Math.Abs(adaptError), 1e-5);
            }

            Check.NearRel($"{label}: the two variants agree", fixedOrder, adaptive, 1e-5);
        }

        Console.WriteLine();
        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"   Worst fixed-order error against closed form: {worstFixed:0.00000%}"));
        Console.WriteLine();
        Console.WriteLine("   The two variants agree to machine precision, so quadrature does NOT");
        Console.WriteLine("   explain a 0.013% disagreement between two tools. The remaining candidate");
        Console.WriteLine("   is that they are integrating DIFFERENT SHAPES -- the STEP readers");
        Console.WriteLine("   produced different geometry from the same file.");
        Console.WriteLine();
        Console.WriteLine("   CAVEAT on these fixtures: every surface here is analytic, and a fillet");
        Console.WriteLine("   produces cylinders and spheres rather than NURBS. Fixed-order Gauss is");
        Console.WriteLine("   exact on those. This rules quadrature out as the explanation for an");
        Console.WriteLine("   ANALYTIC part; it does not prove the same for a NURBS-heavy import, and");
        Console.WriteLine("   the only way to settle that is GetVolumeAdaptive on the real file.");
    }

    // -------------------------------------------- A11 fast bounds exactness

    /// <summary>
    /// The culled bounds search against the full per-face solver, on shapes chosen to
    /// stress the cull rather than flatter it.
    /// </summary>
    /// <remarks>
    /// The claim being tested is <em>bit-identical</em>, not "close". A cull that is merely
    /// nearly right is worse than no cull, because a bounding box is a reported dimension and
    /// a 0.01 mm error in it is invisible until it reaches a drawing.
    /// <para>
    /// The fixtures matter more than the count. A box's extremes are at its vertices, which
    /// the vertex seed finds immediately — that case would pass a broken implementation. The
    /// interesting ones are shapes whose extremes are in face INTERIORS, where the seed is
    /// useless and only the per-extreme evaluation saves it: a sphere has no vertex at any of
    /// its six extremes, and a torus has none anywhere.
    /// </para>
    /// </remarks>
    private static void FastBoundsExactness()
    {
        Heading("A11. Culled optimal bounds vs the full per-face solver");

        Console.WriteLine("   shape              faces   solved    culled    max |delta|   threads");
        Console.WriteLine("   " + new string('-', 76));

        Check.Section("A11 fast bounds");

        (string Label, Func<Shape> Build)[] cases =
        [
            // Extremes at vertices: the easy case, and the one that would hide a bug.
            ("box", () => Shape.Box(40.0, 20.0, 50.0)),

            // Extremes in face interiors, no vertex anywhere near them.
            ("sphere r7", () => Shape.Sphere(7.0)),
            ("torus 20/5", () => Shape.Torus(20.0, 5.0)),
            ("cylinder", () => Shape.Cylinder(10.0, 30.0)),
            ("cone 8->3", () => Shape.Cone(8.0, 3.0, 15.0)),

            // Curved AND many faces, so the cull has something to cull.
            ("filleted box r8", () =>
            {
                using Shape b = Shape.Box(40.0, 20.0, 50.0);
                return b.Fillet(8.0);
            }),

            // A part whose extreme is a small feature sticking out, which the cull must not
            // discard: the lug is 1 of many faces and it alone sets xmax.
            ("plate + lug", () =>
            {
                using Shape plate = Shape.Box(200.0, 100.0, 20.0);
                using Shape lug = Shape.Sphere(6.0);
                using Shape at = lug.Translated(new Point3d(205.0, 50.0, 10.0));
                return plate | at;
            }),

            // Many bores: hundreds of faces, most of them interior and cullable.
            ("plate, 60 bores", () => BoredPlate(60)),
        ];

        double worstDelta = 0.0;
        double worstCull = 1.0;

        foreach ((string label, Func<Shape> build) in cases)
        {
            using Shape shape = build();

            BoundingBox reference = shape.GetOptimalBoundingBox(useTriangulation: false);

            // FORCE the cull. On analytic fixtures Auto correctly declines it -- the solver is
            // microseconds per face -- which would leave the culling path with no coverage at
            // all while it is the path that runs on a real NURBS import. Untested code that
            // only executes on the customer's geometry is the worst place for it to live.
            (BoundingBox fast, BoundsSearch search) =
                shape.GetOptimalBoundingBoxFast(strategy: BoundsStrategy.Cull);

            Check.Equal($"{label}: cull was actually forced", search.StrategyUsed, BoundsStrategy.Cull);

            double delta = Math.Max(
                Math.Max(
                    Math.Max(Math.Abs(fast.Min.X - reference.Min.X), Math.Abs(fast.Min.Y - reference.Min.Y)),
                    Math.Max(Math.Abs(fast.Min.Z - reference.Min.Z), Math.Abs(fast.Max.X - reference.Max.X))),
                Math.Max(Math.Abs(fast.Max.Y - reference.Max.Y), Math.Abs(fast.Max.Z - reference.Max.Z)));

            worstDelta = Math.Max(worstDelta, delta);
            worstCull = Math.Min(worstCull, search.CullRate);

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   {label,-16} {search.FacesTotal,7} {search.FacesEvaluated,8} {search.CullRate,9:P1} {delta,14:E2} {search.ThreadsUsed,9}"));

            // EXACT. Not "within a tolerance" -- the two must agree to the bit, because the
            // cull is a proof and a proof that is only nearly right is not one.
            Check.Near($"{label}: bounds are identical", delta, 0.0, 0.0);

            // Serial must equal parallel, or the partitioning is wrong in a way that shows up
            // only under load.
            (BoundingBox serial, _) =
                shape.GetOptimalBoundingBoxFast(maxThreads: 1, strategy: BoundsStrategy.Cull);
            Check.Near($"{label}: serial matches parallel", serial.Max.X, fast.Max.X, 0.0);
            Check.Near($"{label}: serial matches parallel (min)", serial.Min.Z, fast.Min.Z, 0.0);

            // And all three strategies must agree, since two of them are optimisations of the
            // third. Flat is the baseline: every face solved, nothing proved away.
            (BoundingBox flat, BoundsSearch flatSearch) =
                shape.GetOptimalBoundingBoxFast(strategy: BoundsStrategy.Flat);
            Check.Equal($"{label}: flat solved every face", flatSearch.FacesEvaluated, flatSearch.FacesTotal);
            Check.Near($"{label}: flat matches culled", flat.Max.X, fast.Max.X, 0.0);

            (BoundingBox auto_, _) = shape.GetOptimalBoundingBoxFast();
            Check.Near($"{label}: auto matches culled", auto_.Max.X, fast.Max.X, 0.0);
            Check.Near($"{label}: auto matches culled (min)", auto_.Min.Y, fast.Min.Y, 0.0);
        }

        Console.WriteLine();
        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"   Worst deviation from the full solver: {worstDelta:E2}   (must be exactly 0)"));
        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"   Worst cull rate: {worstCull:P1}"));
        Console.WriteLine();
        Console.WriteLine("   A low cull rate is not a failure -- it means that shape's faces genuinely");
        Console.WriteLine("   all reach the box, which is true of a sphere (one face) and of anything");
        Console.WriteLine("   whose faces are all flush with the envelope. The cull pays on parts with");
        Console.WriteLine("   interior detail, which is what a machined module is.");
    }

    /// <summary>A plate with many bores, so the face count is large and mostly interior.</summary>
    private static Shape BoredPlate(int bores)
    {
        Shape result = Shape.Box(400.0, 400.0, 20.0);

        try
        {
            for (int i = 0; i < bores; i++)
            {
                double angle = 2.0 * Pi * i / bores;
                double radius = 80.0 + (100.0 * (i % 3) / 3.0);

                using Shape tool = Shape.Cylinder(6.0, 30.0);
                using Shape moved = tool.Translated(new Point3d(
                    200.0 + (radius * Math.Cos(angle)),
                    200.0 + (radius * Math.Sin(angle)),
                    -5.0));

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

    // ----------------------- A15 free-form faces with a closed-form volume

    /// <summary>
    /// The test the analytic suite could not be: non-analytic surfaces, known answer.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Every other fixture here is bounded by planes, cylinders, cones, spheres or tori — the
    /// surfaces <c>BRepGProp</c> integrates exactly. Proving an integrator on those proves
    /// nothing about a free-form patch, which was the standing objection to validating an
    /// 882 ppm correction against them.
    /// </para>
    /// <para>
    /// A revolution breaks the deadlock. <c>BRepPrimAPI_MakeRevol</c> builds a
    /// <c>Geom_SurfaceOfRevolution</c> and does not recognise analytic special cases, so
    /// revolving a circular disc about a non-intersecting axis gives a torus whose faces are
    /// <em>not</em> of torus type — while Pappus gives the volume exactly:
    /// <c>V = 2π·d·A</c>, here <c>2π·R·πr² = 2π²Rr²</c>.
    /// </para>
    /// <para>
    /// So the same number can be reached two ways, one analytic and one not, and the
    /// difference between them is purely how the surfaces are represented.
    /// </para>
    /// </remarks>
    private static void FreeFormClosedForm()
    {
        Heading("A15. Free-form faces, volume known in closed form (Pappus)");

        Console.WriteLine("   R      r    bodies  faces  non-analytic         analytic       exact ppm    fixed ppm");
        Console.WriteLine("   " + new string('-', 92));

        Check.Section("A15 free-form closed form");

        double worstExact = 0.0;
        double worstFixed = 0.0;

        foreach ((double major, double minor, int bodies) in new[]
                 {
                     (20.0, 5.0, 1),
                     (20.0, 5.0, 40),
                     (12.0, 3.0, 200),
                     (30.0, 7.0, 400),
                 })
        {
            var parts = new List<Shape>(bodies);

            try
            {
                for (int i = 0; i < bodies; i++)
                {
                    // A planar disc: the flat end face of a cylinder. Rotated into the XZ
                    // plane so its plane CONTAINS the revolution axis -- a disc perpendicular
                    // to the axis would rotate within its own plane and sweep nothing.
                    using Shape rod = Shape.Cylinder(minor, 1.0);
                    Shape[] rodFaces = rod.GetSubShapes(ShapeType.Face);

                    try
                    {
                        Shape disc = rodFaces.First(f =>
                            f.GetFaceMap()[0].SurfaceType == SurfaceType.Plane);

                        using Shape upright = disc.Rotated(Point3d.Origin, Point3d.UnitX, Pi / 2.0);
                        using Shape offset = upright.Translated(new Point3d(major, 0.0, 0.0));
                        using Shape ring = offset.Revolved(
                            Point3d.Origin, new Vector3d(0.0, 0.0, 1.0), 2.0 * Pi);

                        parts.Add(ring.Translated(new Point3d(i % 20 * 200.0, i / 20 * 200.0, 0.0)));
                    }
                    finally
                    {
                        foreach (Shape face in rodFaces)
                        {
                            face.Dispose();
                        }
                    }
                }

                using Shape shape = bodies == 1 ? parts[0].Clone() : Shape.Compound(parts);

                // Pappus: the profile is a disc of area pi*r^2 whose centroid sits R from the
                // axis, so each body is 2*pi*R * pi*r^2.
                double analytic = bodies * 2.0 * Pi * major * Pi * minor * minor;

                FaceInfo[] map = shape.GetFaceMap();
                int nonAnalytic = map.Count(f => f.SurfaceType is not (
                    SurfaceType.Plane or SurfaceType.Cylinder or SurfaceType.Cone
                    or SurfaceType.Sphere or SurfaceType.Torus));

                (MassProperties props, _) = shape.GetVolumeExact();
                double fixedOrder = shape.Measure().Volume;

                double exactPpm = (props.Volume - analytic) / analytic * 1.0e6;
                double fixedPpm = (fixedOrder - analytic) / analytic * 1.0e6;

                worstExact = Math.Max(worstExact, Math.Abs(exactPpm));
                worstFixed = Math.Max(worstFixed, Math.Abs(fixedPpm));

                Console.WriteLine(string.Create(
                    CultureInfo.InvariantCulture,
                    $"   {major,-5:F0} {minor,-5:F0} {bodies,6} {map.Length,6} {nonAnalytic,13} {analytic,16:F4} {exactPpm,15:F4} {fixedPpm,12:F4}"));

                // The fixture is only worth anything if the faces really are non-analytic.
                Check.Greater(
                    $"R{major} r{minor} x{bodies}: faces really are free-form",
                    nonAnalytic,
                    0.0);

                Check.Less(
                    $"R{major} r{minor} x{bodies}: exact matches Pappus",
                    Math.Abs(exactPpm),
                    1.0);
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
        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"   Worst error against Pappus:  exact {worstExact:F4} ppm, fixed {worstFixed:F4} ppm"));
        Console.WriteLine();
        Console.WriteLine("   These faces are surfaces of revolution, not recognised tori, so this is");
        Console.WriteLine("   the first fixture here where BRepGProp cannot fall back on a closed form.");
        Console.WriteLine("   The volume is still exact by Pappus, which is what makes it a test rather");
        Console.WriteLine("   than a comparison between two things that might both be wrong.");

        // GENUINE B-SPLINES, and the last gap closed.
        //
        // A surface of revolution is free-form but it is still a swept circle. A STEP import
        // is knotted NURBS with whatever parameterisation the exporting CAD chose.
        // NurbsConvert emits the EXACT rational B-spline equivalent, so the volume is
        // unchanged and still known in closed form while every analytic shortcut is gone.
        Console.WriteLine();
        Console.WriteLine("   Converted to genuine B-splines (geometry preserved exactly):");
        Console.WriteLine();
        Console.WriteLine("     shape          bspl         analytic     exact ppm   fixed ppm   adapt 1e-3   adapt 1e-9");
        Console.WriteLine("   " + new string('-', 96));

        (string Label, Func<Shape> Build, double Analytic)[] nurbsCases =
        [
            ("box 4x3x2", () => Shape.Box(4.0, 3.0, 2.0), 24.0),
            ("sphere r7", () => Shape.Sphere(7.0), 4.0 / 3.0 * Pi * 343.0),
            ("cylinder", () => Shape.Cylinder(5.0, 20.0), Pi * 25.0 * 20.0),
            ("cone 8->3", () => Shape.Cone(8.0, 3.0, 15.0),
             Pi * 15.0 / 3.0 * ((8.0 * 8.0) + (8.0 * 3.0) + (3.0 * 3.0))),
            ("torus 20/5", () => Shape.Torus(20.0, 5.0), 2.0 * Pi * Pi * 20.0 * 25.0),
        ];

        double worstNurbs = 0.0;
        double worstAdaptive = 0.0;

        foreach ((string label, Func<Shape> build, double analytic) in nurbsCases)
        {
            using Shape original = build();
            using Shape nurbs = original.ToNurbs();

            FaceInfo[] map = nurbs.GetFaceMap();
            int bspline = map.Count(f => f.SurfaceType is SurfaceType.BSpline or SurfaceType.Bezier);

            (MassProperties props, _) = nurbs.GetVolumeExact();
            double fixedOrder = nurbs.Measure().Volume;
            (double coarse, _) = nurbs.GetVolumeAdaptive(1.0e-3);
            (double fine, _) = nurbs.GetVolumeAdaptive(1.0e-9);

            double exactPpm = (props.Volume - analytic) / analytic * 1.0e6;
            double fixedPpm = (fixedOrder - analytic) / analytic * 1.0e6;
            double coarsePpm = (coarse - analytic) / analytic * 1.0e6;
            double finePpm = (fine - analytic) / analytic * 1.0e6;

            worstNurbs = Math.Max(worstNurbs, Math.Abs(exactPpm));
            worstAdaptive = Math.Max(worstAdaptive, Math.Abs(finePpm));

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"     {label,-14} {bspline,4} {analytic,16:F4} {exactPpm,13:F2} {fixedPpm,11:F2} {coarsePpm,12:F2} {finePpm,12:F2}"));

            // The conversion must actually have produced B-splines, or this proves nothing.
            Check.Greater($"{label}: converted to B-splines", bspline, 0.0);

            // BOUNDED, not zero, and the bound is the finding.
            //
            // NurbsConvert is exact for these surfaces, so every deviation here belongs to the
            // integrator. Measured: planar faces stay exact while curved B-splines cost
            // hundreds to thousands of ppm, and the variants disagree with each other by as
            // much as they disagree with analysis. Asserting zero would be asserting something
            // false; asserting nothing would lose the finding. 1% bounds it and still fails on
            // a regression.
            Check.Less($"{label}: NURBS volume within 1%", Math.Abs(exactPpm), 10_000.0);

            // The one claim that matters for choosing a method: adaptive integration, given a
            // tight target, converges where the others do not.
            Check.Less(
                $"{label}: ADAPTIVE converges on NURBS",
                Math.Abs(finePpm),
                Math.Max(Math.Abs(exactPpm), 1.0));
        }

        Console.WriteLine();
        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"   Worst on genuine B-splines:  per-face {worstNurbs:F1} ppm, adaptive {worstAdaptive:F1} ppm"));
        Console.WriteLine();
        Console.WriteLine("   THE CONCLUSION OF THE WHOLE CHAIN.");
        Console.WriteLine();
        Console.WriteLine("   Per-face integration, accumulation over 7,200 faces, and surfaces of");
        Console.WriteLine("   revolution are all exact to 0.000 ppm. Knotted NURBS are not, and that is");
        Console.WriteLine("   where every unexplained number in this investigation lives: fixed-order and");
        Console.WriteLine("   the per-face accumulation are 585 to 8,615 ppm out on the SAME geometry,");
        Console.WriteLine("   disagreeing with each other by as much as with analysis. A reported 882 ppm");
        Console.WriteLine("   gap between two of them sits squarely inside that band.");
        Console.WriteLine();
        Console.WriteLine("   ADAPTIVE INTEGRATION CONVERGES. At eps 1e-3 it is already ~40 ppm; at 1e-9");
        Console.WriteLine("   it reaches 0.2 ppm on every one of these. It is the only variant with an");
        Console.WriteLine("   error target, and on free-form geometry it is the only one that earns the");
        Console.WriteLine("   word exact.");
        Console.WriteLine();
        Console.WriteLine("   So: planar or analytic geometry -- any method, they agree to machine");
        Console.WriteLine("   precision. Free-form -- GetVolumeAdaptive(1e-9), and treat a volume from");
        Console.WriteLine("   Measure as good to about 0.1% rather than to its printed digits.");
    }

    // ------------------------------------- A14 accumulation over many faces

    /// <summary>
    /// Volume over thousands of faces, where the answer is known by construction.
    /// </summary>
    /// <remarks>
    /// <para>
    /// The closed-form suite — box, sphere, torus, cylinder — proves the per-face integration
    /// is right and says nothing about the accumulation, because those shapes have single
    /// digits of faces and never accumulate anything. That was a fair criticism of it.
    /// </para>
    /// <para>
    /// A compound of N disjoint solids fixes that: the volume is exactly N times one solid's,
    /// however many faces it takes to get there, so the answer stays analytic while the face
    /// count goes into the thousands. Placing the whole group far from the origin stresses the
    /// reference point at the same time, which is the other half of the mechanism.
    /// </para>
    /// </remarks>
    private static void VolumeAccumulation()
    {
        Heading("A14. Accumulation: many faces, volume known by construction");

        Console.WriteLine("   bodies  faces        analytic         exact ppm       fixed ppm");
        Console.WriteLine("   " + new string('-', 70));

        Check.Section("A14 accumulation");

        // Each body's volume is closed-form, so N bodies is N times it -- exactly.
        (string Label, Func<Shape> One, double Each)[] kinds =
        [
            ("box", () => Shape.Box(4.0, 3.0, 2.0), 24.0),
            ("sphere", () => Shape.Sphere(2.0), 4.0 / 3.0 * Pi * 8.0),
            ("torus", () => Shape.Torus(4.0, 1.0), 2.0 * Pi * Pi * 4.0 * 1.0),
        ];

        double worstExact = 0.0;

        foreach ((string kindLabel, Func<Shape> one, double each) in kinds)
        {
            foreach (int bodies in new[] { 50, 400, 1200 })
            {
                var parts = new List<Shape>(bodies);

                try
                {
                    // Laid out on a grid, well separated, and the whole group offset far from
                    // the origin so position and accumulation are stressed together.
                    for (int i = 0; i < bodies; i++)
                    {
                        using Shape body = one();
                        parts.Add(body.Translated(new Point3d(
                            50_000.0 + ((i % 40) * 20.0),
                            30_000.0 + ((i / 40) * 20.0),
                            80_000.0)));
                    }

                    using Shape compound = Shape.Compound(parts);

                    double analytic = bodies * each;
                    int faces = compound.Count(ShapeType.Face);

                    (MassProperties props, _) = compound.GetVolumeExact();
                    double fixedOrder = compound.Measure().Volume;

                    double exactPpm = (props.Volume - analytic) / analytic * 1.0e6;
                    double fixedPpm = (fixedOrder - analytic) / analytic * 1.0e6;

                    worstExact = Math.Max(worstExact, Math.Abs(exactPpm));

                    Console.WriteLine(string.Create(
                        CultureInfo.InvariantCulture,
                        $"   {bodies,6} {faces,6} {analytic,15:F4} {exactPpm,17:F4} {fixedPpm,15:F4}   {kindLabel}"));

                    // The accumulation must not drift as the face count grows. 0.1 ppm is far
                    // tighter than the 882 ppm correction under investigation, so if the
                    // accumulation were the weak link this would catch it.
                    Check.Less(
                        $"{kindLabel} x{bodies}: accumulation holds",
                        Math.Abs(exactPpm),
                        0.1);
                }
                finally
                {
                    foreach (Shape part in parts)
                    {
                        part.Dispose();
                    }
                }
            }
        }

        Console.WriteLine();
        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"   Worst accumulation error: {worstExact:F4} ppm over up to 1,200 bodies"));
        Console.WriteLine();
        Console.WriteLine("   This is what the closed-form suite could not test. It does NOT prove the");
        Console.WriteLine("   882 ppm correction on a free-form module is right -- these surfaces are");
        Console.WriteLine("   analytic, and a NURBS patch integrates differently. It proves the");
        Console.WriteLine("   accumulate-and-shift is sound, which was the part in doubt.");

        // The face WALK, which is a separate question from the accumulation.
        //
        // A compound listing the same solid twice is the one fixture available here that
        // distinguishes the two ways of collecting faces. An indexed map hashes with IsSame
        // and stores each face ONCE, giving 1x the volume; a TopExp_Explorer visits every
        // occurrence and gives 2x, which is OCCT's own convention at SkipShared = false.
        //
        // This matters because IsSame also ignores ORIENTATION, so two solids glued along a
        // face had that face stored once with a single orientation and left the other solid's
        // boundary open. That was a real defect and this is the closest fixture to it that
        // can be built without a gluing boolean -- it pins the walk, not the orientation.
        Console.WriteLine();
        Console.WriteLine("   Face walk: a compound listing one solid twice");
        Console.WriteLine();

        using (Shape body = Shape.Box(4.0, 3.0, 2.0))
        using (Shape twice = Shape.Compound([body, body]))
        {
            int faces = twice.Count(ShapeType.Face);
            (MassProperties props, _) = twice.GetVolumeExact();
            double fixedOrder = twice.Measure().Volume;

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"     Count(Face) dedups to {faces}; exact {props.Volume:F4}, fixed {fixedOrder:F4}"));

            // Agreement with OCCT's convention is the assertion. Whether 2x is philosophically
            // right for a duplicated body is not for this wrapper to decide unilaterally --
            // differing from the kernel silently is the failure mode that matters.
            Check.NearRel("duplicate body: exact follows OCCT's convention", props.Volume, fixedOrder, 1e-9);
            Check.NearRel("...which counts each occurrence", props.Volume, 2.0 * 24.0, 1e-9);
            Check.Equal("...while Count(Face) still dedups", faces, 6);
        }
    }

    // ------------------------------ A13 does POSITION change the measured volume

    /// <summary>
    /// Whether a measured volume depends on where the shape sits relative to the origin.
    /// </summary>
    /// <remarks>
    /// <para>
    /// <c>BRepGProp::VolumeProperties</c> picks its integration reference point as
    /// </para>
    /// <code>
    ///   gp_Pnt P(0, 0, 0);
    ///   P.Transform(S.Location());
    ///   Props = GProp_GProps(P);
    /// </code>
    /// <para>
    /// — the origin transformed by the shape's <em>location</em>. A shape carrying its
    /// position as a location therefore gets a reference point that follows it, while a shape
    /// with baked coordinates and an identity location — which is what a STEP or BREP import
    /// generally is — gets the reference at (0,0,0), however far away the material is. The
    /// divergence integral then accumulates large terms that cancel, and precision is lost.
    /// </para>
    /// <para>
    /// It also overwrites whatever <c>GProp_GProps</c> it is handed, so a caller cannot
    /// pre-seed a better reference point.
    /// </para>
    /// </remarks>
    private static void VolumeVersusPosition()
    {
        Heading("A13. Does POSITION change the measured volume?");

        Console.WriteLine("   offset          baked coords      via location        baked ppm");
        Console.WriteLine("   " + new string('-', 70));

        Check.Section("A13 volume vs position");

        // The reference: the same shape at the origin, where both conventions agree.
        double atOrigin;

        using (Shape raw = Shape.Box(40.0, 20.0, 50.0))
        using (Shape shape = raw.Fillet(8.0))
        {
            atOrigin = shape.Measure().Volume;
        }

        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"   at origin       {atOrigin,14:F6}                {"-",14}       0.000"));

        double worstBaked = 0.0;

        foreach (double offset in new[] { 1.0e2, 1.0e3, 1.0e4, 1.0e5, 1.0e6 })
        {
            // BAKED: BRepPrimAPI_MakeBox with a far corner writes the coordinates into the
            // geometry and leaves the location identity, exactly as an import does.
            double baked;
            using (Shape raw = Shape.Box(new Point3d(offset, offset, offset), 40.0, 20.0, 50.0))
            using (Shape shape = raw.Fillet(8.0))
            {
                baked = shape.Measure().Volume;
            }

            // VIA LOCATION: Translated uses BRepBuilderAPI_Transform with Copy = false, which
            // applies a location rather than rewriting the geometry.
            double located;
            using (Shape raw = Shape.Box(40.0, 20.0, 50.0))
            using (Shape shape = raw.Fillet(8.0))
            using (Shape moved = shape.Translated(new Point3d(offset, offset, offset)))
            {
                located = moved.Measure().Volume;
            }

            double bakedPpm = (baked - atOrigin) / atOrigin * 1.0e6;
            double locatedPpm = (located - atOrigin) / atOrigin * 1.0e6;

            worstBaked = Math.Max(worstBaked, Math.Abs(bakedPpm));

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   {offset,-12:0.0e+0} {baked,14:F6} {located,17:F6} {bakedPpm,16:F3}  (located {locatedPpm:F3})"));
        }

        Console.WriteLine();
        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"   Worst deviation from the origin-placed shape: {worstBaked:F3} ppm"));
        Console.WriteLine("   (field report: 131.7 ppm between two files of the same geometry)");

        // The claim: a volume is a property of the geometry, not of where it sits. If this
        // fails, the wrapper returns different volumes for the same part depending on the
        // coordinate system it arrived in -- which is what was reported.
        Check.Less("volume does not depend on position", worstBaked, 1.0);

        // GetVolumeExact must agree with closed-form geometry and be position-independent by
        // construction, since it derives its reference point from the bounding box.
        Console.WriteLine();
        Console.WriteLine("   GetVolumeExact -- reference point from the geometry, not the location:");
        Console.WriteLine();
        Console.WriteLine("     shape             analytic      BRepGProp   explicit ref     ref ppm");
        Console.WriteLine("   " + new string('-', 76));

        (string Label, Func<Shape> Build, double Analytic)[] exactCases =
        [
            ("box 40x20x50", () => Shape.Box(40.0, 20.0, 50.0), 40000.0),
            ("sphere r7", () => Shape.Sphere(7.0), 4.0 / 3.0 * Pi * 343.0),
            ("torus 20/5", () => Shape.Torus(20.0, 5.0), 2.0 * Pi * Pi * 20.0 * 25.0),
            ("cylinder", () => Shape.Cylinder(5.0, 20.0), Pi * 25.0 * 20.0),
            ("bored plate", () => BoredPlate(24), 0.0),
            ("far filleted", () =>
            {
                using Shape b = Shape.Box(new Point3d(1.0e5, 1.0e5, 1.0e5), 40.0, 20.0, 50.0);
                return b.Fillet(8.0);
            }, 0.0),
        ];

        foreach ((string label, Func<Shape> build, double analytic) in exactCases)
        {
            using Shape shape = build();

            double viaGProp = shape.Measure().Volume;
            (MassProperties props, double[] inertia) = shape.GetVolumeExact();

            double reference = analytic > 0.0 ? analytic : viaGProp;
            double ppm = (props.Volume - reference) / reference * 1.0e6;

            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"     {label,-16} {(analytic > 0.0 ? analytic.ToString("F4", CultureInfo.InvariantCulture) : "-"),12} {viaGProp,14:F4} {props.Volume,14:F4} {ppm,11:F3}"));

            if (analytic > 0.0)
            {
                Check.NearRel($"{label}: explicit reference matches analysis", props.Volume, analytic, 1e-9);
            }

            Check.NearRel($"{label}: explicit reference agrees with BRepGProp", props.Volume, viaGProp, 1e-6);

            // The centroid must land inside the shape's own bounds -- a shifted reference
            // point getting the parallel-axis shift backwards would put it far outside.
            BoundingBox bounds = shape.GetBoundingBox();
            Check.That(
                $"{label}: centroid is inside the bounds",
                props.Centroid.X >= bounds.Min.X - 1e-6 && props.Centroid.X <= bounds.Max.X + 1e-6,
                props.Centroid.ToString());

            // Inertia must be positive-definite on the diagonal; a sign error in the
            // accumulate-then-shift would show up here before anywhere else.
            Check.Greater($"{label}: Ixx positive", inertia[0], 0.0);
            Check.Greater($"{label}: Izz positive", inertia[2], 0.0);
        }
    }

    // --------------------------------- A12 does a stored mesh change the volume

    /// <summary>
    /// Whether a measured volume depends on the loaded B-rep carrying a triangulation.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Reported from the field: two binary BREPs written from the same shape, one 9 MB
    /// without triangles and one 37 MB with, measured 188,431.887 and 188,456.696 mm³ —
    /// 131.7 ppm apart, and the same 24.8 mm³ gap seen earlier between this wrapper and
    /// another BRepGProp caller.
    /// </para>
    /// <para>
    /// Two causes are possible and they need separating, because tessellating in-process
    /// showed no change while loading a file that already had triangles did:
    /// </para>
    /// <list type="number">
    ///   <item><description>OCCT integrates the stored triangles instead of the surface.</description></item>
    ///   <item><description>Meshing MODIFIED the shape, so the two files hold different geometry.</description></item>
    /// </list>
    /// <para>
    /// Three files tell them apart. B versus A isolates whether meshing changed the
    /// geometry; C versus B isolates whether stored triangles are read.
    /// </para>
    /// </remarks>
    private static void VolumeVersusStoredMesh()
    {
        Heading("A12. Does a stored triangulation change the measured volume?");

        string scratch = Path.Combine(
            Path.GetTempPath(), "occt-a12-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(scratch);

        Check.Section("A12 volume vs stored mesh");

        try
        {
            Console.WriteLine("   shape          A: never meshed   B: meshed, no tri   C: meshed + tri      C-A ppm");
            Console.WriteLine("   " + new string('-', 88));

            (string Label, Func<Shape> Build)[] cases =
            [
                ("sphere r7", () => Shape.Sphere(7.0)),
                ("torus 20-5", () => Shape.Torus(20.0, 5.0)),
                ("filleted box", () =>
                {
                    using Shape b = Shape.Box(40.0, 20.0, 50.0);
                    return b.Fillet(8.0);
                }),
                ("bored plate", () => BoredPlate(24)),
            ];

            double worstPpm = 0.0;

            foreach ((string label, Func<Shape> build) in cases)
            {
                string a = Path.Combine(scratch, $"{label}-a.bbrep");
                string b = Path.Combine(scratch, $"{label}-b.bbrep");
                string c = Path.Combine(scratch, $"{label}-c.bbrep");

                // A: written from a shape that has NEVER been meshed.
                using (Shape pristine = build())
                {
                    pristine.SaveBinBrep(a, withTriangles: false);
                }

                // B and C: same shape, meshed, written both ways.
                using (Shape meshed = build())
                {
                    using (meshed.Tessellate(MeshingOptions.Default))
                    {
                    }

                    meshed.SaveBinBrep(b, withTriangles: false);
                    meshed.SaveBinBrep(c, withTriangles: true);
                }

                double va;
                double vb;
                double vc;
                int trianglesInC;

                using (Shape la = Shape.LoadBinBrep(a))
                using (Shape lb = Shape.LoadBinBrep(b))
                using (Shape lc = Shape.LoadBinBrep(c))
                {
                    va = la.Measure().Volume;
                    vb = lb.Measure().Volume;
                    vc = lc.Measure().Volume;
                    trianglesInC = lc.Measure().TriangleCount;
                }

                double ppm = (vc - va) / va * 1.0e6;
                worstPpm = Math.Max(worstPpm, Math.Abs(ppm));

                Console.WriteLine(string.Create(
                    CultureInfo.InvariantCulture,
                    $"   {label,-14} {va,15:F6} {vb,19:F6} {vc,17:F6} {ppm,12:F3}"));

                // The triangulated file must actually carry triangles, or the test proves
                // nothing at all -- it would be comparing three identical files.
                Check.Greater($"{label}: file C really carries a mesh", trianglesInC, 0.0);

                Check.NearRel($"{label}: meshing did not change the geometry (B == A)", vb, va, 1e-12);
                Check.NearRel($"{label}: a stored mesh does not change the volume (C == A)", vc, va, 1e-12);
            }

            Console.WriteLine();
            Console.WriteLine(string.Create(
                CultureInfo.InvariantCulture,
                $"   Worst C-A deviation: {worstPpm:F3} ppm   (field report: 131.7 ppm)"));
            Console.WriteLine();
            Console.WriteLine("   BRepGProp::VolumeProperties takes a UseTriangulation flag that defaults");
            Console.WriteLine("   to FALSE, and its triangle branch is guarded by");
            Console.WriteLine("       (UseTriangulation && !NoTri) || (NoSurf && !NoTri)");
            Console.WriteLine("   so triangles are read only when a face has NO SURFACE. A normal solid");
            Console.WriteLine("   has surfaces, so on this evidence a stored mesh cannot move the volume.");
            Console.WriteLine("   If these columns agree, the field report's two files differ in GEOMETRY,");
            Console.WriteLine("   not in mesh state.");
        }
        finally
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
                // Leave it; a stray temp directory is not worth failing a study over.
            }
        }
    }

    // ----------------------------------------------------------- fixtures

    private static Shape Flange(int count, double holeDiameter, double patternDiameter)
    {
        Shape flange = Shape.Cylinder((patternDiameter / 2.0) + 12.0, 8.0);

        try
        {
            for (int i = 0; i < count; i++)
            {
                double angle = 2.0 * Pi * i / count;

                using Shape tool = Shape.Cylinder(holeDiameter / 2.0, 14.0);
                using Shape moved = tool.Translated(new Point3d(
                    patternDiameter / 2.0 * Math.Cos(angle),
                    patternDiameter / 2.0 * Math.Sin(angle),
                    -3.0));

                Shape next = flange.Subtract(moved);
                flange.Dispose();
                flange = next;
            }

            return flange;
        }
        catch
        {
            flange.Dispose();
            throw;
        }
    }

    /// <summary>One of four primitive kinds at a randomised size.</summary>
    private static Shape RandomSolid(Random random, int bias)
    {
        double size = 8.0 + (random.NextDouble() * 30.0);

        // Parenthesised deliberately: a switch expression binds to the expression
        // immediately before it, so `x % 4 switch {...}` parses as `x % (4 switch {...})`.
        return ((random.Next(4) + bias) % 4) switch
        {
            0 => Shape.Box(size, size * 0.7, size * 1.3),
            1 => Shape.Sphere(size * 0.5),
            2 => Shape.Cylinder(size * 0.4, size),
            _ => Shape.Cone(size * 0.5, size * 0.2, size),
        };
    }

    /// <summary>Applies a random rotation and translation, disposing the input.</summary>
    private static Shape Place(Random random, Shape shape, double minimumOffset = 0.0)
    {
        try
        {
            var axis = new Point3d(
                random.NextDouble() - 0.5,
                random.NextDouble() - 0.5,
                random.NextDouble() - 0.5);

            // A degenerate axis would throw; fall back to Z.
            if (Math.Sqrt((axis.X * axis.X) + (axis.Y * axis.Y) + (axis.Z * axis.Z)) < 1e-6)
            {
                axis = Point3d.UnitZ;
            }

            using Shape turned = shape.Rotated(
                Point3d.Origin, axis, random.NextDouble() * 2.0 * Pi);

            double spread = minimumOffset > 0.0 ? 40.0 : 30.0;

            var offset = new Point3d(
                minimumOffset + ((random.NextDouble() - 0.5) * spread),
                (random.NextDouble() - 0.5) * spread,
                (random.NextDouble() - 0.5) * spread);

            return turned.Translated(offset);
        }
        finally
        {
            shape.Dispose();
        }
    }

    private static void Heading(string title)
    {
        Console.WriteLine();
        Console.WriteLine(title);
        Console.WriteLine(new string('─', 78));
    }
}

