using System.Globalization;

namespace MechFaber.CadKernel.OCCT.Smoke;

/// <summary>
/// Known-answer checks over the native surface. Every expected value is either closed-form
/// geometry or a number measured on a real part and recorded because a wrong one shipped.
/// </summary>
internal static class SelfTest
{
    private const double Pi = Math.PI;

    internal static void Run(string scratch)
    {
        Runtime();
        Primitives();
        BoundingBoxes();
        Inertia();
        EdgeLengths();
        Booleans();
        Topology();
        Sections();
        Bores();
        Meshing();
        Distances();
        Exchange(scratch);
        Lifetime();
    }

    // ------------------------------------------------------------------ runtime

    private static void Runtime()
    {
        Check.Section("runtime");

        Version kernel = Occt.KernelVersion;
        Check.Equal("kernel major", kernel.Major, 8);
        Check.Equal("kernel minor", kernel.Minor, 0);
        Check.Equal("kernel patch", kernel.Build, 1);
        Check.That(
            "version string agrees",
            Occt.KernelVersionString.StartsWith("8.0", StringComparison.Ordinal),
            Occt.KernelVersionString);

        // The module initializer must have run before the first P/Invoke above resolved.
        // Setting MMGT_OPT afterwards is silently ineffective: the MSVC CRT snapshots the
        // environment when the native DLL loads.
        Check.Equal(
            "MMGT_OPT set before first P/Invoke",
            Environment.GetEnvironmentVariable("MMGT_OPT") ?? "(unset)",
            "2");

        OcctRuntime.Initialize();
        Check.That("warm-up completed", OcctRuntime.IsWarmedUp);

        OcctRuntime.Initialize();
        Check.That("warm-up is idempotent", OcctRuntime.IsWarmedUp);
    }

    // --------------------------------------------------------------- primitives

    private static void Primitives()
    {
        Check.Section("primitives");

        using (Shape box = Shape.Box(10.0, 20.0, 30.0))
        {
            Measurement m = box.Measure();

            Check.Equal("box type is solid", box.Type, ShapeType.Solid);
            Check.That("box is valid", box.IsValid);
            Check.That("box is not null", !box.IsNull);

            Check.NearRel("box volume", m.Volume, 6000.0, 1e-9);
            Check.NearRel("box area", m.Area, 2.0 * ((10 * 20) + (10 * 30) + (20 * 30)), 1e-9);
            Check.NearPoint("box centroid", m.Centroid, new Point3d(5.0, 10.0, 15.0));

            Point3d size = m.Bounds.Size;
            Check.Near("box bounds dx", size.X, 10.0);
            Check.Near("box bounds dy", size.Y, 20.0);
            Check.Near("box bounds dz", size.Z, 30.0);

            Check.Equal("box solids", m.SolidCount, 1);
            Check.Equal("box faces", m.FaceCount, 6);
            Check.Equal("box edges", m.EdgeCount, 12);

            // Measure must never tessellate as a side effect -- an inspect that silently
            // meshes turns a 2 ms query into a 200 ms one on a large import.
            Check.Equal("measure did not tessellate", m.TriangleCount, 0);

            Check.Equal("count(vertex)", box.Count(ShapeType.Vertex), 8);
            Check.Equal("count(wire)", box.Count(ShapeType.Wire), 6);
            Check.Equal("count(shell)", box.Count(ShapeType.Shell), 1);
        }

        using (Shape cylinder = Shape.Cylinder(5.0, 10.0))
        {
            Measurement m = cylinder.Measure();

            // Relative 1e-6 on curved geometry, 1e-9 on planar. OCCT integrates volume and
            // area by Gauss quadrature over the faces, which is exact for a plane and
            // merely very good on a trimmed analytic surface -- holding it to 1e-9 would
            // produce failures that mean nothing.
            Check.NearRel("cylinder volume", m.Volume, Pi * 25.0 * 10.0, 1e-6);
            Check.NearRel(
                "cylinder area", m.Area, (2.0 * Pi * 25.0) + (2.0 * Pi * 5.0 * 10.0), 1e-6);
            Check.NearPoint("cylinder centroid", m.Centroid, new Point3d(0.0, 0.0, 5.0), 1e-6);

            Check.Equal("cylinder faces", m.FaceCount, 3);

            // Three, not four. The seam edge belongs to the lateral face twice and is
            // counted once; a fourth would mean shared sub-shapes are being double-counted,
            // which is the same defect that once reported a cube's perimeter as 240.
            Check.Equal("cylinder distinct edges", m.EdgeCount, 3);
        }

        using (Shape sphere = Shape.Sphere(7.0))
        {
            Measurement m = sphere.Measure();

            Check.NearRel("sphere volume", m.Volume, 4.0 / 3.0 * Pi * 343.0, 1e-6);
            Check.NearRel("sphere area", m.Area, 4.0 * Pi * 49.0, 1e-6);
            Check.Equal("sphere faces", m.FaceCount, 1);
            Check.NearPoint("sphere centroid", m.Centroid, Point3d.Origin, 1e-6);
        }

        using (Shape cone = Shape.Cone(5.0, 0.0, 10.0))
        {
            Check.NearRel("cone volume", cone.Measure().Volume, Pi * 25.0 * 10.0 / 3.0, 1e-6);
        }

        using (Shape truncated = Shape.Cone(5.0, 3.0, 10.0))
        {
            // pi*h/3 * (R^2 + R*r + r^2)
            double expected = Pi * 10.0 / 3.0 * ((5.0 * 5.0) + (5.0 * 3.0) + (3.0 * 3.0));
            Check.NearRel("truncated cone volume", truncated.Measure().Volume, expected, 1e-6);
        }

        using (Shape torus = Shape.Torus(20.0, 5.0))
        {
            Measurement m = torus.Measure();
            Check.NearRel("torus volume", m.Volume, 2.0 * Pi * Pi * 20.0 * 25.0, 1e-6);
            Check.NearRel("torus area", m.Area, 4.0 * Pi * Pi * 20.0 * 5.0, 1e-6);
        }
    }

    // ------------------------------------------------------------ bounding boxes

    private static void BoundingBoxes()
    {
        Check.Section("bounding boxes");

        using Shape sphere = Shape.Sphere(7.0);

        // The reported dimension. Evaluating the surface gives the true envelope; this is
        // why GetOptimalBoundingBox defaults useTriangulation to false.
        Point3d exact = sphere.GetOptimalBoundingBox(useTriangulation: false).Size;
        Check.Near("optimal bounds, surfaces: dx", exact.X, 14.0, 1e-7);
        Check.Near("optimal bounds, surfaces: dy", exact.Y, 14.0, 1e-7);
        Check.Near("optimal bounds, surfaces: dz", exact.Z, 14.0, 1e-7);

        // A box gap that is not zeroed inflates every reported envelope. One part read
        // 4.98 mm oversize purely from the default gap.
        BoundingBox box = sphere.GetOptimalBoundingBox(useTriangulation: false);
        Check.Near("bounds are centred (gap zeroed)", box.Min.X + box.Max.X, 0.0, 1e-7);

        using (sphere.Tessellate(MeshingOptions.Default))
        {
        }

        // Reading the triangulation INFLATES: measured 14.030402 against a true 14.
        // Acceptable for a prefilter, wrong for a datasheet.
        Point3d inflated = sphere.GetOptimalBoundingBox(useTriangulation: true).Size;
        Check.Greater("optimal bounds, triangulation: inflated", inflated.X, 14.0);
        Check.Less("optimal bounds, triangulation: inflation is small", inflated.X, 14.5);

        // The loose box is NOT conservative on tessellated curved geometry: it can read the
        // inscribed mesh hull and come out UNDER the true size (measured 13.993560). A
        // rejection test built on it can reject a pair that actually touches, so the
        // invariant recorded here is the hazard itself, not a comfortable bound.
        Point3d loose = sphere.GetBoundingBox().Size;
        Check.Less("loose bounds do not exceed the true envelope", loose.X, 14.0 + 1e-6);
        Check.Greater("loose bounds are still close", loose.X, 13.5);

        Console.WriteLine(string.Create(
            CultureInfo.InvariantCulture,
            $"         (r=7 sphere: surfaces {exact.X:F6}, triangulation {inflated.X:F6}, loose {loose.X:F6})"));
    }

    // ------------------------------------------------------------------ inertia

    private static void Inertia()
    {
        Check.Section("inertia");

        // A 100 mm cube of unit density: I = m/12 * (a^2 + b^2) = 1e6/12 * 2e4.
        using Shape cube = Shape.Box(100.0, 100.0, 100.0);
        Measurement m = cube.Measure();

        double expected = 1.0e6 / 12.0 * 2.0e4;

        Check.NearRel("cube volume", m.Volume, 1.0e6, 1e-9);
        Check.NearRel("cube Ixx", m.Ixx, expected, 1e-6);
        Check.NearRel("cube Iyy", m.Iyy, expected, 1e-6);
        Check.NearRel("cube Izz", m.Izz, expected, 1e-6);

        // Products vanish only when inertia is referenced to the centre of mass. A non-zero
        // value here is the signature of a tensor taken about the origin instead, which
        // reads plausible and is wrong by m*d^2.
        Check.Near("cube Ixy is zero", m.Ixy, 0.0, 1.0);
        Check.Near("cube Ixz is zero", m.Ixz, 0.0, 1.0);
        Check.Near("cube Iyz is zero", m.Iyz, 0.0, 1.0);

        // An asymmetric solid must NOT report zero products, or the check above would pass
        // on a stub that returns zeroes.
        // Adjacent, not inside: a block at (30,0,0) would sit WITHIN the cube and fuse back
        // to a symmetric solid, so the check would pass for the wrong reason.
        using Shape lug = Shape.Box(new Point3d(100.0, 0.0, 0.0), 10.0, 10.0, 10.0);
        using Shape stepped = cube.Union(lug);
        Measurement s = stepped.Measure();

        Check.NearRel("stepped solid volume", s.Volume, 1.0e6 + 1000.0, 1e-9);
        Check.Greater("asymmetric solid has a non-zero product", Math.Abs(s.Ixy), 1000.0);
    }

    // -------------------------------------------------------------- edge lengths

    private static void EdgeLengths()
    {
        Check.Section("edge lengths");

        // 12 edges of 10 mm. Read 240 once, because OCCT's LinearProperties defaults
        // SkipShared to false and every edge borders two faces.
        using Shape cube = Shape.Box(10.0, 10.0, 10.0);

        LinearProperties linear = cube.GetLinearProperties();
        Check.NearRel("cube total edge length", linear.TotalEdgeLength, 120.0, 1e-9);
        Check.NearPoint("wireframe centroid", linear.Centroid, new Point3d(5.0, 5.0, 5.0), 1e-9);

        EdgeInfo[] edges = cube.GetEdgeMap();
        Check.Equal("edge map size", edges.Length, 12);
        Check.NearRel("edge map sums to the same length", edges.Sum(e => e.Length), 120.0, 1e-9);
        Check.That("every cube edge is a line", edges.All(e => e.CurveType == CurveType.Line));
        Check.That(
            "edge indices are 1..12",
            edges.Select(e => e.Index).OrderBy(i => i).SequenceEqual(Enumerable.Range(1, 12)));

        // Per-face edges, in one call.
        FaceEdgeMap perFace = cube.GetFaceEdgeMap();

        Check.Equal("one range per face", perFace.Faces.Length, 6);
        Check.Equal("6 faces x 4 edges", perFace.Edges.Length, 24);
        Check.That(
            "every face has four edges",
            perFace.Faces.All(f => f.EdgeCount == 4));
        Check.That(
            "every face perimeter is 40",
            perFace.Faces.All(f => Math.Abs(f.Perimeter - 40.0) < 1e-9));

        // Ranges must tile the edge array with no gap and no overlap.
        int cursor = 0;
        bool tiles = true;
        foreach (FaceEdgeRange range in perFace.Faces.OrderBy(f => f.EdgeStart))
        {
            if (range.EdgeStart != cursor)
            {
                tiles = false;
            }

            cursor += range.EdgeCount;
        }

        Check.That("ranges tile the edge array", tiles);
        Check.Equal("and cover all of it", cursor, perFace.Edges.Length);

        Check.That(
            "face indices join the face map",
            perFace.Faces.Select(f => f.FaceIndex).OrderBy(i => i)
                .SequenceEqual(cube.GetFaceMap().Select(f => f.Index).OrderBy(i => i)));

        // Every cube edge is shared by exactly two faces, so the flat list holds each
        // global index twice -- and 6 x 40 = 240 is exactly the double-counted total the
        // whole-shape call reports as 120. Both numbers are right; they answer different
        // questions.
        Check.NearRel(
            "per-face perimeters sum to twice the wireframe",
            perFace.Faces.Sum(f => f.Perimeter),
            240.0,
            1e-9);
        Check.That(
            "each global edge appears under exactly two faces",
            perFace.Edges.GroupBy(e => e.Index).All(g => g.Count() == 2));
        Check.Equal(
            "and there are 12 distinct edges",
            perFace.Edges.Select(e => e.Index).Distinct().Count(),
            12);

        Check.That(
            "the span accessor agrees with the range",
            perFace.EdgesOf(perFace.Faces[0]).Length == perFace.Faces[0].EdgeCount);

        using Shape cylinder = Shape.Cylinder(5.0, 10.0);
        EdgeInfo[] round = cylinder.GetEdgeMap();
        Check.Equal("cylinder edge map size", round.Length, 3);
        Check.Equal(
            "cylinder has two circles",
            round.Count(e => e.CurveType == CurveType.Circle),
            2);
        Check.NearRel(
            "circle circumference",
            round.First(e => e.CurveType == CurveType.Circle).Length,
            2.0 * Pi * 5.0,
            1e-9);

        // The seam. A cylinder's lateral face is bounded by both circles AND the seam,
        // which bounds it twice in parameter space -- so an explorer walk yields the seam
        // twice and would report the face perimeter as 2*(2*pi*5) + 2*10. Deduping within
        // the face gives 2*(2*pi*5) + 10, which is the answer with each distinct edge
        // counted once.
        FaceEdgeMap tube = cylinder.GetFaceEdgeMap();

        Check.Equal("cylinder has three faces", tube.Faces.Length, 3);

        FaceInfo lateral = cylinder.GetFaceMap()
            .First(f => f.SurfaceType == SurfaceType.Cylinder);

        FaceEdgeRange lateralEdges = tube.Faces.First(f => f.FaceIndex == lateral.Index);

        Check.Equal("the lateral face has three distinct edges", lateralEdges.EdgeCount, 3);
        Check.NearRel(
            "and the seam is counted once",
            lateralEdges.Perimeter,
            (2.0 * 2.0 * Pi * 5.0) + 10.0,
            1e-9);

        // Each flat end is bounded by one circle.
        Check.Equal(
            "each end face has one edge",
            tube.Faces.Count(f => f.EdgeCount == 1),
            2);
    }

    // ----------------------------------------------------------------- booleans

    private static void Booleans()
    {
        Check.Section("booleans");

        using (Shape plate = Shape.Box(10.0, 10.0, 10.0))
        using (Shape drilled = Punch(plate, 5.0, 5.0, radius: 2.0, spanZ: 12.0))
        {
            double expected = 1000.0 - (Pi * 4.0 * 10.0);
            Check.NearRel("cube less a bore", drilled.Measure().Volume, expected, 1e-7);
            Check.That("drilled solid is valid", drilled.IsValid);
        }

        // 40x20 plate with a single 8 mm bore: the pierced face reports 800 - pi*16.
        // Wire-bounded area, not surface extent -- a hole must reduce it.
        using (Shape plate = Shape.Box(40.0, 20.0, 6.0))
        using (Shape drilled = Punch(plate, 20.0, 10.0, radius: 4.0, spanZ: 8.0))
        {
            FaceInfo[] faces = drilled.GetFaceMap();

            FaceInfo top = faces
                .Where(f => f.SurfaceType == SurfaceType.Plane && f.Normal.Z > 0.9)
                .OrderByDescending(f => f.Area)
                .First();

            Check.NearRel("pierced face area", top.Area, 800.0 - (Pi * 16.0), 1e-7);

            // Total area closes in full: two pierced faces, four sides, one bore wall.
            double expected =
                (2.0 * (800.0 - (Pi * 16.0))) + (2.0 * (40.0 + 20.0) * 6.0) + (2.0 * Pi * 4.0 * 6.0);
            Check.NearRel("total surface area", drilled.GetSurfaceArea(), expected, 1e-7);

            Check.Equal(
                "one cylindrical face",
                faces.Count(f => f.SurfaceType == SurfaceType.Cylinder),
                1);
            Check.NearRel(
                "bore radius from the face map",
                faces.First(f => f.SurfaceType == SurfaceType.Cylinder).Radius,
                4.0,
                1e-9);
        }

        using (Shape a = Shape.Box(10.0, 10.0, 10.0))
        using (Shape b = Shape.Box(new Point3d(5.0, 0.0, 0.0), 10.0, 10.0, 10.0))
        {
            using (Shape fused = a | b)
            {
                Check.NearRel("union volume", fused.Measure().Volume, 1500.0, 1e-9);
            }

            using (Shape common = a & b)
            {
                Check.NearRel("intersection volume", common.Measure().Volume, 500.0, 1e-9);
            }

            using (Shape cut = a - b)
            {
                Check.NearRel("difference volume", cut.Measure().Volume, 500.0, 1e-9);
            }

            using (Shape section = a.Section(b))
            {
                Check.Equal("section is a compound", section.Type, ShapeType.Compound);
                Check.Greater("section has edges", section.Count(ShapeType.Edge), 0.0);
            }
        }

        using (Shape raw = Shape.Box(10.0, 10.0, 10.0))
        using (Shape rounded = raw.Fillet(1.0))
        {
            // Rounding removes material from every edge and adds curved faces.
            Check.Less("fillet removes volume", rounded.Measure().Volume, 1000.0);
            Check.Greater("fillet keeps most of it", rounded.Measure().Volume, 950.0);
            Check.Greater("fillet adds faces", rounded.Count(ShapeType.Face), 6.0);
        }
    }

    // ----------------------------------------------------------------- topology

    private static void Topology()
    {
        Check.Section("topology");

        using Shape cube = Shape.Box(10.0, 10.0, 10.0);

        TopologyReport clean = cube.CheckTopology();
        Check.That("closed solid is clean", clean.IsClean);
        Check.Equal("no open edges", clean.OpenEdgeCount, 0);
        Check.Equal("no non-manifold edges", clean.NonManifoldEdgeCount, 0);
        Check.Equal("no defects located", clean.Defects.Count, 0);

        // A lone face is an open shell: each of its four edges is owned by one face.
        Shape[] faces = cube.GetSubShapes(ShapeType.Face);
        try
        {
            Check.Equal("sub-shape enumeration", faces.Length, 6);

            TopologyReport open = faces[0].CheckTopology();
            Check.That("lone face is not clean", !open.IsClean);
            Check.Equal("four open edges", open.OpenEdgeCount, 4);
            Check.Equal("no non-manifold edges on a lone face", open.NonManifoldEdgeCount, 0);
            Check.Equal("all four defects located", open.Defects.Count, 4);
            Check.That(
                "every defect is an open boundary",
                open.Defects.All(d => d.IsOpenBoundary && !d.IsNonManifold));
            Check.That(
                "every defect names one owning face",
                open.Defects.All(d => d.FaceCount == 1));

            // Coordinates must be real, not zeroed: every defect sits on the face's own
            // plane, at an edge midpoint. "Invalid" without a location sends someone
            // hunting through a 274-face import.
            FaceInfo info = faces[0].GetFaceMap()[0];
            double offPlane = open.Defects.Max(d => Math.Abs(
                ((d.At.X - info.Centroid.X) * info.Normal.X) +
                ((d.At.Y - info.Centroid.Y) * info.Normal.Y) +
                ((d.At.Z - info.Centroid.Z) * info.Normal.Z)));
            Check.Near("defect coordinates lie on the face", offPlane, 0.0, 1e-9);

            // The cap bounds what is REPORTED, never what is COUNTED.
            TopologyReport capped = faces[0].CheckTopology(maxDefects: 2);
            Check.Equal("cap limits reported defects", capped.Defects.Count, 2);
            Check.Equal("cap does not limit the tally", capped.OpenEdgeCount, 4);
        }
        finally
        {
            foreach (Shape face in faces)
            {
                face.Dispose();
            }
        }
    }

    // ----------------------------------------------------------------- sections

    private static void Sections()
    {
        Check.Section("sections (exact, boolean path)");

        // 40 x 20 bar. Closed form: A = 800, I = bh^3/12, Z = I/c.
        const double i1 = 40.0 * 20.0 * 20.0 * 20.0 / 12.0;      //  26,666.67
        const double i2 = 20.0 * 40.0 * 40.0 * 40.0 / 12.0;      // 106,666.67

        using (Shape bar = Shape.Box(40.0, 20.0, 50.0))
        {
            SectionProperties s = bar.GetSectionProperties(
                new Point3d(20.0, 10.0, 25.0), new Vector3d(0.0, 0.0, 1.0),
                SectionMethod.Exact);

            Check.NearRel("bar section area", s.Area, 800.0, 1e-6);
            Check.NearRel("bar I1 (weak axis)", s.I1, i1, 1e-6);
            Check.NearRel("bar I2 (strong axis)", s.I2, i2, 1e-6);
            Check.NearRel("bar Z1", s.Z1, i1 / 10.0, 1e-6);
            Check.NearRel("bar Z2", s.Z2, i2 / 20.0, 1e-6);
            Check.NearRel("governing modulus is the smaller", s.ZMin, i1 / 10.0, 1e-6);

            // The slab-thickness correction applies to BENDING only. About the section
            // normal every point already sits at its true in-plane radius, so a correction
            // there would be double-counting -- and the perpendicular-axis theorem is what
            // detects it.
            Check.NearRel("polar = I1 + I2, uncorrected", s.Polar, s.I1 + s.I2, 1e-6);

            Check.NearRel("half-depth C1", s.C1, 10.0, 1e-6);
            Check.NearRel("half-depth C2", s.C2, 20.0, 1e-6);
        }

        // A hollow section must sum four separate wall strips. Reporting the largest single
        // face instead gives 70*4 = 280 and understates the part by a factor of four.
        using (Shape outer = Shape.Box(70.0, 88.0, 60.0))
        using (Shape core = Shape.Box(new Point3d(4.0, 4.0, -5.0), 62.0, 80.0, 70.0))
        using (Shape tube = outer - core)
        {
            SectionProperties s = tube.GetSectionProperties(
                new Point3d(35.0, 44.0, 30.0), new Vector3d(0.0, 0.0, 1.0),
                SectionMethod.Exact);

            Check.NearRel("hollow section area", s.Area, (70.0 * 88.0) - (62.0 * 80.0), 1e-6);
            Check.Greater("hollow section has stiffness", s.I1, 0.0);
        }

        // Weakest section must land toward the thin end of a taper, not at an end grazing a
        // face -- which would always win a "smallest" contest while meaning nothing.
        using (Shape taper = Shape.Cone(10.0, 3.0, 50.0))
        {
            (SectionProperties section, double position) = taper.GetWeakestSection(
                new Vector3d(0.0, 0.0, 1.0), samples: 9, SectionMethod.Exact);

            Check.Greater("weakest section is toward the thin end", position, 30.0);
            Check.Less("weakest section is inset from the end", position, 50.0);
            Check.Greater("weakest section is non-degenerate", section.Area, 0.0);
            Check.Less("weakest section is smaller than the base", section.Area, Pi * 100.0);
        }

        // Position independence. Each sampling plane must be centred on the SHAPE, not on
        // the origin: the plane is infinite and cuts correctly either way, but the sampling
        // slab is a finite box, and a translated part falls outside it -- every sample then
        // reports "misses the shape".
        using (Shape bar = Shape.Box(40.0, 20.0, 50.0))
        using (Shape moved = bar.Translated(new Point3d(137.0, -59.0, 211.0)))
        {
            (SectionProperties here, double _) =
                bar.GetWeakestSection(new Vector3d(0.0, 0.0, 1.0), samples: 5, SectionMethod.Exact);
            (SectionProperties there, double _) =
                moved.GetWeakestSection(new Vector3d(0.0, 0.0, 1.0), samples: 5, SectionMethod.Exact);

            Check.NearRel("translated area is unchanged", there.Area, here.Area, 1e-9);
            Check.NearRel("translated modulus is unchanged", there.ZMin, here.ZMin, 1e-9);
            Check.NearRel("translated area is the closed form", there.Area, 800.0, 1e-6);

            // Rotation independence, which is the harder half and the one that was
            // broken. Second moments about the PRINCIPAL axes are invariant under
            // in-plane rotation -- but read off the inertia tensor's diagonal entries
            // and the axis-aligned bounding box they are not, and an imported STEP body
            // is never aligned with global X and Y. A 40x20 bar at 60 degrees reported
            // I1 = 46,666.7 against a true 26,666.7.
            using Shape turned = bar.Rotated(Point3d.Origin, Point3d.UnitZ, Pi / 3.0);
            (SectionProperties spun, double _) =
                turned.GetWeakestSection(new Vector3d(0.0, 0.0, 1.0), samples: 5, SectionMethod.Exact);

            Check.NearRel("rotated area is unchanged", spun.Area, 800.0, 1e-6);
            Check.NearRel("rotated I1 is unchanged", spun.I1, i1, 1e-5);
            Check.NearRel("rotated I2 is unchanged", spun.I2, i2, 1e-5);
            Check.NearRel("rotated C1 is unchanged", spun.C1, 10.0, 1e-5);
            Check.NearRel("rotated C2 is unchanged", spun.C2, 20.0, 1e-5);
            Check.NearRel("rotated modulus is unchanged", spun.ZMin, here.ZMin, 1e-5);
            Check.NearRel("rotated polar is unchanged", spun.Polar, here.Polar, 1e-5);

            // 30 degrees too, so the check cannot pass on a symmetry that only holds at
            // multiples of 60.
            using Shape tilted = bar.Rotated(Point3d.Origin, Point3d.UnitZ, Pi / 6.0);
            (SectionProperties odd, double _) =
                tilted.GetWeakestSection(new Vector3d(0.0, 0.0, 1.0), samples: 5, SectionMethod.Exact);

            Check.NearRel("30-degree I1 is unchanged", odd.I1, i1, 1e-5);
            Check.NearRel("30-degree modulus is unchanged", odd.ZMin, here.ZMin, 1e-5);

            // And the perpendicular-axis theorem still closes after all that, which it
            // would not if the principal decomposition had quietly mixed in the normal.
            Check.NearRel("rotated polar = I1 + I2", spun.Polar, spun.I1 + spun.I2, 1e-6);
        }

        using (Shape bar = Shape.Box(40.0, 20.0, 50.0))
        using (Shape cut = bar.SectionAt(new Point3d(0.0, 0.0, 25.0), new Vector3d(0.0, 0.0, 1.0)))
        {
            Check.Equal("section curves are a compound", cut.Type, ShapeType.Compound);
            Check.Equal("rectangle section has four edges", cut.Count(ShapeType.Edge), 4);
            Check.NearRel(
                "section perimeter",
                cut.GetLinearProperties().TotalEdgeLength,
                2.0 * (40.0 + 20.0),
                1e-9);
        }
    }

    // -------------------------------------------------------------------- bores

    private static void Bores()
    {
        Check.Section("bores");

        // A through hole in a 10 mm plate: height must equal the PLATE thickness, because
        // it is derived as du*dv/2pi from the face's own parameter range.
        using (Shape plate = Shape.Box(60.0, 60.0, 10.0))
        using (Shape drilled = Punch(plate, 30.0, 30.0, radius: 5.0, spanZ: 14.0))
        {
            (Bore[] bores, int scanned) = drilled.GetBores();

            Check.Greater("faces were scanned", scanned, 0.0);
            Check.Equal("one bore found", bores.Length, 1);

            Bore bore = bores[0];

            // The classification that mattered most: a hole, not a boss. Deciding from the
            // face's centre of mass fails, because on a full 360-degree cylinder the area
            // centroid lies exactly ON the axis -- the radial vector is zero-length and
            // every bore falls through to "boss".
            Check.That("through hole classified as a hole", bore.IsHole);
            Check.NearRel("bore diameter", bore.Diameter, 10.0, 1e-9);
            Check.NearRel("bore height equals plate thickness", bore.Height, 10.0, 1e-6);
            Check.That("bore spans the part", bore.IsThrough);
            Check.Near("bore axis is +/-Z", Math.Abs(bore.Axis.Z), 1.0, 1e-9);
            Check.Near("bore axis is a unit vector", bore.Axis.Length, 1.0, 1e-9);

            // OnAxis must be the wall point PROJECTED onto the axis. Without the
            // projection every bore reads displaced by its own radius and nothing pairs.
            Check.Near("bore is on axis in x", bore.OnAxis.X, 30.0, 1e-6);
            Check.Near("bore is on axis in y", bore.OnAxis.Y, 30.0, 1e-6);

            Check.Equal(
                "bore face index joins the face map",
                drilled.GetFaceMap()
                    .First(f => f.Index == bore.FaceIndex)
                    .SurfaceType,
                SurfaceType.Cylinder);
        }

        // A boss is the same geometry with the material on the other side. If the hole
        // check above passes on a stub that always answers "hole", this fails.
        using (Shape plate = Shape.Box(40.0, 40.0, 5.0))
        using (Shape post = Shape.Cylinder(6.0, 15.0))
        using (Shape moved = post.Translated(new Point3d(20.0, 20.0, 5.0)))
        using (Shape bossed = plate | moved)
        {
            (Bore[] bores, _) = bossed.GetBores();

            Check.Greater("boss geometry produced a bore", bores.Length, 0.0);
            Check.That(
                "standing post classified as a boss",
                bores.Any(b => !b.IsHole && Math.Abs(b.Diameter - 12.0) < 1e-6),
                string.Join(", ", bores.Select(b => b.ToString())));
        }

        // Diameter filtering. The plate's own outer wall is a Ø70 cylinder and must not be
        // reported as a fastener feature.
        using (Shape flange = BoltedFlange())
        {
            (Bore[] all, _) = flange.GetBores(minDiameter: 1.4, maxDiameter: 14.0);
            Check.That(
                "the Ø70 outer wall is filtered out",
                all.All(b => b.Diameter <= 14.0 + 1e-9));

            (Bore[] narrow, _) = flange.GetBores(minDiameter: 20.0, maxDiameter: 100.0);
            Check.That(
                "widening the window finds the outer wall",
                narrow.Any(b => Math.Abs(b.Diameter - 70.0) < 1e-6));

            (Bore[] none, _) = flange.GetBores(minDiameter: 200.0, maxDiameter: 300.0);
            Check.Equal("an empty window finds nothing", none.Length, 0);

            // Six Ø4.3 holes on a Ø50 circle -- one pattern, not six holes.
            FeatureSet features = FeatureExtractor.Extract(flange);

            Check.Equal("nothing was dropped", features.DroppedCount, 0);

            Feature[] circles = features.Features
                .Where(f => f.Kind == FeatureKind.BoltCircle)
                .ToArray();

            Check.Equal("one bolt circle fitted", circles.Length, 1);

            if (circles.Length == 1)
            {
                Check.Equal("six holes on it", circles[0].Count, 6);
                Check.NearRel("hole diameter", circles[0].Diameter, 4.3, 1e-6);
                Check.NearRel("pattern diameter", circles[0].PatternDiameter, 50.0, 1e-6);
                Check.NearPoint(
                    "pattern is centred", circles[0].Location, new Point3d(0.0, 0.0, 4.0), 1e-6);
                Check.That("pattern holes go through", circles[0].IsThrough);
            }
        }
    }

    // ------------------------------------------------------------------ meshing

    private static void Meshing()
    {
        Check.Section("meshing");

        using Shape cube = Shape.Box(10.0, 10.0, 10.0);
        using TriangleMesh mesh = cube.Tessellate(MeshingOptions.Default);

        Check.Equal("cube triangles", mesh.TriangleCount, 12);

        // 24, not 8. Vertices are welded per face on purpose: sharing them across faces
        // would average the hard normals at every seam.
        Check.Equal("cube vertices are welded per face", mesh.VertexCount, 24);
        Check.That("normals are present", mesh.HasNormals);

        Check.Equal("index buffer length", mesh.Indices.Length, 36);
        Check.Equal("vertex span length", mesh.Vertices.Length, 24);
        Check.Equal("coordinate span length", mesh.VertexCoordinates.Length, 72);

        int vertexCount = mesh.VertexCount;
        bool inRange = true;
        foreach (int index in mesh.Indices)
        {
            if (index < 0 || index >= vertexCount)
            {
                inRange = false;
            }
        }

        Check.That("every index is in range", inRange);

        bool unitNormals = true;
        bool axisAligned = true;
        foreach (Vector3d normal in mesh.Normals)
        {
            if (Math.Abs(normal.Length - 1.0) > 1e-9)
            {
                unitNormals = false;
            }

            double dominant = Math.Max(
                Math.Abs(normal.X), Math.Max(Math.Abs(normal.Y), Math.Abs(normal.Z)));
            if (Math.Abs(dominant - 1.0) > 1e-9)
            {
                axisAligned = false;
            }
        }

        Check.That("normals are unit length", unitNormals);
        Check.That("box normals are axis-aligned", axisAligned);

        // Face ranges are the only way a picked triangle resolves back to a measured face,
        // and they cannot be reconstructed afterwards: tessellating a face alone
        // discretises its boundary without its neighbours' constraints, so the counts
        // drift and reconstructed ranges point at the wrong feature.
        MeshFaceRange[] ranges = mesh.GetFaceRanges();
        Check.Equal("one range per face", ranges.Length, 6);
        Check.Equal("ranges cover every triangle", ranges.Sum(r => r.TriangleCount), 12);
        Check.Equal("ranges cover every vertex", ranges.Sum(r => r.VertexCount), 24);

        FaceInfo[] faces = cube.GetFaceMap();
        Check.Equal("face map size", faces.Length, 6);

        // The indices JOIN. Both walk the same indexed map, so this is true by
        // construction -- and if either side switches to a TopExp_Explorer it stops being
        // true silently, which is what this check exists to catch.
        Check.That(
            "range face indices match the face map",
            ranges.Select(r => r.FaceIndex).OrderBy(i => i)
                .SequenceEqual(faces.Select(f => f.Index).OrderBy(i => i)));

        // Strongest available form of that check: the triangles in each range must
        // reconstruct that face's measured area. Planar tessellation is exact, so this is
        // an equality, not an approximation.
        double worst = 0.0;
        ReadOnlySpan<Point3d> vertices = mesh.Vertices;
        ReadOnlySpan<int> indices = mesh.Indices;

        foreach (MeshFaceRange range in ranges)
        {
            double area = 0.0;

            for (int t = 0; t < range.TriangleCount; t++)
            {
                int at = (range.TriangleStart + t) * 3;
                Point3d a = vertices[indices[at]];
                Point3d b = vertices[indices[at + 1]];
                Point3d c = vertices[indices[at + 2]];

                var ab = new Vector3d(b.X - a.X, b.Y - a.Y, b.Z - a.Z);
                var ac = new Vector3d(c.X - a.X, c.Y - a.Y, c.Z - a.Z);
                area += 0.5 * ab.Cross(ac).Length;
            }

            double expected = faces.First(f => f.Index == range.FaceIndex).Area;
            worst = Math.Max(worst, Math.Abs(area - expected));
        }

        Check.Near("per-face triangle area reconstructs the face map", worst, 0.0, 1e-9);

        // Relative deflection must actually do something: absolute 0.4 applies the same
        // tolerance to a 2 mm fillet as to a 200 mm plate, which inflated one vendor module
        // from 283,606 to 390,317 triangles.
        using Shape sphere = Shape.Sphere(7.0);
        using TriangleMesh coarse = sphere.Tessellate(MeshingOptions.Coarse);
        using TriangleMesh fine = sphere.Tessellate(MeshingOptions.Fine);

        Check.Greater("finer deflection makes more triangles", fine.TriangleCount, coarse.TriangleCount);
        Check.Greater("coarse mesh is not empty", coarse.TriangleCount, 0.0);

        // The sphere is what exercises the degenerate-node fallback: both surface
        // derivatives vanish at a pole, so the cross product is zero there and gp_Dir
        // would throw. Every node must still come back with a unit normal, and on a
        // sphere centred at the origin the true normal is radial -- which makes this a
        // check on the VALUES, not merely on their length.
        Check.That("sphere has normals", fine.HasNormals);

        double worstNormal = 0.0;
        ReadOnlySpan<Point3d> points = fine.Vertices;
        ReadOnlySpan<Vector3d> directions = fine.Normals;

        for (int i = 0; i < points.Length; i++)
        {
            Vector3d radial = new Vector3d(points[i].X, points[i].Y, points[i].Z).Normalized();
            worstNormal = Math.Max(worstNormal, Math.Abs(directions[i].Dot(radial) - 1.0));
        }

        // 1e-8, deliberately tight. The nudged surface evaluation reaches 1.2e-10; a
        // regression to averaging the adjacent facets lands at 7.7e-05 and would sail
        // through any tolerance loose enough to be comfortable.
        Check.Near("every sphere normal is radial and outward", worstNormal, 0.0, 1e-8);

        // Measure reports the CACHED triangulation, so it is non-zero only after meshing.
        Check.Greater("measure sees the cached triangulation", sphere.Measure().TriangleCount, 0.0);
    }

    // ---------------------------------------------------------------- distances

    private static void Distances()
    {
        Check.Section("distances");

        using (Shape a = Shape.Box(10.0, 10.0, 10.0))
        using (Shape b = Shape.Box(new Point3d(20.0, 0.0, 0.0), 10.0, 10.0, 10.0))
        {
            DistanceResult d = a.DistanceTo(b);

            Check.Near("gap between two plates", d.Distance, 10.0, 1e-9);
            Check.Near("closest point on the first", d.PointOnFirst.X, 10.0, 1e-9);
            Check.Near("closest point on the second", d.PointOnSecond.X, 20.0, 1e-9);
            Check.That("not touching", !d.IsTouching);
        }

        using (Shape a = Shape.Sphere(5.0))
        using (Shape b = Shape.Sphere(5.0))
        using (Shape moved = b.Translated(new Point3d(20.0, 0.0, 0.0)))
        {
            Check.Near("gap between two spheres", a.DistanceTo(moved).Distance, 10.0, 1e-7);
        }

        using (Shape a = Shape.Box(10.0, 10.0, 10.0))
        using (Shape b = Shape.Box(new Point3d(10.0, 0.0, 0.0), 10.0, 10.0, 10.0))
        {
            DistanceResult touching = a.DistanceTo(b);

            // Zero means touching OR interpenetrating -- OCCT's minimum-distance solver
            // cannot tell them apart, so a real clearance check needs a boolean as well.
            Check.Near("face-to-face contact reads zero", touching.Distance, 0.0, 1e-9);
            Check.That("reported as touching", touching.IsTouching);
        }

        using (Shape a = Shape.Box(10.0, 10.0, 10.0))
        using (Shape b = Shape.Box(new Point3d(5.0, 0.0, 0.0), 10.0, 10.0, 10.0))
        {
            Check.Near("overlap also reads zero", a.DistanceTo(b).Distance, 0.0, 1e-9);

            using Shape common = a & b;
            Check.Greater(
                "a boolean is what distinguishes overlap", common.Measure().Volume, 0.0);
        }

        using (Shape a = Shape.Box(10.0, 10.0, 10.0))
        using (Shape copy = a.Clone())
        {
            Check.That("a clone is the same topological entity", a.IsSameAs(copy));
            Check.NearRel("a clone measures the same", copy.Measure().Volume, 1000.0, 1e-9);

            using Shape other = Shape.Box(10.0, 10.0, 10.0);
            Check.That("a separately built box is not the same entity", !a.IsSameAs(other));
        }
    }

    // ---------------------------------------------------------------- exchange

    private static void Exchange(string scratch)
    {
        Check.Section("exchange");

        using Shape source = BoltedFlange();
        double volume = source.Measure().Volume;

        string brep = Path.Combine(scratch, "flange.brep");
        source.SaveBrep(brep);
        Check.That("BREP written", new FileInfo(brep).Length > 0);

        using (Shape back = Shape.LoadBrep(brep))
        {
            Check.NearRel("BREP round-trip volume", back.Measure().Volume, volume, 1e-12);
            Check.Equal("BREP round-trip faces", back.Count(ShapeType.Face), source.Count(ShapeType.Face));
        }

        string step = Path.Combine(scratch, "flange.step");
        source.SaveStep(step);
        Check.That("STEP written", new FileInfo(step).Length > 0);

        using (Shape back = Shape.LoadStep(step))
        {
            Check.NearRel("STEP round-trip volume", back.Measure().Volume, volume, 1e-6);
        }

        // Non-ASCII paths, on every platform. OCCT's own readers take a char* and will
        // happily fail on a mis-encoded one; the shim hands them UTF-8 throughout.
        string unicodeDir = Path.Combine(scratch, "Träger_日本語_Ω");
        Directory.CreateDirectory(unicodeDir);
        string unicodeFile = Path.Combine(unicodeDir, "Rüssel_圖.brep");

        source.SaveBrep(unicodeFile);
        using (Shape back = Shape.LoadBrep(unicodeFile))
        {
            Check.NearRel("non-ASCII path round-trip", back.Measure().Volume, volume, 1e-12);
        }

        // Binary STL is fixed-width: an 84-byte header plus 50 bytes per triangle. A cube
        // is 12 triangles, so the file is exactly 684 bytes -- which also proves the write
        // saw triangles at all rather than emitting an empty shell.
        using (Shape cube = Shape.Box(10.0, 10.0, 10.0))
        {
            string stl = Path.Combine(scratch, "cube.stl");
            cube.SaveStl(stl, MeshingOptions.Default);
            Check.Equal("binary STL is 84 + 50*12 bytes", (int)new FileInfo(stl).Length, 684);

            string ascii = Path.Combine(scratch, "cube-ascii.stl");
            cube.SaveStl(ascii, MeshingOptions.Default, ascii: true);
            string text = File.ReadAllText(ascii);
            Check.That("ASCII STL is text", text.StartsWith("solid", StringComparison.Ordinal));
            Check.Equal(
                "ASCII STL has 12 facets",
                text.Split("facet normal", StringSplitOptions.None).Length - 1,
                12);
        }

        // glTF. One node per body, named exactly as given: a viewer rigs joints by looking
        // those names up, and a GLB holding a single node called "result" is why a machine
        // once "did not move" in simulation.
        using (Shape first = Shape.Box(10.0, 10.0, 10.0))
        using (Shape second = Shape.Cylinder(4.0, 12.0))
        using (Shape moved = second.Translated(new Point3d(30.0, 0.0, 0.0)))
        {
            var scene = new[]
            {
                new NamedShape(first, "Grundplatte", ShapeColour.FromBytes(0xE8, 0x6C, 0x1A)),
                new NamedShape(moved, "軸_shaft", new ShapeColour(0.1, 0.4, 0.9, 0.5)),
            };

            string glb = Path.Combine(scratch, "scene.glb");
            GltfExporter.Write(scene, glb);

            byte[] head = new byte[4];
            using (FileStream stream = File.OpenRead(glb))
            {
                Check.Equal("GLB header read", stream.Read(head, 0, 4), 4);
            }

            Check.Equal(
                "GLB magic is glTF",
                System.Text.Encoding.ASCII.GetString(head),
                "glTF");
            Check.Greater("GLB carries geometry", new FileInfo(glb).Length, 1000.0);

            string gltf = Path.Combine(scratch, "scene.gltf");
            GltfExporter.Write(scene, gltf, binary: false);

            string json = File.ReadAllText(gltf);
            Check.That(
                "ASCII node name survives",
                json.Contains("Grundplatte", StringComparison.Ordinal));
            Check.That(
                "non-ASCII node name survives",
                json.Contains("軸_shaft", StringComparison.Ordinal));
            Check.That(
                "materials were written",
                json.Contains("\"materials\"", StringComparison.Ordinal));

            // Two nodes, not one. A flattened assembly is the failure this guards.
            int nodes = json.Split("\"mesh\"", StringSplitOptions.None).Length - 1;
            Check.Greater("more than one node", nodes, 1.0);

            string single = Path.Combine(scratch, "single.glb");
            GltfExporter.Write(first, single);
            Check.Greater("single-shape overload works", new FileInfo(single).Length, 100.0);
        }

        // MESH names, not just node names.
        //
        // A viewer resolves a click to the MESH it hit, so the mesh name is the identity the
        // user actually sees. XCAF auto-naming writes the literal string "COMPOUND" as a
        // TDataStd_Name on a compound's label -- OCCT's own IsCompound() tests for that
        // string, so it is a type flag wearing a name's clothes -- and the glTF writer takes
        // the mesh name from the REFERRED label while the node name comes from the instance
        // label. Setting the name on the label AddShape returns therefore fixed the nodes and
        // left every compound's mesh called "COMPOUND".
        //
        // On a 33-part machine that meant every part answered to the same identity: one
        // selection swallowed eight of them.
        using (Shape solid = Shape.Box(10.0, 10.0, 10.0))
        using (Shape partA = Shape.Box(new Point3d(40.0, 0.0, 0.0), 10.0, 10.0, 10.0))
        using (Shape partB = Shape.Box(new Point3d(60.0, 0.0, 0.0), 10.0, 10.0, 10.0))
        using (Shape compound = Shape.Compound([partA, partB]))
        {
            var scene = new[]
            {
                new NamedShape(compound, "motor_right"),
                new NamedShape(solid, "plate"),
            };

            string gltf = Path.Combine(scratch, "names.gltf");
            GltfExporter.Write(scene, gltf, binary: false);

            string json = File.ReadAllText(gltf);

            string[] meshNames = NamesInSection(json, "meshes");
            string[] nodeNames = NamesInSection(json, "nodes");

            Console.WriteLine($"         nodes  : [{string.Join(", ", nodeNames)}]");
            Console.WriteLine($"         meshes : [{string.Join(", ", meshNames)}]");

            Check.That(
                "node names are the part names",
                nodeNames.Contains("motor_right") && nodeNames.Contains("plate"),
                string.Join(", ", nodeNames));

            // The regression itself. "COMPOUND" appearing anywhere means the identity a
            // viewer resolves is the shape type, and every compound shares it.
            Check.That(
                "no mesh is named after the shape type",
                !meshNames.Contains("COMPOUND") && !meshNames.Contains("SOLID"),
                string.Join(", ", meshNames));

            Check.That(
                "a compound's mesh carries the part name",
                meshNames.Contains("motor_right"),
                string.Join(", ", meshNames));

            Check.That(
                "a plain solid's mesh carries the part name",
                meshNames.Contains("plate"),
                string.Join(", ", meshNames));
        }

        // DUPLICATE GEOMETRY, which is what an assembly is mostly made of: two motors, four
        // identical brackets, twenty identical bolts.
        //
        // XCAFDoc_ShapeTool::addShape returns an EXISTING label when it finds an equal shape
        // already in the document, so two parts built from the same geometry can land on one
        // label -- and then the second name overwrites the first and both answer to it. That
        // is the shape of "one selection swallowed eight parts".
        using (Shape motor = Shape.Box(10.0, 10.0, 10.0))
        using (Shape left = motor.Translated(new Point3d(0.0, 0.0, 0.0)))
        using (Shape right = motor.Translated(new Point3d(50.0, 0.0, 0.0)))
        using (Shape gearbox = Shape.Cylinder(6.0, 20.0))
        {
            var scene = new[]
            {
                new NamedShape(left, "motor_left"),
                new NamedShape(gearbox, "gearbox"),
                new NamedShape(right, "motor_right"),
            };

            string gltf = Path.Combine(scratch, "duplicates.gltf");
            GltfExporter.Write(scene, gltf, binary: false);

            string json = File.ReadAllText(gltf);
            string[] meshNames = NamesInSection(json, "meshes");
            string[] nodeNames = NamesInSection(json, "nodes");

            Console.WriteLine($"         dup nodes  : [{string.Join(", ", nodeNames)}]");
            Console.WriteLine($"         dup meshes : [{string.Join(", ", meshNames)}]");

            // Every part must keep its own identity. Distinct counts are the check, because
            // a collapse shows up as a name appearing twice and another vanishing.
            Check.Equal(
                "three distinct node names",
                nodeNames.Distinct().Count(),
                3);
            Check.Equal(
                "three distinct mesh names",
                meshNames.Distinct().Count(),
                3);
            Check.That(
                "both motors keep their own names",
                meshNames.Contains("motor_left") && meshNames.Contains("motor_right"),
                string.Join(", ", meshNames));
        }

        DracoCompression(scratch);
    }

    // ------------------------------------------------------------------- draco

    /// <summary>
    /// Draco glTF compression: that it works at every documented setting, and that it does
    /// not reorganise the file.
    /// </summary>
    private static void DracoCompression(string scratch)
    {
        Check.Section("glTF Draco compression");

        Console.WriteLine($"         available : {GltfExporter.IsDracoAvailable}");

        if (!GltfExporter.IsDracoAvailable)
        {
            // Not a failure. A caller can legitimately build OCCT without Draco; what must
            // hold is that asking for compression then says so instead of writing a
            // full-size file and reporting success.
            using Shape probe = Shape.Box(10.0, 10.0, 10.0);
            Check.Throws<NotSupportedException>(
                "compression without Draco throws rather than falling back",
                () => GltfExporter.Write(
                    probe,
                    Path.Combine(scratch, "no-draco.glb"),
                    MeshingOptions.Default,
                    binary: true,
                    compression: GltfCompression.Default));
            return;
        }

        using Shape body = Shape.Cylinder(20.0, 40.0);
        using Shape ball = Shape.Sphere(14.0);
        using Shape lifted = ball.Translated(new Point3d(0.0, 0.0, 40.0));
        using Shape part = body.Union(lifted);

        var meshing = new MeshingOptions
        {
            LinearDeflection = 0.05,
            AngularDeflection = 0.2,
            Parallel = true,
        };

        var scene = new[] { new NamedShape(part, "housing") };

        string plain = Path.Combine(scratch, "draco-off.gltf");
        string packed = Path.Combine(scratch, "draco-on.gltf");

        GltfExporter.Write(scene, plain, meshing, binary: false);
        GltfExporter.Write(
            scene, packed, meshing, binary: false, compression: GltfCompression.Default);

        string plainJson = File.ReadAllText(plain);
        string packedJson = File.ReadAllText(packed);

        Check.That(
            "the extension is declared as required",
            packedJson.Contains("KHR_draco_mesh_compression", StringComparison.Ordinal));
        Check.That(
            "an uncompressed file declares nothing",
            !plainJson.Contains("KHR_draco_mesh_compression", StringComparison.Ordinal));

        // STRUCTURE. A viewer resolves a click to a primitive, so anything keyed on face or
        // primitive index breaks silently if compression merges, splits or reorders them.
        // KHR_draco_mesh_compression requires the fallback accessors to survive with correct
        // counts, which is what makes this checkable without a Draco decoder.
        (int primitives, long indices, string[] names) before = GltfStructure(plainJson);
        (int primitives, long indices, string[] names) after = GltfStructure(packedJson);

        Check.Equal("primitive count is unchanged", after.primitives, before.primitives);
        Check.Equal("total index count is unchanged", after.indices, before.indices);
        Check.That(
            "mesh names are unchanged",
            after.names.SequenceEqual(before.names, StringComparer.Ordinal),
            string.Join(", ", after.names));
        Check.Greater("the fixture has triangles to compress", (double)before.indices, 0.0);

        // GLB, not the .gltf pair. In the JSON form the geometry lives in a sidecar .bin and
        // the .gltf holds only structure -- which compression makes slightly LARGER, since it
        // adds the extension block. Comparing the two .gltf files measured 2,221 against
        // 2,146 bytes and read as a failure to compress; the vertex data was never in either
        // file. GLB is self-contained, so its size is the geometry's size.
        string plainGlb = Path.Combine(scratch, "draco-off.glb");
        string packedGlb = Path.Combine(scratch, "draco-on.glb");

        GltfExporter.Write(scene, plainGlb, meshing);
        GltfExporter.Write(
            scene, packedGlb, meshing, binary: true, compression: GltfCompression.Default);

        long plainSize = new FileInfo(plainGlb).Length;
        long packedSize = new FileInfo(packedGlb).Length;

        Console.WriteLine(string.Create(
            System.Globalization.CultureInfo.InvariantCulture,
            $"         {plainSize:N0} -> {packedSize:N0} bytes " +
            $"({(double)plainSize / packedSize:F1}x)"));

        Check.Less("compression shrinks the GLB", packedSize, plainSize);

        // Not merely smaller: usefully smaller. A regression that left compression silently
        // disabled would still pass a "smaller by one byte" check.
        Check.Greater("by at least 2x", (double)plainSize / packedSize, 2.0);

        // EVERY LEVEL, 0 through 10. Not thoroughness for its own sake: without the
        // set_num_points patch in dotnet/patches, levels 0-3 and 10 take an ACCESS VIOLATION
        // inside TKDEGLTF -- OCCT hands Draco a mesh claiming zero points, and the predictors
        // those levels select index a corner table sized from that count. A crash is not
        // catchable, so losing the patch fails here by killing the test process, which is the
        // loudest signal available and the reason this loop exists.
        for (int level = 0; level <= 10; level++)
        {
            string file = Path.Combine(scratch, $"draco-level-{level}.glb");

            GltfExporter.Write(
                scene,
                file,
                meshing,
                binary: true,
                compression: GltfCompression.Default with { CompressionLevel = level });

            Check.Greater(
                $"level {level} writes a non-trivial file",
                new FileInfo(file).Length,
                1000.0);
        }

        // Out-of-range settings are rejected rather than clamped. Draco clamps silently, so a
        // caller who asked for 30-bit positions and got whatever the ceiling is would have no
        // way to know the file is coarser than requested.
        Check.Throws<OcctException>(
            "a level above 10 is rejected",
            () => GltfExporter.Write(
                scene,
                Path.Combine(scratch, "draco-bad-level.glb"),
                meshing,
                binary: true,
                compression: GltfCompression.Default with { CompressionLevel = 11 }));

        Check.Throws<OcctException>(
            "quantization above 30 bits is rejected",
            () => GltfExporter.Write(
                scene,
                Path.Combine(scratch, "draco-bad-bits.glb"),
                meshing,
                binary: true,
                compression: GltfCompression.Default with { QuantizePositionBits = 31 }));

        // Lower level = smaller file. The name says "compression level", the value is Draco's
        // SPEED, and the two run in opposite directions -- so this ordering is the only thing
        // standing between the documentation and a caller who reads it as a quality dial.
        long smallest = SizeAt(scratch, scene, meshing, GltfCompression.Smallest);
        long fastest = SizeAt(
            scratch, scene, meshing, GltfCompression.Default with { CompressionLevel = 10 });

        Check.Less("level 0 is smaller than level 10", smallest, fastest);

        // More quantization bits means a bigger file, which is the accuracy/size trade being
        // exposed rather than hidden.
        long precise = SizeAt(scratch, scene, meshing, GltfCompression.HighPrecision);
        long standard = SizeAt(scratch, scene, meshing, GltfCompression.Default);

        Check.Less("14-bit positions are smaller than 20-bit", standard, precise);
    }

    private static long SizeAt(
        string scratch, NamedShape[] scene, MeshingOptions meshing, GltfCompression compression)
    {
        string file = Path.Combine(
            scratch,
            $"draco-{compression.CompressionLevel}-{compression.QuantizePositionBits}.glb");

        GltfExporter.Write(scene, file, meshing, binary: true, compression: compression);
        return new FileInfo(file).Length;
    }

    /// <summary>
    /// Primitive count, total index count and mesh names, read from glTF JSON.
    /// </summary>
    private static (int Primitives, long Indices, string[] Names) GltfStructure(string json)
    {
        using System.Text.Json.JsonDocument document = System.Text.Json.JsonDocument.Parse(json);
        System.Text.Json.JsonElement root = document.RootElement;
        System.Text.Json.JsonElement accessors = root.GetProperty("accessors");

        var names = new List<string>();
        int primitives = 0;
        long indices = 0;

        foreach (System.Text.Json.JsonElement mesh in root.GetProperty("meshes").EnumerateArray())
        {
            names.Add(mesh.TryGetProperty("name", out System.Text.Json.JsonElement name)
                ? name.GetString() ?? string.Empty
                : string.Empty);

            foreach (System.Text.Json.JsonElement primitive in
                mesh.GetProperty("primitives").EnumerateArray())
            {
                primitives++;

                if (primitive.TryGetProperty(
                    "indices", out System.Text.Json.JsonElement reference))
                {
                    indices += accessors[reference.GetInt32()]
                        .GetProperty("count").GetInt64();
                }
            }
        }

        return (primitives, indices, names.ToArray());
    }

    // ---------------------------------------------------------------- lifetime

    private static void Lifetime()
    {
        Check.Section("lifetime and errors");

        Shape disposed = Shape.Box(1.0, 1.0, 1.0);
        disposed.Dispose();

        Check.Throws<ObjectDisposedException>(
            "measuring a disposed shape throws", () => disposed.Measure());
        Check.Throws<ObjectDisposedException>(
            "querying a disposed shape throws", () => _ = disposed.Type);

        // Double dispose must be a no-op, not a double free. A double free here is a
        // process-killing heap corruption, not an exception.
        disposed.Dispose();
        Check.That("double dispose is a no-op", true);

        // A mesh is a standalone snapshot: it owns its buffers and stays readable after the
        // shape it came from is gone.
        TriangleMesh orphan;
        using (Shape temporary = Shape.Box(10.0, 10.0, 10.0))
        {
            orphan = temporary.Tessellate(MeshingOptions.Default);
        }

        using (orphan)
        {
            Check.Equal("mesh outlives its shape", orphan.TriangleCount, 12);

            // Not just readable -- readable and CORRECT. A freed buffer often still reads
            // without faulting and returns whatever the allocator left behind, so the check
            // has to be on the values.
            double furthest = 0.0;
            foreach (Point3d vertex in orphan.Vertices)
            {
                furthest = Math.Max(
                    furthest,
                    Math.Max(Math.Abs(vertex.X), Math.Max(Math.Abs(vertex.Y), Math.Abs(vertex.Z))));
            }

            Check.Near("its buffers still hold the right geometry", furthest, 10.0, 1e-9);
        }

        Check.Throws<ObjectDisposedException>(
            "a disposed mesh refuses to hand out spans", () => _ = orphan.Vertices);

        // Native failures must arrive as a typed managed exception carrying OCCT's own
        // message -- never as an access violation, and never as a silent null.
        Check.Throws<OcctException>(
            "a degenerate box fails cleanly", () => Shape.Box(0.0, 0.0, 0.0).Dispose());
        Check.Throws<OcctException>(
            "a negative radius fails cleanly", () => Shape.Sphere(-1.0).Dispose());
        Check.Throws<OcctException>(
            "an impossible fillet fails cleanly",
            () =>
            {
                using Shape small = Shape.Box(1.0, 1.0, 1.0);
                small.Fillet(10.0).Dispose();
            });

        // Writing into a directory that does not exist must be an ERROR, not a crash.
        //
        // BinTools::Write(shape, const char*) faulted with an access violation there rather
        // than returning false, and an access violation is not a C++ exception -- OCCT_GUARD
        // cannot catch it, so the process dies and the managed side sees a dead runtime
        // instead of an OcctException. The shim now opens the stream itself so a bad path is
        // an ordinary IO failure. Found by a test whose own fixture label contained a slash.
        Check.Throws<OcctException>(
            "writing to a missing directory fails cleanly, not fatally",
            () =>
            {
                using Shape box = Shape.Box(10.0, 10.0, 10.0);
                box.SaveBinBrep(
                    Path.Combine(Path.GetTempPath(), "no-such-dir-8f2a", "part.bbrep"));
            });

        Check.Throws<OcctException>(
            "a missing file fails cleanly",
            () => Shape.LoadStep(Path.Combine(Path.GetTempPath(), "no-such-file-9f3a.step")).Dispose());

        Check.Throws<ArgumentException>(
            "an empty path is rejected in managed code", () => Shape.LoadStep(string.Empty));
        Check.Throws<ArgumentNullException>(
            "a null argument is rejected in managed code",
            () =>
            {
                using Shape box = Shape.Box(1.0, 1.0, 1.0);
                box.Union(null!).Dispose();
            });

        try
        {
            Shape.Sphere(-1.0).Dispose();
        }
        catch (OcctException e)
        {
            Check.That("the exception carries a message", !string.IsNullOrWhiteSpace(e.Message), e.Message);
            Check.That(
                "and OCCT's own diagnostic, not just ours",
                !string.IsNullOrWhiteSpace(e.NativeMessage),
                e.NativeMessage);
            Check.That(
                "and the operation that failed",
                e.Operation.Length > 0,
                e.Operation);
            Check.That(
                "classified as a kernel-side failure",
                e.Kind is OcctErrorKind.KernelFailure
                    or OcctErrorKind.InvalidArgument
                    or OcctErrorKind.NotDone,
                e.Kind.ToString());
        }

        Occt.ReleaseThreadState();
        Check.That("thread state can be released", true);

        // The library must still work after that: releasing the diagnostic buffer is not a
        // shutdown.
        using Shape after = Shape.Box(2.0, 2.0, 2.0);
        Check.NearRel("still usable afterwards", after.Measure().Volume, 8.0, 1e-9);
    }

    /// <summary>
    /// Pulls the <c>"name"</c> values out of one top-level glTF array.
    /// </summary>
    /// <remarks>
    /// Deliberately a string scan rather than a JSON parse. The point is to read the file as
    /// a foreign consumer would, and pulling in a parser to check four names would make the
    /// test depend on a schema the exporter does not control.
    /// </remarks>
    private static string[] NamesInSection(string json, string section)
    {
        int at = json.IndexOf($"\"{section}\"", StringComparison.Ordinal);
        if (at < 0)
        {
            return [];
        }

        // Bounded by the next top-level key, so "nodes" does not read into "meshes".
        int end = json.Length;
        foreach (string other in new[] { "\"meshes\"", "\"nodes\"", "\"accessors\"", "\"materials\"", "\"scenes\"" })
        {
            int next = json.IndexOf(other, at + section.Length + 2, StringComparison.Ordinal);
            if (next > 0 && next < end)
            {
                end = next;
            }
        }

        var found = new List<string>();
        int cursor = at;

        while (true)
        {
            int key = json.IndexOf("\"name\"", cursor, StringComparison.Ordinal);
            if (key < 0 || key >= end)
            {
                break;
            }

            int open = json.IndexOf('"', json.IndexOf(':', key) + 1);
            int close = json.IndexOf('"', open + 1);

            if (open < 0 || close < 0)
            {
                break;
            }

            found.Add(json[(open + 1)..close]);
            cursor = close + 1;
        }

        return [.. found];
    }

    // ----------------------------------------------------------------- fixtures

    /// <summary>
    /// A Ø70 × 8 flange with six Ø4.3 holes on a Ø50 circle. The canonical fixture: it
    /// exercises bore classification, diameter filtering, pattern fitting and exchange all
    /// at once, and the answers are all closed-form.
    /// </summary>
    private static Shape BoltedFlange()
    {
        Shape flange = Shape.Cylinder(35.0, 8.0);

        try
        {
            for (int i = 0; i < 6; i++)
            {
                double angle = i * Pi / 3.0;
                Shape next = Punch(
                    flange,
                    25.0 * Math.Cos(angle),
                    25.0 * Math.Sin(angle),
                    radius: 2.15,
                    spanZ: 12.0);

                flange.Dispose();
                flange = next;
            }
        }
        catch
        {
            flange.Dispose();
            throw;
        }

        return flange;
    }

    /// <summary>
    /// Cuts a through bore. The tool is deliberately longer than the plate and starts
    /// below it: coincident planar faces are the classic way to make a boolean produce a
    /// valid-looking result with a sliver face in it.
    /// </summary>
    private static Shape Punch(Shape plate, double x, double y, double radius, double spanZ)
    {
        using Shape tool = Shape.Cylinder(radius, spanZ);
        using Shape moved = tool.Translated(new Point3d(x, y, -1.0));
        return plate.Subtract(moved);
    }
}
