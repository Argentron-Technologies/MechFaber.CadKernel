namespace MechFaber.CadKernel.OCCT.Smoke;

/// <summary>
/// The pattern-fitting and fastener-pairing rules, exercised over hand-built bore lists.
/// </summary>
/// <remarks>
/// <para>
/// These need no kernel at all, which is the point of keeping the rules in managed code:
/// every one is a tunable heuristic derived from a specific wrong answer on real geometry,
/// and each case below can be stated as six numbers instead of first modelling a solid that
/// exhibits it. Reproducing "Ø1.30 circle with Ø1.40 bolts" from a real gearmotor takes one
/// line here and a CAD session otherwise.
/// </para>
/// <para>
/// They also run in microseconds, so a tolerance can be changed and re-checked in the time
/// a native rebuild would spend on one translation unit.
/// </para>
/// </remarks>
internal static class SelfTestPatterns
{
    private static readonly Vector3d Up = new(0.0, 0.0, 1.0);

    internal static void Run()
    {
        Deduplication();
        AxialClustering();
        RejectCircleSmallerThanItsBolts();
        ConcentricRings();
        HoleRingThreshold();
        ListingCap();
        PartialArcLimitation();
        BoltLines();
    }

    // ------------------------------------------------------------------ dedup

    private static void Deduplication()
    {
        Check.Section("patterns: deduplication");

        // A through hole can present as two cylindrical faces, one per side. Both describe
        // the same physical hole, and counting them twice doubles every hole tally and
        // corrupts every pattern fit downstream.
        var bores = new List<Bore>
        {
            Hole(1, radius: 2.15, at: new Point3d(0.0, 0.0, 4.0)),
            Hole(2, radius: 2.15, at: new Point3d(0.0, 0.0, 4.0)),
        };

        FeatureSet set = FeatureExtractor.Fit(bores, facesScanned: 2);

        Check.Equal("two faces of one hole collapse to one", set.Features.Count, 1);
        Check.Equal("and it is a hole", set.Features[0].Kind, FeatureKind.Hole);
        Check.NearRel("with the right diameter", set.Features[0].Diameter, 4.3, 1e-12);

        // Distinct holes must survive. Rounding to 0.1 mm on position could collapse them.
        var distinct = new List<Bore>
        {
            Hole(1, radius: 2.15, at: new Point3d(0.0, 0.0, 4.0)),
            Hole(2, radius: 2.15, at: new Point3d(9.0, 0.0, 4.0)),
        };

        Check.Equal(
            "two distinct holes stay distinct",
            FeatureExtractor.Fit(distinct, 2).Features.Count,
            2);
    }

    // -------------------------------------------------------- axial clustering

    private static void AxialClustering()
    {
        Check.Section("patterns: axial clustering");

        // Rule 2. A module with a six-hole ring at EACH END shares one axis and one
        // diameter, so without clustering along that axis it fits as a single twelve-hole
        // circle spanning the whole shaft -- a pattern that does not exist, at a diameter
        // no drawing shows.
        var bores = new List<Bore>();
        bores.AddRange(Ring(count: 6, patternRadius: 25.0, z: 0.0, radius: 2.15, firstIndex: 1));
        bores.AddRange(Ring(count: 6, patternRadius: 25.0, z: 40.0, radius: 2.15, firstIndex: 7));

        FeatureSet set = FeatureExtractor.Fit(bores, facesScanned: 12);

        Feature[] circles = set.Features.Where(f => f.Kind == FeatureKind.BoltCircle).ToArray();

        Check.Equal("two rings on one axis fit as two circles", circles.Length, 2);
        Check.That("each carries six holes", circles.All(c => c.Count == 6));
        Check.That(
            "at the right pattern diameter",
            circles.All(c => Math.Abs(c.PatternDiameter - 50.0) < 1e-9));
        Check.That(
            "and at the right positions",
            circles.Select(c => Math.Round(c.Location.Z, 6)).OrderBy(z => z).SequenceEqual([0.0, 40.0]));

        Check.Equal("no holes left over", set.Features.Count, 2);

        // The gap tolerance is what separates them. Rings 1 mm apart are one cluster: two
        // patterns that close together are a chamfer or a counterbore, not two flanges.
        var close = new List<Bore>();
        close.AddRange(Ring(6, 25.0, z: 0.0, radius: 2.15, firstIndex: 1));
        close.AddRange(Ring(6, 25.0, z: 1.0, radius: 2.15, firstIndex: 7));

        Check.Equal(
            "rings 1 mm apart stay one cluster",
            FeatureExtractor.Fit(close, 12).Features.Count(f => f.Kind == FeatureKind.BoltCircle),
            1);
    }

    // ------------------------------------------------------------------ rule 3

    private static void RejectCircleSmallerThanItsBolts()
    {
        Check.Section("patterns: circle smaller than its bolts");

        // A real gearmotor produced "Ø1.30 circle with Ø1.40 bolts" -- geometrically
        // impossible, and it reached a datasheet. Three holes that happen to share an axis
        // and a diameter are not a bolt circle just because a circle can be drawn through
        // them.
        var bores = new List<Bore>
        {
            Hole(1, radius: 0.7, at: new Point3d(0.65, 0.0, 0.0)),
            Hole(2, radius: 0.7, at: new Point3d(-0.325, 0.563, 0.0)),
            Hole(3, radius: 0.7, at: new Point3d(-0.325, -0.563, 0.0)),
        };

        FeatureSet set = FeatureExtractor.Fit(bores, facesScanned: 3);

        Check.Equal(
            "no bolt circle is emitted",
            set.Features.Count(f => f.Kind == FeatureKind.BoltCircle),
            0);

        // Rejected as a PATTERN, still reported as holes. Silently dropping them would
        // lose three real features.
        Check.Equal(
            "the holes are still reported individually",
            set.Features.Count(f => f.Kind == FeatureKind.Hole),
            3);

        // The same three holes on a circle comfortably larger than they are must fit.
        FeatureSet valid = FeatureExtractor.Fit(
            [.. Ring(3, patternRadius: 25.0, z: 0.0, radius: 0.7, firstIndex: 1)],
            facesScanned: 3);

        Check.Equal(
            "a large enough circle does fit",
            valid.Features.Count(f => f.Kind == FeatureKind.BoltCircle),
            1);
    }

    // ------------------------------------------------------------------ rule 5

    private static void ConcentricRings()
    {
        Check.Section("patterns: concentric rings");

        // One plane can carry two circles: a Ø50 bolt pattern inside a Ø80 mounting
        // pattern. Fitting the union gives a mean radius belonging to neither and a
        // "pattern" whose holes sit nowhere near it.
        var bores = new List<Bore>();
        bores.AddRange(Ring(6, patternRadius: 25.0, z: 0.0, radius: 2.15, firstIndex: 1));
        bores.AddRange(Ring(6, patternRadius: 40.0, z: 0.0, radius: 2.15, firstIndex: 7));

        FeatureSet set = FeatureExtractor.Fit(bores, facesScanned: 12);

        Feature[] circles = set.Features
            .Where(f => f.Kind == FeatureKind.BoltCircle)
            .OrderBy(f => f.PatternDiameter)
            .ToArray();

        Check.Equal("split by radius into two circles", circles.Length, 2);

        if (circles.Length == 2)
        {
            Check.NearRel("inner pattern diameter", circles[0].PatternDiameter, 50.0, 1e-9);
            Check.NearRel("outer pattern diameter", circles[1].PatternDiameter, 80.0, 1e-9);
            Check.Equal("inner holes", circles[0].Count, 6);
            Check.Equal("outer holes", circles[1].Count, 6);
        }

        Check.Equal("nothing left over", set.Features.Count, 2);
    }

    // ------------------------------------------------------------------ rule 6

    private static void HoleRingThreshold()
    {
        Check.Section("patterns: hole ring threshold");

        // No flange carries more than a couple of dozen bolts. One 122-hole ring reported
        // as a bolt circle sent a designer hunting for a 122-bolt flange, so above the
        // threshold it is named for what it is: a perforation.
        FeatureSet many = FeatureExtractor.Fit(
            [.. Ring(30, patternRadius: 60.0, z: 0.0, radius: 1.5, firstIndex: 1)],
            facesScanned: 30);

        Check.Equal(
            "30 holes on one circle is a hole ring",
            many.Features.Count(f => f.Kind == FeatureKind.HoleRing),
            1);
        Check.Equal(
            "and not a bolt circle",
            many.Features.Count(f => f.Kind == FeatureKind.BoltCircle),
            0);
        Check.Equal("with the full count", many.Features[0].Count, 30);

        // At the boundary it is still a flange. 24 is the default limit and the rule is
        // strictly greater-than, so 24 must fit as a bolt circle.
        FeatureSet boundary = FeatureExtractor.Fit(
            [.. Ring(24, patternRadius: 60.0, z: 0.0, radius: 1.5, firstIndex: 1)],
            facesScanned: 24);

        Check.Equal(
            "24 holes is still a bolt circle",
            boundary.Features.Count(f => f.Kind == FeatureKind.BoltCircle),
            1);

        // And the threshold is a tunable, not a constant baked into the native side.
        FeatureSet tightened = FeatureExtractor.Fit(
            [.. Ring(8, patternRadius: 60.0, z: 0.0, radius: 1.5, firstIndex: 1)],
            facesScanned: 8,
            new FeatureOptions { MaxBoltCircleHoles = 6 });

        Check.Equal(
            "lowering the threshold reclassifies",
            tightened.Features.Count(f => f.Kind == FeatureKind.HoleRing),
            1);
    }

    // --------------------------------------------------------------- cap
    private static void ListingCap()
    {
        Check.Section("patterns: listing cap");

        // 50 unrelated holes. Distinct diameters, so none group into a pattern.
        var bores = new List<Bore>();
        for (int i = 0; i < 50; i++)
        {
            bores.Add(Hole(i + 1, radius: 1.0 + (i * 0.05), at: new Point3d(i * 10.0, 0.0, 0.0)));
        }

        FeatureSet set = FeatureExtractor.Fit(bores, facesScanned: 50);

        Check.Equal("listing is capped", set.Features.Count, 40);

        // Truncation is REPORTED, never silent. "40 holes" when there are 50 reads as a
        // complete answer and is the more dangerous failure.
        Check.Equal("the remainder is reported", set.DroppedCount, 10);
        Check.Equal("faces scanned is passed through", set.FacesScanned, 50);

        FeatureSet all = FeatureExtractor.Fit(
            bores, facesScanned: 50, new FeatureOptions { MaxListed = 100 });

        Check.Equal("raising the cap lists them all", all.Features.Count, 50);
        Check.Equal("and drops nothing", all.DroppedCount, 0);
    }

    // ------------------------------------------------------- known limitation

    private static void PartialArcLimitation()
    {
        Check.Section("patterns: partial arc (known limitation)");

        // The centre is taken as the CENTROID of the bore positions, which equals the true
        // circle centre only for a complete or symmetric ring. On a partial arc the centroid
        // is pulled inside the arc, the radii come out uneven, and rule 5 splits the group
        // rather than fitting it -- so a 90-degree arc of four holes reports as four holes.
        //
        // Asserted deliberately. Real bolt circles are complete, so this has never cost
        // anything, but it is a property of the implementation and not an accident: a
        // least-squares circle fit is the correct generalisation if partial patterns ever
        // start mattering, and this check is what will fail when someone adds one.
        var arc = new List<Bore>();
        for (int i = 0; i < 4; i++)
        {
            double angle = i * Math.PI / 6.0;   // 0, 30, 60, 90 degrees
            arc.Add(Hole(
                i + 1,
                radius: 2.15,
                at: new Point3d(25.0 * Math.Cos(angle), 25.0 * Math.Sin(angle), 0.0)));
        }

        FeatureSet set = FeatureExtractor.Fit(arc, facesScanned: 4);

        Check.Equal(
            "a 90-degree arc does not fit as a circle",
            set.Features.Count(f => f.Kind == FeatureKind.BoltCircle),
            0);
        Check.Equal(
            "its holes are reported individually instead",
            set.Features.Count(f => f.Kind == FeatureKind.Hole),
            4);

        // A complete ring of the same four holes fits, which is what makes the above a
        // statement about arcs rather than about counts.
        Check.Equal(
            "the complete ring does fit",
            FeatureExtractor
                .Fit([.. Ring(4, 25.0, 0.0, 2.15, 1)], 4)
                .Features.Count(f => f.Kind == FeatureKind.BoltCircle),
            1);
    }

    // ------------------------------------------------------------- bolt lines

    private static void BoltLines()
    {
        Check.Section("fasteners: bolt lines");

        // Two plates. One pair of holes lines up; the second pair misses by 3 mm.
        var plate = new List<Bore>
        {
            Hole(1, radius: 2.5, at: new Point3d(0.0, 0.0, 0.0)),
            Hole(2, radius: 2.5, at: new Point3d(20.0, 0.0, 0.0)),
        };

        var bracket = new List<Bore>
        {
            Hole(1, radius: 2.6, at: new Point3d(0.0, 0.0, -10.0)),
            Hole(2, radius: 2.5, at: new Point3d(20.0, 3.0, -10.0)),
        };

        IReadOnlyList<BoltLine> lines = FastenerDetector.Pair(plate, bracket);

        Check.Equal("one fastener found", lines.Count, 1);

        if (lines.Count == 1)
        {
            Check.Near("axes are collinear", lines[0].PerpendicularOffset, 0.0, 1e-12);
            Check.NearRel("diameter is the mean of the two", lines[0].Diameter, 5.1, 1e-12);

            // Informational, not a criterion: a bolt line is defined by alignment. Two
            // plates 200 mm apart on the same axis are still one bolt line, because a
            // standoff between them is exactly how that gets built.
            Check.NearRel("axial gap", lines[0].AxialGap, 10.0, 1e-12);
        }

        Check.Equal(
            "a 3 mm miss is not a fastener",
            lines.Count(l => Math.Abs(l.First.OnAxis.X - 20.0) < 1e-9),
            0);

        // A bore in the second part serves at most ONE fastener. Without that, a stack of
        // plates produces a combinatorial explosion of "lines" through one physical hole.
        var crowded = new List<Bore>
        {
            Hole(1, radius: 2.5, at: new Point3d(0.0, 0.0, 0.0)),
            Hole(2, radius: 2.5, at: new Point3d(0.5, 0.0, 2.0)),
            Hole(3, radius: 2.5, at: new Point3d(0.9, 0.0, 4.0)),
        };

        var single = new List<Bore>
        {
            Hole(1, radius: 2.5, at: new Point3d(0.0, 0.0, -10.0)),
        };

        Check.Equal(
            "one target bore serves one fastener",
            FastenerDetector.Pair(crowded, single).Count,
            1);

        // Nearest miss wins, so two candidates side by side pair with the right one rather
        // than whichever came first.
        var offset = new List<Bore>
        {
            Hole(1, radius: 2.5, at: new Point3d(1.0, 0.0, 0.0)),
        };

        var candidates = new List<Bore>
        {
            Hole(1, radius: 2.5, at: new Point3d(0.2, 0.0, -10.0)),   // 0.8 away
            Hole(2, radius: 2.5, at: new Point3d(1.05, 0.0, -10.0)),  // 0.05 away
        };

        IReadOnlyList<BoltLine> nearest = FastenerDetector.Pair(offset, candidates);
        Check.Equal("one match", nearest.Count, 1);

        if (nearest.Count == 1)
        {
            Check.Near("the nearer candidate wins", nearest[0].Second.OnAxis.X, 1.05, 1e-12);
        }

        // Opposite axis sense must still pair: the two faces of a through hole routinely
        // disagree about direction, which is why the dot product is compared as |dot|.
        var flipped = new List<Bore>
        {
            new(1, 2.5, 10.0, new Vector3d(0.0, 0.0, -1.0), new Point3d(0.0, 0.0, -10.0), true, true),
        };

        Check.Equal(
            "a reversed axis still pairs",
            FastenerDetector.Pair(plate, flipped).Count,
            1);

        // Perpendicular axes must not.
        var crossed = new List<Bore>
        {
            new(1, 2.5, 10.0, new Vector3d(1.0, 0.0, 0.0), new Point3d(0.0, 0.0, -10.0), true, true),
        };

        Check.Equal(
            "perpendicular axes do not pair",
            FastenerDetector.Pair(plate, crossed).Count,
            0);

        // A boss is not a fastener hole, however well it lines up.
        var boss = new List<Bore>
        {
            new(1, 2.5, 10.0, Up, new Point3d(0.0, 0.0, -10.0), isHole: false, isThrough: false),
        };

        Check.Equal("a boss does not pair", FastenerDetector.Pair(plate, boss).Count, 0);

        // And a diameter mismatch beyond tolerance does not.
        var wrongSize = new List<Bore>
        {
            Hole(1, radius: 6.0, at: new Point3d(0.0, 0.0, -10.0)),
        };

        Check.Equal(
            "a 7 mm diameter difference does not pair",
            FastenerDetector.Pair(plate, wrongSize).Count,
            0);
    }

    // ----------------------------------------------------------------- helpers

    private static Bore Hole(int index, double radius, Point3d at) =>
        new(index, radius, height: 10.0, Up, at, isHole: true, isThrough: true);

    /// <summary>Builds a complete ring of equal holes about the Z axis.</summary>
    private static IEnumerable<Bore> Ring(
        int count,
        double patternRadius,
        double z,
        double radius,
        int firstIndex)
    {
        for (int i = 0; i < count; i++)
        {
            double angle = 2.0 * Math.PI * i / count;

            yield return Hole(
                firstIndex + i,
                radius,
                new Point3d(
                    patternRadius * Math.Cos(angle),
                    patternRadius * Math.Sin(angle),
                    z));
        }
    }
}
