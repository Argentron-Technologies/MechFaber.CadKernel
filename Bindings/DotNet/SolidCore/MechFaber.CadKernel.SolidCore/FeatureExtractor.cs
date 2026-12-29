namespace MechFaber.CadKernel.SolidCore;

/// <summary>
/// Turns a raw bore list into holes, bosses and fitted bolt patterns.
/// </summary>
/// <remarks>
/// <para>
/// This runs in managed code on purpose. The expensive half of feature detection is the
/// per-face cylindrical walk, which is native (see <see cref="Shape.GetBores"/>). What is
/// left operates on a few dozen deduplicated bores, so it costs nothing — and every rule
/// below is a tunable heuristic with a named tolerance derived from a specific wrong answer
/// on real geometry. Keeping them here means they can be corrected and tested without a
/// native rebuild.
/// </para>
/// <para>
/// The rules are applied in a fixed order and that order matters: clustering before
/// fitting, and rejection before emission.
/// </para>
/// <para>
/// Ported from MechFaber.CadKernel.OCCT with its rules and tolerances unchanged. Only the bore source
/// differs: solidcore reports a whole hole as one face when its wall closes round the axis
/// (<see cref="Bore.IsFull"/>) and as two half walls otherwise; both collapse in the same
/// deduplication step. <see cref="Bore.FaceIndex"/> is the 0-based record index.
/// </para>
/// </remarks>
public static class FeatureExtractor
{
    /// <summary>Extracts features from a shape.</summary>
    /// <param name="shape">The shape to inspect.</param>
    /// <param name="options">
    /// Tolerances and budgets. Defaults to <see cref="FeatureOptions.Default"/>.
    /// </param>
    public static FeatureSet Extract(Shape shape, FeatureOptions? options = null)
    {
        ArgumentNullException.ThrowIfNull(shape);
        FeatureOptions opts = options ?? FeatureOptions.Default;

        (Bore[] bores, int facesScanned) =
            shape.GetBores(opts.MinDiameter, opts.MaxDiameter, opts.FaceBudget);

        return Fit(bores, facesScanned, opts);
    }

    /// <summary>Fits features from an already-collected bore list.</summary>
    /// <param name="bores">Raw bores, typically from <see cref="Shape.GetBores"/>.</param>
    /// <param name="facesScanned">How many faces produced this list.</param>
    /// <param name="options">Tolerances and budgets.</param>
    public static FeatureSet Fit(
        IReadOnlyList<Bore> bores,
        int facesScanned,
        FeatureOptions? options = null)
    {
        ArgumentNullException.ThrowIfNull(bores);
        FeatureOptions opts = options ?? FeatureOptions.Default;

        List<Bore> unique = Deduplicate(bores);

        var features = new List<Feature>();
        var consumed = new HashSet<int>();

        // Patterns first, so a bore claimed by a pattern is not also listed individually.
        foreach (List<int> group in GroupByAxisAndDiameter(unique, opts))
        {
            foreach (List<int> cluster in ClusterAlongAxis(unique, group, opts))
            {
                if (cluster.Count < 3)
                {
                    continue;
                }

                foreach (Feature pattern in FitCircles(unique, cluster, opts, consumed))
                {
                    features.Add(pattern);
                }
            }
        }

        // Then the leftovers, capped.
        int listed = 0;
        int dropped = 0;

        for (int i = 0; i < unique.Count; i++)
        {
            if (consumed.Contains(i))
            {
                continue;
            }

            if (listed >= opts.MaxListed)
            {
                dropped++;
                continue;
            }

            Bore bore = unique[i];
            features.Add(new Feature(
                bore.IsHole ? FeatureKind.Hole : FeatureKind.Boss,
                Count: 1,
                Diameter: bore.Diameter,
                Depth: bore.Height,
                PatternDiameter: 0.0,
                Location: bore.OnAxis,
                Axis: bore.Axis,
                IsThrough: bore.IsThrough));

            listed++;
        }

        return new FeatureSet(features, facesScanned, dropped);
    }

    // ------------------------------------------------------------------ steps

    /// <summary>
    /// A through hole is two cylindrical faces, one per side. Collapse on rounded radius and
    /// on-axis position.
    /// </summary>
    private static List<Bore> Deduplicate(IReadOnlyList<Bore> bores)
    {
        var seen = new HashSet<(double R, double X, double Y, double Z)>();
        var unique = new List<Bore>(bores.Count);

        foreach (Bore bore in bores)
        {
            var key = (
                Math.Round(bore.Radius, 2),
                Math.Round(bore.OnAxis.X, 1),
                Math.Round(bore.OnAxis.Y, 1),
                Math.Round(bore.OnAxis.Z, 1));

            if (seen.Add(key))
            {
                unique.Add(bore);
            }
        }

        return unique;
    }

    /// <summary>Rule 1: same axis and same diameter.</summary>
    private static List<List<int>> GroupByAxisAndDiameter(List<Bore> bores, FeatureOptions opts)
    {
        double cosTolerance = Math.Cos(opts.AxisToleranceDegrees * Math.PI / 180.0);
        var groups = new List<List<int>>();

        for (int i = 0; i < bores.Count; i++)
        {
            if (!bores[i].IsHole)
            {
                continue;
            }

            List<int>? target = null;

            foreach (List<int> group in groups)
            {
                Bore head = bores[group[0]];

                if (Math.Abs(head.Diameter - bores[i].Diameter) > opts.DiameterToleranceMm)
                {
                    continue;
                }

                // Canonicalised with Abs so an axis and its reverse match: the two faces of
                // a through hole can report opposite directions.
                if (Math.Abs(head.Axis.Dot(bores[i].Axis)) >= cosTolerance)
                {
                    target = group;
                    break;
                }
            }

            if (target is null)
            {
                groups.Add([i]);
            }
            else
            {
                target.Add(i);
            }
        }

        return groups;
    }

    /// <summary>
    /// Rule 2: cluster along the shared axis <em>before</em> fitting. Without this, a module
    /// with a six-hole ring at each end fits as a single twelve-hole circle spanning the
    /// shaft.
    /// </summary>
    private static List<List<int>> ClusterAlongAxis(
        List<Bore> bores,
        List<int> group,
        FeatureOptions opts)
    {
        if (group.Count == 0)
        {
            return [];
        }

        Vector3d axis = bores[group[0]].Axis;

        List<int> ordered = [.. group.OrderBy(i => Project(bores[i].OnAxis, axis))];

        var clusters = new List<List<int>>();
        var current = new List<int> { ordered[0] };
        double previous = Project(bores[ordered[0]].OnAxis, axis);

        for (int k = 1; k < ordered.Count; k++)
        {
            double position = Project(bores[ordered[k]].OnAxis, axis);

            if (position - previous > opts.AxialClusterGapMm)
            {
                clusters.Add(current);
                current = [];
            }

            current.Add(ordered[k]);
            previous = position;
        }

        clusters.Add(current);
        return clusters;
    }

    /// <summary>Rules 3–6: reject, split, or emit.</summary>
    private static List<Feature> FitCircles(
        List<Bore> bores,
        List<int> cluster,
        FeatureOptions opts,
        HashSet<int> consumed)
    {
        var results = new List<Feature>();

        if (cluster.Count < 3)
        {
            return results;
        }

        // Centre of the candidate ring, as the centroid of the bore positions.
        //
        // LIMITATION: this equals the true circle centre only for a complete or symmetric
        // ring. A partial arc gives an offset centre and therefore uneven radii, which rule
        // 5 below then splits rather than fitting. Real bolt circles are complete, so this
        // holds in practice -- but a least-squares circle fit would be the correct
        // generalisation if partial patterns ever matter. Asserted as a known property in
        // the self-test.
        double cx = 0.0;
        double cy = 0.0;
        double cz = 0.0;

        foreach (int i in cluster)
        {
            cx += bores[i].OnAxis.X;
            cy += bores[i].OnAxis.Y;
            cz += bores[i].OnAxis.Z;
        }

        var centre = new Point3d(cx / cluster.Count, cy / cluster.Count, cz / cluster.Count);

        double[] radii = [.. cluster.Select(i => centre.DistanceTo(bores[i].OnAxis))];
        double meanRadius = radii.Average();
        double holeDiameter = bores[cluster[0]].Diameter;

        // Rule 3: a circle smaller than its own bolts is not a circle. A real gearmotor
        // produced "Ø1.30 circle with Ø1.40 bolts".
        if (meanRadius <= holeDiameter / 2.0)
        {
            return results;
        }

        // Rule 5: a radius deviating from the mean means two concentric rings share this
        // plane. Split by radius and refit each.
        bool scattered = radii.Any(r => Math.Abs(r - meanRadius) >= opts.CircleToleranceMm);

        if (scattered)
        {
            var byRadius = cluster
                .Select((index, position) => (Index: index, Radius: radii[position]))
                .GroupBy(entry => Math.Round(entry.Radius / opts.CircleToleranceMm))
                .Where(g => g.Count() >= 3)
                .ToList();

            // Only recurse if splitting actually separated things; otherwise a scattered set
            // would loop forever on itself.
            if (byRadius.Count > 1 || (byRadius.Count == 1 && byRadius[0].Count() < cluster.Count))
            {
                foreach (var subset in byRadius)
                {
                    results.AddRange(
                        FitCircles(bores, [.. subset.Select(e => e.Index)], opts, consumed));
                }
            }

            return results;
        }

        // Rules 4 and 6: emit.
        FeatureKind kind = cluster.Count > opts.MaxBoltCircleHoles
            ? FeatureKind.HoleRing
            : FeatureKind.BoltCircle;

        foreach (int i in cluster)
        {
            consumed.Add(i);
        }

        results.Add(new Feature(
            kind,
            Count: cluster.Count,
            Diameter: holeDiameter,
            Depth: 0.0,
            PatternDiameter: meanRadius * 2.0,
            Location: centre,
            Axis: bores[cluster[0]].Axis,
            IsThrough: bores[cluster[0]].IsThrough));

        return results;
    }

    private static double Project(Point3d point, Vector3d axis) =>
        (point.X * axis.X) + (point.Y * axis.Y) + (point.Z * axis.Z);
}
