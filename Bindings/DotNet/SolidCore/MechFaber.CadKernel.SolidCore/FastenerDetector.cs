namespace MechFaber.CadKernel.SolidCore;

/// <summary>
/// A bore in one part lined up with a bore in another — a fastener passing through both.
/// </summary>
/// <param name="First">The bore in the first part.</param>
/// <param name="Second">The bore in the second part.</param>
/// <param name="Diameter">Mean of the two bore diameters.</param>
/// <param name="Axis">Axis of the first bore.</param>
/// <param name="PerpendicularOffset">
/// How far the two axes miss each other, measured perpendicular to the axis. Zero means
/// perfectly collinear.
/// </param>
/// <param name="AxialGap">
/// Separation along the shared axis, between the two on-axis points. Informational: a bolt
/// line is defined by alignment, not by proximity.
/// </param>
public readonly record struct BoltLine(
    Bore First,
    Bore Second,
    double Diameter,
    Vector3d Axis,
    double PerpendicularOffset,
    double AxialGap);

/// <summary>Finds fasteners spanning two parts.</summary>
/// <remarks>
/// Managed, like <see cref="FeatureExtractor"/>, and for the same reason: the expensive half
/// is the per-face cylindrical walk, which is native. What remains is three tolerance
/// comparisons over a few dozen bores, and those tolerances are empirical values that want
/// changing without a native rebuild.
/// </remarks>
public static class FastenerDetector
{
    /// <summary>Finds bolt lines between two parts.</summary>
    /// <param name="first">The first part.</param>
    /// <param name="second">The second part.</param>
    /// <param name="options">Tolerances. Defaults to <see cref="FeatureOptions.Default"/>.</param>
    public static IReadOnlyList<BoltLine> FindBoltLines(
        Shape first,
        Shape second,
        FeatureOptions? options = null)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);

        FeatureOptions opts = options ?? FeatureOptions.Default;

        (Bore[] a, _) = first.GetBores(opts.MinDiameter, opts.MaxDiameter, opts.FaceBudget);
        (Bore[] b, _) = second.GetBores(opts.MinDiameter, opts.MaxDiameter, opts.FaceBudget);

        return Pair(a, b, opts);
    }

    /// <summary>Pairs two already-collected bore lists.</summary>
    /// <param name="first">Bores from the first part.</param>
    /// <param name="second">Bores from the second part.</param>
    /// <param name="options">Tolerances.</param>
    public static IReadOnlyList<BoltLine> Pair(
        IReadOnlyList<Bore> first,
        IReadOnlyList<Bore> second,
        FeatureOptions? options = null)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);

        FeatureOptions opts = options ?? FeatureOptions.Default;

        var lines = new List<BoltLine>();
        var claimed = new HashSet<int>();

        foreach (Bore x in first)
        {
            if (!x.IsHole)
            {
                continue;
            }

            int bestIndex = -1;
            double bestOffset = double.MaxValue;

            for (int j = 0; j < second.Count; j++)
            {
                // One bore in the second part serves at most one fastener, otherwise a stack
                // of plates produces a combinatorial explosion of "lines" through the same
                // physical hole.
                if (claimed.Contains(j))
                {
                    continue;
                }

                Bore y = second[j];
                if (!y.IsHole)
                {
                    continue;
                }

                // Abs, so a bore reported with the opposite axis sense still matches its
                // counterpart. Through holes routinely disagree about direction.
                if (Math.Abs(x.Axis.Dot(y.Axis)) < opts.BoltAxisDotMin)
                {
                    continue;
                }

                if (Math.Abs(x.Diameter - y.Diameter) > opts.BoltDiameterDeltaMm)
                {
                    continue;
                }

                double offset = PerpendicularOffset(x, y);
                if (offset > opts.BoltPerpendicularOffsetMm)
                {
                    continue;
                }

                // Nearest miss wins, so two candidate holes side by side pair with the right
                // one rather than whichever came first.
                if (offset < bestOffset)
                {
                    bestOffset = offset;
                    bestIndex = j;
                }
            }

            if (bestIndex < 0)
            {
                continue;
            }

            Bore match = second[bestIndex];
            claimed.Add(bestIndex);

            lines.Add(new BoltLine(
                x,
                match,
                Diameter: 0.5 * (x.Diameter + match.Diameter),
                Axis: x.Axis,
                PerpendicularOffset: bestOffset,
                AxialGap: Math.Abs(AlongAxis(match.OnAxis, x.Axis) - AlongAxis(x.OnAxis, x.Axis))));
        }

        return lines;
    }

    /// <summary>
    /// Distance between the two bore axes, measured perpendicular to the axis direction.
    /// This is what decides whether a bolt could actually pass through both, independent of
    /// how far apart along the axis they sit.
    /// </summary>
    private static double PerpendicularOffset(Bore a, Bore b)
    {
        var between = new Vector3d(
            b.OnAxis.X - a.OnAxis.X,
            b.OnAxis.Y - a.OnAxis.Y,
            b.OnAxis.Z - a.OnAxis.Z);

        double along = between.Dot(a.Axis);

        // Remove the axial component; whatever remains is the miss distance.
        var perpendicular = new Vector3d(
            between.X - (a.Axis.X * along),
            between.Y - (a.Axis.Y * along),
            between.Z - (a.Axis.Z * along));

        return perpendicular.Length;
    }

    private static double AlongAxis(Point3d point, Vector3d axis) =>
        (point.X * axis.X) + (point.Y * axis.Y) + (point.Z * axis.Z);
}
