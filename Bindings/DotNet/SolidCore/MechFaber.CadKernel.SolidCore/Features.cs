namespace MechFaber.CadKernel.SolidCore;

/// <summary>What kind of feature a <see cref="Feature"/> describes.</summary>
public enum FeatureKind
{
    /// <summary>A single hole.</summary>
    Hole,

    /// <summary>A single boss.</summary>
    Boss,

    /// <summary>Three or more equal holes on a fitted circle.</summary>
    BoltCircle,

    /// <summary>
    /// More than <see cref="FeatureOptions.MaxBoltCircleHoles"/> holes on one circle — a
    /// perforation pattern rather than a bolted flange.
    /// </summary>
    HoleRing,
}

/// <summary>A recognised feature: a single bore, or a fitted pattern of them.</summary>
/// <param name="Kind">What sort of feature this is.</param>
/// <param name="Count">Number of bores. One for a single hole or boss.</param>
/// <param name="Diameter">Bore diameter.</param>
/// <param name="Depth">Bore depth. Zero for patterns.</param>
/// <param name="PatternDiameter">Fitted circle diameter. Zero for single bores.</param>
/// <param name="Location">On-axis position, or the fitted pattern centre.</param>
/// <param name="Axis">Bore axis direction.</param>
/// <param name="IsThrough">Whether the bore passes through the part.</param>
public readonly record struct Feature(
    FeatureKind Kind,
    int Count,
    double Diameter,
    double Depth,
    double PatternDiameter,
    Point3d Location,
    Vector3d Axis,
    bool IsThrough)
{
    /// <inheritdoc />
    public override string ToString() => Kind switch
    {
        FeatureKind.BoltCircle or FeatureKind.HoleRing =>
            $"{Kind} {Count}×Ø{Diameter:G4} on Ø{PatternDiameter:G4}",
        _ => $"{Kind} Ø{Diameter:G4} depth={Depth:G4}",
    };
}

/// <summary>
/// Tolerances and budgets for feature extraction. Defaults come from measured behaviour
/// on real vendor geometry, not from first principles — read the remarks on each before
/// changing it.
/// </summary>
public sealed record FeatureOptions
{
    /// <summary>Smallest bore diameter treated as a fastener hole.</summary>
    public double MinDiameter { get; init; } = 1.4;

    /// <summary>Largest bore diameter treated as a fastener hole.</summary>
    public double MaxDiameter { get; init; } = 14.0;

    /// <summary>Maximum faces examined. Caps the cost of an inspect on a large import.</summary>
    public int FaceBudget { get; init; } = 8000;

    /// <summary>Two axes within this angle are treated as the same axis.</summary>
    public double AxisToleranceDegrees { get; init; } = 1.0;

    /// <summary>Two bores within this diameter difference are the same size.</summary>
    public double DiameterToleranceMm { get; init; } = 0.05;

    /// <summary>
    /// Bores further apart than this along the shared axis belong to different clusters.
    /// Without axial clustering, a module with a six-hole ring at each end fits as one
    /// twelve-hole circle spanning the whole shaft.
    /// </summary>
    public double AxialClusterGapMm { get; init; } = 1.5;

    /// <summary>
    /// A radius deviating from the mean by more than this splits the group and refits —
    /// one plane can carry two concentric rings.
    /// </summary>
    public double CircleToleranceMm { get; init; } = 0.15;

    /// <summary>
    /// Above this count the pattern is reported as a <see cref="FeatureKind.HoleRing"/>.
    /// No flange carries more; one such ring sent a designer hunting for a 122-bolt
    /// flange.
    /// </summary>
    public int MaxBoltCircleHoles { get; init; } = 24;

    /// <summary>
    /// Maximum individual holes and bosses listed. Patterns are always reported in full,
    /// with an explicit count of what was dropped.
    /// </summary>
    public int MaxListed { get; init; } = 40;

    /// <summary>
    /// Minimum <c>|dot(axis_a, axis_b)|</c> for two bores to count as collinear. 0.985 is
    /// about 10 degrees.
    /// </summary>
    public double BoltAxisDotMin { get; init; } = 0.985;

    /// <summary>Largest diameter difference tolerated between paired bores.</summary>
    public double BoltDiameterDeltaMm { get; init; } = 2.2;

    /// <summary>
    /// Largest perpendicular miss between two bore axes still counted as one fastener.
    /// </summary>
    public double BoltPerpendicularOffsetMm { get; init; } = 1.2;

    /// <summary>The defaults.</summary>
    public static FeatureOptions Default { get; } = new();
}

/// <summary>The outcome of feature extraction.</summary>
/// <param name="Features">Recognised features, patterns first.</param>
/// <param name="FacesScanned">How many faces were examined.</param>
/// <param name="DroppedCount">
/// Individual bores omitted because <see cref="FeatureOptions.MaxListed"/> was reached.
/// Reported explicitly rather than silently truncated.
/// </param>
public readonly record struct FeatureSet(
    IReadOnlyList<Feature> Features,
    int FacesScanned,
    int DroppedCount);
