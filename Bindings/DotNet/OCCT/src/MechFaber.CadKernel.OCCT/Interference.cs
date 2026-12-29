using System.Runtime.InteropServices;
using MechFaber.CadKernel.OCCT.Interop;

namespace MechFaber.CadKernel.OCCT;

/// <summary>One part in a <see cref="Scene"/>. Blittable; matches <c>occt_scene_part</c>.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct ScenePart
{
    private readonly int _index;
    private readonly int _faceCount;
    private readonly int _triangleCount;
    private readonly int _sharesGeometry;
    private readonly BoundingBox _bounds;

    /// <summary>Zero-based index, in the order parts were added.</summary>
    public int Index => _index;

    /// <summary>Faces in this part.</summary>
    public int FaceCount => _faceCount;

    /// <summary>Triangles in this part's BVH.</summary>
    public int TriangleCount => _triangleCount;

    /// <summary>
    /// True when <see cref="Scene.Add"/> reused the BVH of a part already live in some
    /// scene — the same geometry with the same triangulation — instead of building one.
    /// </summary>
    public bool SharesGeometry => _sharesGeometry != 0;

    /// <summary>
    /// The <em>padded</em> broad-phase bounds — larger than the part by the padding given
    /// to <see cref="Scene.Add"/>. Not a reported dimension; use
    /// <see cref="Shape.GetOptimalBoundingBox"/> for that.
    /// </summary>
    public BoundingBox PaddedBounds => _bounds;

    /// <inheritdoc />
    public override string ToString() =>
        $"part #{_index}: {_faceCount} faces, {_triangleCount} triangles";
}

/// <summary>
/// Two parts whose tessellations overlap. Blittable; matches <c>occt_interference</c>.
/// </summary>
/// <remarks>
/// Approximate by nature — the test is triangle against triangle, so the answer is only
/// as good as the tessellation. A 0.4 mm deflection cannot resolve a 0.05 mm interference.
/// </remarks>
[StructLayout(LayoutKind.Sequential)]
public readonly struct Interference
{
    private readonly int _firstPart;
    private readonly int _secondPart;
    private readonly int _firstFace;
    private readonly int _secondFace;
    private readonly int _firstFacesHit;
    private readonly int _secondFacesHit;
    private readonly Point3d _at;

    /// <summary>Index of the first part.</summary>
    public int FirstPart => _firstPart;

    /// <summary>Index of the second part.</summary>
    public int SecondPart => _secondPart;

    /// <summary>
    /// A representative overlapping face on the first part, joining to
    /// <see cref="FaceInfo.Index"/> on that part's own shape.
    /// </summary>
    public int FirstFace => _firstFace;

    /// <summary>
    /// The face of the second part that <see cref="FirstFace"/> overlaps, joining to
    /// <see cref="FaceInfo.Index"/> on <em>that</em> part's shape.
    /// </summary>
    /// <remarks>
    /// This and <see cref="FirstFace"/> are a matched pair — the same pair
    /// <see cref="At"/> is computed from. They used to be read from two independent
    /// iterations over transposed maps, which gave two faces with no guarantee they had
    /// anything to do with each other.
    /// </remarks>
    public int SecondFace => _secondFace;

    /// <summary>
    /// How many faces of the first part have at least one overlapping triangle. The useful
    /// severity signal: one face touching is a shared mounting surface, fourteen is a part
    /// driven through another.
    /// </summary>
    public int FirstFacesHit => _firstFacesHit;

    /// <summary>How many faces of the second part are involved.</summary>
    public int SecondFacesHit => _secondFacesHit;

    /// <summary>
    /// A point inside the overlap, on the intersection of <see cref="FirstFace"/> and
    /// <see cref="SecondFace"/> — somewhere to look, not a penetration depth. The
    /// tessellation cannot support a depth, so none is reported.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Taken from the triangle pair that named <see cref="FirstFace"/> and
    /// <see cref="SecondFace"/>, at the moment the overlap was found: the crossing point for
    /// a genuine intersection, the middle of the gap for a tolerance-only hit. Either way it
    /// is a point <em>in</em> the region, not merely a point on one of the parts, and it is
    /// in world coordinates at the current pose.
    /// </para>
    /// <para>
    /// Before 8.0.1-alpha.19 this was the centroid of a triangle that took part in the
    /// overlap, which could sit well outside the intersection — and, on a part with fewer
    /// triangles than the other part had faces, was read from an out-of-range array index
    /// and could be arbitrary. If you were treating it as a rough locator, it is now
    /// stronger than that; if you were comparing it against an expected contact point, it
    /// will have changed.
    /// </para>
    /// </remarks>
    public Point3d At => _at;

    /// <inheritdoc />
    public override string ToString() =>
        $"{_firstPart} x {_secondPart}: {_firstFacesHit}/{_secondFacesHit} faces at {_at}";
}

/// <summary>The gap between two parts. Blittable; matches <c>occt_clearance</c>.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct Clearance
{
    private readonly int _firstPart;
    private readonly int _secondPart;
    private readonly double _distance;
    private readonly Point3d _onFirst;
    private readonly Point3d _onSecond;

    /// <summary>Index of the first part.</summary>
    public int FirstPart => _firstPart;

    /// <summary>Index of the second part.</summary>
    public int SecondPart => _secondPart;

    /// <summary>Minimum separation. Zero means the tessellations touch or overlap.</summary>
    public double Distance => _distance;

    /// <summary>The closest point on the first part.</summary>
    public Point3d OnFirst => _onFirst;

    /// <summary>The closest point on the second part.</summary>
    public Point3d OnSecond => _onSecond;

    /// <inheritdoc />
    public override string ToString() =>
        $"{_firstPart} x {_secondPart}: {_distance:G4}";
}

/// <summary>
/// Approximate shared volume of two parts, with the box of the overlapping region.
/// Blittable; matches <c>occt_overlap_volume</c>.
/// </summary>
/// <remarks>
/// <para>
/// Deliberately approximate. The exact intersection volume is a boolean, and on a 33-part
/// machine that cost <strong>59,706 ms over 32 calls</strong> — of which 59,700 ms was one
/// pathological pair, against 2.7 s for the entire rest of the pipeline.
/// </para>
/// <para>
/// The question this number answers is "is that a bearing seated in its housing, or a link
/// swallowed by its own actuator" — separating roughly 0.1 % of a part's volume from 8 %.
/// That is an 80× discrimination, and a mesh at any sane deflection resolves it with room
/// to spare. Exactness buys nothing.
/// </para>
/// </remarks>
[StructLayout(LayoutKind.Sequential)]
public readonly struct OverlapVolume
{
    private readonly double _volume;
    private readonly BoundingBox _bounds;
    private readonly int _axis;
    private readonly int _resolution;
    private readonly double _cellArea;
    private readonly int _rays;
    private readonly int _raysSkipped;

    /// <summary>Approximate shared volume. Zero when the parts do not overlap.</summary>
    public double Volume => _volume;

    /// <summary>
    /// Box of the overlapping region, grown by half a grid cell on the two sampled axes so
    /// it cannot be smaller than the overlap it describes. Default when
    /// <see cref="Volume"/> is zero.
    /// </summary>
    public BoundingBox Bounds => _bounds;

    /// <summary>Which axis was integrated exactly: 0 = X, 1 = Y, 2 = Z.</summary>
    public int IntegratedAxis => _axis;

    /// <summary>Grid resolution used on the two sampled axes.</summary>
    public int Resolution => _resolution;

    /// <summary>Area of one sampling cell — the quantisation of the result.</summary>
    public double CellArea => _cellArea;

    /// <summary>Scanlines integrated.</summary>
    public int Rays => _rays;

    /// <summary>
    /// Scanlines abandoned because a mesh was crossed an odd number of times, meaning the
    /// ray grazed an edge and its interval pairing would have been meaningless.
    /// </summary>
    /// <remarks>
    /// A few are normal. A large fraction means the input is not watertight, and
    /// <see cref="Volume"/> is then an <em>underestimate</em> rather than an answer — check
    /// <see cref="SkippedFraction"/> before trusting a small result. This is the difference
    /// between "these parts barely touch" and "I could not tell".
    /// </remarks>
    public int RaysSkipped => _raysSkipped;

    /// <summary>Fraction of scanlines abandoned, in [0, 1].</summary>
    public double SkippedFraction =>
        _rays + _raysSkipped == 0 ? 0.0 : (double)_raysSkipped / (_rays + _raysSkipped);

    /// <summary>
    /// True when enough scanlines succeeded for the volume to mean something. Fewer than
    /// 5 % skipped.
    /// </summary>
    public bool IsReliable => SkippedFraction < 0.05;

    /// <inheritdoc />
    public override string ToString() =>
        $"{_volume:G6} mm3 (grid {_resolution}, {SkippedFraction:P1} skipped)";
}

/// <summary>
/// The outcome of a continuous clearance check. Blittable; matches
/// <c>occt_sweep_result</c>.
/// </summary>
/// <remarks>
/// <para>
/// The walk is conservative advancement, so the numbers carry guarantees rather than
/// depending on a sample spacing: over the range walked, no dip more than the tolerance
/// below the threshold is missed, and the true minimum distance lies in
/// [<see cref="MinDistanceLowerBound"/>, <see cref="MinDistance"/>]. That bracket is at
/// most the tolerance wide when the sweep was asked to refine the minimum; otherwise it
/// certifies only what the threshold needed.
/// </para>
/// <para>
/// Exact to the tessellation, like every <see cref="Scene"/> query. For the pairs a gate
/// flags, confirm with the B-rep: <see cref="Shape.DistanceTo"/> at the reported pose.
/// </para>
/// </remarks>
[StructLayout(LayoutKind.Sequential)]
public readonly struct SweepResult
{
    private readonly double _minDistance;
    private readonly double _minLowerBound;
    private readonly double _minAt;
    private readonly Point3d _onMoving;
    private readonly Point3d _onStationary;
    private readonly double _firstHitAt;
    private readonly double _elapsedMs;
    private readonly double _firstTouchAt;
    private readonly int _movingPart;
    private readonly int _stationaryPart;
    private readonly int _hit;
    private readonly int _steps;
    private readonly int _truncated;
    private readonly int _pairsTested;
    private readonly int _flooredSteps;
    private readonly int _contactPoses;

    /// <summary>
    /// Smallest distance evaluated anywhere in the sweep. An upper bound on the true
    /// minimum.
    /// </summary>
    public double MinDistance => _minDistance;

    /// <summary>
    /// Certified: the true minimum over the range walked is at least this.
    /// </summary>
    public double MinDistanceLowerBound => _minLowerBound;

    /// <summary>
    /// Sweep parameter at <see cref="MinDistance"/> — radians or model units, relative to
    /// the pose the sweep started from.
    /// </summary>
    public double MinAt => _minAt;

    /// <summary>Witness on the moving part at <see cref="MinAt"/>, world coordinates.</summary>
    public Point3d OnMoving => _onMoving;

    /// <summary>Witness on the stationary part at <see cref="MinAt"/>.</summary>
    public Point3d OnStationary => _onStationary;

    /// <summary>The moving part at the minimum; -1 when nothing was measured.</summary>
    public int MovingPart => _movingPart;

    /// <summary>The stationary part at the minimum; -1 when nothing was measured.</summary>
    public int StationaryPart => _stationaryPart;

    /// <summary>
    /// True when some pose was a collision: within the threshold, and — when a contact
    /// volume was given — sharing more than that volume with a stationary part.
    /// </summary>
    public bool Hit => _hit != 0;

    /// <summary>
    /// The first collision's parameter, or null when there was none. Without a contact
    /// volume, first contact is within tolerance ÷ speed before it, where speed is the
    /// moving set's largest radius from the axis for a rotation and 1 for a translation.
    /// With one, it lags first contact by however far the motion must go to build up that
    /// volume.
    /// </summary>
    public double? FirstHitAt => _hit != 0 ? _firstHitAt : null;

    /// <summary>
    /// The first pose within the threshold of any kind — collision or contact — or null.
    /// </summary>
    public double? FirstTouchAt => double.IsNaN(_firstTouchAt) ? null : _firstTouchAt;

    /// <summary>
    /// Strides lengthened to the minimum step. Inside these the no-miss guarantee does
    /// not hold: a collision narrower than the minimum step could lie between two poses.
    /// </summary>
    public int FlooredSteps => _flooredSteps;

    /// <summary>
    /// Poses within the threshold that the contact volume classed as contact rather than
    /// collision — a sliding fit's mesh sliver, typically.
    /// </summary>
    public int ContactPoses => _contactPoses;

    /// <summary>Poses evaluated.</summary>
    public int Steps => _steps;

    /// <summary>
    /// True when the step budget ran out before the end of the range. The guarantees then
    /// cover only the part of the range walked.
    /// </summary>
    public bool Truncated => _truncated != 0;

    /// <summary>Pair traversals across all poses.</summary>
    public int PairsTested => _pairsTested;

    /// <summary>Native time spent.</summary>
    public TimeSpan Elapsed => TimeSpan.FromMilliseconds(_elapsedMs);

    /// <inheritdoc />
    public override string ToString() =>
        $"min {_minDistance:G6} (>= {_minLowerBound:G6}) at {_minAt:G6}, " +
        $"{(_hit != 0 ? $"hit at {_firstHitAt:G6}" : "no hit")}, {_steps} steps";
}

/// <summary>How a directional contact was made.</summary>
public enum ContactFeature
{
    /// <summary>No contact.</summary>
    None = -1,

    /// <summary>A vertex of the moving part struck a face of the stationary part.</summary>
    MovingVertex = 0,

    /// <summary>A face of the moving part struck a vertex of the stationary part.</summary>
    StationaryVertex = 1,

    /// <summary>An edge of each part met crosswise.</summary>
    EdgeOnEdge = 2,
}

/// <summary>
/// The first closing contact of a translation. Blittable; matches <c>occt_cast_result</c>.
/// </summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct CastResult
{
    private readonly double _travel;
    private readonly Point3d _at;
    private readonly Point3d _normal;
    private readonly double _elapsedMs;
    private readonly int _hit;
    private readonly int _movingPart;
    private readonly int _stationaryPart;
    private readonly int _feature;
    private readonly int _pairsTested;
    private readonly int _reserved;

    /// <summary>
    /// How far the moving set travels before first contact; the maximum travel when
    /// nothing is struck. Zero with <see cref="Hit"/> set means blocked at the start.
    /// </summary>
    public double Travel => _travel;

    /// <summary>True when a contact was found within the maximum travel.</summary>
    public bool Hit => _hit != 0;

    /// <summary>The contact point, world coordinates, on the stationary part.</summary>
    public Point3d ContactPoint => _at;

    /// <summary>Unit normal of the contact, pointing against the travel.</summary>
    public Vector3d Normal => new(_normal.X, _normal.Y, _normal.Z);

    /// <summary>The moving part that made contact; -1 when none.</summary>
    public int MovingPart => _movingPart;

    /// <summary>The stationary part that was struck; -1 when none.</summary>
    public int StationaryPart => _stationaryPart;

    /// <summary>Which features met.</summary>
    public ContactFeature Feature => (ContactFeature)_feature;

    /// <summary>Pair traversals the query opened.</summary>
    public int PairsTested => _pairsTested;

    /// <summary>Native time spent.</summary>
    public TimeSpan Elapsed => TimeSpan.FromMilliseconds(_elapsedMs);

    /// <inheritdoc />
    public override string ToString() =>
        _hit != 0 ? $"contact after {_travel:G6} ({Feature}) at {_at}" : $"clear for {_travel:G6}";
}

/// <summary>Blittable mirror of <c>occt_scene_stats</c>.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct SceneStatistics
{
    public int Parts;
    public int Triangles;
    public int PairsTotal;
    public int PairsRejected;
    public int PairsTested;
    public int ResultsFound;
    public double BroadMs;
    public double NarrowMs;
}

/// <summary>What a scene query actually did.</summary>
/// <param name="Parts">Parts in the scene.</param>
/// <param name="Triangles">Triangles across the whole scene.</param>
/// <param name="PairsTotal">Every pair, <c>n(n-1)/2</c>.</param>
/// <param name="PairsRejected">Pairs discarded by the bounding-box broad phase.</param>
/// <param name="PairsTested">Pairs that reached the narrow phase.</param>
/// <param name="ResultsFound">
/// Total results, even where the caller's buffer truncated the returned list.
/// </param>
/// <param name="BroadPhase">Time in the broad phase.</param>
/// <param name="NarrowPhase">Time in the narrow phase.</param>
/// <remarks>
/// Reported because the whole point of the broad phase is that most pairs never reach the
/// narrow phase, and "it was fast" is not verifiable without the counts.
/// </remarks>
public readonly record struct SceneStats(
    int Parts,
    int Triangles,
    int PairsTotal,
    int PairsRejected,
    int PairsTested,
    int ResultsFound,
    TimeSpan BroadPhase,
    TimeSpan NarrowPhase)
{
    /// <summary>Fraction of pairs the broad phase removed, in [0, 1].</summary>
    public double RejectionRate => PairsTotal == 0 ? 0.0 : (double)PairsRejected / PairsTotal;

    /// <inheritdoc />
    public override string ToString() =>
        $"{Parts} parts, {Triangles} tris: {PairsTested}/{PairsTotal} pairs tested " +
        $"({RejectionRate:P0} rejected) in {(BroadPhase + NarrowPhase).TotalMilliseconds:F1} ms";
}

/// <summary>
/// An assembly of parts, each tessellated once and given its own BVH, queried pairwise
/// for interference and clearance.
/// </summary>
/// <remarks>
/// <para>
/// This type exists because the obvious implementation is quadratic in the wrong variable.
/// Both <c>BRepExtrema_ShapeProximity</c> and a per-pair boolean rebuild their operands'
/// triangle sets and BVHs on every call, so a part appearing in 20 candidate pairs is
/// tessellated and BVH-built 20 times. Measured on a 33-part machine: 90 s wall and
/// 1,530 s CPU for 54 booleans plus 22 exact distances.
/// </para>
/// <para>
/// Here each part's BVH is built once, in <see cref="Add"/>, and reused across every pair
/// it takes part in — so construction is linear in the part count. A bounding-box broad
/// phase then removes the pairs that cannot touch before any triangle work happens.
/// </para>
/// <para>
/// The BVH is built at the rest pose and never rebuilt: a pose is a rigid transform the
/// queries apply as they traverse. Built geometry is shared process-wide, so a second
/// scene of the same parts reuses the first scene's BVHs; see
/// <see cref="ScenePart.SharesGeometry"/>.
/// </para>
/// <para>
/// Not thread-safe. Use one scene from one thread at a time. Separate scenes may be used
/// concurrently, including scenes that share geometry — shared geometry is immutable.
/// </para>
/// </remarks>
public sealed unsafe class Scene : IDisposable
{
    private readonly SceneHandle _handle;
    private bool _disposed;

    private Scene(SceneHandle handle) => _handle = handle;

    /// <summary>Creates an empty scene.</summary>
    public static Scene Create()
    {
        NativeMethods.ThrowIfFailed(NativeMethods.SceneCreate(out nint pointer), nameof(Create));
        return new Scene(SceneHandle.Adopt(pointer));
    }

    /// <summary>Parts added so far.</summary>
    public int Count
    {
        get
        {
            using var lease = Lease();
            NativeMethods.ThrowIfFailed(
                NativeMethods.SceneCount(lease.Pointer, out int count), nameof(Count));
            return count;
        }
    }

    /// <summary>
    /// Adds a part, building its BVH unless a live one can be shared. The scene copies
    /// the shape, so the caller may dispose its own handle afterwards.
    /// </summary>
    /// <remarks>
    /// A part whose geometry and triangulation match a part live in any scene reuses that
    /// part's BVH — a second scene of the same parts, or a second located instance of a
    /// part, costs a walk over its faces. Re-meshing the shape replaces its triangulation
    /// and so is never served the old BVH.
    /// </remarks>
    /// <param name="shape">The part to add.</param>
    /// <param name="options">
    /// Tessellation quality. Pass <see langword="null"/> to reuse an existing
    /// triangulation and throw if the shape has none.
    /// </param>
    /// <param name="padding">
    /// Broad-phase box inflation, per side. Leave <see langword="null"/> to use the linear
    /// deflection, which is the correct default: a triangulated bounding box reads the
    /// <em>inscribed</em> mesh hull and can come out under the true envelope, so an
    /// unpadded box can reject a pair that genuinely touches — and a rejected pair is
    /// never looked at again.
    /// </param>
    /// <returns>The new part's index.</returns>
    public int Add(Shape shape, MeshingOptions? options = null, double? padding = null)
    {
        ArgumentNullException.ThrowIfNull(shape);

        using var lease = Lease();
        using HandleLease shapeLease = new(shape.AcquireHandle());

        int index;

        if (options is { } resolved)
        {
            var parameters = new NativeMeshParams
            {
                LinearDeflection = resolved.LinearDeflection,
                AngularDeflection = resolved.AngularDeflection,
                Relative = resolved.Relative ? 1 : 0,
                Parallel = resolved.Parallel ? 1 : 0,
            };

            NativeMethods.ThrowIfFailed(
                NativeMethods.SceneAdd(
                    lease.Pointer, shapeLease.Pointer, &parameters, padding ?? -1.0, out index),
                nameof(Add));
        }
        else
        {
            NativeMethods.ThrowIfFailed(
                NativeMethods.SceneAdd(
                    lease.Pointer, shapeLease.Pointer, null, padding ?? -1.0, out index),
                nameof(Add));
        }

        return index;
    }

    /// <summary>Adds several parts, meshed with the same options.</summary>
    /// <param name="shapes">The parts to add.</param>
    /// <param name="options">Tessellation quality, or null to reuse existing triangulation.</param>
    /// <param name="padding">Broad-phase padding; null uses the linear deflection.</param>
    public void AddRange(
        IEnumerable<Shape> shapes,
        MeshingOptions? options = null,
        double? padding = null)
    {
        ArgumentNullException.ThrowIfNull(shapes);

        foreach (Shape shape in shapes)
        {
            Add(shape, options, padding);
        }
    }

    /// <summary>
    /// Poses one part: rotates it about an axis and optionally translates it.
    /// </summary>
    /// <param name="part">Zero-based part index.</param>
    /// <param name="origin">A point on the rotation axis.</param>
    /// <param name="axis">Axis direction. Ignored when <paramref name="radians"/> is zero.</param>
    /// <param name="radians">Rotation angle, right-handed about the axis.</param>
    /// <param name="translation">Applied after the rotation. Default is none.</param>
    /// <remarks>
    /// <para>
    /// The placement is <strong>relative to the geometry as added</strong> and
    /// <strong>replaces</strong> any previous placement rather than composing with it. A
    /// sweep steps a joint through its range and back to rest, and composing would drift
    /// instead of returning — so <c>SetPlacement(i, o, a, 0)</c> is exactly the rest pose,
    /// however many poses came before it.
    /// </para>
    /// <para>
    /// <strong>Cost: O(1).</strong> The BVH is built once at the rest pose and never
    /// rebuilt; the part stores a rigid transform and every query applies it during
    /// traversal. Before 8.0.1-alpha.22 this rebuilt the moved part's BVH — 2.5 ms per
    /// pose on the assembly gate, and slower still with scenes posed in parallel.
    /// </para>
    /// <para>
    /// The broad-phase box is refreshed lazily, on the next query or <see cref="Refit"/>.
    /// A rotated part's box is conservative — it can only be larger than the part — so a
    /// pose can cost extra traversal but never a missed pair.
    /// </para>
    /// </remarks>
    public void SetPlacement(
        int part,
        Point3d origin,
        Vector3d axis,
        double radians,
        Point3d translation = default)
    {
        using var lease = Lease();

        NativeMethods.ThrowIfFailed(
            NativeMethods.SceneSetPlacement(
                lease.Pointer,
                part,
                origin,
                new Point3d(axis.X, axis.Y, axis.Z),
                radians,
                translation),
            nameof(SetPlacement));
    }

    /// <summary>Returns one part to the pose it was added in.</summary>
    /// <param name="part">Zero-based part index.</param>
    public void ResetPlacement(int part)
    {
        using var lease = Lease();
        NativeMethods.ThrowIfFailed(
            NativeMethods.SceneResetPlacement(lease.Pointer, part), nameof(ResetPlacement));
    }

    /// <summary>
    /// Refreshes every posed part's transform and broad-phase box now, and reports how
    /// many needed it.
    /// </summary>
    /// <returns>Number of parts refreshed. Nothing is rebuilt.</returns>
    /// <remarks>
    /// Optional — the queries refit themselves. On a chain where only the last two links
    /// moved, this returns 2 however many parts the scene holds.
    /// </remarks>
    public int Refit()
    {
        using var lease = Lease();
        NativeMethods.ThrowIfFailed(
            NativeMethods.SceneRefit(lease.Pointer, out int rebuilt), nameof(Refit));
        return rebuilt;
    }

    /// <summary>Describes one part.</summary>
    /// <param name="index">Zero-based part index.</param>
    public ScenePart GetPart(int index)
    {
        using var lease = Lease();
        NativeMethods.ThrowIfFailed(
            NativeMethods.ScenePartInfo(lease.Pointer, index, out ScenePart part), nameof(GetPart));
        return part;
    }

    /// <summary>Finds every pair of parts whose tessellations overlap.</summary>
    /// <param name="tolerance">
    /// Zero tests for exact triangle intersection. A <em>positive</em> value reports
    /// near-touching as overlap, which is usually what a clash report wants: a nominally
    /// flush joint tessellates to triangles a few microns apart, and calling that a clash
    /// is noise.
    /// </param>
    /// <param name="maxResults">Largest number of results to return.</param>
    /// <returns>The overlapping pairs, and what the query did.</returns>
    public (Interference[] Results, SceneStats Stats) FindOverlaps(
        double tolerance = 0.0,
        int maxResults = 4096)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(tolerance);
        ArgumentOutOfRangeException.ThrowIfNegative(maxResults);

        using var lease = Lease();

        var buffer = new Interference[maxResults];
        SceneStatistics statistics = default;
        int written;

        fixed (Interference* slot = buffer)
        {
            NativeMethods.ThrowIfFailed(
                NativeMethods.SceneOverlaps(
                    lease.Pointer, tolerance, slot, maxResults, out written, &statistics),
                nameof(FindOverlaps));
        }

        return (buffer.AsSpan(0, Math.Min(written, maxResults)).ToArray(), Convert(statistics));
    }

    /// <summary>Finds the gap between every pair of parts closer than a cutoff.</summary>
    /// <param name="maxDistance">
    /// The cutoff. <strong>Not a post-filter</strong>: it seeds the BVH traversal's
    /// incumbent distance, so a pair further apart is abandoned high in the tree instead of
    /// being resolved exactly and then discarded. A small cutoff is therefore much faster
    /// than a large one — the opposite of how a filter behaves, which is why this is a
    /// parameter rather than something to do afterwards.
    /// </param>
    /// <param name="maxResults">Largest number of results to return.</param>
    public (Clearance[] Results, SceneStats Stats) FindClearances(
        double maxDistance,
        int maxResults = 4096)
    {
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(maxDistance);
        ArgumentOutOfRangeException.ThrowIfNegative(maxResults);

        using var lease = Lease();

        var buffer = new Clearance[maxResults];
        SceneStatistics statistics = default;
        int written;

        fixed (Clearance* slot = buffer)
        {
            NativeMethods.ThrowIfFailed(
                NativeMethods.SceneClearances(
                    lease.Pointer, maxDistance, slot, maxResults, out written, &statistics),
                nameof(FindClearances));
        }

        return (buffer.AsSpan(0, Math.Min(written, maxResults)).ToArray(), Convert(statistics));
    }

    /// <summary>
    /// Approximate shared volume of two parts, and the box of the overlapping region.
    /// </summary>
    /// <param name="first">Index of the first part.</param>
    /// <param name="second">Index of the second part.</param>
    /// <param name="resolution">
    /// Grid on the two sampled axes, 4–1024. Cost is O(resolution² · log T) and relative
    /// error roughly 1/resolution, so 64 is a good default and 128 is plenty for a reported
    /// figure.
    /// </param>
    /// <remarks>
    /// Call this for the pairs <see cref="FindOverlaps"/> returned: detection tells you
    /// <em>that</em> two parts intersect, and a shared mounting face intersects exactly as
    /// much as a catastrophe does. The volume is what separates them.
    /// </remarks>
    public OverlapVolume OverlapVolume(int first, int second, int resolution = 64)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(resolution, 4);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(resolution, 1024);

        using var lease = Lease();

        NativeMethods.ThrowIfFailed(
            NativeMethods.SceneOverlapVolume(
                lease.Pointer, first, second, resolution, out OverlapVolume result),
            nameof(OverlapVolume));

        return result;
    }

    /// <summary>
    /// Minimum distance between two specific parts, skipping the broad phase.
    /// </summary>
    /// <param name="first">Index of the first part.</param>
    /// <param name="second">Index of the second part.</param>
    /// <param name="maxDistance">
    /// Traversal cutoff. Returns <paramref name="maxDistance"/> when the parts are further
    /// apart than that, rather than the true distance — the traversal stops early on
    /// purpose.
    /// </param>
    public DistanceResult DistanceBetween(int first, int second, double maxDistance = 1.0e6)
    {
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(maxDistance);

        using var lease = Lease();

        NativeMethods.ThrowIfFailed(
            NativeMethods.SceneDistance(
                lease.Pointer, first, second, maxDistance,
                out double distance, out Point3d onFirst, out Point3d onSecond),
            nameof(DistanceBetween));

        return new DistanceResult(distance, onFirst, onSecond);
    }

    /// <summary>
    /// Finds the gap between every moving part and every stationary part closer than a
    /// cutoff, in one native call.
    /// </summary>
    /// <param name="moving">The parts that move. Must not be empty.</param>
    /// <param name="stationary">
    /// The parts they are checked against. Empty means every part not in
    /// <paramref name="moving"/>. A part in both is treated as moving.
    /// </param>
    /// <param name="maxDistance">
    /// The cutoff; seeds the traversal exactly as in <see cref="FindClearances(double, int)"/>.
    /// </param>
    /// <param name="maxResults">Largest number of results to return.</param>
    /// <returns>
    /// One <see cref="Clearance"/> per pair within the cutoff, with the moving part as
    /// <see cref="Clearance.FirstPart"/>; stats count |moving| × |stationary| pairs.
    /// </returns>
    /// <remarks>
    /// Replaces a loop of <see cref="DistanceBetween"/> calls per pose, which crosses the
    /// interop boundary once per pair and skips the broad phase.
    /// </remarks>
    public (Clearance[] Results, SceneStats Stats) FindClearances(
        ReadOnlySpan<int> moving,
        ReadOnlySpan<int> stationary,
        double maxDistance,
        int maxResults = 4096)
    {
        if (moving.IsEmpty)
        {
            throw new ArgumentException("The moving set must not be empty.", nameof(moving));
        }

        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(maxDistance);
        ArgumentOutOfRangeException.ThrowIfNegative(maxResults);

        using var lease = Lease();

        var buffer = new Clearance[maxResults];
        SceneStatistics statistics = default;
        int written;

        fixed (int* movingPointer = moving)
        fixed (int* stationaryPointer = stationary)
        fixed (Clearance* slot = buffer)
        {
            NativeMethods.ThrowIfFailed(
                NativeMethods.SceneClearancesBetween(
                    lease.Pointer,
                    movingPointer,
                    moving.Length,
                    stationaryPointer,
                    stationary.Length,
                    maxDistance,
                    slot,
                    maxResults,
                    out written,
                    &statistics),
                nameof(FindClearances));
        }

        return (buffer.AsSpan(0, Math.Min(written, maxResults)).ToArray(), Convert(statistics));
    }

    /// <summary>
    /// Continuous clearance check of a rotation: the moving parts turn together about an
    /// axis from <paramref name="fromRadians"/> to <paramref name="toRadians"/>, on top of
    /// their current placements, against the stationary parts.
    /// </summary>
    /// <param name="moving">The parts that turn. Must not be empty.</param>
    /// <param name="stationary">Checked against; empty means every other part.</param>
    /// <param name="origin">A point on the axis.</param>
    /// <param name="axis">Axis direction; need not be unit.</param>
    /// <param name="fromRadians">Start angle, relative to the current pose.</param>
    /// <param name="toRadians">End angle; may be below the start to sweep backwards.</param>
    /// <param name="threshold">Required clearance. A distance at or below it is a hit.</param>
    /// <param name="tolerance">
    /// How far below the threshold a dip may go unseen, in model units. Smaller costs more
    /// steps near contact and nothing in free space.
    /// </param>
    /// <param name="maxStep">Largest step in radians; 0 for none.</param>
    /// <param name="maxSteps">Pose budget; 0 for the native default of 100,000.</param>
    /// <param name="stopAtFirstHit">Stop at the first pose within the threshold.</param>
    /// <param name="refineMinimum">
    /// Also bracket the minimum distance to <paramref name="tolerance"/>. Without it the
    /// walk certifies only the threshold, and <see cref="SweepResult.MinDistanceLowerBound"/>
    /// can sit well below <see cref="SweepResult.MinDistance"/>.
    /// </param>
    /// <param name="minStep">
    /// Floor on each stride, in radians; 0 for none. Bounds the walk at range ÷ minStep
    /// poses where a sliding fit would otherwise crawl at tolerance-sized steps, and gives
    /// up the no-miss guarantee inside the floored strides
    /// (<see cref="SweepResult.FlooredSteps"/>).
    /// </param>
    /// <param name="contactVolume">
    /// When positive, a pose within the threshold counts as a collision only if some pair
    /// shares more than this volume; otherwise it is contact
    /// (<see cref="SweepResult.ContactPoses"/>). Set it above a sliding fit's mesh sliver.
    /// </param>
    /// <remarks>
    /// <para>
    /// Conservative advancement, done natively: at each pose the set-to-set distance is
    /// found exactly (to the mesh), and since no point of the moving set travels faster
    /// than its largest radius from the axis, the next pose is as far on as the distance
    /// allows. There is no sample spacing to choose and nothing between samples to miss.
    /// </para>
    /// <para>
    /// With a threshold of zero, a stretch where the parts overlap reads zero throughout
    /// and is crossed at tolerance ÷ radius a step. Stop at the first hit, or use a
    /// positive threshold, when overlap is expected.
    /// </para>
    /// <para>
    /// Placements are not modified. See <see cref="SweepResult"/> for what the numbers
    /// guarantee.
    /// </para>
    /// </remarks>
    public SweepResult SweepRotation(
        ReadOnlySpan<int> moving,
        ReadOnlySpan<int> stationary,
        Point3d origin,
        Vector3d axis,
        double fromRadians,
        double toRadians,
        double threshold,
        double tolerance = 0.01,
        double maxStep = 0.0,
        int maxSteps = 0,
        bool stopAtFirstHit = false,
        bool refineMinimum = false,
        double minStep = 0.0,
        double contactVolume = 0.0)
    {
        var parameters = new NativeSweepParams
        {
            MinStep = minStep,
            ContactVolume = contactVolume,
            Origin = origin,
            Axis = new Point3d(axis.X, axis.Y, axis.Z),
            Start = fromRadians,
            End = toRadians,
            Motion = 0,
        };

        return Sweep(
            moving, stationary, parameters, threshold, tolerance, maxStep, maxSteps, stopAtFirstHit,
            refineMinimum, nameof(SweepRotation));
    }

    /// <summary>
    /// Continuous clearance check of a translation: the moving parts slide together along
    /// <paramref name="direction"/> from <paramref name="from"/> to <paramref name="to"/>
    /// model units, on top of their current placements, against the stationary parts.
    /// </summary>
    /// <param name="moving">The parts that slide. Must not be empty.</param>
    /// <param name="stationary">Checked against; empty means every other part.</param>
    /// <param name="direction">Direction of travel; need not be unit.</param>
    /// <param name="from">Start offset along the unit direction.</param>
    /// <param name="to">End offset; may be below the start.</param>
    /// <param name="threshold">Required clearance. A distance at or below it is a hit.</param>
    /// <param name="tolerance">How far below the threshold a dip may go unseen.</param>
    /// <param name="maxStep">Largest step in model units; 0 for none.</param>
    /// <param name="maxSteps">Pose budget; 0 for the native default of 100,000.</param>
    /// <param name="stopAtFirstHit">Stop at the first pose within the threshold.</param>
    /// <param name="refineMinimum">Also bracket the minimum distance to the tolerance.</param>
    /// <param name="minStep">Floor on each stride, in model units; 0 for none.</param>
    /// <param name="contactVolume">Volume a collision must exceed; 0 for none.</param>
    /// <remarks>
    /// For a straight-line motion prefer <see cref="CastTranslation"/>, which is exact, one
    /// call, and ignores surfaces sliding along the motion.
    /// </remarks>
    public SweepResult SweepTranslation(
        ReadOnlySpan<int> moving,
        ReadOnlySpan<int> stationary,
        Vector3d direction,
        double from,
        double to,
        double threshold,
        double tolerance = 0.01,
        double maxStep = 0.0,
        int maxSteps = 0,
        bool stopAtFirstHit = false,
        bool refineMinimum = false,
        double minStep = 0.0,
        double contactVolume = 0.0)
    {
        var parameters = new NativeSweepParams
        {
            MinStep = minStep,
            ContactVolume = contactVolume,
            Axis = new Point3d(direction.X, direction.Y, direction.Z),
            Start = from,
            End = to,
            Motion = 1,
        };

        return Sweep(
            moving, stationary, parameters, threshold, tolerance, maxStep, maxSteps, stopAtFirstHit,
            refineMinimum, nameof(SweepTranslation));
    }

    /// <inheritdoc />
    public void Dispose()
    {
        if (_disposed)
        {
            return;
        }

        _disposed = true;
        _handle.Dispose();
    }

    private static SceneStats Convert(SceneStatistics raw) => new(
        raw.Parts,
        raw.Triangles,
        raw.PairsTotal,
        raw.PairsRejected,
        raw.PairsTested,
        raw.ResultsFound,
        TimeSpan.FromMilliseconds(raw.BroadMs),
        TimeSpan.FromMilliseconds(raw.NarrowMs));

    /// <summary>
    /// Exact directional distance: how far the moving parts can translate together along
    /// <paramref name="direction"/> before they first touch a stationary part, and where.
    /// </summary>
    /// <param name="moving">The parts that move. Must not be empty.</param>
    /// <param name="stationary">Checked against; empty means every other part.</param>
    /// <param name="direction">Direction of travel; need not be unit.</param>
    /// <param name="maxTravel">How far to look, in model units.</param>
    /// <remarks>
    /// <para>
    /// Exact to the tessellation, with no stepping and no tolerance. Polyhedra under
    /// translation first meet vertex-to-face or edge-to-edge, so this casts every vertex
    /// both ways and solves every edge pair, over the BVHs, earliest-first.
    /// </para>
    /// <para>
    /// Only <em>closing</em> contacts count: a face stops the motion only if it faces into
    /// it. Surfaces running parallel to the travel — a pin in its bore, a slide on its
    /// rail — never stop it, touching or not, so a sliding fit is one call. For the same
    /// reason an overlap that already exists does not stop it either; only the next
    /// closing contact does. Placements are not modified.
    /// </para>
    /// </remarks>
    public CastResult CastTranslation(
        ReadOnlySpan<int> moving,
        ReadOnlySpan<int> stationary,
        Vector3d direction,
        double maxTravel)
    {
        if (moving.IsEmpty)
        {
            throw new ArgumentException("The moving set must not be empty.", nameof(moving));
        }

        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(maxTravel);

        using var lease = Lease();

        CastResult result;

        fixed (int* movingPointer = moving)
        fixed (int* stationaryPointer = stationary)
        {
            NativeMethods.ThrowIfFailed(
                NativeMethods.SceneCast(
                    lease.Pointer,
                    movingPointer,
                    moving.Length,
                    stationaryPointer,
                    stationary.Length,
                    new Point3d(direction.X, direction.Y, direction.Z),
                    maxTravel,
                    out result),
                nameof(CastTranslation));
        }

        return result;
    }

    private SweepResult Sweep(
        ReadOnlySpan<int> moving,
        ReadOnlySpan<int> stationary,
        NativeSweepParams parameters,
        double threshold,
        double tolerance,
        double maxStep,
        int maxSteps,
        bool stopAtFirstHit,
        bool refineMinimum,
        string operation)
    {
        if (moving.IsEmpty)
        {
            throw new ArgumentException("The moving set must not be empty.", nameof(moving));
        }

        ArgumentOutOfRangeException.ThrowIfNegative(threshold);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(tolerance);
        ArgumentOutOfRangeException.ThrowIfNegative(maxStep);
        ArgumentOutOfRangeException.ThrowIfNegative(maxSteps);

        parameters.Threshold = threshold;
        parameters.Tolerance = tolerance;
        parameters.MaxStep = maxStep;
        parameters.MaxSteps = maxSteps;
        parameters.StopAtFirstHit = stopAtFirstHit ? 1 : 0;
        parameters.RefineMinimum = refineMinimum ? 1 : 0;

        using var lease = Lease();

        SweepResult result;

        fixed (int* movingPointer = moving)
        fixed (int* stationaryPointer = stationary)
        {
            NativeMethods.ThrowIfFailed(
                NativeMethods.SceneSweep(
                    lease.Pointer,
                    movingPointer,
                    moving.Length,
                    stationaryPointer,
                    stationary.Length,
                    in parameters,
                    out result),
                operation);
        }

        return result;
    }

    private HandleLease Lease()
    {
        ObjectDisposedException.ThrowIf(_disposed, this);
        return new HandleLease(_handle);
    }
}
