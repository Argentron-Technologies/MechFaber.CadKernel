using System.Runtime.InteropServices;
using MechFaber.CadKernel.SolidCore.Interop;

namespace MechFaber.CadKernel.SolidCore;

// The assembly interference scene (scene.rs). Result structs are blittable with the sizes scene.rs
// asserts and keep MechFaber.CadKernel.OCCT's layouts and public members; face indices are 0-based.

/// <summary>One part in a <see cref="Scene"/>. Blittable; <c>ScScenePart</c>, 64 bytes.</summary>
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

    /// <summary>True when the part reused a live BVH (the same mesh, here or in another live
    /// scene, or an instance) instead of building one.</summary>
    public bool SharesGeometry => _sharesGeometry != 0;

    /// <summary>The <em>padded</em> broad-phase bounds at the current pose. Not a reported dimension.</summary>
    public BoundingBox PaddedBounds => _bounds;

    /// <inheritdoc />
    public override string ToString() => $"part #{_index}: {_faceCount} faces, {_triangleCount} triangles";
}

/// <summary>Two parts whose tessellations overlap. Blittable; <c>ScInterference</c>, 48 bytes.</summary>
/// <remarks>Approximate by nature: triangle against triangle, as good as the tessellation.</remarks>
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

    /// <summary>A representative overlapping face of the first part: a <strong>0-based</strong>
    /// record index joining <see cref="FaceInfo.Index"/> on that part's shape (MechFaber.CadKernel.OCCT: 1-based).</summary>
    public int FirstFace => _firstFace;

    /// <summary>The face of the second part that <see cref="FirstFace"/> overlaps (0-based), from the same triangle pair.</summary>
    public int SecondFace => _secondFace;

    /// <summary>Faces of the first part with at least one overlapping triangle.</summary>
    public int FirstFacesHit => _firstFacesHit;

    /// <summary>Faces of the second part with at least one overlapping triangle.</summary>
    public int SecondFacesHit => _secondFacesHit;

    /// <summary>A point in the overlap, world coordinates at the current pose.</summary>
    public Point3d At => _at;

    /// <inheritdoc />
    public override string ToString() => $"{_firstPart} x {_secondPart}: {_firstFacesHit}/{_secondFacesHit} faces at {_at}";
}

/// <summary>The gap between two parts. Blittable; <c>ScClearance</c>, 64 bytes.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct Clearance
{
    private readonly int _firstPart;
    private readonly int _secondPart;
    private readonly double _distance;
    private readonly Point3d _onFirst;
    private readonly Point3d _onSecond;

    /// <summary>Index of the first part (the moving part, for the moving/stationary query).</summary>
    public int FirstPart => _firstPart;

    /// <summary>Index of the second part.</summary>
    public int SecondPart => _secondPart;

    /// <summary>Minimum separation of the tessellations; zero when they touch or overlap.</summary>
    public double Distance => _distance;

    /// <summary>The closest point on the first part.</summary>
    public Point3d OnFirst => _onFirst;

    /// <summary>The closest point on the second part.</summary>
    public Point3d OnSecond => _onSecond;

    /// <inheritdoc />
    public override string ToString() => $"{_firstPart} x {_secondPart}: {_distance:G4}";
}

/// <summary>
/// Approximate shared volume of two parts (scanline integration of the two meshes), with the box
/// of the overlapping region. Blittable; <c>ScOverlapVolume</c>, 80 bytes.
/// </summary>
/// <remarks>For an exact figure use <see cref="Shape.Intersect(Shape)"/> and
/// <see cref="Shape.GetVolume"/>; this answers "seated or swallowed" without a boolean.</remarks>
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

    /// <summary>Approximate shared volume; zero when the parts do not overlap.</summary>
    public double Volume => _volume;

    /// <summary>Box of the overlapping region; default when <see cref="Volume"/> is zero.</summary>
    public BoundingBox Bounds => _bounds;

    /// <summary>Which axis was integrated exactly: 0 = X, 1 = Y, 2 = Z.</summary>
    public int IntegratedAxis => _axis;

    /// <summary>Grid resolution on the two sampled axes.</summary>
    public int Resolution => _resolution;

    /// <summary>Area of one sampling cell.</summary>
    public double CellArea => _cellArea;

    /// <summary>Scanlines integrated.</summary>
    public int Rays => _rays;

    /// <summary>Scanlines abandoned on a parity failure. A large fraction means a mesh is not
    /// watertight and <see cref="Volume"/> is an underestimate.</summary>
    /// <remarks>On the kernel's meshes this is 0: they are watertight across face boundaries, and a
    /// scanline through a shared triangle edge counts as one crossing, not two.</remarks>
    public int RaysSkipped => _raysSkipped;

    /// <summary>Fraction of scanlines abandoned, in [0, 1].</summary>
    public double SkippedFraction => _rays + _raysSkipped == 0 ? 0.0 : (double)_raysSkipped / (_rays + _raysSkipped);

    /// <summary>True when fewer than 5 % of scanlines were skipped.</summary>
    public bool IsReliable => SkippedFraction < 0.05;

    /// <inheritdoc />
    public override string ToString() => $"{_volume:G6} mm3 (grid {_resolution}, {SkippedFraction:P1} skipped)";
}

/// <summary>
/// The outcome of a continuous clearance check (conservative advancement). Blittable;
/// <c>ScSweepResult</c>, 128 bytes. The true minimum lies in
/// [<see cref="MinDistanceLowerBound"/>, <see cref="MinDistance"/>]; exact to the tessellation.
/// </summary>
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

    /// <summary>Smallest distance evaluated; an upper bound on the true minimum.</summary>
    public double MinDistance => _minDistance;

    /// <summary>Certified lower bound on the true minimum over the range walked.</summary>
    public double MinDistanceLowerBound => _minLowerBound;

    /// <summary>Sweep parameter at <see cref="MinDistance"/> (radians or model units, from the start pose).</summary>
    public double MinAt => _minAt;

    /// <summary>Witness on the moving part at <see cref="MinAt"/>, world.</summary>
    public Point3d OnMoving => _onMoving;

    /// <summary>Witness on the stationary part at <see cref="MinAt"/>.</summary>
    public Point3d OnStationary => _onStationary;

    /// <summary>The moving part at the minimum; -1 when nothing was measured.</summary>
    public int MovingPart => _movingPart;

    /// <summary>The stationary part at the minimum; -1 when nothing was measured.</summary>
    public int StationaryPart => _stationaryPart;

    /// <summary>True when some pose was a collision.</summary>
    public bool Hit => _hit != 0;

    /// <summary>The first collision's parameter, or null (NaN natively) when there was none.</summary>
    public double? FirstHitAt => _hit != 0 && !double.IsNaN(_firstHitAt) ? _firstHitAt : null;

    /// <summary>The first pose within the threshold of any kind, or null.</summary>
    public double? FirstTouchAt => double.IsNaN(_firstTouchAt) ? null : _firstTouchAt;

    /// <summary>Strides lengthened to the minimum step (no no-miss guarantee inside them).</summary>
    public int FlooredSteps => _flooredSteps;

    /// <summary>Poses within the threshold the contact volume classed as contact.</summary>
    public int ContactPoses => _contactPoses;

    /// <summary>Poses evaluated.</summary>
    public int Steps => _steps;

    /// <summary>True when the step budget ran out before the end of the range.</summary>
    public bool Truncated => _truncated != 0;

    /// <summary>Pair traversals across all poses.</summary>
    public int PairsTested => _pairsTested;

    /// <summary>Native time spent.</summary>
    public TimeSpan Elapsed => TimeSpan.FromMilliseconds(_elapsedMs);

    /// <inheritdoc />
    public override string ToString() =>
        $"min {_minDistance:G6} (>= {_minLowerBound:G6}) at {_minAt:G6}, " +
        $"{(Hit ? $"hit at {_firstHitAt:G6}" : "no hit")}, {_steps} steps";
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

/// <summary>The first closing contact of a translation. Blittable; <c>ScCastResult</c>, 88 bytes.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct CastResult
{
    private readonly double _travel;
    private readonly Point3d _at;
    private readonly Vector3d _normal;
    private readonly double _elapsedMs;
    private readonly int _hit;
    private readonly int _movingPart;
    private readonly int _stationaryPart;
    private readonly int _feature;
    private readonly int _pairsTested;
    private readonly int _reserved;

    /// <summary>Travel before first contact; the maximum travel when nothing is struck. Zero with
    /// <see cref="Hit"/> means blocked at the start.</summary>
    public double Travel => _travel;

    /// <summary>True when a contact was found within the maximum travel.</summary>
    public bool Hit => _hit != 0;

    /// <summary>The contact point, world, on the stationary part.</summary>
    public Point3d ContactPoint => _at;

    /// <summary>Unit contact normal, against the travel.</summary>
    public Vector3d Normal => _normal;

    /// <summary>The moving part that made contact; -1 when none.</summary>
    public int MovingPart => _movingPart;

    /// <summary>The stationary part struck; -1 when none.</summary>
    public int StationaryPart => _stationaryPart;

    /// <summary>Which features met.</summary>
    public ContactFeature Feature => (ContactFeature)_feature;

    /// <summary>Pair traversals the query opened.</summary>
    public int PairsTested => _pairsTested;

    /// <summary>Native time spent.</summary>
    public TimeSpan Elapsed => TimeSpan.FromMilliseconds(_elapsedMs);

    /// <inheritdoc />
    public override string ToString() => Hit ? $"contact after {_travel:G6} ({Feature}) at {_at}" : $"clear for {_travel:G6}";
}

/// <summary>What a scene query did.</summary>
/// <param name="Parts">Parts in the scene.</param>
/// <param name="Triangles">Triangles across the scene.</param>
/// <param name="PairsTotal">Pairs considered.</param>
/// <param name="PairsRejected">Pairs discarded by the box broad phase.</param>
/// <param name="PairsTested">Pairs that reached the narrow phase.</param>
/// <param name="ResultsFound">Total results, even where <c>maxResults</c> truncated the list.</param>
/// <param name="BroadPhase">Time in the broad phase.</param>
/// <param name="NarrowPhase">Time in the narrow phase.</param>
public readonly record struct SceneStats(
    int Parts, int Triangles, int PairsTotal, int PairsRejected, int PairsTested, int ResultsFound, TimeSpan BroadPhase, TimeSpan NarrowPhase)
{
    /// <summary>Fraction of pairs the broad phase removed, in [0, 1].</summary>
    public double RejectionRate => PairsTotal == 0 ? 0.0 : (double)PairsRejected / PairsTotal;

    /// <inheritdoc />
    public override string ToString() =>
        $"{Parts} parts, {Triangles} tris: {PairsTested}/{PairsTotal} pairs tested ({RejectionRate:P0} rejected)";
}

/// <summary>Owns one native <c>ScScene*</c> (<c>sc_scene_destroy</c>).</summary>
internal sealed class SceneHandle : SafeHandle
{
    internal SceneHandle()
        : base(nint.Zero, ownsHandle: true)
    {
    }

    public override bool IsInvalid => handle == nint.Zero;

    internal static SceneHandle Adopt(nint pointer)
    {
        var wrapper = new SceneHandle();
        wrapper.SetHandle(pointer);
        return wrapper;
    }

    protected override bool ReleaseHandle()
    {
        NativeMethods.SceneDestroy(handle);
        return true;
    }
}

/// <summary>
/// An assembly of parts, each meshed once into its own BVH, queried pairwise for interference,
/// clearance, swept clearance and directional contact (<c>solidcore-scene</c>). The counterpart of
/// MechFaber.CadKernel.OCCT's <c>Scene</c> with the same members.
/// </summary>
/// <remarks>
/// <para>
/// Parts are meshed by the kernel exactly as <see cref="Shape.Tessellate(MeshingOptions?)"/> meshes
/// them (the same chord tolerance from <see cref="MeshingOptions"/>), so face indices in results are
/// the shape's 0-based record indices. Built BVHs are shared: the same mesh added again (in this or
/// any live scene) reuses its BVH, and the same <see cref="Shape"/> added again to this scene with
/// the same options becomes an instance of its first part (<see cref="AddInstance"/>).
/// </para>
/// <para>
/// Unlike MechFaber.CadKernel.OCCT's, a scene may be used from several threads: native calls on one scene
/// are serialised. A pose is a rigid transform applied during traversal (O(1) to set).
/// </para>
/// </remarks>
public sealed unsafe class Scene : IDisposable
{
    private readonly SceneHandle _handle;
    private readonly Dictionary<(Shape Shape, double Chord), int> _firstPartOf = new(new ShapeChordComparer());
    private int _disposed;

    private Scene(SceneHandle handle) => _handle = handle;

    /// <summary>Creates an empty scene.</summary>
    public static Scene Create()
    {
        nint p;
        Native.Check(NativeMethods.SceneCreate(&p), nameof(Create));
        return new Scene(SceneHandle.Adopt(p));
    }

    /// <summary>Parts added so far.</summary>
    public int Count
    {
        get
        {
            using var l = Lease();
            uint n;
            Native.Check(NativeMethods.SceneCount(l.Pointer, &n), nameof(Count));
            return (int)n;
        }
    }

    /// <summary>
    /// Adds a part (<c>sc_scene_add_body</c>). The scene keeps its own mesh, so the caller may dispose
    /// the shape afterwards. Adding the same shape again with the same options adds an instance of
    /// its first part instead of meshing it again.
    /// </summary>
    /// <param name="shape">The part.</param>
    /// <param name="options">Tessellation; null reuses the tolerance the shape was last meshed at
    /// (<see cref="Shape.Mesh"/> or <see cref="Shape.Tessellate(MeshingOptions?)"/>, as MechFaber.CadKernel.OCCT's
    /// null reused the cached triangulation), else <see cref="MeshingOptions.Default"/>.</param>
    /// <param name="padding">Broad-phase box inflation per side; null for the chord tolerance, the
    /// right default (a mesh's box is the inscribed hull).</param>
    /// <returns>The new part's index.</returns>
    public int Add(Shape shape, MeshingOptions? options = null, double? padding = null)
    {
        ArgumentNullException.ThrowIfNull(shape);
        double chord = options is null && shape.MeshedChord is double meshed
            ? meshed
            : (options ?? MeshingOptions.Default).ChordFor(shape.GetBoundingBox());
        int source;
        lock (_firstPartOf)
        {
            if (!_firstPartOf.TryGetValue((shape, chord), out source))
            {
                source = -1;
            }
        }

        if (source >= 0)
        {
            return AddInstance(source, Point3d.Origin, default, 0.0, default, padding);
        }

        using var l = Lease();
        using var s = new LeaseSet([shape], nameof(shape));
        uint index;
        Native.Check(NativeMethods.SceneAddBody(l.Pointer, s.Pointers[0], chord, padding ?? -1.0, &index), nameof(Add));
        lock (_firstPartOf)
        {
            _firstPartOf.TryAdd((shape, chord), (int)index);
        }

        return (int)index;
    }

    /// <summary>Adds several parts with the same options.</summary>
    /// <param name="shapes">The parts.</param>
    /// <param name="options">Tessellation; null for the default.</param>
    /// <param name="padding">Broad-phase padding; null for the chord tolerance.</param>
    public void AddRange(IEnumerable<Shape> shapes, MeshingOptions? options = null, double? padding = null)
    {
        ArgumentNullException.ThrowIfNull(shapes);
        foreach (Shape shape in shapes)
        {
            Add(shape, options, padding);
        }
    }

    /// <summary>
    /// Adds another instance of part <paramref name="source"/>'s mesh, sharing its BVH, with its rest
    /// pose moved by a rotation about an axis and then a translation (<c>sc_scene_add_instance</c>).
    /// </summary>
    /// <param name="source">The part whose mesh to share.</param>
    /// <param name="origin">A point on the rotation axis.</param>
    /// <param name="axis">Axis direction; may be zero when <paramref name="radians"/> is 0.</param>
    /// <param name="radians">Rotation angle.</param>
    /// <param name="translation">Applied after the rotation.</param>
    /// <param name="padding">Broad-phase padding; null takes the source's.</param>
    /// <returns>The new part's index.</returns>
    public int AddInstance(int source, Point3d origin, Vector3d axis, double radians, Vector3d translation = default, double? padding = null)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(source);
        using var l = Lease();
        uint index;
        Native.Check(
            NativeMethods.SceneAddInstance(l.Pointer, (uint)source, (double*)&origin, (double*)&axis, radians, (double*)&translation, padding ?? -1.0, &index),
            nameof(AddInstance));
        return (int)index;
    }

    /// <summary>Adds a part from a raw triangle mesh (<c>sc_scene_add_mesh</c>).</summary>
    /// <param name="positions">Vertices.</param>
    /// <param name="triangles">Three indices per triangle, counter-clockwise from outside.</param>
    /// <param name="triangleFaces">The 0-based face of each triangle, or empty for all 0.</param>
    /// <param name="padding">Padding; null for 0.1 % of the part's largest extent.</param>
    public int AddMesh(ReadOnlySpan<Point3d> positions, ReadOnlySpan<int> triangles, ReadOnlySpan<int> triangleFaces = default, double? padding = null)
    {
        if (triangles.Length % 3 != 0)
        {
            throw new ArgumentException("Triangles need three indices each.", nameof(triangles));
        }

        if (!triangleFaces.IsEmpty && triangleFaces.Length != triangles.Length / 3)
        {
            throw new ArgumentException("One face per triangle is required.", nameof(triangleFaces));
        }

        using var l = Lease();
        uint index;
        fixed (Point3d* p = positions)
        fixed (int* t = triangles)
        fixed (int* f = triangleFaces)
        {
            Native.Check(
                NativeMethods.SceneAddMesh(
                    l.Pointer, (double*)p, (nuint)positions.Length, (uint*)t, (nuint)(triangles.Length / 3),
                    triangleFaces.IsEmpty ? null : (uint*)f, padding ?? -1.0, &index),
                nameof(AddMesh));
        }

        return (int)index;
    }

    /// <summary>
    /// Poses one part relative to its geometry as added, <strong>replacing</strong> any previous
    /// placement: a rotation about the axis through <paramref name="origin"/>, then
    /// <paramref name="translation"/>. O(1); boxes refresh on the next query or <see cref="Refit"/>.
    /// </summary>
    /// <param name="part">Zero-based part index.</param>
    /// <param name="origin">A point on the rotation axis.</param>
    /// <param name="axis">Axis direction; may be zero when <paramref name="radians"/> is 0.</param>
    /// <param name="radians">Rotation angle, right-handed.</param>
    /// <param name="translation">Applied after the rotation (a <see cref="Point3d"/>, as in MechFaber.CadKernel.OCCT).</param>
    [System.Runtime.CompilerServices.OverloadResolutionPriority(1)]
    public void SetPlacement(int part, Point3d origin, Vector3d axis, double radians, Point3d translation = default) =>
        SetPlacement(part, origin, axis, radians, translation.ToVector());

    /// <summary>Poses one part; see <see cref="SetPlacement(int, Point3d, Vector3d, double, Point3d)"/>.</summary>
    /// <param name="part">Zero-based part index.</param>
    /// <param name="origin">A point on the rotation axis.</param>
    /// <param name="axis">Axis direction.</param>
    /// <param name="radians">Rotation angle.</param>
    /// <param name="translation">Applied after the rotation.</param>
    public void SetPlacement(int part, Point3d origin, Vector3d axis, double radians, Vector3d translation)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(part);
        using var l = Lease();
        Native.Check(
            NativeMethods.SceneSetPlacement(l.Pointer, (uint)part, (double*)&origin, (double*)&axis, radians, (double*)&translation),
            nameof(SetPlacement));
    }

    /// <summary>Returns one part to the pose it was added in.</summary>
    /// <param name="part">Zero-based part index.</param>
    public void ResetPlacement(int part)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(part);
        using var l = Lease();
        Native.Check(NativeMethods.SceneResetPlacement(l.Pointer, (uint)part), nameof(ResetPlacement));
    }

    /// <summary>Refreshes every posed part's box now; optional, queries refit themselves.</summary>
    /// <returns>How many parts needed it.</returns>
    public int Refit()
    {
        using var l = Lease();
        uint n;
        Native.Check(NativeMethods.SceneRefit(l.Pointer, &n), nameof(Refit));
        return (int)n;
    }

    /// <summary>Describes one part.</summary>
    /// <param name="index">Zero-based part index.</param>
    public ScenePart GetPart(int index)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(index);
        using var l = Lease();
        ScenePart p;
        Native.Check(NativeMethods.ScenePartInfo(l.Pointer, (uint)index, &p), nameof(GetPart));
        return p;
    }

    /// <summary>Every pair whose tessellations overlap (<c>sc_scene_overlaps</c>).</summary>
    /// <param name="tolerance">0 for contact within 1e-7; a positive value also reports near-touching.</param>
    /// <param name="maxResults">Largest number of results returned (the stats count all).</param>
    public (Interference[] Results, SceneStats Stats) FindOverlaps(double tolerance = 0.0, int maxResults = 4096)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(tolerance);
        ArgumentOutOfRangeException.ThrowIfNegative(maxResults);
        using var l = Lease();
        var buffer = new Interference[maxResults];
        SceneStatistics st;
        nuint written;
        fixed (Interference* b = buffer)
        {
            Native.Check(NativeMethods.SceneOverlaps(l.Pointer, tolerance, b, (nuint)maxResults, &written, &st), nameof(FindOverlaps));
        }

        return (buffer[..(int)written], Convert(st));
    }

    /// <summary>The gap of every pair closer than <paramref name="maxDistance"/> (<c>sc_scene_clearances</c>).
    /// The cutoff seeds the traversal, so a small one is fast.</summary>
    /// <param name="maxDistance">The cutoff.</param>
    /// <param name="maxResults">Largest number of results returned.</param>
    public (Clearance[] Results, SceneStats Stats) FindClearances(double maxDistance, int maxResults = 4096)
    {
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(maxDistance);
        ArgumentOutOfRangeException.ThrowIfNegative(maxResults);
        using var l = Lease();
        var buffer = new Clearance[maxResults];
        SceneStatistics st;
        nuint written;
        fixed (Clearance* b = buffer)
        {
            Native.Check(NativeMethods.SceneClearances(l.Pointer, maxDistance, b, (nuint)maxResults, &written, &st), nameof(FindClearances));
        }

        return (buffer[..(int)written], Convert(st));
    }

    /// <summary>
    /// The gap of every (moving, stationary) pair within <paramref name="maxDistance"/>, the moving
    /// part first (<c>sc_scene_clearances_between</c>).
    /// </summary>
    /// <param name="moving">The moving parts; not empty.</param>
    /// <param name="stationary">Checked against; empty means every part not moving. A part in both is moving.</param>
    /// <param name="maxDistance">The cutoff.</param>
    /// <param name="maxResults">Largest number of results returned.</param>
    public (Clearance[] Results, SceneStats Stats) FindClearances(ReadOnlySpan<int> moving, ReadOnlySpan<int> stationary, double maxDistance, int maxResults = 4096)
    {
        RequireMoving(moving);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(maxDistance);
        ArgumentOutOfRangeException.ThrowIfNegative(maxResults);
        uint[] m = Parts(moving, nameof(moving));
        uint[] s = Parts(stationary, nameof(stationary));
        using var l = Lease();
        var buffer = new Clearance[maxResults];
        SceneStatistics st;
        nuint written;
        fixed (uint* mp = m)
        fixed (uint* sp = s)
        fixed (Clearance* b = buffer)
        {
            Native.Check(
                NativeMethods.SceneClearancesBetween(l.Pointer, mp, (nuint)m.Length, sp, (nuint)s.Length, maxDistance, b, (nuint)maxResults, &written, &st),
                nameof(FindClearances));
        }

        return (buffer[..(int)written], Convert(st));
    }

    /// <summary>Approximate shared volume of two parts (<c>sc_scene_overlap_volume</c>).</summary>
    /// <param name="first">First part.</param>
    /// <param name="second">Second part.</param>
    /// <param name="resolution">Grid on the two sampled axes, 4–1024; error roughly 1/resolution.</param>
    public OverlapVolume OverlapVolume(int first, int second, int resolution = 64)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(first);
        ArgumentOutOfRangeException.ThrowIfNegative(second);
        ArgumentOutOfRangeException.ThrowIfLessThan(resolution, 4);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(resolution, 1024);
        using var l = Lease();
        OverlapVolume v;
        Native.Check(NativeMethods.SceneOverlapVolume(l.Pointer, (uint)first, (uint)second, (uint)resolution, &v), nameof(OverlapVolume));
        return v;
    }

    /// <summary>Minimum distance between two parts, skipping the broad phase (<c>sc_scene_distance</c>);
    /// <paramref name="maxDistance"/> when they are further apart than it.</summary>
    /// <param name="first">First part.</param>
    /// <param name="second">Second part (not <paramref name="first"/>).</param>
    /// <param name="maxDistance">Traversal cutoff.</param>
    public DistanceResult DistanceBetween(int first, int second, double maxDistance = 1.0e6)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(first);
        ArgumentOutOfRangeException.ThrowIfNegative(second);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(maxDistance);
        using var l = Lease();
        double d;
        Point3d a;
        Point3d b;
        Native.Check(NativeMethods.SceneDistance(l.Pointer, (uint)first, (uint)second, maxDistance, &d, (double*)&a, (double*)&b), nameof(DistanceBetween));
        // The mesh distance, not a certified bracket: Lower = Upper = Distance, verdict undecided.
        return new DistanceResult(d, a, b) { Lower = d, Upper = d, Verdict = ContactVerdict.Undecided };
    }

    /// <summary>
    /// Continuous clearance check of a rotation of the moving parts about an axis, from
    /// <paramref name="fromRadians"/> to <paramref name="toRadians"/> on top of their placements
    /// (<c>sc_scene_sweep</c>, motion 0). Placements are not modified.
    /// </summary>
    /// <param name="moving">The parts that turn; not empty.</param>
    /// <param name="stationary">Checked against; empty means every other part.</param>
    /// <param name="origin">A point on the axis.</param>
    /// <param name="axis">Axis direction.</param>
    /// <param name="fromRadians">Start angle.</param>
    /// <param name="toRadians">End angle.</param>
    /// <param name="threshold">Required clearance; at or below it is a hit.</param>
    /// <param name="tolerance">How far below the threshold a dip may go unseen.</param>
    /// <param name="maxStep">Largest step in radians; 0 for none.</param>
    /// <param name="maxSteps">Pose budget; 0 for 100,000.</param>
    /// <param name="stopAtFirstHit">Stop at the first hit.</param>
    /// <param name="refineMinimum">Also bracket the minimum to the tolerance.</param>
    /// <param name="minStep">Floor on each stride; 0 for none.</param>
    /// <param name="contactVolume">Shared volume a collision must exceed; 0 for none.</param>
    public SweepResult SweepRotation(
        ReadOnlySpan<int> moving, ReadOnlySpan<int> stationary, Point3d origin, Vector3d axis, double fromRadians, double toRadians, double threshold,
        double tolerance = 0.01, double maxStep = 0.0, int maxSteps = 0, bool stopAtFirstHit = false, bool refineMinimum = false,
        double minStep = 0.0, double contactVolume = 0.0) =>
        Sweep(moving, stationary, new ScSweepParams { Origin = origin, Axis = axis, Start = fromRadians, End = toRadians, Motion = 0 },
            threshold, tolerance, maxStep, maxSteps, stopAtFirstHit, refineMinimum, minStep, contactVolume, nameof(SweepRotation));

    /// <summary>
    /// Continuous clearance check of a translation of the moving parts along
    /// <paramref name="direction"/> from <paramref name="from"/> to <paramref name="to"/>
    /// (<c>sc_scene_sweep</c>, motion 1). Prefer <see cref="CastTranslation"/> for a straight line.
    /// </summary>
    /// <param name="moving">The parts that slide; not empty.</param>
    /// <param name="stationary">Checked against; empty means every other part.</param>
    /// <param name="direction">Direction of travel.</param>
    /// <param name="from">Start offset along the unit direction.</param>
    /// <param name="to">End offset.</param>
    /// <param name="threshold">Required clearance.</param>
    /// <param name="tolerance">How far below the threshold a dip may go unseen.</param>
    /// <param name="maxStep">Largest step; 0 for none.</param>
    /// <param name="maxSteps">Pose budget; 0 for 100,000.</param>
    /// <param name="stopAtFirstHit">Stop at the first hit.</param>
    /// <param name="refineMinimum">Also bracket the minimum.</param>
    /// <param name="minStep">Floor on each stride; 0 for none.</param>
    /// <param name="contactVolume">Shared volume a collision must exceed; 0 for none.</param>
    public SweepResult SweepTranslation(
        ReadOnlySpan<int> moving, ReadOnlySpan<int> stationary, Vector3d direction, double from, double to, double threshold,
        double tolerance = 0.01, double maxStep = 0.0, int maxSteps = 0, bool stopAtFirstHit = false, bool refineMinimum = false,
        double minStep = 0.0, double contactVolume = 0.0) =>
        Sweep(moving, stationary, new ScSweepParams { Axis = direction, Start = from, End = to, Motion = 1 },
            threshold, tolerance, maxStep, maxSteps, stopAtFirstHit, refineMinimum, minStep, contactVolume, nameof(SweepTranslation));

    /// <summary>
    /// Exact travel of the moving parts along <paramref name="direction"/> before their first
    /// <em>closing</em> contact with a stationary part (<c>sc_scene_cast</c>). Surfaces sliding along
    /// the travel never stop it. Placements are not modified.
    /// </summary>
    /// <param name="moving">The parts that move; not empty.</param>
    /// <param name="stationary">Checked against; empty means every other part.</param>
    /// <param name="direction">Direction of travel; not zero.</param>
    /// <param name="maxTravel">How far to look.</param>
    public CastResult CastTranslation(ReadOnlySpan<int> moving, ReadOnlySpan<int> stationary, Vector3d direction, double maxTravel)
    {
        RequireMoving(moving);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(maxTravel);
        uint[] m = Parts(moving, nameof(moving));
        uint[] s = Parts(stationary, nameof(stationary));
        using var l = Lease();
        CastResult r;
        fixed (uint* mp = m)
        fixed (uint* sp = s)
        {
            Native.Check(
                NativeMethods.SceneCast(l.Pointer, mp, (nuint)m.Length, sp, (nuint)s.Length, (double*)&direction, maxTravel, &r),
                nameof(CastTranslation));
        }

        return r;
    }

    /// <inheritdoc />
    public void Dispose()
    {
        if (Interlocked.Exchange(ref _disposed, 1) != 0)
        {
            return;
        }

        _handle.Dispose();
        lock (_firstPartOf)
        {
            _firstPartOf.Clear();
        }
    }

    private SweepResult Sweep(
        ReadOnlySpan<int> moving, ReadOnlySpan<int> stationary, ScSweepParams p, double threshold, double tolerance, double maxStep, int maxSteps,
        bool stopAtFirstHit, bool refineMinimum, double minStep, double contactVolume, string operation)
    {
        RequireMoving(moving);
        ArgumentOutOfRangeException.ThrowIfNegative(threshold);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(tolerance);
        ArgumentOutOfRangeException.ThrowIfNegative(maxStep);
        ArgumentOutOfRangeException.ThrowIfNegative(maxSteps);
        ArgumentOutOfRangeException.ThrowIfNegative(minStep);
        ArgumentOutOfRangeException.ThrowIfNegative(contactVolume);
        p.Threshold = threshold;
        p.Tolerance = tolerance;
        p.MaxStep = maxStep;
        p.MaxSteps = maxSteps;
        p.StopAtFirstHit = stopAtFirstHit ? 1 : 0;
        p.RefineMinimum = refineMinimum ? 1 : 0;
        p.MinStep = minStep;
        p.ContactVolume = contactVolume;
        uint[] m = Parts(moving, nameof(moving));
        uint[] s = Parts(stationary, nameof(stationary));
        using var l = Lease();
        SweepResult r;
        fixed (uint* mp = m)
        fixed (uint* sp = s)
        {
            Native.Check(NativeMethods.SceneSweep(l.Pointer, mp, (nuint)m.Length, sp, (nuint)s.Length, &p, &r), operation);
        }

        return r;
    }

    private static void RequireMoving(ReadOnlySpan<int> moving)
    {
        if (moving.IsEmpty)
        {
            throw new ArgumentException("The moving set must not be empty.", nameof(moving));
        }
    }

    private static uint[] Parts(ReadOnlySpan<int> parts, string name)
    {
        var result = new uint[parts.Length];
        for (int i = 0; i < parts.Length; i++)
        {
            ArgumentOutOfRangeException.ThrowIfNegative(parts[i], name);
            result[i] = (uint)parts[i];
        }

        return result;
    }

    private static SceneStats Convert(SceneStatistics raw) => new(
        raw.Parts, raw.Triangles, raw.PairsTotal, raw.PairsRejected, raw.PairsTested, raw.ResultsFound,
        TimeSpan.FromMilliseconds(raw.BroadMs), TimeSpan.FromMilliseconds(raw.NarrowMs));

    private HandleLease Lease()
    {
        ObjectDisposedException.ThrowIf(Volatile.Read(ref _disposed) != 0, this);
        return new HandleLease(_handle);
    }

    /// <summary>Reference identity of the shape, value equality of the chord.</summary>
    private sealed class ShapeChordComparer : IEqualityComparer<(Shape Shape, double Chord)>
    {
        public bool Equals((Shape Shape, double Chord) x, (Shape Shape, double Chord) y) =>
            ReferenceEquals(x.Shape, y.Shape) && x.Chord.Equals(y.Chord);

        public int GetHashCode((Shape Shape, double Chord) obj) =>
            HashCode.Combine(System.Runtime.CompilerServices.RuntimeHelpers.GetHashCode(obj.Shape), obj.Chord);
    }
}
