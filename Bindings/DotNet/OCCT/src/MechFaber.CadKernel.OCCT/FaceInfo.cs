using System.Runtime.InteropServices;

namespace MechFaber.CadKernel.OCCT;

/// <summary>
/// Analytic kind of a face's underlying surface. Matches OCCT's
/// <c>GeomAbs_SurfaceType</c>.
/// </summary>
public enum SurfaceType
{
    /// <summary>A flat plane.</summary>
    Plane = 0,

    /// <summary>A circular cylinder.</summary>
    Cylinder = 1,

    /// <summary>A circular cone.</summary>
    Cone = 2,

    /// <summary>A sphere.</summary>
    Sphere = 3,

    /// <summary>A torus.</summary>
    Torus = 4,

    /// <summary>A Bézier surface.</summary>
    Bezier = 5,

    /// <summary>A B-spline surface.</summary>
    BSpline = 6,

    /// <summary>A surface of revolution.</summary>
    Revolution = 7,

    /// <summary>A surface of linear extrusion.</summary>
    Extrusion = 8,

    /// <summary>An offset of another surface.</summary>
    Offset = 9,

    /// <summary>Anything else.</summary>
    Other = 10,
}

/// <summary>
/// Classification of a single face. Blittable; layout matches <c>occt_face_info</c>, so
/// the whole face map crosses the ABI in one call.
/// </summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct FaceInfo
{
    private readonly int _index;
    private readonly int _surfaceType;
    private readonly double _area;
    private readonly Point3d _centroid;
    private readonly Vector3d _normal;
    private readonly double _uMin;
    private readonly double _uMax;
    private readonly double _vMin;
    private readonly double _vMax;
    private readonly double _radius;
    private readonly double _radiusMinor;
    private readonly Point3d _axisLocation;
    private readonly Vector3d _axisDirection;

    /// <summary>
    /// One-based face index. Shared with <see cref="Shape.GetSubShapes"/> for
    /// <see cref="ShapeType.Face"/> and with <see cref="MeshFaceRange.FaceIndex"/>, so
    /// all three can be joined directly — they walk the same indexed map.
    /// </summary>
    public int Index => _index;

    /// <summary>Analytic kind of the underlying surface.</summary>
    public SurfaceType SurfaceType => (SurfaceType)_surfaceType;

    /// <summary>Surface area of this face, wire-bounded (a hole reduces it).</summary>
    public double Area => _area;

    /// <summary>Centre of area of this face.</summary>
    public Point3d Centroid => _centroid;

    /// <summary>
    /// Outward unit normal sampled at the UV midpoint. Orientation-corrected, so a
    /// reversed face reports its outward normal. For a curved face this is one
    /// representative sample, not a property of the whole face.
    /// </summary>
    public Vector3d Normal => _normal;

    /// <summary>Parameter-space bounds: minimum U.</summary>
    public double UMin => _uMin;

    /// <summary>Parameter-space bounds: maximum U.</summary>
    public double UMax => _uMax;

    /// <summary>Parameter-space bounds: minimum V.</summary>
    public double VMin => _vMin;

    /// <summary>Parameter-space bounds: maximum V.</summary>
    public double VMax => _vMax;

    /// <summary>
    /// Cylinder or sphere radius, cone reference radius, or torus major radius. Zero
    /// for free-form surfaces, where no analytic radius exists.
    /// </summary>
    public double Radius => _radius;

    /// <summary>Torus minor radius, or cone semi-angle in radians. Zero otherwise.</summary>
    public double RadiusMinor => _radiusMinor;

    /// <summary>
    /// A point on the surface's axis, or the plane's position. Meaningful only for
    /// analytic surfaces.
    /// </summary>
    public Point3d AxisLocation => _axisLocation;

    /// <summary>
    /// The surface's axis direction, or plane normal. Meaningful only for analytic
    /// surfaces; <see langword="default"/> for spheres and free-form.
    /// </summary>
    public Vector3d AxisDirection => _axisDirection;

    /// <summary>True when this face has an analytic axis and radius.</summary>
    public bool IsAnalytic => SurfaceType is SurfaceType.Plane
        or SurfaceType.Cylinder
        or SurfaceType.Cone
        or SurfaceType.Sphere
        or SurfaceType.Torus;

    /// <inheritdoc />
    public override string ToString() => IsAnalytic && _radius > 0.0
        ? $"#{_index} {SurfaceType} r={_radius:G4} area={_area:G4}"
        : $"#{_index} {SurfaceType} area={_area:G4}";
}

/// <summary>How the optimal-bounds search decides what to skip.</summary>
public enum BoundsStrategy
{
    /// <summary>
    /// Time a sample of faces, then choose. The right default: whether culling pays depends
    /// on the per-face solver cost, which spans three orders of magnitude — measured 2.8 µs
    /// per face on an analytic part against 4 ms on a NURBS-heavy import, so a face count
    /// alone predicts it badly in both directions.
    /// </summary>
    Auto = 0,

    /// <summary>
    /// Always prove-and-skip. Forces the culling path onto geometry where
    /// <see cref="Auto"/> would decline it — which is how that path stays tested — and
    /// overrides the calibration if it misjudges a real file.
    /// </summary>
    Cull = 1,

    /// <summary>Always solve every face, in parallel. The baseline.</summary>
    Flat = 2,
}

/// <summary>What the fast optimal-bounds search had to do.</summary>
/// <param name="FacesTotal">Faces in the shape.</param>
/// <param name="FacesEvaluated">Faces that needed the exact per-face solver.</param>
/// <param name="FacesAnalytic">
/// Faces whose surface is plane, cylinder, cone, sphere or torus. A census, not a cost —
/// useful for deciding whether closed-form extrema would be worth adding, which after a
/// good cull they generally are not.
/// </param>
/// <param name="ThreadsUsed">Workers the search actually used.</param>
/// <param name="StrategyUsed">
/// What <see cref="BoundsStrategy.Auto"/> resolved to. Worth reading: it says whether the
/// calibration thought this shape's faces were dear enough to be worth culling.
/// </param>
/// <param name="Prefilter">Vertex seed plus the cheap per-face upper bounds.</param>
/// <param name="Exact">The surviving solver calls.</param>
public readonly record struct BoundsSearch(
    int FacesTotal,
    int FacesEvaluated,
    int FacesAnalytic,
    int ThreadsUsed,
    BoundsStrategy StrategyUsed,
    TimeSpan Prefilter,
    TimeSpan Exact)
{
    /// <summary>
    /// Fraction of faces proved unable to affect the box, in [0, 1]. This is the whole
    /// speedup: on a machined part it should be close to 1.
    /// </summary>
    public double CullRate =>
        FacesTotal == 0 ? 0.0 : 1.0 - ((double)FacesEvaluated / FacesTotal);

    /// <inheritdoc />
    public override string ToString() =>
        $"{FacesEvaluated}/{FacesTotal} faces solved ({CullRate:P1} culled) on {ThreadsUsed} threads";
}

/// <summary>Wireframe properties of a shape.</summary>
/// <param name="TotalEdgeLength">Sum of the lengths of every distinct edge.</param>
/// <param name="Centroid">Centre of the wireframe, weighted by edge length.</param>
/// <remarks>
/// A separate type from <see cref="MassProperties"/> on purpose. OCCT reuses one
/// accumulator (<c>GProp_GProps</c>) for length, area and volume, so its <c>Mass()</c>
/// means a different physical quantity depending on which function filled it. Giving
/// each flavour its own managed type makes that impossible to mix up.
/// </remarks>
public readonly record struct LinearProperties(double TotalEdgeLength, Point3d Centroid);

/// <summary>The result of a minimum-distance query between two shapes.</summary>
/// <param name="Distance">
/// Minimum separation. Zero means the shapes touch <em>or</em> interpenetrate — OCCT's
/// solver cannot distinguish those, so a genuine clearance check needs a boolean
/// intersection as well.
/// </param>
/// <param name="PointOnFirst">The closest point on the first shape.</param>
/// <param name="PointOnSecond">The closest point on the second shape.</param>
public readonly record struct DistanceResult(
    double Distance,
    Point3d PointOnFirst,
    Point3d PointOnSecond)
{
    /// <summary>True when the shapes are in contact or overlapping.</summary>
    public bool IsTouching => Distance <= 0.0;
}

/// <summary>
/// An edge whose face count is not two — a topology defect. Blittable; matches
/// <c>occt_topo_defect</c>.
/// </summary>
/// <remarks>
/// <see cref="Shape.IsValid"/> answers "is this well-formed" with a single bool, which
/// on a 274-face import sends someone hunting. This says <em>where</em>. An edge owned
/// by one face is an open boundary; by three or more, non-manifold. Both render
/// perfectly, mesh wrongly, and cannot be printed.
/// </remarks>
[StructLayout(LayoutKind.Sequential)]
public readonly struct TopologyDefect
{
    private readonly int _edgeIndex;
    private readonly int _faceCount;
    private readonly Point3d _at;

    /// <summary>
    /// One-based edge index, joining to <see cref="EdgeInfo.Index"/> so the defect can
    /// be related to its curve type and length.
    /// </summary>
    public int EdgeIndex => _edgeIndex;

    /// <summary>How many faces own this edge. Never two — that case is not a defect.</summary>
    public int FaceCount => _faceCount;

    /// <summary>Midpoint of the offending edge, by arc length.</summary>
    public Point3d At => _at;

    /// <summary>True when exactly one face owns the edge: an open boundary.</summary>
    public bool IsOpenBoundary => _faceCount == 1;

    /// <summary>True when three or more faces own the edge: non-manifold.</summary>
    public bool IsNonManifold => _faceCount >= 3;

    /// <inheritdoc />
    public override string ToString() =>
        $"{(IsOpenBoundary ? "open" : "nonmanifold")} edge #{_edgeIndex} ({_faceCount} faces) at {_at}";
}

/// <summary>The outcome of a topology check.</summary>
/// <param name="Defects">
/// Located defects, capped at the requested limit. Empty when the shape is manifold and
/// closed.
/// </param>
/// <param name="OpenEdgeCount">Total open boundary edges, regardless of the cap.</param>
/// <param name="NonManifoldEdgeCount">Total non-manifold edges, regardless of the cap.</param>
public readonly record struct TopologyReport(
    IReadOnlyList<TopologyDefect> Defects,
    int OpenEdgeCount,
    int NonManifoldEdgeCount)
{
    /// <summary>True when no edge has an unexpected face count.</summary>
    public bool IsClean => OpenEdgeCount == 0 && NonManifoldEdgeCount == 0;
}
