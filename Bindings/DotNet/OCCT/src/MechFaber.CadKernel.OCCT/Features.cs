using System.Runtime.InteropServices;

namespace MechFaber.CadKernel.OCCT;

/// <summary>Analytic kind of an edge's underlying curve. Matches <c>GeomAbs_CurveType</c>.</summary>
public enum CurveType
{
    /// <summary>A straight line.</summary>
    Line = 0,

    /// <summary>A circular arc.</summary>
    Circle = 1,

    /// <summary>An elliptical arc.</summary>
    Ellipse = 2,

    /// <summary>A hyperbolic arc.</summary>
    Hyperbola = 3,

    /// <summary>A parabolic arc.</summary>
    Parabola = 4,

    /// <summary>A Bézier curve.</summary>
    Bezier = 5,

    /// <summary>A B-spline curve.</summary>
    BSpline = 6,

    /// <summary>An offset of another curve.</summary>
    Offset = 7,

    /// <summary>Anything else.</summary>
    Other = 8,
}

/// <summary>One edge, labelled. Blittable; matches <c>occt_edge_info</c>.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct EdgeInfo
{
    private readonly int _index;
    private readonly int _curveType;
    private readonly double _length;

    /// <summary>
    /// One-based edge index. Seam edges appear once, so summing <see cref="Length"/>
    /// across the map gives a correct perimeter.
    /// </summary>
    public int Index => _index;

    /// <summary>Analytic kind of the underlying curve.</summary>
    public CurveType CurveType => (CurveType)_curveType;

    /// <summary>Exact arc length, computed off the curve rather than a tessellation.</summary>
    public double Length => _length;

    /// <inheritdoc />
    public override string ToString() => $"#{_index} {CurveType} len={_length:G4}";
}

/// <summary>
/// The slice of a <see cref="TriangleMesh"/> belonging to one face. Blittable; matches
/// <c>occt_face_range</c>.
/// </summary>
/// <remarks>
/// This is what turns a picked triangle back into a measured feature. It cannot be
/// reconstructed after the fact: tessellating a face on its own discretises its boundary
/// without its neighbours' constraints, so the counts drift from the assembly mesh and
/// reconstructed ranges would be confidently wrong — worse than absent, because a viewer
/// would highlight the wrong feature rather than nothing.
/// </remarks>
[StructLayout(LayoutKind.Sequential)]
public readonly struct MeshFaceRange
{
    private readonly int _faceIndex;
    private readonly int _vertexStart;
    private readonly int _vertexCount;
    private readonly int _triangleStart;
    private readonly int _triangleCount;

    /// <summary>
    /// One-based face index, equal to <see cref="FaceInfo.Index"/> for the same shape.
    /// Both walk the same indexed map, so the two join directly.
    /// </summary>
    public int FaceIndex => _faceIndex;

    /// <summary>First vertex belonging to this face.</summary>
    public int VertexStart => _vertexStart;

    /// <summary>Number of vertices belonging to this face.</summary>
    public int VertexCount => _vertexCount;

    /// <summary>
    /// First <em>triangle</em> belonging to this face. Multiply by 3 to index
    /// <see cref="TriangleMesh.Indices"/>.
    /// </summary>
    public int TriangleStart => _triangleStart;

    /// <summary>Number of triangles belonging to this face.</summary>
    public int TriangleCount => _triangleCount;

    /// <inheritdoc />
    public override string ToString() =>
        $"face #{_faceIndex}: tris [{_triangleStart}..{_triangleStart + _triangleCount})";
}

/// <summary>
/// The slice of a face-edge map belonging to one face. Blittable; matches
/// <c>occt_face_edge_range</c>.
/// </summary>
/// <remarks>
/// Shaped like <see cref="MeshFaceRange"/> on purpose — the same start/count idiom over a
/// flat array — because <see cref="FaceInfo"/> cannot carry a variable-length edge list and
/// a per-face perimeter needs one.
/// </remarks>
[StructLayout(LayoutKind.Sequential)]
public readonly struct FaceEdgeRange
{
    private readonly int _faceIndex;
    private readonly int _edgeStart;
    private readonly int _edgeCount;
    private readonly double _perimeter;

    /// <summary>One-based face index, joining to <see cref="FaceInfo.Index"/>.</summary>
    public int FaceIndex => _faceIndex;

    /// <summary>First entry in the edge array belonging to this face.</summary>
    public int EdgeStart => _edgeStart;

    /// <summary>Number of edges belonging to this face.</summary>
    public int EdgeCount => _edgeCount;

    /// <summary>
    /// Sum of this face's edge lengths, each distinct edge counted once.
    /// </summary>
    public double Perimeter => _perimeter;

    /// <inheritdoc />
    public override string ToString() =>
        $"face #{_faceIndex}: {_edgeCount} edges, perimeter {_perimeter:G6}";
}

/// <summary>Every face's edges, flat, with a range per face.</summary>
/// <param name="Edges">
/// All faces' edges concatenated. <see cref="EdgeInfo.Index"/> is the <em>global</em> edge
/// index, the same one <see cref="Shape.GetEdgeMap"/> reports.
/// </param>
/// <param name="Faces">One range per face, indexing into <paramref name="Edges"/>.</param>
/// <remarks>
/// An edge shared by two faces <strong>appears in both ranges</strong> — that is what a
/// per-face perimeter requires — but carries the same index in each. So summing every
/// range's perimeter double-counts shared edges, deliberately, while a join on
/// <see cref="EdgeInfo.Index"/> still identifies one edge. Use
/// <see cref="Shape.GetLinearProperties"/> for a whole-shape total.
/// </remarks>
public readonly record struct FaceEdgeMap(
    EdgeInfo[] Edges,
    FaceEdgeRange[] Faces)
{
    /// <summary>The edges belonging to one face, as a span over <see cref="Edges"/>.</summary>
    /// <param name="range">A range from <see cref="Faces"/>.</param>
    public ReadOnlySpan<EdgeInfo> EdgesOf(FaceEdgeRange range) =>
        Edges.AsSpan(range.EdgeStart, range.EdgeCount);
}

/// <summary>How a cross-section is computed.</summary>
public enum SectionMethod
{
    /// <summary>
    /// Clip the triangulation with the plane and integrate the resulting polygon.
    /// </summary>
    /// <remarks>
    /// <para>
    /// O(T) per plane with no kernel call, which is what makes a multi-sample sweep
    /// affordable. Requires an existing triangulation.
    /// </para>
    /// <para>
    /// Exact to the <em>tessellation</em>, not to the B-rep. For a prismatic or polygonal
    /// section — a plate, a box tube, an I-beam, an L-section — there is no error at all:
    /// measured 0.000 % against closed form on all of those.
    /// </para>
    /// <para>
    /// On a section through a fillet this reports a modulus roughly 1.6 % <em>above</em>
    /// <see cref="Exact"/>. That is not this method over-reporting: measured against a
    /// converged reference — a plane clip at 0.01 mm deflection, which has nothing left to
    /// be wrong about — this method is within 0.1 % and slightly <em>low</em>, while
    /// <see cref="Exact"/> is the one 1.6 % below truth. See the remarks on
    /// <see cref="Exact"/> for why.
    /// </para>
    /// <para>
    /// At a coarse deflection the modulus does read genuinely high, because the extreme
    /// fibre distance is a single point on a tight arc and loses proportionally more to the
    /// inscribed polygon than the second moment does. Measured: −3.2 % at
    /// <see cref="MeshingOptions.Coarse"/> against Exact, converging by
    /// <see cref="MeshingOptions.Default"/>. Areas and second moments always read low, which
    /// is the safe direction; only the modulus can invert, and only on a coarse mesh.
    /// </para>
    /// </remarks>
    Tessellation,

    /// <summary>
    /// Cut a thin slab out of the solid with a boolean and integrate its volume.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Exact to the B-rep, including curved outlines, and needs no triangulation. Costs one
    /// <c>BRepAlgoAPI_Common</c> per plane — measured at roughly 15 ms each, so a 5-sample
    /// sweep over 33 parts is 165 booleans and 7.1 s.
    /// </para>
    /// <para>
    /// <strong>Conservative where the section varies along the axis.</strong> The slab has a
    /// finite 0.5 mm thickness and the extreme fibre distance is taken from a bounding box
    /// over it, so where the section grows along the axis — which is precisely what a fillet
    /// does — the box picks up the largest cross-section in the slab. <c>c</c> is then too
    /// large and <c>Z = I/c</c> too small: measured 1.6 % below the true planar modulus on a
    /// filleted bar.
    /// </para>
    /// <para>
    /// Biased safe, so it remains a sound choice for a strength gate. But if you want the
    /// modulus of a specific plane rather than a conservative bound,
    /// <see cref="Tessellation"/> at <see cref="MeshingOptions.Default"/> or finer is the
    /// more accurate of the two.
    /// </para>
    /// </remarks>
    Exact,

    /// <summary>
    /// <see cref="Tessellation"/>, falling back to <see cref="Exact"/> for the geometry it
    /// cannot handle.
    /// </summary>
    /// <remarks>
    /// <para>
    /// There is exactly one such case, and it is not a tolerance: a compound whose solids
    /// share space in the cutting plane. Green's theorem gives the area enclosed <em>once</em>
    /// by the boundary, so material inside two bodies' outlines is counted twice — measured
    /// 2.000×, 3.000× and 9.000× on two, three and nine coincident bodies. The clip refuses
    /// that case rather than returning a number, and this option turns the refusal into a
    /// boolean for that shape only.
    /// </para>
    /// <para>
    /// Use this when a batch mixes single-solid and multi-body parts — which a STEP import
    /// generally does. The per-part cost is <see cref="Tessellation"/>'s except for the
    /// bodies that need the boolean, so one awkward part in a batch does not put the whole
    /// batch on the slow path.
    /// </para>
    /// <para>
    /// Preferred over quietly defaulting <see cref="Tessellation"/> to a fallback: which
    /// algorithm produced a number stays a property of what the caller asked for, not of
    /// hidden geometry state.
    /// </para>
    /// </remarks>
    Auto,
}

/// <summary>
/// Section properties at one cutting plane. Blittable; matches
/// <c>occt_section_props_t</c>.
/// </summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct SectionProperties
{
    private readonly double _area;
    private readonly double _i1;
    private readonly double _i2;
    private readonly double _polar;
    private readonly double _c1;
    private readonly double _c2;
    private readonly double _z1;
    private readonly double _z2;

    /// <summary>Cross-sectional area. Correct for hollow sections.</summary>
    public double Area => _area;

    /// <summary>Smaller of the two bending second moments.</summary>
    public double I1 => _i1;

    /// <summary>Larger of the two bending second moments.</summary>
    public double I2 => _i2;

    /// <summary>
    /// Second moment about the section normal. Carries no slab-thickness correction,
    /// because about that axis every point already sits at its true in-plane radius.
    /// </summary>
    public double Polar => _polar;

    /// <summary>Half-depth paired with <see cref="I1"/>.</summary>
    public double C1 => _c1;

    /// <summary>Half-depth paired with <see cref="I2"/>.</summary>
    public double C2 => _c2;

    /// <summary>Section modulus <see cref="I1"/> / <see cref="C1"/>.</summary>
    public double Z1 => _z1;

    /// <summary>Section modulus <see cref="I2"/> / <see cref="C2"/>.</summary>
    public double Z2 => _z2;

    /// <summary>The governing (smaller) section modulus.</summary>
    public double ZMin => Math.Min(_z1, _z2);

    /// <inheritdoc />
    public override string ToString() =>
        $"A={_area:G6} I={_i1:G6}/{_i2:G6} Z={_z1:G6}/{_z2:G6}";
}

/// <summary>One cylindrical face, characterised. Blittable; matches <c>occt_bore</c>.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct Bore
{
    private readonly int _faceIndex;
    private readonly double _radius;
    private readonly double _height;
    private readonly Vector3d _axis;
    private readonly Point3d _onAxis;
    private readonly int _isHole;
    private readonly int _through;

    /// <summary>
    /// Constructs a bore directly. Normally these come from <see cref="Shape.GetBores"/>,
    /// but the pattern-fitting rules in <see cref="FeatureExtractor"/> are pure geometry
    /// over a bore list, and being able to state that list by hand is what makes those
    /// rules testable without first constructing a solid that exhibits the case.
    /// </summary>
    /// <param name="faceIndex">One-based index of the source face.</param>
    /// <param name="radius">Cylinder radius.</param>
    /// <param name="height">Swept height along the axis.</param>
    /// <param name="axis">Unit axis direction.</param>
    /// <param name="onAxis">Wall point projected onto the axis.</param>
    /// <param name="isHole">True for a hole, false for a boss.</param>
    /// <param name="isThrough">True when the bore spans the part.</param>
    public Bore(
        int faceIndex,
        double radius,
        double height,
        Vector3d axis,
        Point3d onAxis,
        bool isHole,
        bool isThrough)
    {
        _faceIndex = faceIndex;
        _radius = radius;
        _height = height;
        _axis = axis;
        _onAxis = onAxis;
        _isHole = isHole ? 1 : 0;
        _through = isThrough ? 1 : 0;
    }

    /// <summary>One-based index of the source face.</summary>
    public int FaceIndex => _faceIndex;

    /// <summary>Cylinder radius.</summary>
    public double Radius => _radius;

    /// <summary>Diameter, for convenience.</summary>
    public double Diameter => _radius * 2.0;

    /// <summary>
    /// Swept height along the axis. Computed as <c>du·dv/2π</c>, which equals
    /// <c>area/(2πr)</c> exactly without any area integration.
    /// </summary>
    public double Height => _height;

    /// <summary>Unit axis direction.</summary>
    public Vector3d Axis => _axis;

    /// <summary>
    /// A wall point <em>projected onto the axis</em>. Without that projection every bore
    /// reads displaced by its own radius and nothing pairs.
    /// </summary>
    public Point3d OnAxis => _onAxis;

    /// <summary>True for a hole (material outside), false for a boss.</summary>
    public bool IsHole => _isHole != 0;

    /// <summary>True when the bore spans the part along its own axis.</summary>
    public bool IsThrough => _through != 0;

    /// <inheritdoc />
    public override string ToString() =>
        $"{(IsHole ? "hole" : "boss")} Ø{Diameter:G4} h={_height:G4}{(IsThrough ? " through" : "")}";
}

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
