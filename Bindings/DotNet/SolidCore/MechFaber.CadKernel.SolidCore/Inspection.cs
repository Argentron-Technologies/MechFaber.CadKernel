using System.Runtime.InteropServices;

namespace MechFaber.CadKernel.SolidCore;

// Inspection result types. Each is blittable with the layout inspect.rs asserts (sizes in the
// summaries), and keeps MechFaber.CadKernel.OCCT's public shape, except that every face and edge index is
// the kernel record's 0-based index (MechFaber.CadKernel.OCCT: 1-based TopTools map indices).

/// <summary>Analytic kind of a face's surface; OCCT's <c>GeomAbs_SurfaceType</c> numbering.</summary>
public enum SurfaceType
{
    /// <summary>A flat plane.</summary>
    Plane = 0,

    /// <summary>A circular cylinder.</summary>
    Cylinder = 1,

    /// <summary>A circular cone.</summary>
    Cone = 2,

    /// <summary>A sphere (also a ball patch lying on one).</summary>
    Sphere = 3,

    /// <summary>A torus.</summary>
    Torus = 4,

    /// <summary>A Bézier surface (not produced by solidcore).</summary>
    Bezier = 5,

    /// <summary>A B-spline surface (also blends and screw sweeps, held as their certified net).</summary>
    BSpline = 6,

    /// <summary>A surface of revolution.</summary>
    Revolution = 7,

    /// <summary>A surface of linear extrusion (not produced by solidcore).</summary>
    Extrusion = 8,

    /// <summary>An offset surface (not produced by solidcore).</summary>
    Offset = 9,

    /// <summary>Anything else.</summary>
    Other = 10,
}

/// <summary>Analytic kind of an edge's curve; OCCT's <c>GeomAbs_CurveType</c> numbering.</summary>
public enum CurveType
{
    /// <summary>A straight line.</summary>
    Line = 0,

    /// <summary>A circular arc.</summary>
    Circle = 1,

    /// <summary>An elliptical arc.</summary>
    Ellipse = 2,

    /// <summary>A hyperbolic arc (not produced).</summary>
    Hyperbola = 3,

    /// <summary>A parabolic arc (not produced).</summary>
    Parabola = 4,

    /// <summary>A Bézier curve (not produced).</summary>
    Bezier = 5,

    /// <summary>A B-spline (also polylines).</summary>
    BSpline = 6,

    /// <summary>An offset curve (not produced).</summary>
    Offset = 7,

    /// <summary>Anything else (a surface-intersection curve).</summary>
    Other = 8,
}

/// <summary>
/// One face, classified (<see cref="Shape.GetFaceMap"/>). Blittable; <c>ScFaceInfo</c>, 160 bytes,
/// OCCT's <c>occt_face_info</c> layout.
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

    /// <summary><strong>0-based</strong> record face index, joining <see cref="MeshFaceRange.FaceIndex"/>,
    /// <see cref="RayHit.FaceIndex"/> and every feature that takes faces (MechFaber.CadKernel.OCCT: 1-based).</summary>
    public int Index => _index;

    /// <summary>Analytic kind of the surface.</summary>
    public SurfaceType SurfaceType => (SurfaceType)_surfaceType;

    /// <summary>Area of the trimmed face.</summary>
    public double Area => _area;

    /// <summary>Centre of area.</summary>
    public Point3d Centroid => _centroid;

    /// <summary>Outward unit normal at an interior point of the trimmed face (OCCT sampled the
    /// parameter rectangle's middle, which can lie in a hole).</summary>
    public Vector3d Normal => _normal;

    /// <summary>Minimum U, in OCCT's conventions for analytic surfaces (a cylinder's angle, a plane's x…).</summary>
    public double UMin => _uMin;

    /// <summary>Maximum U.</summary>
    public double UMax => _uMax;

    /// <summary>Minimum V (a cylinder's height along its axis from <see cref="AxisLocation"/>, a cone's slant distance…).</summary>
    public double VMin => _vMin;

    /// <summary>Maximum V.</summary>
    public double VMax => _vMax;

    /// <summary>Cylinder or sphere radius, the cone's radius at <see cref="AxisLocation"/>, the
    /// torus's major radius; zero for free-form surfaces.</summary>
    public double Radius => _radius;

    /// <summary>Torus minor radius, or cone semi-angle in radians; zero otherwise.</summary>
    public double RadiusMinor => _radiusMinor;

    /// <summary>A point on the axis, or the plane's origin. Analytic surfaces only.</summary>
    public Point3d AxisLocation => _axisLocation;

    /// <summary>The axis direction, or the plane's surface normal (not necessarily outward);
    /// zero for spheres and free-form faces.</summary>
    public Vector3d AxisDirection => _axisDirection;

    /// <summary>True for a plane, cylinder, cone, sphere or torus.</summary>
    public bool IsAnalytic => SurfaceType is SurfaceType.Plane or SurfaceType.Cylinder or SurfaceType.Cone
        or SurfaceType.Sphere or SurfaceType.Torus;

    /// <inheritdoc />
    public override string ToString() => IsAnalytic && _radius > 0.0
        ? $"#{_index} {SurfaceType} r={_radius:G4} area={_area:G4}"
        : $"#{_index} {SurfaceType} area={_area:G4}";
}

/// <summary>One edge, labelled. Blittable; <c>ScEdgeInfo</c>, 16 bytes.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct EdgeInfo
{
    private readonly int _index;
    private readonly int _curveType;
    private readonly double _length;

    /// <summary><strong>0-based</strong> record edge index. Seams appear once in
    /// <see cref="Shape.GetEdgeMap"/>, so summing <see cref="Length"/> gives the total.</summary>
    public int Index => _index;

    /// <summary>Analytic kind of the curve.</summary>
    public CurveType CurveType => (CurveType)_curveType;

    /// <summary>Exact length.</summary>
    public double Length => _length;

    /// <inheritdoc />
    public override string ToString() => $"#{_index} {CurveType} len={_length:G4}";
}

/// <summary>The slice of a <see cref="TriangleMesh"/> one face owns. Blittable; <c>ScFaceRange</c>, 20 bytes.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct MeshFaceRange
{
    private readonly int _faceIndex;
    private readonly int _vertexStart;
    private readonly int _vertexCount;
    private readonly int _triangleStart;
    private readonly int _triangleCount;

    /// <summary><strong>0-based</strong> face index, equal to <see cref="FaceInfo.Index"/>.</summary>
    public int FaceIndex => _faceIndex;

    /// <summary>First vertex of this face.</summary>
    public int VertexStart => _vertexStart;

    /// <summary>Number of vertices of this face.</summary>
    public int VertexCount => _vertexCount;

    /// <summary>First <em>triangle</em> of this face (times 3 indexes <see cref="TriangleMesh.Indices"/>).</summary>
    public int TriangleStart => _triangleStart;

    /// <summary>Number of triangles of this face.</summary>
    public int TriangleCount => _triangleCount;

    /// <inheritdoc />
    public override string ToString() => $"face #{_faceIndex}: tris [{_triangleStart}..{_triangleStart + _triangleCount})";
}

/// <summary>The slice of a face-edge map one face owns. Blittable; <c>ScFaceEdgeRange</c>, 24 bytes.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct FaceEdgeRange
{
    private readonly int _faceIndex;
    private readonly int _edgeStart;
    private readonly int _edgeCount;
    private readonly int _reserved;
    private readonly double _perimeter;

    /// <summary><strong>0-based</strong> face index.</summary>
    public int FaceIndex => _faceIndex;

    /// <summary>First entry of <see cref="FaceEdgeMap.Edges"/> belonging to this face.</summary>
    public int EdgeStart => _edgeStart;

    /// <summary>Number of edges of this face.</summary>
    public int EdgeCount => _edgeCount;

    /// <summary>Sum of this face's edge lengths, each distinct edge once.</summary>
    public double Perimeter => _perimeter;

    /// <inheritdoc />
    public override string ToString() => $"face #{_faceIndex}: {_edgeCount} edges, perimeter {_perimeter:G6}";
}

/// <summary>Every face's edges, flat, with a range per face.</summary>
/// <param name="Edges">All faces' edges concatenated; <see cref="EdgeInfo.Index"/> is the global
/// record edge index, so an edge two faces share appears under both with one index.</param>
/// <param name="Faces">One range per face.</param>
public readonly record struct FaceEdgeMap(EdgeInfo[] Edges, FaceEdgeRange[] Faces)
{
    /// <summary>The edges of one face.</summary>
    /// <param name="range">A range from <see cref="Faces"/>.</param>
    public ReadOnlySpan<EdgeInfo> EdgesOf(FaceEdgeRange range) => Edges.AsSpan(range.EdgeStart, range.EdgeCount);
}

/// <summary>
/// One cylindrical face, characterised (<see cref="Shape.GetBores"/>). Blittable; <c>ScBore</c>,
/// 80 bytes (field order differs from OCCT's <c>occt_bore</c>; the public members are the same,
/// plus <see cref="IsFull"/>).
/// </summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct Bore
{
    private readonly int _faceIndex;
    private readonly int _isHole;
    private readonly int _through;
    private readonly int _full;
    private readonly double _radius;
    private readonly double _height;
    private readonly Vector3d _axis;
    private readonly Point3d _onAxis;

    /// <summary>Constructs a bore directly, to test the pattern rules of <see cref="FeatureExtractor"/>
    /// and <see cref="FastenerDetector"/> on a stated bore list.</summary>
    /// <param name="faceIndex">0-based index of the source face.</param>
    /// <param name="radius">Cylinder radius.</param>
    /// <param name="height">Wall depth along the axis.</param>
    /// <param name="axis">Unit axis direction.</param>
    /// <param name="onAxis">The wall's middle projected onto the axis.</param>
    /// <param name="isHole">True for a hole, false for a boss.</param>
    /// <param name="isThrough">True when the bore spans the part.</param>
    /// <param name="isFull">True when the wall closes round its axis.</param>
    public Bore(int faceIndex, double radius, double height, Vector3d axis, Point3d onAxis, bool isHole, bool isThrough, bool isFull = true)
    {
        _faceIndex = faceIndex;
        _isHole = isHole ? 1 : 0;
        _through = isThrough ? 1 : 0;
        _full = isFull ? 1 : 0;
        _radius = radius;
        _height = height;
        _axis = axis;
        _onAxis = onAxis;
    }

    /// <summary><strong>0-based</strong> index of the source face.</summary>
    public int FaceIndex => _faceIndex;

    /// <summary>Cylinder radius.</summary>
    public double Radius => _radius;

    /// <summary>Diameter.</summary>
    public double Diameter => _radius * 2.0;

    /// <summary>Wall depth along the axis: du·dv/2π over the face's parameter bounds (area / 2πr).</summary>
    public double Height => _height;

    /// <summary>Unit axis direction.</summary>
    public Vector3d Axis => _axis;

    /// <summary>The middle of the wall's extent, on the axis.</summary>
    public Point3d OnAxis => _onAxis;

    /// <summary>True for a hole (the outward normal points at the axis), false for a boss.</summary>
    public bool IsHole => _isHole != 0;

    /// <summary>True when the wall spans the body's extent along its axis (within 0.51 mm).</summary>
    public bool IsThrough => _through != 0;

    /// <summary>True when the wall closes round its axis (one face for the whole bore); a hole
    /// split into two half walls reads false on each.</summary>
    public bool IsFull => _full != 0;

    /// <inheritdoc />
    public override string ToString() =>
        $"{(IsHole ? "hole" : "boss")} Ø{Diameter:G4} h={_height:G4}{(IsThrough ? " through" : "")}";
}

/// <summary>An edge whose face count is not two. Blittable; <c>ScTopoDefect</c>, 32 bytes.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct TopologyDefect
{
    private readonly int _edgeIndex;
    private readonly int _faceCount;
    private readonly Point3d _at;

    /// <summary><strong>0-based</strong> record edge index, joining <see cref="EdgeInfo.Index"/>.</summary>
    public int EdgeIndex => _edgeIndex;

    /// <summary>How many faces use the edge. Never two.</summary>
    public int FaceCount => _faceCount;

    /// <summary>The edge's middle point.</summary>
    public Point3d At => _at;

    /// <summary>One face: an open boundary.</summary>
    public bool IsOpenBoundary => _faceCount == 1;

    /// <summary>Three or more faces: non-manifold.</summary>
    public bool IsNonManifold => _faceCount >= 3;

    /// <inheritdoc />
    public override string ToString() =>
        $"{(IsOpenBoundary ? "open" : "nonmanifold")} edge #{_edgeIndex} ({_faceCount} faces) at {_at}";
}

/// <summary>The outcome of <see cref="Shape.CheckTopology"/>.</summary>
/// <param name="Defects">Located defects, capped at the requested limit.</param>
/// <param name="OpenEdgeCount">All open boundary edges.</param>
/// <param name="NonManifoldEdgeCount">All non-manifold edges.</param>
public readonly record struct TopologyReport(IReadOnlyList<TopologyDefect> Defects, int OpenEdgeCount, int NonManifoldEdgeCount)
{
    /// <summary>True when no edge has an unexpected face count.</summary>
    public bool IsClean => OpenEdgeCount == 0 && NonManifoldEdgeCount == 0;
}

/// <summary>How a cross-section is computed. Kept for MechFaber.CadKernel.OCCT call sites: solidcore
/// always integrates the exact plane section in closed form, so every value gives the same
/// (exact) answer.</summary>
public enum SectionMethod
{
    /// <summary>OCCT: clip the triangulation. Here: exact.</summary>
    Tessellation,

    /// <summary>OCCT: a thin boolean slab. Here: exact.</summary>
    Exact,

    /// <summary>OCCT: tessellation with a boolean fallback. Here: exact.</summary>
    Auto,
}

/// <summary>
/// Section properties at one plane, about the section's centroid. Blittable;
/// <c>ScSectionProps</c>, 88 bytes (OCCT's fields plus <see cref="Centroid"/>).
/// </summary>
/// <remarks>Exact: the kernel's plane section is integrated with Green's theorem over its lines
/// and arcs. OCCT's tessellation clip read low on curved outlines and its slab method's
/// <c>c</c> high where the section varies.</remarks>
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
    private readonly Point3d _centroid;

    /// <summary>Cross-sectional area (holes subtracted).</summary>
    public double Area => _area;

    /// <summary>Smaller principal second moment.</summary>
    public double I1 => _i1;

    /// <summary>Larger principal second moment.</summary>
    public double I2 => _i2;

    /// <summary>Polar second moment (about the section normal through the centroid), I1 + I2.</summary>
    public double Polar => _polar;

    /// <summary>Extreme fibre distance paired with <see cref="I1"/> (across the weak axis).</summary>
    public double C1 => _c1;

    /// <summary>Extreme fibre distance paired with <see cref="I2"/>.</summary>
    public double C2 => _c2;

    /// <summary>Section modulus <see cref="I1"/> / <see cref="C1"/>.</summary>
    public double Z1 => _z1;

    /// <summary>Section modulus <see cref="I2"/> / <see cref="C2"/>.</summary>
    public double Z2 => _z2;

    /// <summary>The governing (smaller) section modulus.</summary>
    public double ZMin => Math.Min(_z1, _z2);

    /// <summary>The section's centroid.</summary>
    public Point3d Centroid => _centroid;

    /// <inheritdoc />
    public override string ToString() => $"A={_area:G6} I={_i1:G6}/{_i2:G6} Z={_z1:G6}/{_z2:G6}";
}

/// <summary>How much of a face is seen from a direction. Blittable; <c>ScFaceVisibility</c>, 24 bytes.</summary>
/// <remarks>Undercut: <see cref="Visible"/> zero from both +pull and −pull. A wall parallel to the
/// view reads visible (edge-on) with <see cref="Facing"/> zero.</remarks>
[StructLayout(LayoutKind.Sequential)]
public readonly struct FaceVisibility
{
    private readonly int _faceIndex;
    private readonly int _samples;
    private readonly double _visible;
    private readonly double _facing;

    /// <summary><strong>0-based</strong> face index, joining <see cref="FaceInfo.Index"/>.</summary>
    public int FaceIndex => _faceIndex;

    /// <summary>In-face samples used; zero for a degenerate face.</summary>
    public int Samples => _samples;

    /// <summary>Area fraction with a clear line of sight to the viewer, facing it or edge-on.</summary>
    public double Visible => _visible;

    /// <summary>Area fraction whose outward normal points toward the viewer.</summary>
    public double Facing => _facing;

    /// <inheritdoc />
    public override string ToString() => $"face {_faceIndex}: {_visible:P1} visible, {_facing:P1} facing ({_samples} samples)";
}

/// <summary>Total edge length and the length-weighted centroid of the edges.</summary>
/// <param name="TotalEdgeLength">Sum of the edge lengths (seams once).</param>
/// <param name="Centroid">Centroid of the edges by length.</param>
public readonly record struct LinearProperties(double TotalEdgeLength, Point3d Centroid);
