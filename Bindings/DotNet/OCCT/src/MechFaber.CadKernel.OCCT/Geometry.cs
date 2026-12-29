using System.Globalization;
using System.Runtime.InteropServices;

namespace MechFaber.CadKernel.OCCT;

/// <summary>
/// Topological kind of a <see cref="Shape"/>. Values match OCCT's
/// <c>TopAbs_ShapeEnum</c>.
/// </summary>
public enum ShapeType
{
    /// <summary>A group of arbitrary sub-shapes.</summary>
    Compound = 0,

    /// <summary>A set of solids connected by their faces.</summary>
    CompSolid = 1,

    /// <summary>A closed volume bounded by shells.</summary>
    Solid = 2,

    /// <summary>A set of faces connected by their edges.</summary>
    Shell = 3,

    /// <summary>A bounded region of a surface.</summary>
    Face = 4,

    /// <summary>A sequence of edges connected by vertices.</summary>
    Wire = 5,

    /// <summary>A bounded region of a curve.</summary>
    Edge = 6,

    /// <summary>A point in 3D space.</summary>
    Vertex = 7,

    /// <summary>Wildcard, used when querying for shapes of any kind.</summary>
    Shape = 8,
}

/// <summary>A point in three-dimensional space. Blittable; 3 × <see cref="double"/>.</summary>
/// <param name="X">Coordinate along the X axis.</param>
/// <param name="Y">Coordinate along the Y axis.</param>
/// <param name="Z">Coordinate along the Z axis.</param>
[StructLayout(LayoutKind.Sequential)]
public readonly record struct Point3d(double X, double Y, double Z)
{
    /// <summary>The origin, <c>(0, 0, 0)</c>.</summary>
    public static Point3d Origin => default;

    /// <summary>The unit vector along X, useful as a rotation axis.</summary>
    public static Point3d UnitX => new(1.0, 0.0, 0.0);

    /// <summary>The unit vector along Y, useful as a rotation axis.</summary>
    public static Point3d UnitY => new(0.0, 1.0, 0.0);

    /// <summary>The unit vector along Z, useful as a rotation axis.</summary>
    public static Point3d UnitZ => new(0.0, 0.0, 1.0);

    /// <summary>Euclidean distance from the origin.</summary>
    public double Length => Math.Sqrt((X * X) + (Y * Y) + (Z * Z));

    /// <summary>Euclidean distance to <paramref name="other"/>.</summary>
    /// <param name="other">The point to measure to.</param>
    public double DistanceTo(Point3d other)
    {
        double dx = X - other.X;
        double dy = Y - other.Y;
        double dz = Z - other.Z;
        return Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));
    }

    /// <summary>Component-wise addition.</summary>
    /// <param name="left">Left operand.</param>
    /// <param name="right">Right operand.</param>
    public static Point3d operator +(Point3d left, Point3d right) =>
        new(left.X + right.X, left.Y + right.Y, left.Z + right.Z);

    /// <summary>Component-wise subtraction.</summary>
    /// <param name="left">Left operand.</param>
    /// <param name="right">Right operand.</param>
    public static Point3d operator -(Point3d left, Point3d right) =>
        new(left.X - right.X, left.Y - right.Y, left.Z - right.Z);

    /// <summary>Uniform scaling.</summary>
    /// <param name="point">The point to scale.</param>
    /// <param name="scale">The factor.</param>
    public static Point3d operator *(Point3d point, double scale) =>
        new(point.X * scale, point.Y * scale, point.Z * scale);

    /// <inheritdoc />
    public override string ToString() =>
        string.Create(CultureInfo.InvariantCulture, $"({X:G6}, {Y:G6}, {Z:G6})");
}

/// <summary>
/// A direction or displacement in three-dimensional space. Distinct from
/// <see cref="Point3d"/> so that a normal cannot be silently used as a position.
/// Blittable; 3 × <see cref="double"/>.
/// </summary>
/// <param name="X">Component along the X axis.</param>
/// <param name="Y">Component along the Y axis.</param>
/// <param name="Z">Component along the Z axis.</param>
[StructLayout(LayoutKind.Sequential)]
public readonly record struct Vector3d(double X, double Y, double Z)
{
    /// <summary>Magnitude of the vector.</summary>
    public double Length => Math.Sqrt((X * X) + (Y * Y) + (Z * Z));

    /// <summary>
    /// Returns this vector scaled to unit length, or <see langword="default"/> if it
    /// has no direction.
    /// </summary>
    public Vector3d Normalized()
    {
        double length = Length;
        return length == 0.0 ? default : new Vector3d(X / length, Y / length, Z / length);
    }

    /// <summary>Dot product with <paramref name="other"/>.</summary>
    /// <param name="other">The other vector.</param>
    public double Dot(Vector3d other) => (X * other.X) + (Y * other.Y) + (Z * other.Z);

    /// <summary>Cross product with <paramref name="other"/>.</summary>
    /// <param name="other">The other vector.</param>
    public Vector3d Cross(Vector3d other) => new(
        (Y * other.Z) - (Z * other.Y),
        (Z * other.X) - (X * other.Z),
        (X * other.Y) - (Y * other.X));

    /// <inheritdoc />
    public override string ToString() =>
        string.Create(CultureInfo.InvariantCulture, $"<{X:G6}, {Y:G6}, {Z:G6}>");
}

/// <summary>
/// Axis-aligned bounding box. Blittable; layout matches <c>occt_bbox</c>
/// (xmin, ymin, zmin, xmax, ymax, zmax).
/// </summary>
/// <param name="Min">Corner with the smallest coordinates.</param>
/// <param name="Max">Corner with the largest coordinates.</param>
[StructLayout(LayoutKind.Sequential)]
public readonly record struct BoundingBox(Point3d Min, Point3d Max)
{
    /// <summary>Extent along each axis.</summary>
    public Point3d Size => Max - Min;

    /// <summary>Midpoint of the box.</summary>
    public Point3d Center => (Min + Max) * 0.5;

    /// <summary>Length of the space diagonal.</summary>
    public double Diagonal => Size.Length;

    /// <inheritdoc />
    public override string ToString() => $"[{Min} .. {Max}]";
}

/// <summary>
/// Integrated properties of a shape. Blittable; layout matches
/// <c>occt_mass_props</c>.
/// </summary>
/// <param name="Volume">
/// Enclosed volume in model units cubed. Meaningful only for closed solids; an open
/// shell reports a value derived from the divergence integral and should be treated
/// as unreliable.
/// </param>
/// <param name="Area">Total surface area in model units squared.</param>
/// <param name="Centroid">Centre of mass, assuming uniform density.</param>
[StructLayout(LayoutKind.Sequential)]
public readonly record struct MassProperties(double Volume, double Area, Point3d Centroid);

/// <summary>
/// Controls how finely <see cref="Shape.Tessellate(MeshingOptions?)"/> approximates curved geometry.
/// </summary>
/// <param name="LinearDeflection">
/// Maximum distance between the mesh and the true surface, in model units — or as a
/// fraction of each edge's length when <paramref name="Relative"/> is true.
/// </param>
/// <param name="AngularDeflection">Maximum angle between adjacent facets, in radians.</param>
/// <param name="Relative">
/// When true, <paramref name="LinearDeflection"/> scales with feature size instead of
/// being absolute. <strong>Keep this true.</strong> An absolute deflection applies
/// 0.4 mm to a 2 mm fillet as readily as to a 200 mm plate, which inflated one vendor
/// module from 283,606 to 390,317 triangles.
/// </param>
/// <param name="Parallel">
/// Tessellate faces on multiple threads. <strong>Defaults to false deliberately.</strong>
/// Parallelise at exactly one level: fanning out over parts <em>and</em> enabling this
/// took an 8-part job from 250 ms to 20,400 ms.
/// </param>
public readonly record struct MeshingOptions(
    double LinearDeflection,
    double AngularDeflection = 0.1,
    bool Relative = true,
    bool Parallel = false)
{
    /// <summary>
    /// Deflection 0.4, angular 0.1, relative, single-threaded. Matches build123d's
    /// <c>Shape.mesh()</c> so that two kernels do not disagree quietly about triangle
    /// counts.
    /// </summary>
    public static MeshingOptions Default => new(0.4);

    /// <summary>Fewer triangles, visibly faceted curves. Good for previews.</summary>
    public static MeshingOptions Coarse => new(1.0, 0.8);

    /// <summary>Dense output, suitable for printing or analysis.</summary>
    public static MeshingOptions Fine => new(0.05, 0.05);

    /// <summary>
    /// Absolute rather than relative deflection, for the rare case where a fixed
    /// tolerance in model units is genuinely wanted.
    /// </summary>
    /// <param name="millimetres">Absolute linear deflection.</param>
    /// <param name="angular">Angular deflection in radians.</param>
    public static MeshingOptions Absolute(double millimetres, double angular = 0.1) =>
        new(millimetres, angular, Relative: false);
}

/// <summary>
/// One ray's nearest hit on the exact B-rep, or a miss. Blittable; matches
/// <c>occt_ray_hit</c>.
/// </summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct RayHit
{
    private readonly double _distance;
    private readonly Point3d _point;
    private readonly Point3d _normal;
    private readonly int _faceIndex;
    private readonly int _hit;

    /// <summary>True when the ray struck the shape within range.</summary>
    public bool Hit => _hit != 0;

    /// <summary>Distance along the unit direction from the origin; 0 on a miss.</summary>
    public double Distance => _distance;

    /// <summary>The hit point, on the surface.</summary>
    public Point3d Point => _point;

    /// <summary>Outward unit surface normal at the hit, face orientation applied.</summary>
    public Vector3d Normal => new(_normal.X, _normal.Y, _normal.Z);

    /// <summary>
    /// 1-based face struck, joining <see cref="FaceInfo.Index"/>; 0 on a miss.
    /// </summary>
    public int FaceIndex => _faceIndex;

    /// <inheritdoc />
    public override string ToString() =>
        _hit != 0 ? $"face {_faceIndex} at {_distance:G6}" : "miss";
}

/// <summary>
/// How much of one face can be seen from a direction, as fractions of its area.
/// Blittable; matches <c>occt_face_visibility</c>.
/// </summary>
/// <remarks>
/// <para>
/// Undercut: <see cref="Visible"/> is zero from both +pull and −pull. Partial side action:
/// visible from neither side in full. Parting line: the outline of the set visible from
/// +pull. <see cref="Visible"/> counts edge-on area, so a wall parallel to the pull reads
/// as releasing from both sides rather than as an undercut; <see cref="Facing"/> is zero
/// for such a wall, which is how to find it.
/// </para>
/// <para>
/// Quantised by the sample grid — 1 ÷ samples² per face — and exact per sample.
/// </para>
/// </remarks>
[StructLayout(LayoutKind.Sequential)]
public readonly struct FaceVisibility
{
    private readonly int _faceIndex;
    private readonly int _samples;
    private readonly double _visible;
    private readonly double _facing;

    /// <summary>1-based face, joining <see cref="FaceInfo.Index"/>.</summary>
    public int FaceIndex => _faceIndex;

    /// <summary>
    /// In-face samples used. Zero for a degenerate face, whose fractions are then zero
    /// and mean nothing.
    /// </summary>
    public int Samples => _samples;

    /// <summary>
    /// Area fraction with a clear line of sight toward the viewer, facing it or edge-on.
    /// </summary>
    public double Visible => _visible;

    /// <summary>Area fraction whose outward normal points toward the viewer.</summary>
    public double Facing => _facing;

    /// <inheritdoc />
    public override string ToString() =>
        $"face {_faceIndex}: {_visible:P1} visible, {_facing:P1} facing ({_samples} samples)";
}

/// <summary>
/// What a shape's cached triangulation currently is. Blittable; matches
/// <c>occt_mesh_summary</c>.
/// </summary>
/// <remarks>
/// Cheap — one walk over the faces reading counts. <see cref="Shape.Tessellate(MeshingOptions?)"/> copies
/// every vertex and evaluates a surface normal at each, and <see cref="Shape.Measure"/>
/// integrates volume and inertia, so neither is the way to ask "what did I get".
/// </remarks>
[StructLayout(LayoutKind.Sequential)]
public readonly struct MeshSummary
{
    private readonly double _maxDeflection;
    private readonly int _triangles;
    private readonly int _nodes;
    private readonly int _facesMeshed;
    private readonly int _facesTotal;
    private readonly int _remeshed;
    private readonly int _reserved;

    /// <summary>
    /// Largest per-face deflection OCCT recorded for the triangulation. An estimate made
    /// by the mesher, not a measurement; zero when unmeshed.
    /// </summary>
    public double MaxDeflection => _maxDeflection;

    /// <summary>Triangles across every meshed face.</summary>
    public int TriangleCount => _triangles;

    /// <summary>Nodes across every meshed face. Shared edges count once per face.</summary>
    public int NodeCount => _nodes;

    /// <summary>Faces that carry a triangulation.</summary>
    public int FacesMeshed => _facesMeshed;

    /// <summary>Faces in the shape.</summary>
    public int FacesTotal => _facesTotal;

    /// <summary>
    /// From <see cref="Shape.Mesh"/> only: whether any face's triangulation was replaced.
    /// False means the request was satisfied by what was already there.
    /// </summary>
    public bool Remeshed => _remeshed != 0;

    /// <summary>True when every face carries a triangulation.</summary>
    public bool IsComplete => _facesTotal > 0 && _facesMeshed == _facesTotal;

    /// <inheritdoc />
    public override string ToString() =>
        $"{_triangles} triangles on {_facesMeshed}/{_facesTotal} faces, deflection {_maxDeflection:G4}";
}
