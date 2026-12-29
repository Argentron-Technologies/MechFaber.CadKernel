using System.Globalization;
using System.Runtime.InteropServices;

namespace MechFaber.CadKernel.SolidCore;

/// <summary>
/// Topological kind, for <see cref="Shape.Count"/>. Values match MechFaber.CadKernel.OCCT's
/// <c>ShapeType</c> (OCCT's <c>TopAbs_ShapeEnum</c>) so code switches by namespace.
/// </summary>
/// <remarks>
/// solidcore's B-rep has regions, shells, faces, loops, edges and vertices; it has no compound or
/// compsolid entity, so those two kinds are not countable (a body with several lumps reports them
/// through <see cref="Solid"/>). <see cref="Wire"/> counts face loops, OCCT's wires.
/// </remarks>
public enum ShapeType
{
    /// <summary>A group of arbitrary sub-shapes. Not a solidcore entity.</summary>
    Compound = 0,

    /// <summary>A set of solids connected by their faces. Not a solidcore entity.</summary>
    CompSolid = 1,

    /// <summary>A closed volume (a solidcore lump: a bounded material region).</summary>
    Solid = 2,

    /// <summary>A set of faces connected by their edges.</summary>
    Shell = 3,

    /// <summary>A bounded region of a surface.</summary>
    Face = 4,

    /// <summary>A closed chain of edges bounding a face (a solidcore loop).</summary>
    Wire = 5,

    /// <summary>A bounded region of a curve.</summary>
    Edge = 6,

    /// <summary>A point.</summary>
    Vertex = 7,

    /// <summary>Wildcard. Not countable.</summary>
    Shape = 8,
}

/// <summary>What a B-rep file holds, from <see cref="Shape.DetectBrepFormat(string)"/>.</summary>
public enum BrepFormat
{
    /// <summary>Not a B-rep format this library recognises.</summary>
    Unknown = 0,

    /// <summary>solidcore's native B-rep (magic <c>SCBREP</c>): what <see cref="Shape.LoadBrep"/> reads.</summary>
    Native = 1,

    /// <summary>OpenCascade's text BREP (<c>BRepTools::Write</c>). Not read: regenerate or use STEP.</summary>
    OcctText = 2,

    /// <summary>OpenCascade's binary BREP (<c>BinTools::Write</c>). Not read: regenerate or use STEP.</summary>
    OcctBinary = 3,

    /// <summary>A cadkernel-tagged native file (magic <c>CADKNB1</c>) written by another kernel. Refused.</summary>
    ForeignKernel = 4,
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
    public double DistanceTo(Point3d other) => (this - other).Length;

    /// <summary>Component-wise addition.</summary>
    /// <param name="left">Left operand.</param>
    /// <param name="right">Right operand.</param>
    public static Point3d operator +(Point3d left, Point3d right) =>
        new(left.X + right.X, left.Y + right.Y, left.Z + right.Z);

    /// <summary>Displacement of a point by a vector.</summary>
    /// <param name="left">The point.</param>
    /// <param name="right">The displacement.</param>
    public static Point3d operator +(Point3d left, Vector3d right) =>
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

    /// <summary>This point's coordinates as a vector from the origin.</summary>
    public Vector3d ToVector() => new(X, Y, Z);

    /// <inheritdoc />
    public override string ToString() =>
        string.Create(CultureInfo.InvariantCulture, $"({X:G6}, {Y:G6}, {Z:G6})");
}

/// <summary>
/// A direction or displacement. Distinct from <see cref="Point3d"/> so a normal cannot be used as
/// a position by accident. Blittable; 3 × <see cref="double"/>.
/// </summary>
/// <param name="X">Component along the X axis.</param>
/// <param name="Y">Component along the Y axis.</param>
/// <param name="Z">Component along the Z axis.</param>
[StructLayout(LayoutKind.Sequential)]
public readonly record struct Vector3d(double X, double Y, double Z)
{
    /// <summary>+X.</summary>
    public static Vector3d UnitX => new(1.0, 0.0, 0.0);

    /// <summary>+Y.</summary>
    public static Vector3d UnitY => new(0.0, 1.0, 0.0);

    /// <summary>+Z.</summary>
    public static Vector3d UnitZ => new(0.0, 0.0, 1.0);

    /// <summary>Magnitude of the vector.</summary>
    public double Length => Math.Sqrt((X * X) + (Y * Y) + (Z * Z));

    /// <summary>This vector scaled to unit length, or <see langword="default"/> if it has no direction.</summary>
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

    /// <summary>Uniform scaling.</summary>
    /// <param name="v">The vector.</param>
    /// <param name="s">The factor.</param>
    public static Vector3d operator *(Vector3d v, double s) => new(v.X * s, v.Y * s, v.Z * s);

    /// <summary>Component-wise addition.</summary>
    /// <param name="a">Left operand.</param>
    /// <param name="b">Right operand.</param>
    public static Vector3d operator +(Vector3d a, Vector3d b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);

    /// <summary>Component-wise subtraction.</summary>
    /// <param name="a">Left operand.</param>
    /// <param name="b">Right operand.</param>
    public static Vector3d operator -(Vector3d a, Vector3d b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);

    /// <summary>Negation.</summary>
    /// <param name="a">The vector.</param>
    public static Vector3d operator -(Vector3d a) => new(-a.X, -a.Y, -a.Z);

    /// <summary>A unit vector perpendicular to this one (any of them).</summary>
    public Vector3d AnyPerpendicular()
    {
        Vector3d n = Normalized();
        Vector3d helper = Math.Abs(n.X) < 0.9 ? UnitX : UnitY;
        return n.Cross(helper).Normalized();
    }

    /// <inheritdoc />
    public override string ToString() =>
        string.Create(CultureInfo.InvariantCulture, $"<{X:G6}, {Y:G6}, {Z:G6}>");
}

/// <summary>Axis-aligned bounding box (xmin, ymin, zmin, xmax, ymax, zmax).</summary>
/// <param name="Min">Corner with the smallest coordinates.</param>
/// <param name="Max">Corner with the largest coordinates.</param>
/// <remarks>solidcore's boxes are always the exact tight box of the body, never a padded or
/// tessellation hull.</remarks>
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

/// <summary>Integrated properties of a body.</summary>
/// <param name="Volume">Enclosed volume, certified by the kernel (relative error below 1e-9).</param>
/// <param name="Area">Total surface area.</param>
/// <param name="Centroid">Centre of mass at uniform density.</param>
public readonly record struct MassProperties(double Volume, double Area, Point3d Centroid);

/// <summary>
/// Everything one measurement pass produces; the counterpart of MechFaber.CadKernel.OCCT's
/// <c>Measurement</c>, with the same property names.
/// </summary>
/// <param name="Volume">Certified enclosed volume.</param>
/// <param name="Area">Total surface area.</param>
/// <param name="Centroid">Centre of mass at uniform density.</param>
/// <param name="Bounds">The exact tight box.</param>
/// <param name="Ixx">Moment of inertia about X through the centroid, unit density.</param>
/// <param name="Iyy">Moment of inertia about Y through the centroid.</param>
/// <param name="Izz">Moment of inertia about Z through the centroid.</param>
/// <param name="Ixy">XY entry of the inertia tensor (the kernel's sign convention: the tensor's
/// off-diagonal, that is minus the product of inertia).</param>
/// <param name="Ixz">XZ entry of the inertia tensor.</param>
/// <param name="Iyz">YZ entry of the inertia tensor.</param>
/// <param name="SolidCount">Lumps (bounded material regions).</param>
/// <param name="FaceCount">Faces.</param>
/// <param name="EdgeCount">Edges.</param>
/// <param name="TriangleCount">Triangles of the shape's last mesh (<see cref="Shape.Mesh"/> or
/// <see cref="Shape.Tessellate(MeshingOptions?)"/> on this <see cref="Shape"/> object); 0 when it
/// has not been meshed. Measuring never meshes.</param>
public readonly record struct Measurement(
    double Volume,
    double Area,
    Point3d Centroid,
    BoundingBox Bounds,
    double Ixx,
    double Iyy,
    double Izz,
    double Ixy,
    double Ixz,
    double Iyz,
    int SolidCount,
    int FaceCount,
    int EdgeCount,
    int TriangleCount)
{
    /// <inheritdoc />
    public override string ToString() =>
        $"vol={Volume:G6} area={Area:G6} solids={SolidCount} faces={FaceCount} edges={EdgeCount}";
}

/// <summary>
/// Controls how finely <see cref="Shape.Tessellate(MeshingOptions?)"/> approximates curved
/// geometry. Same shape as MechFaber.CadKernel.OCCT's, mapped onto solidcore's single chord tolerance.
/// </summary>
/// <param name="LinearDeflection">
/// Largest distance between mesh and surface (the chord tolerance), in model units; or, when
/// <paramref name="Relative"/>, as a percentage of the body's bounding-box diagonal (0.4 means
/// 0.4 % of the diagonal).
/// </param>
/// <param name="AngularDeflection">Ignored: solidcore's mesher is driven by the chord tolerance
/// alone. Kept so MechFaber.CadKernel.OCCT call sites compile.</param>
/// <param name="Relative">Scale <paramref name="LinearDeflection"/> with the body's size.</param>
/// <param name="Parallel">Ignored: solidcore meshes on the calling thread. Parallelise over parts.</param>
public readonly record struct MeshingOptions(
    double LinearDeflection,
    double AngularDeflection = 0.1,
    bool Relative = true,
    bool Parallel = false)
{
    /// <summary>Chord 0.4 % of the diagonal.</summary>
    public static MeshingOptions Default => new(0.4);

    /// <summary>Fewer triangles, visibly faceted: chord 1 % of the diagonal.</summary>
    public static MeshingOptions Coarse => new(1.0, 0.8);

    /// <summary>Dense output: chord 0.05 % of the diagonal.</summary>
    public static MeshingOptions Fine => new(0.05, 0.05);

    /// <summary>An absolute chord tolerance in model units.</summary>
    /// <param name="millimetres">Absolute chord tolerance.</param>
    /// <param name="angular">Ignored; see <see cref="AngularDeflection"/>.</param>
    public static MeshingOptions Absolute(double millimetres, double angular = 0.1) =>
        new(millimetres, angular, Relative: false);

    internal double ChordFor(BoundingBox box) =>
        Relative ? LinearDeflection * 0.01 * Math.Max(box.Diagonal, 1e-9) : LinearDeflection;
}

/// <summary>
/// What a shape's last mesh was (<see cref="Shape.Mesh"/>, <see cref="Shape.GetMeshSummary"/>);
/// the counterpart of MechFaber.CadKernel.OCCT's <c>MeshSummary</c>, with the same members.
/// </summary>
public readonly struct MeshSummary : IEquatable<MeshSummary>
{
    internal MeshSummary(double maxDeflection, int triangles, int nodes, int facesMeshed, int facesTotal, bool remeshed)
    {
        MaxDeflection = maxDeflection;
        TriangleCount = triangles;
        NodeCount = nodes;
        FacesMeshed = facesMeshed;
        FacesTotal = facesTotal;
        Remeshed = remeshed;
    }

    /// <summary>
    /// The absolute chord tolerance the mesh was made to: the mesher's bound on the distance
    /// between a triangle and its surface (MechFaber.CadKernel.OCCT: OCCT's recorded per-face estimate).
    /// Zero when unmeshed.
    /// </summary>
    public double MaxDeflection { get; }

    /// <summary>Triangles across every meshed face.</summary>
    public int TriangleCount { get; }

    /// <summary>Mesh vertices across every face; vertices are welded per face, so a vertex on a
    /// shared edge counts once per face (as MechFaber.CadKernel.OCCT's node count).</summary>
    public int NodeCount { get; }

    /// <summary>Faces that carry triangles.</summary>
    public int FacesMeshed { get; }

    /// <summary>Faces in the shape.</summary>
    public int FacesTotal { get; }

    /// <summary>
    /// From <see cref="Shape.Mesh"/> only: true when it meshed, false when the request was
    /// satisfied by the shape's last mesh. Always false from <see cref="Shape.GetMeshSummary"/>.
    /// </summary>
    public bool Remeshed { get; }

    /// <summary>True when every face carries triangles.</summary>
    public bool IsComplete => FacesTotal > 0 && FacesMeshed == FacesTotal;

    internal MeshSummary WithRemeshed(bool remeshed) =>
        new(MaxDeflection, TriangleCount, NodeCount, FacesMeshed, FacesTotal, remeshed);

    /// <inheritdoc />
    public bool Equals(MeshSummary other) =>
        MaxDeflection.Equals(other.MaxDeflection) && TriangleCount == other.TriangleCount && NodeCount == other.NodeCount
        && FacesMeshed == other.FacesMeshed && FacesTotal == other.FacesTotal && Remeshed == other.Remeshed;

    /// <inheritdoc />
    public override bool Equals(object? obj) => obj is MeshSummary other && Equals(other);

    /// <inheritdoc />
    public override int GetHashCode() => HashCode.Combine(MaxDeflection, TriangleCount, NodeCount, FacesMeshed, FacesTotal, Remeshed);

    /// <summary>Equality of every member.</summary>
    /// <param name="left">Left operand.</param>
    /// <param name="right">Right operand.</param>
    public static bool operator ==(MeshSummary left, MeshSummary right) => left.Equals(right);

    /// <summary>Inequality of any member.</summary>
    /// <param name="left">Left operand.</param>
    /// <param name="right">Right operand.</param>
    public static bool operator !=(MeshSummary left, MeshSummary right) => !left.Equals(right);

    /// <inheritdoc />
    public override string ToString() =>
        $"{TriangleCount} triangles on {FacesMeshed}/{FacesTotal} faces, deflection {MaxDeflection:G4}";
}

/// <summary>How MechFaber.CadKernel.OCCT's optimal-bounds search decided what to skip. Accepted by
/// <see cref="Shape.GetOptimalBoundingBoxFast"/> and ignored: solidcore's box is one exact call.</summary>
public enum BoundsStrategy
{
    /// <summary>Choose from a timed sample (MechFaber.CadKernel.OCCT's default).</summary>
    Auto = 0,

    /// <summary>Always prove-and-skip faces.</summary>
    Cull = 1,

    /// <summary>Evaluate every face. What solidcore reports.</summary>
    Flat = 2,
}

/// <summary>What the bounds search did (from <see cref="Shape.GetOptimalBoundingBoxFast"/>).</summary>
/// <param name="FacesTotal">Faces in the shape.</param>
/// <param name="FacesEvaluated">Faces the box was computed from: all of them.</param>
/// <param name="FacesAnalytic">Not computed by MechFaber.CadKernel.SolidCore: 0.</param>
/// <param name="ThreadsUsed">Threads used: 1.</param>
/// <param name="StrategyUsed">Always <see cref="BoundsStrategy.Flat"/>.</param>
/// <param name="Prefilter">Zero: there is no prefilter.</param>
/// <param name="Exact">Time of the kernel's exact box call.</param>
public readonly record struct BoundsSearch(
    int FacesTotal,
    int FacesEvaluated,
    int FacesAnalytic,
    int ThreadsUsed,
    BoundsStrategy StrategyUsed,
    TimeSpan Prefilter,
    TimeSpan Exact)
{
    /// <summary>Fraction of faces proved unable to affect the box, in [0, 1]; 0 from solidcore.</summary>
    public double CullRate => FacesTotal == 0 ? 0.0 : 1.0 - ((double)FacesEvaluated / FacesTotal);

    /// <inheritdoc />
    public override string ToString() =>
        $"{FacesEvaluated}/{FacesTotal} faces solved ({CullRate:P1} culled) on {ThreadsUsed} threads";
}

/// <summary>
/// One ray's nearest hit on the exact B-rep, or a miss (from
/// <see cref="Shape.Intersect(ReadOnlySpan{Point3d}, ReadOnlySpan{Vector3d}, double, double)"/>).
/// Blittable; matches <c>ScRayHit</c> (OCCT's <c>occt_ray_hit</c> layout).
/// </summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct RayHit
{
    private readonly double _distance;
    private readonly Point3d _point;
    private readonly Vector3d _normal;
    private readonly int _faceIndex;
    private readonly int _hit;

    /// <summary>True when the ray struck the shape within range.</summary>
    public bool Hit => _hit != 0;

    /// <summary>Distance along the unit direction from the origin; 0 on a miss.</summary>
    public double Distance => _distance;

    /// <summary>The hit point, on the surface.</summary>
    public Point3d Point => _point;

    /// <summary>Outward unit surface normal at the hit, exact (face orientation applied).</summary>
    public Vector3d Normal => _normal;

    /// <summary>Face struck, a <strong>0-based</strong> record index joining
    /// <see cref="FaceInfo.Index"/> (MechFaber.CadKernel.OCCT: 1-based, 0 on a miss); -1 on a miss.</summary>
    public int FaceIndex => _hit != 0 ? _faceIndex : -1;

    /// <inheritdoc />
    public override string ToString() => Hit ? $"face {FaceIndex} at {Distance:G6}" : "miss";
}

/// <summary>One face a ray crosses (from <see cref="Shape.RayHits"/>).</summary>
/// <param name="FaceIndex">0-based record face index.</param>
/// <param name="Point">Where the ray meets the face.</param>
/// <param name="Distance">Distance from the ray origin along the unit direction.</param>
public readonly record struct FaceHit(int FaceIndex, Point3d Point, double Distance);

/// <summary>The result of a minimum-distance query between two shapes.</summary>
/// <param name="Distance">The middle of the certified bracket [<see cref="Lower"/>, <see cref="Upper"/>];
/// 0 when the shapes touch or overlap.</param>
/// <param name="PointOnFirst">Witness point on the first shape (NaN when the kernel gave none).</param>
/// <param name="PointOnSecond">Witness point on the second shape (NaN when none).</param>
public readonly record struct DistanceResult(double Distance, Point3d PointOnFirst, Point3d PointOnSecond)
{
    /// <summary>Proved lower bound of the boundary distance.</summary>
    public double Lower { get; init; }

    /// <summary>Proved upper bound of the boundary distance.</summary>
    public double Upper { get; init; }

    /// <summary>The kernel's verdict on contact.</summary>
    public ContactVerdict Verdict { get; init; }

    /// <summary>True when the shapes are in contact or overlapping.</summary>
    public bool IsTouching => Distance <= 0.0;
}

/// <summary>A three-valued answer from a certified query.</summary>
public enum ContactVerdict
{
    /// <summary>Not proved either way.</summary>
    Undecided,

    /// <summary>Proved true.</summary>
    Yes,

    /// <summary>Proved false.</summary>
    No,
}

/// <summary>A certified contact answer with its distance bracket and witnesses.</summary>
/// <param name="Verdict">Yes, no or undecided.</param>
/// <param name="Lower">Proved lower bound of the distance.</param>
/// <param name="Upper">Proved upper bound of the distance.</param>
/// <param name="PointOnFirst">Witness on the first body, NaN when none.</param>
/// <param name="PointOnSecond">Witness on the second body, NaN when none.</param>
public readonly record struct ContactResult(
    ContactVerdict Verdict, double Lower, double Upper, Point3d PointOnFirst, Point3d PointOnSecond);

/// <summary>Where a point lies relative to a body.</summary>
public enum PointClass
{
    /// <summary>Outside the material.</summary>
    Outside = 0,

    /// <summary>Inside the material.</summary>
    Inside = 1,

    /// <summary>On the boundary.</summary>
    OnBoundary = 2,
}

/// <summary>Per-face area and centroid (from <see cref="Shape.GetFaceProperties"/>).</summary>
/// <param name="Index">0-based record face index.</param>
/// <param name="Area">Face area.</param>
/// <param name="Centroid">Centre of area.</param>
public readonly record struct FaceProperties(int Index, double Area, Point3d Centroid);

/// <summary>Per-edge length and middle point (from <see cref="Shape.GetEdgeProperties"/>).</summary>
/// <param name="Index">0-based record edge index.</param>
/// <param name="Length">Edge length.</param>
/// <param name="Middle">The edge's middle point.</param>
public readonly record struct EdgeProperties(int Index, double Length, Point3d Middle);

/// <summary>How a sweep's profile is carried along its path.</summary>
public enum SweepFrame
{
    /// <summary>The profile turns with the path's tangent.</summary>
    Follow = 0,

    /// <summary>The profile keeps its orientation (a translational sweep).</summary>
    Translate = 1,

    /// <summary>The profile follows the tangent but keeps an "up" direction.</summary>
    Upright = 2,
}

/// <summary>How a shell or an offset closes the gap that opens where two moved faces part (an
/// outward wall's convex edge, an inward wall's concave one, and the vertices where such edges
/// meet). Named and numbered as OpenCascade's <c>GeomAbs_JoinType</c>.</summary>
public enum JoinType
{
    /// <summary>Rounded: the tube of radius |distance| about the edge (a cylinder about a line, a
    /// torus about a circle) and a sphere about a vertex, so every point of the moved side is
    /// |distance| from the body. OpenCascade's thick solid default.</summary>
    Arc = 0,

    /// <summary>Sharp: the two faces extended until they meet in a mitre.</summary>
    Intersection = 2,
}

/// <summary>An sRGB colour with alpha, each component in [0, 1]. Pass sRGB, not linear: the
/// glTF writer converts to glTF's linear space and the reader converts back.</summary>
/// <param name="R">Red, sRGB.</param>
/// <param name="G">Green, sRGB.</param>
/// <param name="B">Blue, sRGB.</param>
/// <param name="A">Alpha. 1 is opaque.</param>
public readonly record struct ShapeColour(double R, double G, double B, double A = 1.0)
{
    /// <summary>A colour from 0–255 sRGB byte components.</summary>
    /// <param name="r">Red, 0–255.</param>
    /// <param name="g">Green, 0–255.</param>
    /// <param name="b">Blue, 0–255.</param>
    /// <param name="a">Alpha, 0–255.</param>
    public static ShapeColour FromBytes(byte r, byte g, byte b, byte a = 255) =>
        new(r / 255.0, g / 255.0, b / 255.0, a / 255.0);
}

/// <summary>A shape with a name (and, for exporters that carry it, a colour).</summary>
/// <param name="Shape">The shape. Not owned: disposing a <see cref="NamedShape"/> is the shape's owner's job.</param>
/// <param name="Name">Product name, or null.</param>
/// <param name="Colour">sRGB display colour, or null. glTF and IGES export carry it; STEP export ignores it.</param>
public readonly record struct NamedShape(Shape Shape, string? Name, ShapeColour? Colour = null);
