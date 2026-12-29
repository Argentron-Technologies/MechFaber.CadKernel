using System.Runtime.InteropServices;
using MechFaber.CadKernel.SolidCore.Interop;

namespace MechFaber.CadKernel.SolidCore;

/// <summary>Which boolean <see cref="Shape.Boolean"/> computes.</summary>
public enum BooleanOperation
{
    /// <summary>Union (OCCT fuse).</summary>
    Union = 0,

    /// <summary>Difference, first minus second (OCCT cut).</summary>
    Subtract = 1,

    /// <summary>Intersection (OCCT common).</summary>
    Intersect = 2,
}

/// <summary>
/// A solidcore body: a solid, a sheet, or several lumps. Wraps an immutable native
/// <c>ScBody*</c>; the counterpart of MechFaber.CadKernel.OCCT's <c>Shape</c> with the same names where
/// the meaning carries over.
/// </summary>
/// <remarks>
/// <para>
/// <strong>Bodies are immutable.</strong> Every operation returns a <em>new</em> shape and leaves
/// the receiver untouched; <see cref="Dispose"/> frees the native handle. Dispose intermediates
/// (<c>using</c> declarations are easiest); a dropped shape is freed by its finalizer.
/// </para>
/// <para>
/// <strong>Thread-safe for reads.</strong> The native body is <c>Send + Sync</c> and the kernel
/// state is per thread, so any number of threads may query and build from the same shape at once.
/// A <see cref="Dispose"/> racing a call waits for the call to release its borrow.
/// </para>
/// <para>
/// Bounding boxes are always exact, volumes are certified, face and edge indices are the kernel
/// record's 0-based indices (<see cref="RecordJson"/>), and booleans that leave nothing fail with
/// <see cref="SolidCoreErrorKind.EmptyResult"/> instead of returning an empty shape.
/// </para>
/// </remarks>
public sealed unsafe partial class Shape : IDisposable
{
    private readonly ShapeHandle _handle;
    private int _disposed;

    private Shape(ShapeHandle handle) => _handle = handle;

    // ------------------------------------------------------------------ primitives

    /// <summary>An axis-aligned box with one corner at the origin.</summary>
    /// <param name="dx">Extent along X. Must be positive.</param>
    /// <param name="dy">Extent along Y. Must be positive.</param>
    /// <param name="dz">Extent along Z. Must be positive.</param>
    public static Shape Box(double dx, double dy, double dz) => Box(Point3d.Origin, dx, dy, dz);

    /// <summary>An axis-aligned box with its minimum corner at <paramref name="corner"/>.</summary>
    /// <param name="corner">The minimum corner.</param>
    /// <param name="dx">Extent along X. Must be positive.</param>
    /// <param name="dy">Extent along Y. Must be positive.</param>
    /// <param name="dz">Extent along Z. Must be positive.</param>
    public static Shape Box(Point3d corner, double dx, double dy, double dz)
    {
        var size = new Vector3d(dx, dy, dz);
        nint r;
        return Produce(NativeMethods.Box((double*)&corner, (double*)&size, &r), r, nameof(Box));
    }

    /// <summary>A cylinder along +Z with its base centred on the origin.</summary>
    /// <param name="radius">Radius. Must be positive.</param>
    /// <param name="height">Height along Z. Must be positive.</param>
    public static Shape Cylinder(double radius, double height) => Cylinder(Point3d.Origin, radius, height);

    /// <summary>A cylinder along +Z standing on <paramref name="baseCenter"/>.</summary>
    /// <param name="baseCenter">Centre of the bottom face.</param>
    /// <param name="radius">Radius. Must be positive.</param>
    /// <param name="height">Height along Z. Must be positive.</param>
    public static Shape Cylinder(Point3d baseCenter, double radius, double height)
    {
        nint r;
        return Produce(NativeMethods.Cylinder((double*)&baseCenter, radius, height, &r), r, nameof(Cylinder));
    }

    /// <summary>A sphere centred on the origin.</summary>
    /// <param name="radius">Radius. Must be positive.</param>
    public static Shape Sphere(double radius) => Sphere(Point3d.Origin, radius);

    /// <summary>A sphere.</summary>
    /// <param name="center">Centre.</param>
    /// <param name="radius">Radius. Must be positive.</param>
    public static Shape Sphere(Point3d center, double radius)
    {
        nint r;
        return Produce(NativeMethods.Sphere((double*)&center, radius, &r), r, nameof(Sphere));
    }

    /// <summary>A cone or frustum along +Z standing on the origin.</summary>
    /// <param name="baseRadius">Radius at z = 0. May be zero.</param>
    /// <param name="topRadius">Radius at z = height. May be zero.</param>
    /// <param name="height">Height along Z. Must be positive.</param>
    public static Shape Cone(double baseRadius, double topRadius, double height) =>
        Cone(Point3d.Origin, baseRadius, topRadius, height);

    /// <summary>A cone or frustum along +Z standing on <paramref name="baseCenter"/>.</summary>
    /// <param name="baseCenter">Centre of the base.</param>
    /// <param name="baseRadius">Radius at the base. May be zero.</param>
    /// <param name="topRadius">Radius at the top. May be zero.</param>
    /// <param name="height">Height along Z. Must be positive.</param>
    public static Shape Cone(Point3d baseCenter, double baseRadius, double topRadius, double height)
    {
        nint r;
        return Produce(NativeMethods.Cone((double*)&baseCenter, baseRadius, topRadius, height, &r), r, nameof(Cone));
    }

    /// <summary>A torus about +Z centred on the origin.</summary>
    /// <param name="majorRadius">Distance from the axis to the tube centre.</param>
    /// <param name="minorRadius">Tube radius.</param>
    public static Shape Torus(double majorRadius, double minorRadius) => Torus(Point3d.Origin, majorRadius, minorRadius);

    /// <summary>A torus about +Z.</summary>
    /// <param name="center">Centre.</param>
    /// <param name="majorRadius">Distance from the axis to the tube centre.</param>
    /// <param name="minorRadius">Tube radius.</param>
    public static Shape Torus(Point3d center, double majorRadius, double minorRadius)
    {
        nint r;
        return Produce(NativeMethods.Torus((double*)&center, majorRadius, minorRadius, &r), r, nameof(Torus));
    }

    /// <summary>
    /// A wedge (solidcore convention): base at y = 0 over x in [0, dx], z in [0, dz]; the face at
    /// y = dy spans <paramref name="topX"/> and <paramref name="topZ"/>; offset by <paramref name="corner"/>.
    /// </summary>
    /// <param name="corner">Placement of the local origin.</param>
    /// <param name="dx">Base extent along X.</param>
    /// <param name="dy">Height along Y.</param>
    /// <param name="dz">Base extent along Z.</param>
    /// <param name="topX">Top face x range (min, max).</param>
    /// <param name="topZ">Top face z range (min, max).</param>
    public static Shape Wedge(Point3d corner, double dx, double dy, double dz, (double Min, double Max) topX, (double Min, double Max) topZ)
    {
        var dims = new Vector3d(dx, dy, dz);
        double* tx = stackalloc double[] { topX.Min, topX.Max };
        double* tz = stackalloc double[] { topZ.Min, topZ.Max };
        nint r;
        return Produce(NativeMethods.Wedge((double*)&corner, (double*)&dims, tx, tz, &r), r, nameof(Wedge));
    }

    // ------------------------------------------------------------------ booleans

    /// <summary>Boolean union of this shape and <paramref name="other"/>.</summary>
    /// <param name="other">The shape to add.</param>
    public Shape Union(Shape other) => Boolean(other, BooleanOperation.Union);

    /// <summary>Boolean difference: this shape with <paramref name="other"/> removed.</summary>
    /// <param name="other">The shape to remove.</param>
    /// <exception cref="SolidCoreException">Kind <see cref="SolidCoreErrorKind.EmptyResult"/> when nothing is left.</exception>
    public Shape Subtract(Shape other) => Boolean(other, BooleanOperation.Subtract);

    /// <summary>Boolean intersection of this shape and <paramref name="other"/>.</summary>
    /// <param name="other">The shape to intersect with.</param>
    /// <exception cref="SolidCoreException">
    /// Kind <see cref="SolidCoreErrorKind.EmptyResult"/> when the shapes share no material.
    /// MechFaber.CadKernel.OCCT returned a shape with zero solids instead; see <see cref="TryIntersect"/>.
    /// </exception>
    public Shape Intersect(Shape other) => Boolean(other, BooleanOperation.Intersect);

    /// <summary>
    /// Intersection, or null when the shapes share no material: the
    /// <c>common.Count(ShapeType.Solid) == 0</c> idiom of MechFaber.CadKernel.OCCT code.
    /// </summary>
    /// <param name="other">The shape to intersect with.</param>
    public Shape? TryIntersect(Shape other)
    {
        try
        {
            return Intersect(other);
        }
        catch (SolidCoreException e) when (e.Kind == SolidCoreErrorKind.EmptyResult)
        {
            return null;
        }
    }

    /// <summary>A boolean, optionally under the kernel's proved contract.</summary>
    /// <param name="other">Second operand.</param>
    /// <param name="operation">Which boolean.</param>
    /// <param name="proved">Run under the proved contract: operands and result proved valid and
    /// facing out (slower).</param>
    public Shape Boolean(Shape other, BooleanOperation operation, bool proved = false)
    {
        ArgumentNullException.ThrowIfNull(other);
        using var mine = Lease();
        using var theirs = other.Lease();
        nint r;
        return Produce(
            NativeMethods.Boolean(mine.Pointer, theirs.Pointer, (int)operation, Native.Bool(proved), &r), r, operation.ToString());
    }

    /// <summary>Union of many shapes in one call.</summary>
    /// <param name="shapes">The shapes. Not disposed.</param>
    public static Shape UnionAll(IEnumerable<Shape> shapes)
    {
        using var leases = new LeaseSet(shapes, nameof(shapes));
        if (leases.Pointers.Length == 0)
        {
            throw new ArgumentException("At least one shape is required.", nameof(shapes));
        }

        nint r;
        fixed (nint* items = leases.Pointers)
        {
            return Produce(NativeMethods.UnionAll(items, (nuint)leases.Pointers.Length, &r), r, nameof(UnionAll));
        }
    }

    /// <summary>Boolean union. Equivalent to <see cref="Union"/>.</summary>
    /// <param name="left">Left operand.</param>
    /// <param name="right">Right operand.</param>
    public static Shape operator |(Shape left, Shape right)
    {
        ArgumentNullException.ThrowIfNull(left);
        return left.Union(right);
    }

    /// <summary>Boolean difference. Equivalent to <see cref="Subtract"/>.</summary>
    /// <param name="left">Shape to subtract from.</param>
    /// <param name="right">Shape to remove.</param>
    public static Shape operator -(Shape left, Shape right)
    {
        ArgumentNullException.ThrowIfNull(left);
        return left.Subtract(right);
    }

    /// <summary>Boolean intersection. Equivalent to <see cref="Intersect(Shape)"/>.</summary>
    /// <param name="left">Left operand.</param>
    /// <param name="right">Right operand.</param>
    public static Shape operator &(Shape left, Shape right)
    {
        ArgumentNullException.ThrowIfNull(left);
        return left.Intersect(right);
    }

    // ------------------------------------------------------------------ transforms

    /// <summary>An independent copy (a new handle on a copy of the body).</summary>
    public Shape Clone()
    {
        using var l = Lease();
        nint r;
        return Produce(NativeMethods.Copy(l.Pointer, &r), r, nameof(Clone));
    }

    /// <summary>This shape translated by <paramref name="offset"/>.</summary>
    /// <param name="offset">Translation vector (a <see cref="Point3d"/>, as in MechFaber.CadKernel.OCCT).</param>
    public Shape Translated(Point3d offset) => Translated(offset.ToVector());

    /// <summary>This shape translated by <paramref name="offset"/>.</summary>
    /// <param name="offset">Translation vector.</param>
    public Shape Translated(Vector3d offset)
    {
        Span<double> m = stackalloc double[16];
        m[0] = 1;
        m[5] = 1;
        m[10] = 1;
        m[12] = offset.X;
        m[13] = offset.Y;
        m[14] = offset.Z;
        m[15] = 1;
        return Transformed(m, nameof(Translated));
    }

    /// <summary>This shape rotated about an axis, right-handed.</summary>
    /// <param name="origin">A point on the axis.</param>
    /// <param name="direction">Axis direction (a <see cref="Point3d"/>, as in MechFaber.CadKernel.OCCT). Not zero.</param>
    /// <param name="radians">Angle in radians.</param>
    public Shape Rotated(Point3d origin, Point3d direction, double radians) => Rotated(origin, direction.ToVector(), radians);

    /// <summary>This shape rotated about an axis, right-handed.</summary>
    /// <param name="origin">A point on the axis.</param>
    /// <param name="axis">Axis direction. Not zero.</param>
    /// <param name="radians">Angle in radians.</param>
    public Shape Rotated(Point3d origin, Vector3d axis, double radians)
    {
        Vector3d k = axis.Normalized();
        if (k == default)
        {
            throw new ArgumentException("The rotation axis must not be zero.", nameof(axis));
        }

        double c = Math.Cos(radians);
        double s = Math.Sin(radians);
        double t = 1 - c;

        // Column-vector rotation R (Rodrigues).
        Span<double> rot =
        [
            (t * k.X * k.X) + c, (t * k.X * k.Y) - (s * k.Z), (t * k.X * k.Z) + (s * k.Y),
            (t * k.X * k.Y) + (s * k.Z), (t * k.Y * k.Y) + c, (t * k.Y * k.Z) - (s * k.X),
            (t * k.X * k.Z) - (s * k.Y), (t * k.Y * k.Z) + (s * k.X), (t * k.Z * k.Z) + c,
        ];

        // The ABI's matrix is row-vector: rows are the images of x, y, z (Rᵀ), row 4 the
        // translation o - R o.
        Span<double> m = stackalloc double[16];
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                m[(4 * i) + j] = rot[(3 * j) + i];
            }
        }

        double[] o = [origin.X, origin.Y, origin.Z];
        for (int j = 0; j < 3; j++)
        {
            m[12 + j] = o[j] - ((rot[3 * j] * o[0]) + (rot[(3 * j) + 1] * o[1]) + (rot[(3 * j) + 2] * o[2]));
        }

        m[15] = 1;
        return Transformed(m, nameof(Rotated));
    }

    /// <summary>
    /// This shape transformed by a row-vector 4×4 matrix, row-major: rows 1–3 are the images of
    /// x, y and z, row 4 the translation (<c>p' = p·M</c>).
    /// </summary>
    /// <param name="matrix">Sixteen numbers.</param>
    public Shape Transformed(ReadOnlySpan<double> matrix) => Transformed(matrix, nameof(Transformed));

    private Shape Transformed(ReadOnlySpan<double> matrix, string operation)
    {
        if (matrix.Length != 16)
        {
            throw new ArgumentException("A transform needs 16 numbers.", nameof(matrix));
        }

        using var l = Lease();
        nint r;
        fixed (double* m = matrix)
        {
            return Produce(NativeMethods.Transformed(l.Pointer, m, &r), r, operation);
        }
    }

    // ------------------------------------------------------------------ queries

    /// <summary>Always false: a solidcore shape always holds a body. Kept for MechFaber.CadKernel.OCCT call sites.</summary>
    public bool IsNull
    {
        get
        {
            ObjectDisposedException.ThrowIf(Volatile.Read(ref _disposed) != 0, this);
            return false;
        }
    }

    /// <summary>
    /// Whether the body passes the kernel's validity check (<see cref="CheckValid"/> returns null).
    /// Cheaper than <see cref="Check"/>, which also proves the volume positive.
    /// </summary>
    public bool IsValid => CheckValid() is null;

    /// <summary>The topological kind: <see cref="ShapeType.Compound"/> for several lumps,
    /// <see cref="ShapeType.Solid"/> for one closed solid, <see cref="ShapeType.Face"/> or
    /// <see cref="ShapeType.Shell"/> for a sheet of one or more faces.</summary>
    public ShapeType Type
    {
        get
        {
            if (SolidCount > 1)
            {
                return ShapeType.Compound;
            }

            if (IsSolid)
            {
                return ShapeType.Solid;
            }

            return Count(ShapeType.Face) == 1 ? ShapeType.Face : ShapeType.Shell;
        }
    }

    /// <summary>
    /// Volume, area, centroid, exact bounds, inertia and counts. Several native calls; the
    /// counterpart of MechFaber.CadKernel.OCCT's single-call <c>Measure</c>.
    /// </summary>
    /// <param name="optimalBounds">Ignored: solidcore's bounds are always exact.</param>
    public Measurement Measure(bool optimalBounds = true)
    {
        _ = optimalBounds;
        MassProperties mass = GetMassProperties();
        BoundingBox box = GetBoundingBox();
        double[,] t = GetInertia();
        (int faces, int edges, _) = Counts();
        return new Measurement(
            mass.Volume, mass.Area, mass.Centroid, box,
            t[0, 0], t[1, 1], t[2, 2], t[0, 1], t[0, 2], t[1, 2],
            SolidCount, faces, edges, Volatile.Read(ref _mesh)?.Summary.TriangleCount ?? 0);
    }

    /// <summary>The exact tight axis-aligned box.</summary>
    /// <remarks>MechFaber.CadKernel.OCCT's loose box could be a tessellation hull; solidcore's is exact,
    /// so this and <see cref="GetOptimalBoundingBox"/> are the same call.</remarks>
    public BoundingBox GetBoundingBox()
    {
        using var l = Lease();
        BoundingBox box;
        Native.Check(NativeMethods.Bounds(l.Pointer, (double*)&box), nameof(GetBoundingBox));
        return box;
    }

    /// <summary>The exact tight box; identical to <see cref="GetBoundingBox"/>.</summary>
    /// <param name="useTriangulation">Ignored.</param>
    public BoundingBox GetOptimalBoundingBox(bool useTriangulation = false)
    {
        _ = useTriangulation;
        return GetBoundingBox();
    }

    /// <summary>The certified volume.</summary>
    public double GetVolume()
    {
        using var l = Lease();
        double v;
        Native.Check(NativeMethods.Volume(l.Pointer, &v), nameof(GetVolume));
        return v;
    }

    /// <summary>Volume, surface area and centroid in one call.</summary>
    public MassProperties GetMassProperties()
    {
        using var l = Lease();
        double* v = stackalloc double[5];
        Native.Check(NativeMethods.MassProperties(l.Pointer, v), nameof(GetMassProperties));
        return new MassProperties(v[1], v[0], new Point3d(v[2], v[3], v[4]));
    }

    /// <summary>
    /// Volume and inertia for code written against MechFaber.CadKernel.OCCT's <c>GetVolumeExact</c>:
    /// solidcore's integrals do not depend on where the body sits, so this is just
    /// <see cref="GetMassProperties"/> plus the six inertia terms (Ixx, Iyy, Izz, Ixy, Ixz, Iyz
    /// about the centroid).
    /// </summary>
    /// <param name="maxThreads">Ignored.</param>
    public (MassProperties Properties, double[] Inertia) GetVolumeExact(int maxThreads = 0)
    {
        _ = maxThreads;
        double[,] t = GetInertia();
        return (GetMassProperties(), [t[0, 0], t[1, 1], t[2, 2], t[0, 1], t[0, 2], t[1, 2]]);
    }

    /// <summary>
    /// The certified volume, for code written against MechFaber.CadKernel.OCCT's <c>GetVolumeAdaptive</c>.
    /// The kernel certifies the volume to a relative 1e-9 whatever is asked;
    /// <c>RelativeError</c> reports that bound.
    /// </summary>
    /// <param name="epsilon">Ignored.</param>
    public (double Volume, double RelativeError) GetVolumeAdaptive(double epsilon = 1e-6)
    {
        _ = epsilon;
        return (GetVolume(), 1e-9);
    }

    /// <summary>Total surface area.</summary>
    public double GetSurfaceArea() => GetMassProperties().Area;

    /// <summary>The inertia tensor about the centroid at unit density (3×3).</summary>
    public double[,] GetInertia()
    {
        using var l = Lease();
        double* v = stackalloc double[9];
        Native.Check(NativeMethods.Inertia(l.Pointer, v), nameof(GetInertia));
        var t = new double[3, 3];
        for (int i = 0; i < 9; i++)
        {
            t[i / 3, i % 3] = v[i];
        }

        return t;
    }

    /// <summary>
    /// Counts sub-entities of a kind. Faces, edges and vertices come from the body's counts,
    /// solids are its lumps, shells and wires (face loops) are counted in the record.
    /// </summary>
    /// <param name="type">Kind to count. <see cref="ShapeType.Compound"/>,
    /// <see cref="ShapeType.CompSolid"/> and <see cref="ShapeType.Shape"/> are not solidcore
    /// entities and throw.</param>
    public int Count(ShapeType type)
    {
        switch (type)
        {
            case ShapeType.Solid:
                return SolidCount;
            case ShapeType.Face:
                return Counts().Faces;
            case ShapeType.Edge:
                return Counts().Edges;
            case ShapeType.Vertex:
                return Counts().Vertices;
            case ShapeType.Shell:
            case ShapeType.Wire:
                using (var l = Lease())
                {
                    uint* n = stackalloc uint[2];
                    Native.Check(NativeMethods.ShellAndLoopCounts(l.Pointer, n), nameof(Count));
                    return (int)n[type == ShapeType.Shell ? 0 : 1];
                }

            default:
                throw new NotSupportedException($"solidcore bodies have no {type} entities to count.");
        }
    }

    /// <summary>Face, edge and vertex counts in one call.</summary>
    public (int Faces, int Edges, int Vertices) Counts()
    {
        using var l = Lease();
        uint* c = stackalloc uint[3];
        Native.Check(NativeMethods.Counts(l.Pointer, c), nameof(Counts));
        return ((int)c[0], (int)c[1], (int)c[2]);
    }

    /// <summary>Number of lumps (bounded material regions).</summary>
    public int SolidCount
    {
        get
        {
            using var l = Lease();
            uint n;
            Native.Check(NativeMethods.SolidCount(l.Pointer, &n), nameof(SolidCount));
            return (int)n;
        }
    }

    /// <summary>Whether the body is one closed manifold solid (not a sheet).</summary>
    public bool IsSolid
    {
        get
        {
            using var l = Lease();
            byte b;
            Native.Check(NativeMethods.IsSolid(l.Pointer, &b), nameof(IsSolid));
            return b != 0;
        }
    }

    /// <summary>The full soundness check: closed, valid, volume proved positive.</summary>
    /// <returns>Null when sound, else the reason.</returns>
    public string? Check()
    {
        using var l = Lease();
        byte* reason;
        Native.Check(NativeMethods.Check(l.Pointer, &reason), nameof(Check));
        return Native.TakeString(reason);
    }

    /// <summary>The validity check alone (no volume-sign proof; a fraction of <see cref="Check"/>'s cost).</summary>
    /// <returns>Null when valid, else the failure.</returns>
    public string? CheckValid()
    {
        using var l = Lease();
        byte* reason;
        Native.Check(NativeMethods.CheckValid(l.Pointer, &reason), nameof(CheckValid));
        return Native.TakeString(reason);
    }

    /// <summary>Where a point lies relative to the body.</summary>
    /// <param name="point">The point.</param>
    public PointClass Classify(Point3d point)
    {
        using var l = Lease();
        int c;
        Native.Check(NativeMethods.Classify(l.Pointer, (double*)&point, &c), nameof(Classify));
        return (PointClass)c;
    }

    /// <summary>The portable B-rep record as JSON: regions, shells, faces, edges, vertices and
    /// their geometry. Its face and edge order is the indexing every query here uses.</summary>
    public string RecordJson()
    {
        using var l = Lease();
        byte* s;
        Native.Check(NativeMethods.RecordJson(l.Pointer, &s), nameof(RecordJson));
        return Native.TakeString(s) ?? string.Empty;
    }

    /// <summary>Area and centroid of every face, by record index.</summary>
    public FaceProperties[] GetFaceProperties()
    {
        using var l = Lease();
        ScDoubles d;
        Native.Check(NativeMethods.FaceProps(l.Pointer, &d), nameof(GetFaceProperties));
        double[] v = Native.Take(d);
        var result = new FaceProperties[v.Length / 4];
        for (int i = 0; i < result.Length; i++)
        {
            result[i] = new FaceProperties(i, v[4 * i], new Point3d(v[(4 * i) + 1], v[(4 * i) + 2], v[(4 * i) + 3]));
        }

        return result;
    }

    /// <summary>Length and middle point of every edge, by record index.</summary>
    public EdgeProperties[] GetEdgeProperties()
    {
        using var l = Lease();
        ScDoubles d;
        Native.Check(NativeMethods.EdgeProps(l.Pointer, &d), nameof(GetEdgeProperties));
        double[] v = Native.Take(d);
        var result = new EdgeProperties[v.Length / 4];
        for (int i = 0; i < result.Length; i++)
        {
            result[i] = new EdgeProperties(i, v[4 * i], new Point3d(v[(4 * i) + 1], v[(4 * i) + 2], v[(4 * i) + 3]));
        }

        return result;
    }

    /// <summary>Outward unit normal of <paramref name="face"/> at the middle of <paramref name="edge"/>.</summary>
    /// <param name="edge">Record edge index.</param>
    /// <param name="face">Record face index (a face using the edge).</param>
    public Vector3d FaceNormalAtEdge(int edge, int face)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(edge);
        ArgumentOutOfRangeException.ThrowIfNegative(face);
        using var l = Lease();
        Vector3d n;
        Native.Check(NativeMethods.FaceNormalAtEdge(l.Pointer, (uint)edge, (uint)face, (double*)&n), nameof(FaceNormalAtEdge));
        return n;
    }

    /// <summary>The curve pieces of every edge, by record index.</summary>
    public Curve[][] EdgeCurves()
    {
        using var l = Lease();
        ScDoubles d;
        Native.Check(NativeMethods.EdgeCurves(l.Pointer, &d), nameof(EdgeCurves));
        double[] v = Native.Take(d);
        int edges = (int)v[0];
        var result = new Curve[edges][];
        int at = 1;
        for (int e = 0; e < edges; e++)
        {
            int pieces = (int)v[at++];
            result[e] = new Curve[pieces];
            for (int p = 0; p < pieces; p++)
            {
                result[e][p] = Curve.ReadOne(v, ref at);
            }
        }

        return result;
    }

    /// <summary>Every face the ray (half-line) crosses, nearest first.</summary>
    /// <param name="origin">Ray origin.</param>
    /// <param name="direction">Ray direction; need not be unit.</param>
    public FaceHit[] RayHits(Point3d origin, Vector3d direction)
    {
        using var l = Lease();
        return CastRay(l.Pointer, origin, direction.Normalized());
    }

    private static FaceHit[] CastRay(nint body, Point3d origin, Vector3d unit)
    {
        ScDoubles d;
        Native.Check(NativeMethods.RayHits(body, (double*)&origin, (double*)&unit, &d), nameof(RayHits));
        double[] v = Native.Take(d);
        var hits = new FaceHit[v.Length / 5];
        for (int i = 0; i < hits.Length; i++)
        {
            int k = 5 * i;
            hits[i] = new FaceHit((int)v[k], new Point3d(v[k + 1], v[k + 2], v[k + 3]), v[k + 4]);
        }

        return hits;
    }

    /// <summary>
    /// Casts a batch of rays against the exact B-rep and returns each ray's nearest hit in
    /// (<paramref name="minDistance"/>, <paramref name="maxDistance"/>] (<c>sc_intersect_rays</c>).
    /// </summary>
    /// <param name="origins">Ray origins.</param>
    /// <param name="directions">Ray directions, one per origin; need not be unit, must not be zero.</param>
    /// <param name="maxDistance">Furthest hit to report.</param>
    /// <param name="minDistance">Nearest hit to report; keep it positive for origins on the shape.</param>
    /// <returns>One <see cref="RayHit"/> per ray, with the exact outward normal.
    /// <see cref="RayHit.FaceIndex"/> is the 0-based record index.</returns>
    public RayHit[] Intersect(ReadOnlySpan<Point3d> origins, ReadOnlySpan<Vector3d> directions, double maxDistance, double minDistance = 1e-6)
    {
        if (origins.Length != directions.Length)
        {
            throw new ArgumentException("Each origin needs exactly one direction.", nameof(directions));
        }

        ArgumentOutOfRangeException.ThrowIfNegative(minDistance);
        ArgumentOutOfRangeException.ThrowIfLessThanOrEqual(maxDistance, minDistance);
        var hits = new RayHit[origins.Length];
        if (origins.IsEmpty)
        {
            return hits;
        }

        using var l = Lease();
        fixed (Point3d* o = origins)
        fixed (Vector3d* d = directions)
        fixed (RayHit* h = hits)
        {
            Native.Check(
                NativeMethods.IntersectRays(l.Pointer, (double*)o, (double*)d, (nuint)origins.Length, minDistance, maxDistance, h),
                nameof(Intersect));
        }

        return hits;
    }

    // ------------------------------------------------------------------ contact

    /// <summary>
    /// The minimum boundary distance to <paramref name="other"/>, certified to a bracket of width
    /// <paramref name="width"/>. <see cref="DistanceResult.Distance"/> is the bracket's middle;
    /// <see cref="DistanceResult.Lower"/> and <see cref="DistanceResult.Upper"/> are its proved ends.
    /// </summary>
    /// <param name="other">The shape to measure to.</param>
    /// <param name="width">Bracket width to refine to.</param>
    /// <returns>The distance. Where the kernel's search ended before the bracket was that narrow,
    /// <see cref="DistanceResult.Verdict"/> is <see cref="ContactVerdict.Undecided"/>, and the distance
    /// is known only to lie between <see cref="DistanceResult.Lower"/> and <see cref="DistanceResult.Upper"/>.</returns>
    /// <exception cref="SolidCoreException">The kernel found no upper end, so there is no distance to
    /// give (<see cref="SolidCoreException.Code"/> <c>ContactUndecided</c>).</exception>
    public DistanceResult DistanceTo(Shape other, double width = 1e-6)
    {
        ContactResult c = Decided(Distance(other, width), width);
        double distance = c.Upper <= 0.0 ? 0.0 : Math.Max(0.0, 0.5 * (c.Lower + c.Upper));
        return new DistanceResult(distance, c.PointOnFirst, c.PointOnSecond) { Lower = c.Lower, Upper = c.Upper, Verdict = c.Verdict };
    }

    /// <summary><paramref name="c"/> when its bracket has two ends; else refused, with the bracket.</summary>
    internal static ContactResult Decided(ContactResult c, double width) =>
        double.IsFinite(c.Lower) && double.IsFinite(c.Upper)
            ? c
            : throw new SolidCoreException(1, "ContactUndecided", nameof(DistanceTo),
                string.Create(System.Globalization.CultureInfo.InvariantCulture, $"the kernel did not decide the distance to {width:g}: it is between {c.Lower:g} and {c.Upper:g}"));

    /// <summary>Certified boundary distance bracket (<c>sc_distance</c>). Look at
    /// <see cref="ContactResult.Verdict"/>: <see cref="ContactVerdict.Undecided"/> means the bracket is
    /// wider than asked, and its upper end may be infinite.</summary>
    /// <param name="other">The other shape.</param>
    /// <param name="width">Bracket width to refine to.</param>
    public ContactResult Distance(Shape other, double width = 1e-6) =>
        Contact(other, width, static (a, b, w, v, n) => NativeMethods.Distance(a, b, w, v, n), nameof(Distance));

    /// <summary>Whether the shapes meet within <paramref name="tolerance"/> (<c>sc_meets</c>).</summary>
    /// <param name="other">The other shape.</param>
    /// <param name="tolerance">Contact tolerance.</param>
    public ContactResult Meets(Shape other, double tolerance = 1e-6) =>
        Contact(other, tolerance, static (a, b, w, v, n) => NativeMethods.Meets(a, b, w, v, n), nameof(Meets));

    /// <summary><see cref="ContactVerdict.Yes"/> when no interior overlap is proved, <see cref="ContactVerdict.No"/>
    /// when overlap is proved.</summary>
    /// <param name="other">The other shape.</param>
    public ContactVerdict InteriorsDisjoint(Shape other)
    {
        ArgumentNullException.ThrowIfNull(other);
        using var mine = Lease();
        using var theirs = other.Lease();
        byte* verdict;
        Native.Check(NativeMethods.InteriorsDisjoint(mine.Pointer, theirs.Pointer, &verdict), nameof(InteriorsDisjoint));
        return ParseVerdict(Native.TakeString(verdict));
    }

    private delegate int ContactCall(nint a, nint b, double x, byte** verdict, double* numbers);

    private ContactResult Contact(Shape other, double x, ContactCall call, string operation)
    {
        ArgumentNullException.ThrowIfNull(other);
        using var mine = Lease();
        using var theirs = other.Lease();
        byte* verdict;
        double* n = stackalloc double[8];
        Native.Check(call(mine.Pointer, theirs.Pointer, x, &verdict, n), operation);
        return new ContactResult(
            ParseVerdict(Native.TakeString(verdict)), n[0], n[1], new Point3d(n[2], n[3], n[4]), new Point3d(n[5], n[6], n[7]));
    }

    private static ContactVerdict ParseVerdict(string? v) => v switch
    {
        "yes" => ContactVerdict.Yes,
        "no" => ContactVerdict.No,
        _ => ContactVerdict.Undecided,
    };

    // ------------------------------------------------------------------ meshing, drawing

    /// <summary>
    /// Tessellates this shape (<c>sc_mesh_full</c>): positions, per-vertex normals, triangles,
    /// and one <see cref="MeshFaceRange"/> per record face (<see cref="TriangleMesh.GetFaceRanges"/>).
    /// The mesh is a standalone managed snapshot; the shape remembers its tolerance and summary
    /// (<see cref="GetMeshSummary"/>), as MechFaber.CadKernel.OCCT cached the triangulation.
    /// </summary>
    /// <param name="options">Quality. Null re-meshes at the tolerance this shape was last meshed at
    /// (the same triangles: the mesher is deterministic), as MechFaber.CadKernel.OCCT's null read back the
    /// cached triangulation; a shape never meshed gets <see cref="MeshingOptions.Default"/>. Only
    /// the chord tolerance is used (see <see cref="MeshingOptions"/>).</param>
    /// <exception cref="SolidCoreException">Kind <see cref="SolidCoreErrorKind.MeshFailed"/> when a face could not be meshed.</exception>
    public TriangleMesh Tessellate(MeshingOptions? options = null)
    {
        double chord = options is null && MeshedChord is double meshed
            ? meshed
            : (options ?? MeshingOptions.Default).ChordFor(GetBoundingBox());
        TriangleMesh mesh = TessellateAt(chord);
        Remember(chord, mesh);
        return mesh;
    }

    /// <summary>Meshes at an absolute chord tolerance (<c>sc_mesh_full</c>).</summary>
    private TriangleMesh TessellateAt(double chord)
    {
        using var l = Lease();
        ScDoubles positions;
        ScDoubles normals;
        ScUInts triangles;
        ScArray ranges;
        Native.Check(NativeMethods.MeshFull(l.Pointer, chord, &positions, &normals, &triangles, &ranges), nameof(Tessellate));

        // Each Take frees its buffer; the nesting frees every one even if a copy throws.
        double[] xyz;
        double[] nrm;
        int[] indices;
        MeshFaceRange[] faceRanges;
        try
        {
            xyz = Native.Take(positions);
        }
        finally
        {
            try
            {
                nrm = Native.Take(normals);
            }
            finally
            {
                try
                {
                    indices = Native.Take(triangles);
                }
                finally
                {
                    faceRanges = ranges.Take<MeshFaceRange>(&NativeMethods.FaceRangesFree);
                }
            }
        }

        return new TriangleMesh(xyz, nrm, indices, faceRanges);
    }

    /// <summary>Tessellates exactly as asked. <paramref name="force"/> is ignored: unlike
    /// MechFaber.CadKernel.OCCT's, <see cref="Tessellate(MeshingOptions?)"/> never hands back an older, finer mesh.</summary>
    /// <param name="options">Quality.</param>
    /// <param name="force">Ignored.</param>
    public TriangleMesh Tessellate(MeshingOptions? options, bool force)
    {
        _ = force;
        return Tessellate(options);
    }

    /// <summary>
    /// Hidden-line drawing viewed along <paramref name="viewDirection"/>, as the kernel's JSON
    /// (<c>solidcore_ops::hlr::Drawing</c>: visible and hidden edges projected into the view).
    /// </summary>
    /// <param name="viewDirection">Direction the viewer looks along.</param>
    /// <param name="up">Up direction of the view.</param>
    public string HiddenLines(Vector3d viewDirection, Vector3d up)
    {
        using var l = Lease();
        byte* s;
        Native.Check(NativeMethods.HlrJson(l.Pointer, (double*)&viewDirection, (double*)&up, &s), nameof(HiddenLines));
        return Native.TakeString(s) ?? string.Empty;
    }

    /// <summary>
    /// Hidden-line drawing of several shapes seen together along <paramref name="viewDirection"/>,
    /// as the kernel's JSON (<c>solidcore_ops::hlr::Drawing</c>): each shape hides the others' lines;
    /// a line's <c>placement</c> is its shape's index, and edges between tangent faces carry
    /// <c>"tangent": true</c>.
    /// </summary>
    /// <param name="shapes">The shapes, in the order <c>placement</c> refers to.</param>
    /// <param name="viewDirection">Direction the viewer looks along.</param>
    /// <param name="up">Up direction of the view.</param>
    public static string HiddenLines(IEnumerable<Shape> shapes, Vector3d viewDirection, Vector3d up)
    {
        ArgumentNullException.ThrowIfNull(shapes);
        Shape[] items = [.. shapes];
        using var leases = new LeaseSet(items, nameof(shapes));
        byte* s;
        fixed (nint* bodies = leases.Pointers)
        {
            Native.Check(NativeMethods.HlrSceneJson(bodies, (nuint)items.Length, (double*)&viewDirection, (double*)&up, &s), nameof(HiddenLines));
        }

        return Native.TakeString(s) ?? string.Empty;
    }

    // ------------------------------------------------------------------ lifetime

    /// <inheritdoc />
    public void Dispose()
    {
        if (Interlocked.Exchange(ref _disposed, 1) != 0)
        {
            return;
        }

        _handle.Dispose();
    }

    private HandleLease Lease()
    {
        ObjectDisposedException.ThrowIf(Volatile.Read(ref _disposed) != 0, this);
        return new HandleLease(_handle);
    }

    /// <summary>The handle, for callers that hold several borrows at once (<see cref="LeaseSet"/>).</summary>
    internal SafeHandle AcquireHandle()
    {
        ObjectDisposedException.ThrowIf(Volatile.Read(ref _disposed) != 0, this);
        return _handle;
    }

    /// <summary>Checks a status and adopts the body it produced.</summary>
    internal static Shape Produce(int status, nint pointer, string operation)
    {
        Native.Check(status, operation);
        if (pointer == nint.Zero)
        {
            throw new SolidCoreException(SolidCoreErrorKind.Unknown, $"{operation} reported success but returned no body.");
        }

        return new Shape(ShapeHandle.Adopt(pointer));
    }

    /// <summary>Adopts a body pointer the library returned (already checked).</summary>
    internal static Shape Adopt(nint pointer) => new(ShapeHandle.Adopt(pointer));

    /// <summary>Two unit vectors spanning the plane normal to <paramref name="normal"/>.</summary>
    internal static (Vector3d U, Vector3d V) PlaneAxes(Vector3d normal)
    {
        Vector3d n = normal.Normalized();
        if (n == default)
        {
            throw new ArgumentException("A plane normal must not be zero.", nameof(normal));
        }

        Vector3d u = n.AnyPerpendicular();
        return (u, n.Cross(u));
    }
}
