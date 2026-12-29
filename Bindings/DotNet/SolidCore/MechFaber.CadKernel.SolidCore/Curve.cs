using System.Runtime.InteropServices;
using MechFaber.CadKernel.SolidCore.Interop;

namespace MechFaber.CadKernel.SolidCore;

/// <summary>
/// A bounded 3D curve as solidcore takes and returns it: a <see cref="Line"/>, an
/// <see cref="Arc"/> or a <see cref="Nurbs"/>. Profiles, paths and boundaries for the
/// curve-based modelling operations on <see cref="Shape"/> are lists of these.
/// </summary>
/// <remarks>Not in MechFaber.CadKernel.OCCT, which builds only from primitives and files.</remarks>
public abstract record Curve
{
    private protected Curve()
    {
    }

    internal abstract int Kind { get; }

    internal abstract void Write(List<double> data);

    /// <summary>A straight segment.</summary>
    /// <param name="start">Start point.</param>
    /// <param name="end">End point.</param>
    public static Line LineBetween(Point3d start, Point3d end) => new(start, end);

    /// <summary>A full circle, as an arc from 0 to 2π.</summary>
    /// <param name="center">Centre.</param>
    /// <param name="axis">Normal of the circle's plane; the arc runs counter-clockwise about it.</param>
    /// <param name="radius">Radius.</param>
    public static Arc Circle(Point3d center, Vector3d axis, double radius) =>
        new(center, axis, axis.AnyPerpendicular(), radius, 0.0, 2.0 * Math.PI);

    /// <summary>
    /// A closed polygon through <paramref name="points"/> (the last point joins the first).
    /// </summary>
    /// <param name="points">Corners, at least three.</param>
    public static Curve[] Polygon(params ReadOnlySpan<Point3d> points)
    {
        if (points.Length < 3)
        {
            throw new ArgumentException("A polygon needs at least three points.", nameof(points));
        }

        var result = new Curve[points.Length];
        for (int i = 0; i < points.Length; i++)
        {
            result[i] = new Line(points[i], points[(i + 1) % points.Length]);
        }

        return result;
    }

    /// <summary>An axis-aligned rectangle in the plane z = <paramref name="z"/>, counter-clockwise seen from +Z.</summary>
    /// <param name="x0">Minimum x.</param>
    /// <param name="y0">Minimum y.</param>
    /// <param name="x1">Maximum x.</param>
    /// <param name="y1">Maximum y.</param>
    /// <param name="z">Plane height.</param>
    public static Curve[] Rectangle(double x0, double y0, double x1, double y1, double z = 0.0) =>
        Polygon(new Point3d(x0, y0, z), new Point3d(x1, y0, z), new Point3d(x1, y1, z), new Point3d(x0, y1, z));

    /// <summary>
    /// The interpolating spline through <paramref name="points"/> (<c>sc_spline_through</c>).
    /// </summary>
    /// <param name="points">Points to pass through, in order.</param>
    /// <param name="degree">Spline degree (3 is cubic).</param>
    /// <param name="startTangent">Tangent at the start, or null for free.</param>
    /// <param name="endTangent">Tangent at the end, or null for free.</param>
    public static unsafe Nurbs SplineThrough(
        ReadOnlySpan<Point3d> points, int degree = 3, Vector3d? startTangent = null, Vector3d? endTangent = null)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(degree, 1);
        Vector3d s = startTangent.GetValueOrDefault();
        Vector3d e = endTangent.GetValueOrDefault();
        ScDoubles result;
        fixed (Point3d* p = points)
        {
            Native.Check(
                NativeMethods.SplineThrough(
                    (double*)p, (nuint)points.Length, (uint)degree,
                    startTangent.HasValue ? (double*)&s : null,
                    endTangent.HasValue ? (double*)&e : null,
                    &result),
                nameof(SplineThrough));
        }

        Curve[] curves = Unpack(Native.Take(result));
        return curves.Length == 1 && curves[0] is Nurbs n
            ? n
            : throw new SolidCoreException(SolidCoreErrorKind.Unknown, "SplineThrough returned no NURBS curve.");
    }

    /// <summary>
    /// The exact offset of this planar curve in its plane (<c>sc_offset_curve</c>). Arcs are
    /// taken as NURBS: call it on <see cref="Arc.ToNurbs"/>.
    /// </summary>
    /// <param name="distance">Offset distance.</param>
    /// <param name="left">Offset to the left of the direction of travel about the plane normal.</param>
    /// <param name="tolerance">Fit tolerance for offsets that are not exact in closed form.</param>
    /// <returns>The offset pieces and the plane normal used.</returns>
    public unsafe (Curve[] Pieces, Vector3d Normal) OffsetInPlane(double distance, bool left = true, double tolerance = 1e-6)
    {
        using var buffer = new CurveBuffer([this]);
        ScDoubles result;
        Vector3d normal;
        Native.Check(
            NativeMethods.OffsetCurve(buffer.Curves[0], distance, Native.Bool(left), tolerance, &result, (double*)&normal),
            nameof(OffsetInPlane));
        return (Unpack(Native.Take(result)), normal);
    }

    /// <summary>Reads curves packed as <c>kind len data[len]</c> per curve.</summary>
    internal static Curve[] Unpack(ReadOnlySpan<double> packed)
    {
        var curves = new List<Curve>();
        int at = 0;
        while (at < packed.Length)
        {
            curves.Add(ReadOne(packed, ref at));
        }

        return [.. curves];
    }

    internal static Curve ReadOne(ReadOnlySpan<double> packed, ref int at)
    {
        int kind = (int)packed[at];
        int len = (int)packed[at + 1];
        ReadOnlySpan<double> d = packed.Slice(at + 2, len);
        at += 2 + len;
        return kind switch
        {
            0 => new Line(new Point3d(d[0], d[1], d[2]), new Point3d(d[3], d[4], d[5])),
            1 => new Arc(new Point3d(d[0], d[1], d[2]), new Vector3d(d[3], d[4], d[5]), new Vector3d(d[6], d[7], d[8]), d[9], d[10], d[11]),
            2 => ReadNurbs(d),
            _ => throw new SolidCoreException(SolidCoreErrorKind.Unknown, $"Unknown curve kind {kind} from the kernel."),
        };
    }

    private static Nurbs ReadNurbs(ReadOnlySpan<double> d)
    {
        int degree = (int)d[0];
        int count = (int)d[1];
        var points = new Point3d[count];
        var weights = new double[count];
        for (int i = 0; i < count; i++)
        {
            int k = 2 + (4 * i);
            points[i] = new Point3d(d[k], d[k + 1], d[k + 2]);
            weights[i] = d[k + 3];
        }

        return new Nurbs(degree, points, weights, d[(2 + (4 * count))..].ToArray());
    }
}

/// <summary>A straight segment from <paramref name="Start"/> to <paramref name="End"/> (ABI kind 0).</summary>
/// <param name="Start">Start point.</param>
/// <param name="End">End point.</param>
public sealed record Line(Point3d Start, Point3d End) : Curve
{
    internal override int Kind => 0;

    internal override void Write(List<double> data) =>
        data.AddRange([Start.X, Start.Y, Start.Z, End.X, End.Y, End.Z]);
}

/// <summary>
/// A circular arc (ABI kind 1): counter-clockwise about <paramref name="Axis"/> from
/// <paramref name="Reference"/>, angles in radians.
/// </summary>
/// <param name="Center">Centre.</param>
/// <param name="Axis">Normal of the arc's plane.</param>
/// <param name="Reference">Direction of angle 0, in the plane.</param>
/// <param name="Radius">Radius.</param>
/// <param name="StartAngle">Start angle.</param>
/// <param name="EndAngle">End angle.</param>
public sealed record Arc(Point3d Center, Vector3d Axis, Vector3d Reference, double Radius, double StartAngle, double EndAngle) : Curve
{
    internal override int Kind => 1;

    internal override void Write(List<double> data) =>
        data.AddRange([
            Center.X, Center.Y, Center.Z, Axis.X, Axis.Y, Axis.Z, Reference.X, Reference.Y, Reference.Z,
            Radius, StartAngle, EndAngle,
        ]);

    /// <summary>The point at angle <paramref name="t"/>.</summary>
    /// <param name="t">Angle in radians.</param>
    public Point3d PointAt(double t)
    {
        (Vector3d x, Vector3d y) = Frame();
        return Center + (((x * Math.Cos(t)) + (y * Math.Sin(t))) * Radius);
    }

    /// <summary>
    /// The exact rational quadratic NURBS of this arc. Surface operations (<see cref="Shape.Ruled"/>,
    /// <see cref="Shape.Fill"/>, <see cref="Shape.Network"/>) take arcs in this form.
    /// </summary>
    public Nurbs ToNurbs()
    {
        double sweep = EndAngle - StartAngle;
        int segments = Math.Max(1, (int)Math.Ceiling((Math.Abs(sweep) / (Math.PI / 2.0)) - 1e-12));
        double step = sweep / segments;
        double w = Math.Cos(step / 2.0);
        (Vector3d x, Vector3d y) = Frame();
        var points = new List<Point3d>();
        var weights = new List<double>();
        var knots = new List<double> { 0, 0, 0 };
        for (int i = 0; i < segments; i++)
        {
            double a0 = StartAngle + (i * step);
            double am = a0 + (step / 2.0);
            if (i == 0)
            {
                points.Add(Center + (((x * Math.Cos(a0)) + (y * Math.Sin(a0))) * Radius));
                weights.Add(1.0);
            }

            points.Add(Center + (((x * Math.Cos(am)) + (y * Math.Sin(am))) * (Radius / w)));
            weights.Add(w);
            double a1 = a0 + step;
            points.Add(Center + (((x * Math.Cos(a1)) + (y * Math.Sin(a1))) * Radius));
            weights.Add(1.0);
            if (i < segments - 1)
            {
                double k = (double)(i + 1) / segments;
                knots.Add(k);
                knots.Add(k);
            }
        }

        knots.AddRange([1, 1, 1]);
        return new Nurbs(2, [.. points], [.. weights], [.. knots]);
    }

    private (Vector3d X, Vector3d Y) Frame()
    {
        Vector3d z = Axis.Normalized();
        Vector3d x = (Reference - (z * Reference.Dot(z))).Normalized();
        return (x, z.Cross(x));
    }
}

/// <summary>
/// A NURBS curve (ABI kind 2): control points in Cartesian coordinates with their weights, and
/// the full knot vector (clamped: <c>count + degree + 1</c> knots).
/// </summary>
/// <param name="Degree">Degree.</param>
/// <param name="ControlPoints">Control points.</param>
/// <param name="Weights">One weight per control point (all 1 for a non-rational spline).</param>
/// <param name="Knots">Knot vector.</param>
public sealed record Nurbs(int Degree, IReadOnlyList<Point3d> ControlPoints, IReadOnlyList<double> Weights, IReadOnlyList<double> Knots) : Curve
{
    /// <summary>A non-rational B-spline (all weights 1).</summary>
    /// <param name="degree">Degree.</param>
    /// <param name="controlPoints">Control points.</param>
    /// <param name="knots">Knot vector.</param>
    public static Nurbs BSpline(int degree, IReadOnlyList<Point3d> controlPoints, IReadOnlyList<double> knots) =>
        new(degree, controlPoints, [.. Enumerable.Repeat(1.0, controlPoints.Count)], knots);

    internal override int Kind => 2;

    internal override void Write(List<double> data)
    {
        if (Weights.Count != ControlPoints.Count)
        {
            throw new ArgumentException("A NURBS curve needs one weight per control point.");
        }

        data.Add(Degree);
        data.Add(ControlPoints.Count);
        for (int i = 0; i < ControlPoints.Count; i++)
        {
            Point3d p = ControlPoints[i];
            data.AddRange([p.X, p.Y, p.Z, Weights[i]]);
        }

        data.AddRange(Knots);
    }
}

/// <summary>
/// Curves laid out as <c>ScCurve</c> records over one block of native memory, valid until
/// disposed. Native memory (not pinned arrays) so the records can be passed by value or array.
/// </summary>
internal sealed unsafe class CurveBuffer : IDisposable
{
    private double* _data;
    private ScCurve* _curves;

    internal CurveBuffer(IEnumerable<Curve> curves)
    {
        ArgumentNullException.ThrowIfNull(curves);
        var data = new List<double>();
        var spans = new List<(int Kind, int Start, int Length)>();
        foreach (Curve? c in curves)
        {
            if (c is null)
            {
                throw new ArgumentException("A curve list holds a null curve.", nameof(curves));
            }

            int start = data.Count;
            c.Write(data);
            spans.Add((c.Kind, start, data.Count - start));
        }

        Count = spans.Count;
        _data = (double*)NativeMemory.Alloc((nuint)Math.Max(1, data.Count), sizeof(double));
        _curves = (ScCurve*)NativeMemory.Alloc((nuint)Math.Max(1, spans.Count), (nuint)sizeof(ScCurve));
        CollectionsMarshal.AsSpan(data).CopyTo(new Span<double>(_data, data.Count));
        for (int i = 0; i < spans.Count; i++)
        {
            _curves[i] = new ScCurve { Kind = spans[i].Kind, Data = _data + spans[i].Start, Len = (nuint)spans[i].Length };
        }
    }

    internal int Count { get; }

    internal ScCurve* Pointer => _curves;

    internal Span<ScCurve> Curves => new(_curves, Count);

    public void Dispose()
    {
        NativeMemory.Free(_data);
        NativeMemory.Free(_curves);
        _data = null;
        _curves = null;
    }
}
