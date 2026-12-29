using MechFaber.CadKernel.SolidCore.Interop;

namespace MechFaber.CadKernel.SolidCore;

/// <summary>Curve-based modelling and features: what solidcore adds over MechFaber.CadKernel.OCCT.</summary>
public sealed unsafe partial class Shape
{
    // ------------------------------------------------------------------ from curves

    /// <summary>Planar face(s) bounded by closed loops of curves; inner loops become holes. A sheet.</summary>
    /// <param name="loops">The loops' curves, end to end.</param>
    public static Shape PlanarFace(IEnumerable<Curve> loops)
    {
        using var c = new CurveBuffer(loops);
        nint r;
        return Produce(NativeMethods.PlanarFace(c.Pointer, (nuint)c.Count, &r), r, nameof(PlanarFace));
    }

    /// <summary>Extrudes a closed planar profile.</summary>
    /// <param name="profile">The profile's curves, a closed loop (and any hole loops).</param>
    /// <param name="direction">Extrusion direction.</param>
    /// <param name="distance">Distance along it.</param>
    /// <param name="draftRadians">Draft angle in radians (0 for a straight prism).</param>
    /// <param name="cap">Cap the ends into a solid; false gives a sheet.</param>
    public static Shape Extrude(IEnumerable<Curve> profile, Vector3d direction, double distance, double draftRadians = 0.0, bool cap = true)
    {
        using var c = new CurveBuffer(profile);
        nint r;
        return Produce(
            NativeMethods.Extrude(c.Pointer, (nuint)c.Count, (double*)&direction, distance, draftRadians, Native.Bool(cap), &r),
            r, nameof(Extrude));
    }

    /// <summary>Revolves a planar profile about an axis.</summary>
    /// <param name="profile">The profile's curves.</param>
    /// <param name="origin">A point on the axis.</param>
    /// <param name="axis">Axis direction.</param>
    /// <param name="radians">Angle (2π for a full revolution).</param>
    /// <param name="cap">Cap a partial revolution into a solid.</param>
    public static Shape Revolve(IEnumerable<Curve> profile, Point3d origin, Vector3d axis, double radians, bool cap = true)
    {
        using var c = new CurveBuffer(profile);
        nint r;
        return Produce(
            NativeMethods.Revolve(c.Pointer, (nuint)c.Count, (double*)&origin, (double*)&axis, radians, Native.Bool(cap), &r),
            r, nameof(Revolve));
    }

    /// <summary>Sweeps a profile along a path.</summary>
    /// <param name="profile">The profile's curves.</param>
    /// <param name="path">The path's curves, end to end.</param>
    /// <param name="frame">How the profile is carried.</param>
    /// <param name="up">The kept "up" for <see cref="SweepFrame.Upright"/> (default +Z).</param>
    /// <param name="cap">Cap the ends.</param>
    public static Shape Sweep(IEnumerable<Curve> profile, IEnumerable<Curve> path, SweepFrame frame = SweepFrame.Follow, Vector3d? up = null, bool cap = true)
    {
        using var p = new CurveBuffer(profile);
        using var q = new CurveBuffer(path);
        Vector3d u = up.GetValueOrDefault();
        nint r;
        return Produce(
            NativeMethods.Sweep(p.Pointer, (nuint)p.Count, q.Pointer, (nuint)q.Count, (int)frame, up.HasValue ? (double*)&u : null, Native.Bool(cap), &r),
            r, nameof(Sweep));
    }

    /// <summary>Lofts through sections, each a closed loop of curves, in order.</summary>
    /// <param name="sections">The sections.</param>
    /// <param name="degree">Degree across the sections; 1 is ruled.</param>
    /// <param name="cap">Cap the ends.</param>
    public static Shape Loft(IEnumerable<IEnumerable<Curve>> sections, int degree = 3, bool cap = true)
    {
        ArgumentNullException.ThrowIfNull(sections);
        ArgumentOutOfRangeException.ThrowIfLessThan(degree, 1);
        var all = new List<Curve>();
        var counts = new List<uint>();
        foreach (IEnumerable<Curve> s in sections)
        {
            int before = all.Count;
            all.AddRange(s);
            counts.Add((uint)(all.Count - before));
        }

        using var c = new CurveBuffer(all);
        uint[] countArray = [.. counts];
        nint r;
        fixed (uint* n = countArray)
        {
            return Produce(NativeMethods.Loft(c.Pointer, n, (nuint)countArray.Length, (uint)degree, Native.Bool(cap), &r), r, nameof(Loft));
        }
    }

    /// <summary>A ruled sheet between two curves. Arcs must be given as NURBS (<see cref="Arc.ToNurbs"/>).</summary>
    /// <param name="a">First curve.</param>
    /// <param name="b">Second curve.</param>
    public static Shape Ruled(Curve a, Curve b)
    {
        ArgumentNullException.ThrowIfNull(a);
        ArgumentNullException.ThrowIfNull(b);
        using var c = new CurveBuffer([a, b]);
        nint r;
        return Produce(NativeMethods.Ruled(c.Curves[0], c.Curves[1], &r), r, nameof(Ruled));
    }

    /// <summary>A sheet filling 3, 4 or more boundary curves that meet end to end (arcs as NURBS).</summary>
    /// <param name="boundary">The boundary curves.</param>
    public static Shape Fill(IEnumerable<Curve> boundary)
    {
        using var c = new CurveBuffer(boundary);
        nint r;
        return Produce(NativeMethods.Fill(c.Pointer, (nuint)c.Count, &r), r, nameof(Fill));
    }

    /// <summary>A Gordon surface through a network of u and v curves (arcs as NURBS).</summary>
    /// <param name="uCurves">Curves in one direction.</param>
    /// <param name="vCurves">Curves crossing them.</param>
    public static Shape Network(IEnumerable<Curve> uCurves, IEnumerable<Curve> vCurves)
    {
        using var u = new CurveBuffer(uCurves);
        using var v = new CurveBuffer(vCurves);
        nint r;
        return Produce(NativeMethods.Network(u.Pointer, (nuint)u.Count, v.Pointer, (nuint)v.Count, &r), r, nameof(Network));
    }

    /// <summary>A B-spline sheet from a grid of points, as its control net or interpolated.</summary>
    /// <param name="points">Points, [row, column]; at least 4 × 4 (a cubic in each direction).</param>
    /// <param name="interpolate">Pass through the points instead of using them as control points.</param>
    public static Shape GridSurface(Point3d[,] points, bool interpolate = false)
    {
        ArgumentNullException.ThrowIfNull(points);
        int rows = points.GetLength(0);
        int cols = points.GetLength(1);
        var flat = new Point3d[rows * cols];
        for (int i = 0; i < rows; i++)
        {
            for (int j = 0; j < cols; j++)
            {
                flat[(i * cols) + j] = points[i, j];
            }
        }

        nint r;
        fixed (Point3d* p = flat)
        {
            return Produce(NativeMethods.GridSurface((double*)p, (ulong)rows, (ulong)cols, Native.Bool(interpolate), &r), r, nameof(GridSurface));
        }
    }

    /// <summary>
    /// A screw sweep (a thread) of a closed polygon given as (radius, axial) pairs about an axis.
    /// </summary>
    /// <param name="section">The section's corners as (radial, axial) offsets from <paramref name="origin"/>.</param>
    /// <param name="origin">A point on the axis.</param>
    /// <param name="axis">Axis direction.</param>
    /// <param name="radial">The radial direction the section is drawn in.</param>
    /// <param name="pitch">Advance per turn.</param>
    /// <param name="turns">Number of turns.</param>
    public static Shape Screw(IReadOnlyList<(double Radius, double Axial)> section, Point3d origin, Vector3d axis, Vector3d radial, double pitch, double turns)
    {
        ArgumentNullException.ThrowIfNull(section);
        var flat = new double[2 * section.Count];
        for (int i = 0; i < section.Count; i++)
        {
            flat[2 * i] = section[i].Radius;
            flat[(2 * i) + 1] = section[i].Axial;
        }

        nint r;
        fixed (double* s = flat)
        {
            return Produce(
                NativeMethods.Screw(s, (nuint)section.Count, (double*)&origin, (double*)&axis, (double*)&radial, pitch, turns, &r),
                r, nameof(Screw));
        }
    }

    // ------------------------------------------------------------------ blends

    /// <summary>Rounds every edge with a constant radius.</summary>
    /// <param name="radius">Fillet radius.</param>
    public Shape Fillet(double radius) => Fillet(radius, Enumerable.Range(0, Counts().Edges));

    /// <summary>Rounds the given edges with a constant radius.</summary>
    /// <param name="radius">Fillet radius.</param>
    /// <param name="edges">Record edge indices.</param>
    public Shape Fillet(double radius, IEnumerable<int> edges)
    {
        uint[] e = Native.Indices(edges, nameof(edges));
        using var l = Lease();
        nint r;
        fixed (uint* p = e)
        {
            return Produce(NativeMethods.Fillet(l.Pointer, p, (nuint)e.Length, radius, &r), r, nameof(Fillet));
        }
    }

    /// <summary>Variable-radius fillet of one edge: radii at evenly spaced stations from the end
    /// nearer <paramref name="start"/>.</summary>
    /// <param name="edge">Record edge index.</param>
    /// <param name="start">A point near the end the first radius applies to.</param>
    /// <param name="radii">Radii, at least two.</param>
    public Shape FilletVariable(int edge, Point3d start, ReadOnlySpan<double> radii)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(edge);
        using var l = Lease();
        nint r;
        fixed (double* p = radii)
        {
            return Produce(NativeMethods.FilletVariable(l.Pointer, (uint)edge, (double*)&start, p, (nuint)radii.Length, &r), r, nameof(FilletVariable));
        }
    }

    /// <summary>Equal-distance chamfer of every edge.</summary>
    /// <param name="distance">Chamfer distance.</param>
    public Shape Chamfer(double distance) => Chamfer(distance, Enumerable.Range(0, Counts().Edges));

    /// <summary>Equal-distance chamfer of the given edges.</summary>
    /// <param name="distance">Chamfer distance.</param>
    /// <param name="edges">Record edge indices.</param>
    public Shape Chamfer(double distance, IEnumerable<int> edges)
    {
        uint[] e = Native.Indices(edges, nameof(edges));
        using var l = Lease();
        nint r;
        fixed (uint* p = e)
        {
            return Produce(NativeMethods.Chamfer(l.Pointer, p, (nuint)e.Length, distance, double.NaN, null, &r), r, nameof(Chamfer));
        }
    }

    /// <summary>Two-distance chamfer: <paramref name="distance1"/> measured along face
    /// <c>alongFaces[i]</c> of edge i, <paramref name="distance2"/> along the other face.</summary>
    /// <param name="distance1">Distance along the named face.</param>
    /// <param name="distance2">Distance along the other face.</param>
    /// <param name="edges">Record edge indices.</param>
    /// <param name="alongFaces">One record face index per edge.</param>
    public Shape Chamfer(double distance1, double distance2, IReadOnlyList<int> edges, IReadOnlyList<int> alongFaces)
    {
        uint[] e = Native.Indices(edges, nameof(edges));
        uint[] f = Native.Indices(alongFaces, nameof(alongFaces));
        if (e.Length != f.Length)
        {
            throw new ArgumentException("One face per edge is required.", nameof(alongFaces));
        }

        using var l = Lease();
        nint r;
        fixed (uint* pe = e)
        fixed (uint* pf = f)
        {
            return Produce(NativeMethods.Chamfer(l.Pointer, pe, (nuint)e.Length, distance1, distance2, pf, &r), r, nameof(Chamfer));
        }
    }

    /// <summary>Distance-angle chamfer: <paramref name="distance"/> along face <c>alongFaces[i]</c>
    /// and <paramref name="radians"/> to it.</summary>
    /// <param name="distance">Distance along the named face.</param>
    /// <param name="radians">Angle to that face.</param>
    /// <param name="edges">Record edge indices.</param>
    /// <param name="alongFaces">One record face index per edge.</param>
    public Shape ChamferAngle(double distance, double radians, IReadOnlyList<int> edges, IReadOnlyList<int> alongFaces)
    {
        uint[] e = Native.Indices(edges, nameof(edges));
        uint[] f = Native.Indices(alongFaces, nameof(alongFaces));
        if (e.Length != f.Length)
        {
            throw new ArgumentException("One face per edge is required.", nameof(alongFaces));
        }

        using var l = Lease();
        nint r;
        fixed (uint* pe = e)
        fixed (uint* pf = f)
        {
            return Produce(NativeMethods.ChamferAngle(l.Pointer, pe, pf, (nuint)e.Length, distance, radians, &r), r, nameof(ChamferAngle));
        }
    }

    // ------------------------------------------------------------------ offsets

    /// <summary>Hollows the solid inward with wall <paramref name="thickness"/>, removing the open faces;
    /// the faces meet in mitres (<see cref="JoinType.Intersection"/>).</summary>
    /// <param name="thickness">Wall thickness (its sign is ignored: the wall goes inward).</param>
    /// <param name="openFaces">Record face indices to remove.</param>
    public Shape Shell(double thickness, IEnumerable<int> openFaces)
    {
        uint[] f = Native.Indices(openFaces, nameof(openFaces));
        using var l = Lease();
        nint r;
        fixed (uint* p = f)
        {
            return Produce(NativeMethods.Shell(l.Pointer, p, (nuint)f.Length, thickness, &r), r, nameof(Shell));
        }
    }

    /// <summary>Hollows the solid inward with wall <paramref name="thickness"/>, removing the open faces,
    /// the gaps the wall opens at concave edges and vertices closed by <paramref name="join"/>
    /// (OpenCascade's <c>BRepOffsetAPI_MakeThickSolid</c> join).</summary>
    /// <param name="thickness">Wall thickness (its sign is ignored: the wall goes inward).</param>
    /// <param name="openFaces">Record face indices to remove.</param>
    /// <param name="join">Rounded (<see cref="JoinType.Arc"/>, OpenCascade's default) or mitred.</param>
    public Shape Shell(double thickness, IEnumerable<int> openFaces, JoinType join)
    {
        uint[] f = Native.Indices(openFaces, nameof(openFaces));
        using var l = Lease();
        nint r;
        fixed (uint* p = f)
        {
            return Produce(NativeMethods.ShellJoin(l.Pointer, p, (nuint)f.Length, thickness, (uint)join, &r), r, nameof(Shell));
        }
    }

    /// <summary>Offsets every face by <paramref name="distance"/> (outward when positive).</summary>
    /// <param name="distance">Offset distance.</param>
    /// <param name="roundConvexEdges">Round convex edges instead of extending faces to meet.</param>
    public Shape Offset(double distance, bool roundConvexEdges = false)
    {
        using var l = Lease();
        nint r;
        return Produce(NativeMethods.Offset(l.Pointer, distance, Native.Bool(roundConvexEdges), &r), r, nameof(Offset));
    }

    /// <summary>Offsets every face by <paramref name="distance"/> (outward when positive), the gaps
    /// between the moved faces closed by <paramref name="join"/>.</summary>
    /// <param name="distance">Offset distance.</param>
    /// <param name="join">Rounded with radius |distance| (<see cref="JoinType.Arc"/>) or mitred.</param>
    public Shape Offset(double distance, JoinType join)
    {
        using var l = Lease();
        nint r;
        return Produce(NativeMethods.OffsetJoin(l.Pointer, distance, (uint)join, &r), r, nameof(Offset));
    }

    /// <summary>Offsets a sheet by <paramref name="distance"/> along its normals.</summary>
    /// <param name="distance">Offset distance.</param>
    public Shape OffsetSheet(double distance)
    {
        using var l = Lease();
        nint r;
        return Produce(NativeMethods.OffsetSheet(l.Pointer, distance, &r), r, nameof(OffsetSheet));
    }

    /// <summary>Thickens a sheet into a solid.</summary>
    /// <param name="thickness">Thickness.</param>
    /// <param name="symmetric">Grow to both sides by half each.</param>
    public Shape Thicken(double thickness, bool symmetric = false)
    {
        using var l = Lease();
        nint r;
        return Produce(NativeMethods.Thicken(l.Pointer, thickness, Native.Bool(symmetric), &r), r, nameof(Thicken));
    }

    /// <summary>Drafts faces by an angle about a neutral plane.</summary>
    /// <param name="faces">Record face indices.</param>
    /// <param name="neutralOrigin">A point on the neutral plane.</param>
    /// <param name="neutralNormal">The neutral plane's normal.</param>
    /// <param name="pull">Pull direction.</param>
    /// <param name="radians">Draft angle.</param>
    public Shape Draft(IEnumerable<int> faces, Point3d neutralOrigin, Vector3d neutralNormal, Vector3d pull, double radians)
    {
        uint[] f = Native.Indices(faces, nameof(faces));
        using var l = Lease();
        nint r;
        fixed (uint* p = f)
        {
            return Produce(
                NativeMethods.Draft(l.Pointer, p, (nuint)f.Length, (double*)&neutralOrigin, (double*)&neutralNormal, (double*)&pull, radians, &r),
                r, nameof(Draft));
        }
    }

    // ------------------------------------------------------------------ cutting, trimming

    /// <summary>
    /// Splits by the plane through <paramref name="origin"/> with normal <paramref name="normal"/>.
    /// </summary>
    /// <param name="origin">A point on the plane.</param>
    /// <param name="normal">Plane normal; <c>Front</c> is the side it points to.</param>
    /// <param name="extent">Half-size of the square cutting sheet; defaults to the body's diagonal.</param>
    /// <returns>Both sides, or null when the plane misses the body.</returns>
    public (Shape Behind, Shape Front)? Split(Point3d origin, Vector3d normal, double? extent = null)
    {
        (Vector3d u, Vector3d v) = PlaneAxes(normal);
        return Split(origin, u, v, extent ?? Math.Max(1.0, 2.0 * GetBoundingBox().Diagonal + origin.Length));
    }

    /// <summary>Splits by the plane through <paramref name="origin"/> spanned by <paramref name="u"/>
    /// and <paramref name="v"/> (a square of half-size <paramref name="extent"/>).</summary>
    /// <param name="origin">A point on the plane.</param>
    /// <param name="u">First in-plane axis.</param>
    /// <param name="v">Second in-plane axis; <c>Front</c> is on the side of u × v.</param>
    /// <param name="extent">Half-size of the cutting square.</param>
    /// <returns>Both sides, or null when the plane misses the body.</returns>
    /// <remarks>
    /// A plane clear of the body's exact box is answered null here without calling the kernel:
    /// <c>sc_split</c> (ABI 1) reports such a plane as found, with the whole body on both sides.
    /// </remarks>
    public (Shape Behind, Shape Front)? Split(Point3d origin, Vector3d u, Vector3d v, double extent)
    {
        if (MissesBox(GetBoundingBox(), origin, u.Cross(v)))
        {
            return null;
        }

        using var l = Lease();
        byte found;
        nint behind = 0;
        nint front = 0;
        Native.Check(NativeMethods.Split(l.Pointer, (double*)&origin, (double*)&u, (double*)&v, extent, &found, &behind, &front), nameof(Split));
        return found == 0 ? null : (Adopt(behind), Adopt(front));
    }

    /// <summary>Whether every corner of the box lies strictly on one side of the plane.</summary>
    private static bool MissesBox(BoundingBox box, Point3d origin, Vector3d normal)
    {
        Vector3d n = normal.Normalized();
        if (n == default)
        {
            throw new ArgumentException("The plane's axes must not be parallel.", nameof(normal));
        }

        int above = 0;
        int below = 0;
        for (int i = 0; i < 8; i++)
        {
            var corner = new Point3d(
                (i & 1) == 0 ? box.Min.X : box.Max.X,
                (i & 2) == 0 ? box.Min.Y : box.Max.Y,
                (i & 4) == 0 ? box.Min.Z : box.Max.Z);
            double s = (corner - origin).ToVector().Dot(n);
            above += s > 0 ? 1 : 0;
            below += s < 0 ? 1 : 0;
        }

        return above == 8 || below == 8;
    }

    /// <summary>
    /// The cross-section at a plane, as planar sheet faces. MechFaber.CadKernel.OCCT returned the section
    /// <em>edges</em>; solidcore returns the regions they bound (their edges are the section curves).
    /// </summary>
    /// <param name="origin">A point on the cutting plane.</param>
    /// <param name="normal">Plane normal.</param>
    /// <exception cref="SolidCoreException">Kind <see cref="SolidCoreErrorKind.EmptyResult"/> when the plane misses.</exception>
    public Shape SectionAt(Point3d origin, Vector3d normal)
    {
        (Vector3d u, Vector3d v) = PlaneAxes(normal);
        return Section(origin, u, v);
    }

    /// <summary>The cross-section by the plane through <paramref name="origin"/> spanned by
    /// <paramref name="xAxis"/> and <paramref name="yAxis"/>, as planar sheet faces.</summary>
    /// <param name="origin">A point on the plane.</param>
    /// <param name="xAxis">First in-plane axis.</param>
    /// <param name="yAxis">Second in-plane axis.</param>
    public Shape Section(Point3d origin, Vector3d xAxis, Vector3d yAxis)
    {
        using var l = Lease();
        nint r;
        return Produce(NativeMethods.Section(l.Pointer, (double*)&origin, (double*)&xAxis, (double*)&yAxis, &r), r, nameof(Section));
    }

    /// <summary>Projects curves onto a face along a direction.</summary>
    /// <param name="face">Record face index.</param>
    /// <param name="curves">Curves to project.</param>
    /// <param name="direction">Projection direction.</param>
    public Curve[] ProjectCurves(int face, IEnumerable<Curve> curves, Vector3d direction)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(face);
        using var c = new CurveBuffer(curves);
        using var l = Lease();
        ScDoubles d;
        Native.Check(NativeMethods.ProjectCurves(l.Pointer, (uint)face, c.Pointer, (nuint)c.Count, (double*)&direction, &d), nameof(ProjectCurves));
        return Curve.Unpack(Native.Take(d));
    }

    /// <summary>Imprints curves lying on a face: the face is split along them.</summary>
    /// <param name="face">Record face index.</param>
    /// <param name="curves">Curves on the face.</param>
    public Shape SplitFace(int face, IEnumerable<Curve> curves)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(face);
        using var c = new CurveBuffer(curves);
        using var l = Lease();
        nint r;
        return Produce(NativeMethods.SplitFace(l.Pointer, (uint)face, c.Pointer, (nuint)c.Count, &r), r, nameof(SplitFace));
    }

    /// <summary>
    /// A copy without the given faces and the edges and vertices only they used. Nothing is
    /// healed: what is left of a solid is an open sheet (for example, to sew new faces in with
    /// <see cref="Sew"/>).
    /// </summary>
    /// <param name="faces">Record face indices.</param>
    public Shape RemoveFaces(IEnumerable<int> faces)
    {
        uint[] f = Native.Indices(faces, nameof(faces));
        using var l = Lease();
        nint r;
        fixed (uint* p = f)
        {
            return Produce(NativeMethods.RemoveFaces(l.Pointer, p, (nuint)f.Length, &r), r, nameof(RemoveFaces));
        }
    }

    /// <summary>
    /// Trims this over-long prism at the first faces of <paramref name="targets"/> it meets along
    /// <paramref name="along"/> (up-to-next extrusion).
    /// </summary>
    /// <param name="targets">Bodies to stop at.</param>
    /// <param name="along">Extrusion direction.</param>
    /// <exception cref="SolidCoreException">Kind <see cref="SolidCoreErrorKind.NoStop"/> when the stop is not proved.</exception>
    public Shape ExtrudeToNext(IEnumerable<Shape> targets, Vector3d along)
    {
        using var l = Lease();
        using var t = new LeaseSet(targets, nameof(targets));
        nint r;
        fixed (nint* p = t.Pointers)
        {
            return Produce(NativeMethods.ExtrudeToNext(l.Pointer, p, (nuint)t.Pointers.Length, (double*)&along, &r), r, nameof(ExtrudeToNext));
        }
    }

    /// <summary>Sews sheets into one body.</summary>
    /// <param name="sheets">The sheets. Not disposed.</param>
    /// <param name="tolerance">Gap tolerance.</param>
    /// <returns>The sewn body and whether it closed into a solid.</returns>
    public static (Shape Shape, bool Closed) Sew(IEnumerable<Shape> sheets, double tolerance = 1e-6)
    {
        using var t = new LeaseSet(sheets, nameof(sheets));
        byte closed;
        nint r;
        fixed (nint* p = t.Pointers)
        {
            Shape s = Produce(NativeMethods.Sew(p, (nuint)t.Pointers.Length, tolerance, &closed, &r), r, nameof(Sew));
            return (s, closed != 0);
        }
    }

    /// <summary>
    /// Lays faces flat in one plane (sheet-metal development), as the kernel's JSON: per face
    /// <c>{"mirrored": bool, "loops": [[{"kind": "seg"|"curve"|"spans", ...}]]}</c>.
    /// </summary>
    /// <param name="faces">Record face indices; <c>faces[0]</c> is laid in its own frame and every
    /// other face against a placed face it shares an edge with.</param>
    /// <param name="depth">Depth of the developed (neutral) surface along the sheet side's normal.</param>
    /// <param name="target">Error bound for a certified flat edge; must be positive.</param>
    public string FlattenFaces(IEnumerable<int> faces, double depth, double target)
    {
        uint[] f = Native.Indices(faces, nameof(faces));
        using var l = Lease();
        byte* s;
        fixed (uint* p = f)
        {
            Native.Check(NativeMethods.FlattenFaces(l.Pointer, p, (nuint)f.Length, depth, target, &s), nameof(FlattenFaces));
        }

        return Native.TakeString(s) ?? string.Empty;
    }
}

/// <summary>Catalogue thread sections (<c>sc_thread_section</c>), for <see cref="Shape.Screw"/>.</summary>
public static class ThreadSection
{
    /// <summary>The groove section of a catalogue thread and its pitch.</summary>
    /// <param name="designation">Thread designation, for example <c>M6</c>.</param>
    /// <param name="internalThread">The internal (nut) groove instead of the external (bolt) one.</param>
    /// <param name="faceRadius">Radius of the face the thread is cut into.</param>
    /// <returns>The section as (radius, axial) pairs and the pitch.</returns>
    /// <exception cref="SolidCoreException">Kind <see cref="SolidCoreErrorKind.UnknownThread"/> for an unknown designation.</exception>
    public static unsafe ((double Radius, double Axial)[] Section, double Pitch) Find(string designation, bool internalThread, double faceRadius)
    {
        ArgumentException.ThrowIfNullOrEmpty(designation);
        byte[] name = Native.ToUtf8(designation);
        ScDoubles d;
        double pitch;
        fixed (byte* n = name)
        {
            Native.Check(NativeMethods.ThreadSection(n, Native.Bool(internalThread), faceRadius, &d, &pitch), nameof(Find));
        }

        double[] v = Native.Take(d);
        var pairs = new (double, double)[v.Length / 2];
        for (int i = 0; i < pairs.Length; i++)
        {
            pairs[i] = (v[2 * i], v[(2 * i) + 1]);
        }

        return (pairs, pitch);
    }
}
