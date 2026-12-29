using System.Runtime.InteropServices;
using MechFaber.CadKernel.OCCT.Interop;

namespace MechFaber.CadKernel.OCCT;

/// <summary>
/// A boundary-representation shape: solid, face, edge, compound, and so on. Wraps OCCT's
/// <c>TopoDS_Shape</c>.
/// </summary>
/// <remarks>
/// <para>
/// Shapes own native memory and must be disposed. Every operation that yields geometry
/// returns a <em>new</em> shape rather than mutating the receiver, so intermediate
/// results need disposing too — <c>using</c> declarations are the least painful way.
/// </para>
/// <para>
/// Instances are not thread-safe. Concurrent reads of distinct shapes are fine;
/// concurrent operations touching the same shape are not, because OCCT caches
/// tessellation and other derived data onto shared underlying geometry.
/// </para>
/// </remarks>
public sealed unsafe class Shape : IDisposable
{
    private readonly ShapeHandle _handle;
    private bool _disposed;

    private Shape(ShapeHandle handle) => _handle = handle;

    /// <summary>Topological kind of this shape.</summary>
    public ShapeType Type
    {
        get
        {
            using var lease = Lease();
            NativeMethods.ThrowIfFailed(
                NativeMethods.ShapeTypeOf(lease.Pointer, out int type), nameof(Type));
            return (ShapeType)type;
        }
    }

    /// <summary>True when this shape carries no geometry.</summary>
    public bool IsNull
    {
        get
        {
            using var lease = Lease();
            NativeMethods.ThrowIfFailed(
                NativeMethods.ShapeIsNull(lease.Pointer, out int isNull), nameof(IsNull));
            return isNull != 0;
        }
    }

    /// <summary>
    /// True when the shape passes OCCT's topological and geometric validity checks. Worth
    /// testing before a boolean: OCCT fails on invalid input in ways far harder to
    /// diagnose than an up-front check. Use <see cref="CheckTopology"/> to find out
    /// <em>where</em>.
    /// </summary>
    public bool IsValid
    {
        get
        {
            using var lease = Lease();
            NativeMethods.ThrowIfFailed(
                NativeMethods.ShapeIsValid(lease.Pointer, out int valid), nameof(IsValid));
            return valid != 0;
        }
    }

    // ------------------------------------------------------------ factories

    /// <summary>Creates an axis-aligned box with one corner at the origin.</summary>
    /// <param name="dx">Extent along X. Must be positive.</param>
    /// <param name="dy">Extent along Y. Must be positive.</param>
    /// <param name="dz">Extent along Z. Must be positive.</param>
    public static Shape Box(double dx, double dy, double dz) => Box(Point3d.Origin, dx, dy, dz);

    /// <summary>Creates an axis-aligned box with its minimum corner at <paramref name="corner"/>.</summary>
    /// <param name="corner">The minimum corner.</param>
    /// <param name="dx">Extent along X. Must be positive.</param>
    /// <param name="dy">Extent along Y. Must be positive.</param>
    /// <param name="dz">Extent along Z. Must be positive.</param>
    public static Shape Box(Point3d corner, double dx, double dy, double dz) =>
        Produce(NativeMethods.MakeBox(corner, dx, dy, dz, out nint result), result, nameof(Box));

    /// <summary>Creates a cylinder along +Z with its base centred on the origin.</summary>
    /// <param name="radius">Radius. Must be positive.</param>
    /// <param name="height">Height along Z. Must be positive.</param>
    public static Shape Cylinder(double radius, double height) =>
        Produce(NativeMethods.MakeCylinder(radius, height, out nint result), result, nameof(Cylinder));

    /// <summary>Creates a sphere centred on the origin.</summary>
    /// <param name="radius">Radius. Must be positive.</param>
    public static Shape Sphere(double radius) =>
        Produce(NativeMethods.MakeSphere(radius, out nint result), result, nameof(Sphere));

    /// <summary>Creates a cone or truncated cone along +Z.</summary>
    /// <param name="baseRadius">Radius at z = 0. May be zero for an inverted apex.</param>
    /// <param name="topRadius">Radius at z = height. May be zero for a pointed apex.</param>
    /// <param name="height">Height along Z. Must be positive.</param>
    public static Shape Cone(double baseRadius, double topRadius, double height) =>
        Produce(
            NativeMethods.MakeCone(baseRadius, topRadius, height, out nint result),
            result,
            nameof(Cone));

    /// <summary>Creates a torus in the XY plane centred on the origin.</summary>
    /// <param name="majorRadius">Distance from the origin to the tube centre.</param>
    /// <param name="minorRadius">Radius of the tube.</param>
    public static Shape Torus(double majorRadius, double minorRadius) =>
        Produce(
            NativeMethods.MakeTorus(majorRadius, minorRadius, out nint result),
            result,
            nameof(Torus));

    /// <summary>
    /// Builds a thin oriented slab: a cutting box normal to <paramref name="axis"/>.
    /// </summary>
    /// <param name="point">Centre of the slab.</param>
    /// <param name="axis">Slab normal. Must not be a zero vector.</param>
    /// <param name="span">Side length of the slab's square face.</param>
    /// <param name="thickness">Slab thickness along the axis.</param>
    public static Shape Slab(Point3d point, Vector3d axis, double span, double thickness = 0.5) =>
        Produce(
            NativeMethods.MakeSlab(
                point, new Point3d(axis.X, axis.Y, axis.Z), span, thickness, out nint result),
            result,
            nameof(Slab));

    /// <summary>
    /// Returns this shape with every surface and curve rewritten as a B-spline.
    /// </summary>
    /// <remarks>
    /// The geometry is <strong>preserved exactly</strong>, not approximated: OCCT emits the
    /// rational B-spline equivalent of an analytic surface, and a cylinder becomes a rational
    /// B-spline that is the same surface. So every measurement is unchanged while the kernel
    /// loses the closed-form shortcuts it had for planes, cylinders, cones, spheres and tori.
    /// <para>
    /// That combination is why this exists here: it is the only way to test an integrator on
    /// genuine NURBS against an answer that is still known analytically. It is also useful in
    /// its own right for consumers that reject analytic surfaces.
    /// </para>
    /// </remarks>
    public Shape ToNurbs()
    {
        using var lease = Lease();
        return Produce(
            NativeMethods.MakeNurbs(lease.Pointer, out nint result), result, nameof(ToNurbs));
    }

    /// <summary>Sweeps this shape about an axis.</summary>
    /// <param name="origin">A point on the axis.</param>
    /// <param name="axis">Axis direction. Must not be a zero vector.</param>
    /// <param name="radians">
    /// Sweep angle. Pass <c>2π</c> (or 0) for a full revolution.
    /// </param>
    /// <remarks>
    /// <para>
    /// A face sweeps into a solid, a wire into a shell. The profile must not cross the axis —
    /// it would sweep through itself, and that is reported rather than producing nonsense.
    /// </para>
    /// <para>
    /// <strong>The result's faces are surfaces of revolution, not recognised analytic
    /// types.</strong> Revolving a circular disc produces a torus whose faces do not report
    /// as <see cref="SurfaceType.Torus"/>. That is worth knowing if you are measuring the
    /// result — and it is also the reason this exists: it is the only way here to build a
    /// shape with free-form faces whose volume is still known in closed form, by Pappus,
    /// <c>V = 2π·d·A</c>. Every other primitive gives analytic surfaces, which integrate
    /// exactly and so cannot test an integrator.
    /// </para>
    /// </remarks>
    public Shape Revolved(Point3d origin, Vector3d axis, double radians)
    {
        using var lease = Lease();
        return Produce(
            NativeMethods.MakeRevolution(
                lease.Pointer, origin, new Point3d(axis.X, axis.Y, axis.Z), radians,
                out nint result),
            result,
            nameof(Revolved));
    }

    /// <summary>
    /// Groups shapes into a compound, with no boolean.
    /// </summary>
    /// <param name="shapes">The shapes to group. Not disposed; the result aliases them.</param>
    /// <remarks>
    /// Distinct from <see cref="Union"/>: a fuse of overlapping solids merges them into one
    /// solid, whereas this leaves them as separate bodies that happen to occupy the same
    /// space. That is what a multi-body STEP import can look like, and it is the case where
    /// a per-solid measurement can double-count shared material — so being able to construct
    /// one is what makes that testable.
    /// </remarks>
    public static unsafe Shape Compound(IReadOnlyList<Shape> shapes)
    {
        ArgumentNullException.ThrowIfNull(shapes);

        if (shapes.Count == 0)
        {
            throw new ArgumentException("At least one shape is required.", nameof(shapes));
        }

        // Leases held across the call so nothing is freed mid-flight.
        var leases = new List<SafeHandle>(shapes.Count);
        var acquired = new List<bool>(shapes.Count);

        try
        {
            nint[] pointers = new nint[shapes.Count];

            for (int i = 0; i < shapes.Count; i++)
            {
                Shape shape = shapes[i]
                    ?? throw new ArgumentException($"Shape at index {i} is null.", nameof(shapes));

                SafeHandle handle = shape.AcquireHandle();
                bool taken = false;
                handle.DangerousAddRef(ref taken);

                leases.Add(handle);
                acquired.Add(taken);

                ObjectDisposedException.ThrowIf(!taken, typeof(Shape));
                pointers[i] = handle.DangerousGetHandle();
            }

            fixed (nint* block = pointers)
            {
                return Produce(
                    NativeMethods.MakeCompound(block, shapes.Count, out nint result),
                    result,
                    nameof(Compound));
            }
        }
        finally
        {
            for (int i = leases.Count - 1; i >= 0; i--)
            {
                if (acquired[i])
                {
                    leases[i].DangerousRelease();
                }
            }
        }
    }

    // ----------------------------------------------------------------- I/O

    /// <summary>Reads a STEP (AP203/AP214/AP242) file.</summary>
    /// <param name="path">Path to the file. Non-ASCII paths work on all platforms.</param>
    public static Shape LoadStep(string path) =>
        Load(path, static (string p, out nint r) => NativeMethods.StepRead(p, out r), nameof(LoadStep));

    /// <summary>Reads an IGES file.</summary>
    /// <param name="path">Path to the file.</param>
    public static Shape LoadIges(string path) =>
        Load(path, static (string p, out nint r) => NativeMethods.IgesRead(p, out r), nameof(LoadIges));

    /// <summary>Reads OCCT's native ASCII BREP format.</summary>
    /// <param name="path">Path to the file.</param>
    public static Shape LoadBrep(string path) =>
        Load(path, static (string p, out nint r) => NativeMethods.BrepRead(p, out r), nameof(LoadBrep));

    /// <summary>Reads OCCT's native <em>binary</em> BREP format.</summary>
    /// <param name="path">Path to the file.</param>
    /// <remarks>
    /// Same geometry and the same lossless round-trip as <see cref="LoadBrep"/>, but
    /// without parsing every coordinate as text. Measured on a filleted plate with 12
    /// bores: <strong>0.84 ms against 29.16 ms</strong> to read, and 57,709 bytes against
    /// 1,663,964 — 35× faster and 29× smaller. The size win is B-spline poles, which ASCII
    /// writes as roughly 20 characters each; a trivial analytic shape with round
    /// coordinates can go slightly the other way, but real parts carry fillets and
    /// imported surfaces. Both formats write full double precision, so there is no
    /// accuracy trade-off.
    ///
    /// The two formats are <strong>not</strong> interchangeable. Handed an ASCII file this
    /// says so, rather than failing with a parse error twelve megabytes in.
    /// </remarks>
    public static Shape LoadBinBrep(string path) =>
        Load(
            path,
            static (string p, out nint r) => NativeMethods.BinBrepRead(p, out r),
            nameof(LoadBinBrep));

    /// <summary>Writes this shape as STEP AP214.</summary>
    /// <param name="path">Destination path.</param>
    public void SaveStep(string path)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);
        using var lease = Lease();
        NativeMethods.ThrowIfFailed(NativeMethods.StepWrite(lease.Pointer, path), nameof(SaveStep));
    }

    /// <summary>
    /// Writes OCCT's native BREP format — the cheapest lossless handoff, with no
    /// tessellation and no unit guessing.
    /// </summary>
    /// <param name="path">Destination path.</param>
    public void SaveBrep(string path)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);
        using var lease = Lease();
        NativeMethods.ThrowIfFailed(NativeMethods.BrepWrite(lease.Pointer, path), nameof(SaveBrep));
    }

    /// <summary>Writes OCCT's native <em>binary</em> BREP format.</summary>
    /// <param name="path">Destination path.</param>
    /// <param name="withTriangles">
    /// Store the cached triangulation alongside the geometry. Worth it when the reader will
    /// mesh anyway — meshing is the one cost in the pipeline that cannot be removed, so
    /// carrying it in the file removes it from the reader.
    /// </param>
    /// <remarks>
    /// Read back with <see cref="LoadBinBrep"/>, not <see cref="LoadBrep"/>. Normals are
    /// never stored even with triangles: they are derived from the surface on read, which
    /// is both smaller on disk and more accurate than a stored average.
    /// </remarks>
    public void SaveBinBrep(string path, bool withTriangles = true)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);
        using var lease = Lease();
        NativeMethods.ThrowIfFailed(
            NativeMethods.BinBrepWrite(lease.Pointer, path, withTriangles ? 1 : 0),
            nameof(SaveBinBrep));
    }

    /// <summary>
    /// Writes this shape as STL. The shape must already be tessellated — call
    /// <see cref="Tessellate(MeshingOptions?)"/> first, or use the overload that takes
    /// <see cref="MeshingOptions"/>.
    /// </summary>
    /// <param name="path">Destination path.</param>
    /// <param name="ascii">Write text STL instead of the more compact binary form.</param>
    public void SaveStl(string path, bool ascii = false)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);
        using var lease = Lease();
        NativeMethods.ThrowIfFailed(
            NativeMethods.StlWrite(lease.Pointer, path, ascii ? 1 : 0), nameof(SaveStl));
    }

    /// <summary>Tessellates and writes this shape as STL in one step.</summary>
    /// <param name="path">Destination path.</param>
    /// <param name="options">Tessellation quality.</param>
    /// <param name="ascii">Write text STL instead of binary.</param>
    public void SaveStl(string path, MeshingOptions options, bool ascii = false)
    {
        // Tessellation is cached on the underlying geometry, so meshing here is what
        // makes the subsequent write produce triangles at all.
        using (Tessellate(options))
        {
        }

        SaveStl(path, ascii);
    }

    // ------------------------------------------------------------- queries

    /// <summary>
    /// Computes volume, area, centroid, bounds, inertia and all sub-shape counts in a
    /// single native call. Prefer this over the individual properties when you need more
    /// than one of them: three separate topology traversals cost roughly 56 ms of a 250 ms
    /// per-part budget.
    /// </summary>
    /// <param name="optimalBounds">
    /// Use the tight bounding-box algorithm. Slower, but required for correct envelopes on
    /// NURBS geometry.
    /// </param>
    public Measurement Measure(bool optimalBounds = true)
    {
        using var lease = Lease();
        NativeMethods.ThrowIfFailed(
            NativeMethods.Measure(lease.Pointer, optimalBounds ? 1 : 0, out Measurement result),
            nameof(Measure));
        return result;
    }

    /// <summary>
    /// Loose axis-aligned bounds.
    /// </summary>
    /// <remarks>
    /// <strong>Not reliably conservative.</strong> On a shape that already carries
    /// triangulation this reads the inscribed mesh hull — a sphere of radius 7 measures
    /// 13.993560 against a true 14. If you use this as a rejection test, pad by the mesh
    /// deflection, or it can reject a pair that actually touches. For a reported dimension
    /// use <see cref="GetOptimalBoundingBox"/>.
    /// </remarks>
    public BoundingBox GetBoundingBox()
    {
        using var lease = Lease();
        NativeMethods.ThrowIfFailed(
            NativeMethods.ShapeBBox(lease.Pointer, out BoundingBox box), nameof(GetBoundingBox));
        return box;
    }

    /// <summary>
    /// Computes a tight bounding box by re-evaluating curved geometry instead of accepting
    /// the tessellation hull.
    /// </summary>
    /// <param name="useTriangulation">
    /// Read existing triangulation instead of evaluating the surfaces. Faster, but
    /// <strong>inflated</strong>: measured 14.030402 for a sphere of radius 7 against a
    /// true 14. Defaults to <see langword="false"/> because this method exists to produce
    /// reported dimensions, and 0.03 mm on a 14 mm sphere becomes millimetres on a real
    /// vendor part. Pass <see langword="true"/> only for a prefilter.
    /// </param>
    public BoundingBox GetOptimalBoundingBox(bool useTriangulation = false)
    {
        using var lease = Lease();
        NativeMethods.ThrowIfFailed(
            NativeMethods.ShapeBBoxOptimal(
                lease.Pointer, useTriangulation ? 1 : 0, out BoundingBox box),
            nameof(GetOptimalBoundingBox));
        return box;
    }

    /// <summary>
    /// The exact optimal bounding box, computed by proving most faces cannot affect it.
    /// </summary>
    /// <param name="maxThreads">
    /// 0 for all cores, 1 for serial. Explicit rather than ambient because only the caller
    /// knows whether it is already running parts in parallel — an inspect of one part is the
    /// one place inner threading cannot collide with an outer level.
    /// </param>
    /// <param name="strategy">
    /// How to decide what to skip. <see cref="BoundsStrategy.Auto"/> times a sample and
    /// chooses; the other two force the decision. All three return the same box.
    /// </param>
    /// <returns>The box, and what the search had to do to get it.</returns>
    /// <remarks>
    /// <para>
    /// <strong>Bit-identical to <see cref="GetOptimalBoundingBox"/>.</strong> Nothing is
    /// approximated; faces are skipped only when skipping them is provably free.
    /// </para>
    /// <para>
    /// <c>BRepBndLib::AddOptimal</c> runs a generic extrema search once per face — 5,266
    /// times on one thread for a real vendor module, which measured 21 s of a 24.8 s
    /// measure call. But the exact box of the <em>shape</em> is a far weaker requirement
    /// than the exact box of every face: a lower bound from the shape's vertices, which lie
    /// exactly on it, plus a cheap upper bound per face, proves most faces irrelevant. The
    /// survivors get the solver, in parallel.
    /// </para>
    /// <para>
    /// <see cref="BoundsSearch.CullRate"/> is the number worth watching: it says how much of
    /// the solver work was proved unnecessary rather than skipped on a guess.
    /// </para>
    /// </remarks>
    public (BoundingBox Bounds, BoundsSearch Search) GetOptimalBoundingBoxFast(
        int maxThreads = 0,
        BoundsStrategy strategy = BoundsStrategy.Auto)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(maxThreads);

        using var lease = Lease();

        NativeMethods.ThrowIfFailed(
            NativeMethods.ShapeBBoxOptimalFast(
                lease.Pointer, (int)strategy, maxThreads,
                out BoundingBox box, out BoundsStatistics stats),
            nameof(GetOptimalBoundingBoxFast));

        return (box, new BoundsSearch(
            stats.FacesTotal,
            stats.FacesEvaluated,
            stats.FacesAnalytic,
            stats.ThreadsUsed,
            (BoundsStrategy)stats.StrategyUsed,
            TimeSpan.FromMilliseconds(stats.PrefilterMs),
            TimeSpan.FromMilliseconds(stats.ExactMs)));
    }

    /// <summary>
    /// Volume, centre of mass and inertia integrated about a reference point derived from the
    /// <em>geometry</em> rather than from where the shape sits.
    /// </summary>
    /// <param name="maxThreads">0 for all cores, 1 for serial.</param>
    /// <returns>Volume and centroid (area is not filled), plus the six inertia terms.</returns>
    /// <remarks>
    /// <para>
    /// <strong>Use this when a volume must be reproducible from the geometry alone.</strong>
    /// <c>BRepGProp::VolumeProperties</c> — which <see cref="Measure"/> and
    /// <see cref="GetMassProperties"/> call — places its integration reference at the origin
    /// transformed by the shape's <em>location</em>:
    /// </para>
    /// <code>
    ///   gp_Pnt P(0, 0, 0);
    ///   P.Transform(S.Location());
    ///   Props = GProp_GProps(P);
    /// </code>
    /// <para>
    /// So the reference follows a part that carries its position as a location, and stays at
    /// the world origin for one with baked coordinates — which is what an import generally
    /// is. It also overwrites any <c>GProp_GProps</c> handed to it, so the point cannot be
    /// chosen by the caller. Two files holding the same 5,266 faces and 52 solids measured
    /// 131.7 ppm apart through it.
    /// </para>
    /// <para>
    /// This integrates face by face about the bounding-box centre and accumulates, shifting
    /// to the centre of mass once at the end. Same part, same number, however it arrived.
    /// </para>
    /// <para>
    /// <strong>What this does NOT fix: accuracy on free-form faces.</strong> It removes the
    /// dependence on where the shape sits; it uses the same per-face quadrature underneath.
    /// Measured on shapes converted to genuine B-splines, it is 585–6,605 ppm from the
    /// closed-form answer — a different wrong number from <see cref="Measure"/>, not a better
    /// one. For a NURBS part use <see cref="GetVolumeAdaptive"/>, which converges to 0.2 ppm.
    /// This is the right call only when reproducibility across coordinate systems is what you
    /// need.
    /// </para>
    /// </remarks>
    public unsafe (MassProperties Properties, double[] Inertia) GetVolumeExact(int maxThreads = 0)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(maxThreads);

        using var lease = Lease();

        double[] inertia = new double[6];

        fixed (double* slot = inertia)
        {
            NativeMethods.ThrowIfFailed(
                NativeMethods.ShapeVolumeExact(
                    lease.Pointer, maxThreads, out MassProperties props, slot),
                nameof(GetVolumeExact));

            return (props, inertia);
        }
    }

    /// <summary>
    /// Volume by <em>adaptive</em> Gauss integration, with the relative error the integrator
    /// reports reaching.
    /// </summary>
    /// <param name="epsilon">
    /// Target relative error per face. Must be in (0, 0.001] — above that OCCT silently
    /// reverts to non-adaptive integration, so a loose tolerance buys no adaptation rather
    /// than a loose answer.
    /// </param>
    /// <returns>The volume, and the relative error reported.</returns>
    /// <remarks>
    /// <para>
    /// <strong>Use this for free-form geometry.</strong> It is the only variant here with an
    /// error target, and measured against closed-form answers on shapes converted to genuine
    /// B-splines it is the only one that converges: 0.2 ppm at <c>epsilon = 1e-9</c>, against
    /// 585–8,615 ppm for both fixed-order quadrature (<see cref="Measure"/>) and the per-face
    /// accumulation (<see cref="GetVolumeExact"/>) on the same shapes.
    /// </para>
    /// <para>
    /// On planar or analytic geometry every method agrees to machine precision, so this buys
    /// nothing there and costs adaptive subdivision. The distinction is the surface kind, not
    /// the size of the part.
    /// </para>
    /// <para>
    /// A volume from <see cref="Measure"/> on a NURBS-heavy import should be treated as good
    /// to roughly 0.1 %, not to its printed digits. Two callers using different quadratures on
    /// the same file will disagree at that level, and neither is wrong.
    /// </para>
    /// </remarks>
    public (double Volume, double RelativeError) GetVolumeAdaptive(double epsilon = 1e-6)
    {
        using var lease = Lease();
        NativeMethods.ThrowIfFailed(
            NativeMethods.ShapeVolumeAdaptive(
                lease.Pointer, epsilon, out double volume, out double achieved),
            nameof(GetVolumeAdaptive));
        return (volume, achieved);
    }

    /// <summary>Computes volume, surface area and centre of mass in one pass.</summary>
    public MassProperties GetMassProperties()
    {
        using var lease = Lease();
        NativeMethods.ThrowIfFailed(
            NativeMethods.ShapeMassProps(lease.Pointer, out MassProperties props),
            nameof(GetMassProperties));
        return props;
    }

    /// <summary>Computes total edge length and the wireframe centroid.</summary>
    public LinearProperties GetLinearProperties()
    {
        using var lease = Lease();
        NativeMethods.ThrowIfFailed(
            NativeMethods.ShapeLinearProps(lease.Pointer, out MassProperties raw),
            nameof(GetLinearProperties));

        // The native side packs edge length into the `area` slot, because OCCT reuses one
        // accumulator for length, area and volume. Unpacking it into a purpose-built type
        // here is what stops that leaking outward.
        return new LinearProperties(raw.Area, raw.Centroid);
    }

    /// <summary>Total surface area, wire-bounded so a hole reduces it correctly.</summary>
    public double GetSurfaceArea()
    {
        using var lease = Lease();
        NativeMethods.ThrowIfFailed(
            NativeMethods.ShapeSurfaceArea(lease.Pointer, out double area), nameof(GetSurfaceArea));
        return area;
    }

    /// <summary>Counts distinct sub-shapes of the given kind. Shared sub-shapes count once.</summary>
    /// <param name="type">Kind of sub-shape to count.</param>
    public int Count(ShapeType type)
    {
        using var lease = Lease();
        NativeMethods.ThrowIfFailed(
            NativeMethods.ShapeCount(lease.Pointer, (int)type, out int count), nameof(Count));
        return count;
    }

    /// <summary>
    /// Enumerates distinct sub-shapes of the given kind. Each returned shape is
    /// independently owned and must be disposed.
    /// </summary>
    /// <param name="type">Kind of sub-shape to return.</param>
    public Shape[] GetSubShapes(ShapeType type)
    {
        using var lease = Lease();
        nint pointer = lease.Pointer;

        NativeMethods.ThrowIfFailed(
            NativeMethods.ShapeCount(pointer, (int)type, out int count), nameof(GetSubShapes));

        if (count == 0)
        {
            return [];
        }

        nint[] raw = new nint[count];
        fixed (nint* slot = raw)
        {
            NativeMethods.ThrowIfFailed(
                NativeMethods.ShapeSubShapes(pointer, (int)type, slot, count, out _),
                nameof(GetSubShapes));
        }

        // Wrap eagerly so a failure part-way through still leaves every already-created
        // handle owned by a disposable Shape.
        var shapes = new Shape[count];
        int wrapped = 0;
        try
        {
            for (; wrapped < count; wrapped++)
            {
                shapes[wrapped] = new Shape(ShapeHandle.Adopt(raw[wrapped]));
            }
        }
        catch
        {
            for (int i = 0; i < wrapped; i++)
            {
                shapes[i].Dispose();
            }

            for (int i = wrapped; i < count; i++)
            {
                NativeMethods.ShapeDestroy(raw[i]);
            }

            throw;
        }

        return shapes;
    }

    /// <summary>
    /// True when this shape and <paramref name="other"/> are the same topological entity,
    /// ignoring orientation. Needed to de-duplicate seam edges, which belong to two wires
    /// and would otherwise be counted twice in a perimeter.
    /// </summary>
    /// <param name="other">The shape to compare against.</param>
    public bool IsSameAs(Shape other)
    {
        ArgumentNullException.ThrowIfNull(other);

        using var mine = Lease();
        using var theirs = other.Lease();

        NativeMethods.ThrowIfFailed(
            NativeMethods.ShapeIsSame(mine.Pointer, theirs.Pointer, out int same), nameof(IsSameAs));
        return same != 0;
    }

    /// <summary>Computes the minimum distance between this shape and another.</summary>
    /// <param name="other">The shape to measure to.</param>
    public DistanceResult DistanceTo(Shape other)
    {
        ArgumentNullException.ThrowIfNull(other);

        using var mine = Lease();
        using var theirs = other.Lease();

        NativeMethods.ThrowIfFailed(
            NativeMethods.Distance(
                mine.Pointer, theirs.Pointer, out double distance,
                out Point3d onA, out Point3d onB),
            nameof(DistanceTo));

        return new DistanceResult(distance, onA, onB);
    }

    /// <summary>
    /// Locates topology defects: edges owned by one face (open boundary) or three or more
    /// (non-manifold).
    /// </summary>
    /// <param name="maxDefects">Maximum defects to locate. Tallies are always complete.</param>
    /// <remarks>
    /// <see cref="IsValid"/> tells you a shape is broken; this tells you where. Both an
    /// open and a non-manifold body render perfectly and look identical to a good one in a
    /// screenshot.
    /// </remarks>
    public TopologyReport CheckTopology(int maxDefects = 12)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(maxDefects);

        using var lease = Lease();

        var buffer = new TopologyDefect[maxDefects];
        int written;
        int open;
        int nonManifold;

        fixed (TopologyDefect* slot = buffer)
        {
            NativeMethods.ThrowIfFailed(
                NativeMethods.TopologyDefects(
                    lease.Pointer, slot, maxDefects, out written, out open, out nonManifold),
                nameof(CheckTopology));
        }

        int kept = Math.Min(written, maxDefects);
        return new TopologyReport(buffer.AsSpan(0, kept).ToArray(), open, nonManifold);
    }

    // ------------------------------------------------------------- sections

    /// <summary>
    /// Cuts this shape with an infinite plane, returning a compound of the section edges.
    /// </summary>
    /// <param name="origin">A point on the cutting plane.</param>
    /// <param name="normal">Plane normal. Must not be a zero vector.</param>
    public Shape SectionAt(Point3d origin, Vector3d normal)
    {
        using var lease = Lease();
        return Produce(
            NativeMethods.SectionPlane(
                lease.Pointer, origin, new Point3d(normal.X, normal.Y, normal.Z), out nint result),
            result,
            nameof(SectionAt));
    }

    /// <summary>
    /// Computes area, both bending second moments, the polar term and both section moduli
    /// at one cutting plane.
    /// </summary>
    /// <param name="point">A point on the cutting plane.</param>
    /// <param name="normal">Plane normal. Must not be a zero vector.</param>
    /// <param name="method">
    /// Which algorithm to use. Defaults to <see cref="SectionMethod.Tessellation"/>.
    /// </param>
    /// <remarks>
    /// Both methods handle hollow sections correctly — four separate wall strips in the
    /// plane are summed properly, where reporting a single largest face would not.
    /// </remarks>
    public SectionProperties GetSectionProperties(
        Point3d point,
        Vector3d normal,
        SectionMethod method = SectionMethod.Tessellation)
    {
        using var lease = Lease();
        var axis = new Point3d(normal.X, normal.Y, normal.Z);

        SectionProperties result;
        OcctStatus status = method == SectionMethod.Exact
            ? NativeMethods.SectionProps(lease.Pointer, point, axis, out result)
            : NativeMethods.SectionPropsMesh(lease.Pointer, point, axis, out result);

        // Auto retries with the boolean, and only for the case the clip refuses.
        if (status != OcctStatus.Ok && method == SectionMethod.Auto)
        {
            status = NativeMethods.SectionProps(lease.Pointer, point, axis, out result);
        }

        if (status == OcctStatus.Ok)
        {
            return result;
        }

        // Last resort, and only for Auto: fuse the bodies and cut the result.
        //
        // A compound whose solids overlap only PARTIALLY defeats both methods — the clip
        // double-counts the shared material, and OCCT's boolean declines the compound
        // outright because self-intersecting input is not valid for BOPAlgo, reporting
        // "section plane misses the shape". Fusing first produces one valid solid, and then
        // the boolean is well defined. Costs one fuse for the shape, not one per plane.
        if (method == SectionMethod.Auto)
        {
            using Shape? fused = TryFuseSolids();

            if (fused is not null)
            {
                return fused.GetSectionProperties(point, normal, SectionMethod.Exact);
            }
        }

        NativeMethods.ThrowIfFailed(status, nameof(GetSectionProperties));
        return result;
    }

    /// <summary>
    /// Finds the weakest cross-section along an axis by sampling planes and keeping the
    /// smallest section modulus.
    /// </summary>
    /// <param name="axis">Axis to sweep along.</param>
    /// <param name="samples">Number of planes to sample. Must be at least 2.</param>
    /// <returns>The governing section and its position along the axis.</returns>
    /// <remarks>
    /// Samples are inset from both ends, because at the extremes the plane grazes a face
    /// and the section degenerates — which would always win a "smallest" contest while
    /// meaning nothing. The result depends on the geometry and not on where the shape
    /// happens to sit — with <see cref="SectionMethod.Tessellation"/> that is automatic,
    /// because an infinite plane has nothing to fall outside of.
    /// </remarks>
    /// <param name="method">
    /// Which algorithm to use. Defaults to <see cref="SectionMethod.Tessellation"/>, which
    /// is what makes a sweep affordable: the exact method costs one boolean per sample, so
    /// 5 samples across 33 parts is 165 booleans, measured at 7.1 s.
    /// </param>
    public (SectionProperties Section, double Position) GetWeakestSection(
        Vector3d axis,
        int samples = 5,
        SectionMethod method = SectionMethod.Tessellation)
    {
        using var lease = Lease();
        var direction = new Point3d(axis.X, axis.Y, axis.Z);

        SectionProperties result;
        double position;

        OcctStatus status = method == SectionMethod.Exact
            ? NativeMethods.WeakestSection(
                lease.Pointer, direction, samples, out result, out position)
            : NativeMethods.WeakestSectionMesh(
                lease.Pointer, direction, samples, out result, out position);

        if (status != OcctStatus.Ok && method == SectionMethod.Auto)
        {
            status = NativeMethods.WeakestSection(
                lease.Pointer, direction, samples, out result, out position);
        }

        if (status == OcctStatus.Ok)
        {
            return (result, position);
        }

        // See GetSectionProperties: a partially-overlapping compound defeats both methods,
        // and fusing the bodies first makes the boolean well defined.
        if (method == SectionMethod.Auto)
        {
            using Shape? fused = TryFuseSolids();

            if (fused is not null)
            {
                return fused.GetWeakestSection(axis, samples, SectionMethod.Exact);
            }
        }

        NativeMethods.ThrowIfFailed(status, nameof(GetWeakestSection));
        return (result, position);
    }

    // -------------------------------------------------------------- mapping

    /// <summary>
    /// Classifies every face in one native call: surface kind, area, centroid, normal,
    /// parameter bounds and analytic axis/radius where one exists.
    /// </summary>
    /// <remarks>
    /// Deliberately bulk. Classifying faces individually would cost eight ABI crossings
    /// per face, which on a 2,000-face import is 16,000 transitions to produce a couple of
    /// hundred kilobytes.
    /// </remarks>
    public FaceInfo[] GetFaceMap()
    {
        using var lease = Lease();
        nint pointer = lease.Pointer;

        NativeMethods.ThrowIfFailed(
            NativeMethods.FaceCount(pointer, out int count), nameof(GetFaceMap));

        if (count == 0)
        {
            return [];
        }

        var faces = new FaceInfo[count];
        fixed (FaceInfo* slot = faces)
        {
            NativeMethods.ThrowIfFailed(
                NativeMethods.FaceMap(pointer, slot, count, out _), nameof(GetFaceMap));
        }

        return faces;
    }

    /// <summary>
    /// Every face's edges in one call, with a per-face range carrying its perimeter.
    /// </summary>
    /// <remarks>
    /// <para>
    /// <strong>Not faster than a per-face loop.</strong> Measured against
    /// <see cref="GetSubShapes"/> plus a <see cref="GetEdgeMap"/> per face, this runs at
    /// about 0.7×, flat from 7 to 72 faces — so roughly 1.4× <em>slower</em>. The crossing
    /// count that motivated it is not a real cost: a source-generated P/Invoke crossing is
    /// nanoseconds, while this call builds an extra global edge map and resolves a global
    /// index per entry.
    /// </para>
    /// <para>
    /// What it does give: one call instead of a loop, per-face perimeters already summed,
    /// and a <em>global</em> edge index so a shared edge can be recognised across the two
    /// faces that own it. If you don't need the join, the per-face loop is the faster code
    /// and there is no reason to switch.
    /// </para>
    /// <para>
    /// Indices join outward: <see cref="FaceEdgeRange.FaceIndex"/> matches
    /// <see cref="FaceInfo.Index"/>, and each <see cref="EdgeInfo.Index"/> is the global
    /// edge index from <see cref="GetEdgeMap"/>. A shared edge appears under both its faces
    /// with the same index, so a join finds it and a naive sum double-counts it.
    /// </para>
    /// </remarks>
    public FaceEdgeMap GetFaceEdgeMap()
    {
        using var lease = Lease();
        nint pointer = lease.Pointer;

        // Count first. Guessing the edge total wrong on a large import is the expensive
        // mistake here, and counting is one walk.
        NativeMethods.ThrowIfFailed(
            NativeMethods.FaceEdgeMap(pointer, null, 0, out int edgeTotal, null, 0, out int faceTotal),
            nameof(GetFaceEdgeMap));

        if (faceTotal == 0)
        {
            return new FaceEdgeMap([], []);
        }

        var edges = new EdgeInfo[edgeTotal];
        var ranges = new FaceEdgeRange[faceTotal];

        fixed (EdgeInfo* edgeSlot = edges)
        fixed (FaceEdgeRange* rangeSlot = ranges)
        {
            NativeMethods.ThrowIfFailed(
                NativeMethods.FaceEdgeMap(
                    pointer, edgeSlot, edgeTotal, out _, rangeSlot, faceTotal, out _),
                nameof(GetFaceEdgeMap));
        }

        return new FaceEdgeMap(edges, ranges);
    }

    /// <summary>
    /// Labels every edge with its curve kind and exact length. Seam edges appear once, so
    /// summing <see cref="EdgeInfo.Length"/> gives a correct perimeter.
    /// </summary>
    public EdgeInfo[] GetEdgeMap()
    {
        using var lease = Lease();
        nint pointer = lease.Pointer;

        int count;
        NativeMethods.ThrowIfFailed(
            NativeMethods.EdgeMap(pointer, null, 0, out count), nameof(GetEdgeMap));

        if (count == 0)
        {
            return [];
        }

        var edges = new EdgeInfo[count];
        fixed (EdgeInfo* slot = edges)
        {
            NativeMethods.ThrowIfFailed(
                NativeMethods.EdgeMap(pointer, slot, count, out _), nameof(GetEdgeMap));
        }

        return edges;
    }

    /// <summary>
    /// Finds cylindrical faces within a diameter range. Raw input to
    /// <see cref="FeatureExtractor"/>; most callers want that instead.
    /// </summary>
    /// <param name="minDiameter">Smallest diameter of interest.</param>
    /// <param name="maxDiameter">Largest diameter of interest.</param>
    /// <param name="faceBudget">Maximum faces to examine. Zero means all.</param>
    /// <returns>The bores found, and how many faces were examined.</returns>
    public (Bore[] Bores, int FacesScanned) GetBores(
        double minDiameter = 1.4,
        double maxDiameter = 14.0,
        int faceBudget = 8000)
    {
        using var lease = Lease();
        nint pointer = lease.Pointer;

        // Two passes: the first counts, the second fills. Counting is cheap relative to a
        // wrong guess at the buffer size on a large import.
        int count;
        int facesScanned;
        NativeMethods.ThrowIfFailed(
            NativeMethods.Bores(
                pointer, minDiameter, maxDiameter, faceBudget,
                null, 0, out count, out facesScanned),
            nameof(GetBores));

        if (count == 0)
        {
            return ([], facesScanned);
        }

        var bores = new Bore[count];
        fixed (Bore* slot = bores)
        {
            NativeMethods.ThrowIfFailed(
                NativeMethods.Bores(
                    pointer, minDiameter, maxDiameter, faceBudget, slot, count, out _, out _),
                nameof(GetBores));
        }

        return (bores, facesScanned);
    }

    // ------------------------------------------------------------ modelling

    /// <summary>Returns an independent copy sharing the same underlying geometry.</summary>
    public Shape Clone()
    {
        using var lease = Lease();
        return Produce(
            NativeMethods.ShapeClone(lease.Pointer, out nint result), result, nameof(Clone));
    }

    /// <summary>Returns this shape translated by <paramref name="offset"/>.</summary>
    /// <param name="offset">Translation vector.</param>
    public Shape Translated(Point3d offset)
    {
        using var lease = Lease();
        return Produce(
            NativeMethods.ShapeTranslate(lease.Pointer, offset, out nint result),
            result,
            nameof(Translated));
    }

    /// <summary>Returns this shape rotated about an arbitrary axis.</summary>
    /// <param name="origin">A point on the rotation axis.</param>
    /// <param name="direction">Axis direction. Must not be a zero vector.</param>
    /// <param name="radians">Rotation angle in radians, right-handed about the axis.</param>
    public Shape Rotated(Point3d origin, Point3d direction, double radians)
    {
        using var lease = Lease();
        return Produce(
            NativeMethods.ShapeRotate(lease.Pointer, origin, direction, radians, out nint result),
            result,
            nameof(Rotated));
    }

    /// <summary>Boolean union of this shape and <paramref name="other"/>.</summary>
    /// <param name="other">The shape to add.</param>
    public Shape Union(Shape other) => Combine(other, BooleanOp.Fuse, nameof(Union));

    /// <summary>Boolean difference: this shape with <paramref name="other"/> removed.</summary>
    /// <param name="other">The shape to remove.</param>
    public Shape Subtract(Shape other) => Combine(other, BooleanOp.Cut, nameof(Subtract));

    /// <summary>Boolean intersection of this shape and <paramref name="other"/>.</summary>
    /// <param name="other">The shape to intersect with.</param>
    public Shape Intersect(Shape other) => Combine(other, BooleanOp.Common, nameof(Intersect));

    /// <summary>Intersection curves between this shape and <paramref name="other"/>.</summary>
    /// <param name="other">The shape to section against.</param>
    public Shape Section(Shape other) => Combine(other, BooleanOp.Section, nameof(Section));

    /// <summary>Rounds every edge with a constant radius.</summary>
    /// <param name="radius">Fillet radius. Must be positive and small enough for the geometry.</param>
    public Shape Fillet(double radius)
    {
        using var lease = Lease();
        return Produce(
            NativeMethods.FilletAll(lease.Pointer, radius, out nint result), result, nameof(Fillet));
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

    // -------------------------------------------------------------- meshing

    /// <summary>
    /// Tessellates this shape into a triangle mesh. The result is a standalone snapshot
    /// and stays valid after the shape is disposed.
    /// </summary>
    /// <param name="options">
    /// Tessellation quality. Defaults to <see cref="MeshingOptions.Default"/>.
    /// </param>
    public TriangleMesh Tessellate(MeshingOptions? options = null)
    {
        MeshingOptions resolved = options ?? MeshingOptions.Default;

        var native = new NativeMeshParams
        {
            LinearDeflection = resolved.LinearDeflection,
            AngularDeflection = resolved.AngularDeflection,
            Relative = resolved.Relative ? 1 : 0,
            Parallel = resolved.Parallel ? 1 : 0,
        };

        using var lease = Lease();
        NativeMethods.ThrowIfFailed(
            NativeMethods.MeshCreate(lease.Pointer, in native, out nint result),
            nameof(Tessellate));

        return TriangleMesh.Adopt(result);
    }

    /// <summary>
    /// Tessellates this shape, re-meshing an existing triangulation that does not match
    /// the request when <paramref name="force"/> is set, and returns a snapshot.
    /// </summary>
    /// <param name="options">Tessellation quality.</param>
    /// <param name="force">
    /// Replace a triangulation that is finer than asked for. See <see cref="Mesh"/>.
    /// </param>
    public TriangleMesh Tessellate(MeshingOptions? options, bool force)
    {
        if (force)
        {
            Mesh(options, force: true);
        }

        return Tessellate(options);
    }

    /// <summary>
    /// Tessellates this shape in place — the triangulation is cached on the shape, as
    /// with <see cref="Tessellate(MeshingOptions?)"/> — and reports what it now carries,
    /// without copying a snapshot out.
    /// </summary>
    /// <param name="options">
    /// Tessellation quality. Defaults to <see cref="MeshingOptions.Default"/>.
    /// </param>
    /// <param name="force">
    /// <para>
    /// False keeps an existing triangulation that is at least as fine as requested, which
    /// is OCCT's behaviour and the reason a <em>coarser</em> request used to do nothing:
    /// a face is left alone whenever its deflection is under 1.1× the request.
    /// </para>
    /// <para>
    /// True also requires it to be over 0.9× the request, so a mismatch in either
    /// direction is re-meshed. Check <see cref="MeshSummary.Remeshed"/> to see which
    /// happened.
    /// </para>
    /// </param>
    /// <remarks>
    /// Meshing changes the triangulation seen through every <see cref="Shape"/> that
    /// shares this geometry, and a <see cref="Scene"/> built before it keeps the mesh it
    /// was built from. Use this instead of <c>using (shape.Tessellate(...)) { }</c> when
    /// you only want the shape meshed: the snapshot evaluates a surface normal at every
    /// node, which is most of its cost.
    /// </remarks>
    public MeshSummary Mesh(MeshingOptions? options = null, bool force = false)
    {
        MeshingOptions resolved = options ?? MeshingOptions.Default;

        var native = new NativeMeshParams
        {
            LinearDeflection = resolved.LinearDeflection,
            AngularDeflection = resolved.AngularDeflection,
            Relative = resolved.Relative ? 1 : 0,
            Parallel = resolved.Parallel ? 1 : 0,
        };

        using var lease = Lease();
        NativeMethods.ThrowIfFailed(
            NativeMethods.ShapeMesh(lease.Pointer, in native, force ? 1 : 0, out MeshSummary summary),
            nameof(Mesh));

        return summary;
    }

    /// <summary>
    /// Casts a batch of rays against the exact B-rep and returns each ray's nearest hit.
    /// </summary>
    /// <param name="origins">Ray origins.</param>
    /// <param name="directions">Ray directions, one per origin; need not be unit.</param>
    /// <param name="maxDistance">Furthest hit to report, in model units.</param>
    /// <param name="minDistance">
    /// Nearest hit to report. Keep it positive for origins sampled <em>on</em> the shape,
    /// or each ray hits its own face at zero.
    /// </param>
    /// <returns>One <see cref="RayHit"/> per ray, in order.</returns>
    /// <remarks>
    /// <c>IntCurvesFace_ShapeIntersector</c>, loaded once for the batch: each ray meets the
    /// faces' true surfaces, classified against their real boundaries, so tool reach, wall
    /// thickness, sink and escape readings are exact rather than chord-limited. Face
    /// indices join <see cref="GetFaceMap"/>. Single-threaded.
    /// </remarks>
    public RayHit[] Intersect(
        ReadOnlySpan<Point3d> origins,
        ReadOnlySpan<Vector3d> directions,
        double maxDistance,
        double minDistance = 1e-6)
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

        var packed = new Point3d[directions.Length];
        for (int i = 0; i < directions.Length; i++)
        {
            packed[i] = new Point3d(directions[i].X, directions[i].Y, directions[i].Z);
        }

        using var lease = Lease();

        fixed (Point3d* originPointer = origins)
        fixed (Point3d* directionPointer = packed)
        fixed (RayHit* hitPointer = hits)
        {
            NativeMethods.ThrowIfFailed(
                NativeMethods.ShapeIntersectRays(
                    lease.Pointer,
                    originPointer,
                    directionPointer,
                    origins.Length,
                    minDistance,
                    maxDistance,
                    hitPointer),
                nameof(Intersect));
        }

        return hits;
    }

    /// <summary>
    /// How much of each face can be seen from <paramref name="direction"/> — the viewer at
    /// infinity along it, looking back — as fractions of the face's area.
    /// </summary>
    /// <param name="direction">Where the viewer is; need not be unit.</param>
    /// <param name="samplesPerSide">
    /// Sample grid per face, 2–256. The fractions are quantised to 1 ÷ samples² per face.
    /// </param>
    /// <param name="maxThreads">Threads to split faces across; 0 for all cores.</param>
    /// <returns>One entry per face, indexed as <see cref="GetFaceMap"/>.</returns>
    /// <remarks>
    /// Not HLR: <c>HLRBRep_Algo</c> reports visible edges, not face areas. Each face is
    /// sampled over its trimmed parameter domain, weighted by area, and every sample casts
    /// an exact ray toward the viewer. See <see cref="FaceVisibility"/> for reading
    /// undercuts, side actions and the parting line off the result.
    /// </remarks>
    public FaceVisibility[] VisibleFaces(Vector3d direction, int samplesPerSide = 12, int maxThreads = 0)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(samplesPerSide, 2);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(samplesPerSide, 256);
        ArgumentOutOfRangeException.ThrowIfNegative(maxThreads);

        using var lease = Lease();

        var view = new Point3d(direction.X, direction.Y, direction.Z);

        NativeMethods.ThrowIfFailed(
            NativeMethods.ShapeVisibleFaces(lease.Pointer, view, samplesPerSide, maxThreads, null, 0, out int count),
            nameof(VisibleFaces));

        var faces = new FaceVisibility[count];

        if (count > 0)
        {
            fixed (FaceVisibility* slot = faces)
            {
                NativeMethods.ThrowIfFailed(
                    NativeMethods.ShapeVisibleFaces(
                        lease.Pointer, view, samplesPerSide, maxThreads, slot, count, out _),
                    nameof(VisibleFaces));
            }
        }

        return faces;
    }

    /// <summary>
    /// What this shape's cached triangulation currently is — counts and the recorded
    /// deflection, meshing nothing.
    /// </summary>
    public MeshSummary GetMeshSummary()
    {
        using var lease = Lease();
        NativeMethods.ThrowIfFailed(
            NativeMethods.ShapeMeshSummary(lease.Pointer, out MeshSummary summary),
            nameof(GetMeshSummary));

        return summary;
    }

    // ------------------------------------------------------------- lifetime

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

    // -------------------------------------------------------------- helpers

    private HandleLease Lease()
    {
        ObjectDisposedException.ThrowIf(_disposed, this);
        return new HandleLease(_handle);
    }

    /// <summary>
    /// Exposes the underlying handle for callers that must hold several leases at once —
    /// <see cref="HandleLease"/> is a ref struct and cannot be stored in a collection.
    /// Callers are responsible for the ref-count.
    /// </summary>
    internal SafeHandle AcquireHandle()
    {
        ObjectDisposedException.ThrowIf(_disposed, this);
        return _handle;
    }

    private Shape Combine(Shape other, BooleanOp op, string operation)
    {
        ArgumentNullException.ThrowIfNull(other);

        using var mine = Lease();
        using var theirs = other.Lease();

        return Produce(
            NativeMethods.Boolean((int)op, mine.Pointer, theirs.Pointer, out nint result),
            result,
            operation);
    }

    private static Shape Produce(OcctStatus status, nint pointer, string operation)
    {
        NativeMethods.ThrowIfFailed(status, operation);

        if (pointer == nint.Zero)
        {
            throw new OcctException(
                OcctErrorKind.Unknown, $"{operation} reported success but returned no shape.");
        }

        return new Shape(ShapeHandle.Adopt(pointer));
    }

    /// <summary>
    /// Fuses this shape's solids into one, or returns null if there is nothing to fuse or
    /// the fuse fails.
    /// </summary>
    /// <remarks>
    /// Only used by <see cref="SectionMethod.Auto"/>. Returns null rather than throwing so
    /// the caller can surface the <em>original</em> failure, which describes the actual
    /// geometry problem, instead of a secondary one from the recovery attempt.
    /// </remarks>
    private Shape? TryFuseSolids()
    {
        Shape[] solids;

        try
        {
            solids = GetSubShapes(ShapeType.Solid);
        }
        catch (OcctException)
        {
            return null;
        }

        try
        {
            if (solids.Length < 2)
            {
                return null;
            }

            Shape accumulated = solids[0].Clone();

            try
            {
                for (int i = 1; i < solids.Length; i++)
                {
                    Shape next = accumulated.Union(solids[i]);
                    accumulated.Dispose();
                    accumulated = next;
                }

                return accumulated;
            }
            catch (OcctException)
            {
                accumulated.Dispose();
                return null;
            }
        }
        finally
        {
            foreach (Shape solid in solids)
            {
                solid.Dispose();
            }
        }
    }

    private delegate OcctStatus ReadFile(string path, out nint result);

    private static Shape Load(string path, ReadFile read, string operation)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);
        return Produce(read(path, out nint result), result, operation);
    }
}
