using System.Diagnostics;
using MechFaber.CadKernel.SolidCore.Interop;

namespace MechFaber.CadKernel.SolidCore;

/// <summary>
/// The rest of MechFaber.CadKernel.OCCT's <c>Shape</c> surface: <see cref="Slab"/>, <see cref="ToNurbs"/>,
/// <see cref="Revolved"/>, the mesh summary (<see cref="Mesh"/>, <see cref="GetMeshSummary"/>)
/// and <see cref="GetOptimalBoundingBoxFast"/>.
/// </summary>
public sealed unsafe partial class Shape
{
    /// <summary>The triangulation this shape was last meshed at (<see cref="Mesh"/> or
    /// <see cref="Tessellate(MeshingOptions?)"/>); null until then. One immutable record, swapped
    /// whole, so concurrent readers never see a torn state.</summary>
    private MeshState? _mesh;

    private sealed record MeshState(double Chord, MeshSummary Summary);

    /// <summary>The chord tolerance of the last mesh, or null when this shape has not been meshed.
    /// <see cref="Scene.Add(Shape, MeshingOptions?, double?)"/> with null options reuses it, as
    /// MechFaber.CadKernel.OCCT's scene reused the cached triangulation.</summary>
    internal double? MeshedChord => Volatile.Read(ref _mesh)?.Chord;

    // ------------------------------------------------------------------ factories

    /// <summary>
    /// A thin oriented slab: a square box of side <paramref name="span"/> and thickness
    /// <paramref name="thickness"/>, centred on <paramref name="point"/>, its thickness along
    /// <paramref name="axis"/>. Volume <c>span² · thickness</c>.
    /// </summary>
    /// <param name="point">Centre of the slab.</param>
    /// <param name="axis">Slab normal. Must not be zero.</param>
    /// <param name="span">Side of the square face. Must be positive.</param>
    /// <param name="thickness">Thickness along the axis. Must be positive.</param>
    public static Shape Slab(Point3d point, Vector3d axis, double span, double thickness = 0.5)
    {
        if (!(span > 0) || double.IsInfinity(span))
        {
            throw new ArgumentOutOfRangeException(nameof(span), span, "The span must be positive and finite.");
        }

        if (!(thickness > 0) || double.IsInfinity(thickness))
        {
            throw new ArgumentOutOfRangeException(nameof(thickness), thickness, "The thickness must be positive and finite.");
        }

        Vector3d n = axis.Normalized();
        if (n == default)
        {
            throw new ArgumentException("The slab axis must not be zero.", nameof(axis));
        }

        (Vector3d u, Vector3d v) = PlaneAxes(n);
        using Shape box = Box(new Point3d(-0.5 * span, -0.5 * span, -0.5 * thickness), span, span, thickness);

        // Row-vector placement: x -> u, y -> v, z -> n (right-handed, v = n x u), origin -> point.
        Span<double> m =
        [
            u.X, u.Y, u.Z, 0,
            v.X, v.Y, v.Z, 0,
            n.X, n.Y, n.Z, 0,
            point.X, point.Y, point.Z, 1,
        ];
        return box.Transformed(m, nameof(Slab));
    }

    /// <summary>
    /// This shape with every analytic surface and edge curve rewritten as its exact (rational)
    /// B-spline (<c>sc_to_nurbs</c>, the kernel's <c>turn_to_nurbs</c>).
    /// </summary>
    /// <remarks>
    /// The geometry is preserved, not approximated: volume, area and bounds are unchanged, but no
    /// face reports a plane, cylinder, cone, sphere or torus afterwards (<see cref="GetFaceMap"/>
    /// gives <see cref="SurfaceType.BSpline"/>). As in MechFaber.CadKernel.OCCT, the point is to exercise
    /// code on genuine NURBS against answers still known in closed form.
    /// </remarks>
    public Shape ToNurbs()
    {
        using var l = Lease();
        nint r;
        return Produce(NativeMethods.ToNurbs(l.Pointer, &r), r, nameof(ToNurbs));
    }

    /// <summary>Sweeps this shape (a face or sheet) about an axis (<c>sc_revolve_body</c>).</summary>
    /// <param name="origin">A point on the axis.</param>
    /// <param name="axis">Axis direction. Must not be zero.</param>
    /// <param name="radians">Sweep angle, right-handed about <paramref name="axis"/>; 0 or a magnitude
    /// of 2π or more is a full revolution, a negative angle turns the other way.</param>
    /// <remarks>
    /// <para>
    /// The profile is the sheet's boundary, so a planar face sweeps into a solid; a partial turn is
    /// capped. The profile must not cross the axis. A closed solid has no boundary to sweep and
    /// throws <see cref="SolidCoreException"/> with <see cref="SolidCoreErrorKind.InvalidArgument"/>
    /// (MechFaber.CadKernel.OCCT swept a wire into a shell; solidcore shapes are never wires).
    /// </para>
    /// <para>
    /// Unlike MechFaber.CadKernel.OCCT, revolving a disc gives a face the kernel knows as a torus. The
    /// volume is still Pappus's <c>V = 2π·d·A</c>; use <see cref="ToNurbs"/> on the result for
    /// free-form faces.
    /// </para>
    /// </remarks>
    public Shape Revolved(Point3d origin, Vector3d axis, double radians)
    {
        Vector3d k = axis.Normalized();
        if (k == default)
        {
            throw new ArgumentException("The revolution axis must not be zero.", nameof(axis));
        }

        if (!double.IsFinite(radians))
        {
            throw new ArgumentOutOfRangeException(nameof(radians), radians, "The angle must be finite.");
        }

        if (radians < 0)
        {
            k = -k;
            radians = -radians;
        }

        if (radians == 0 || radians >= 2 * Math.PI)
        {
            radians = 2 * Math.PI;
        }

        using var l = Lease();
        nint r;
        return Produce(NativeMethods.RevolveBody(l.Pointer, (double*)&origin, (double*)&k, radians, &r), r, nameof(Revolved));
    }

    // ------------------------------------------------------------------ mesh summary

    /// <summary>
    /// Meshes this shape and reports what it carries, without copying a snapshot out; the
    /// counterpart of MechFaber.CadKernel.OCCT's in-place <c>Mesh</c>.
    /// </summary>
    /// <param name="options">Quality; defaults to <see cref="MeshingOptions.Default"/>.</param>
    /// <param name="force">
    /// False keeps the last mesh when its chord tolerance is at most 1.1× the request (at least as
    /// fine); true also requires it to be at least 0.9× the request, so a mismatch either way is
    /// re-meshed. These are MechFaber.CadKernel.OCCT's rules; <see cref="MeshSummary.Remeshed"/> says which
    /// happened.
    /// </param>
    /// <remarks>
    /// solidcore keeps no triangulation on the body. What a shape remembers is its last mesh's
    /// tolerance and summary (per <see cref="Shape"/> object, not shared with clones), which
    /// <see cref="GetMeshSummary"/>, <see cref="Measure"/>'s <see cref="Measurement.TriangleCount"/>
    /// and <see cref="Scene.Add(Shape, MeshingOptions?, double?)"/> with null options read.
    /// </remarks>
    /// <exception cref="SolidCoreException">Kind <see cref="SolidCoreErrorKind.MeshFailed"/> when a face could not be meshed.</exception>
    public MeshSummary Mesh(MeshingOptions? options = null, bool force = false)
    {
        double chord = (options ?? MeshingOptions.Default).ChordFor(GetBoundingBox());
        MeshState? held = Volatile.Read(ref _mesh);
        if (held is not null && held.Chord <= 1.1 * chord && (!force || held.Chord >= 0.9 * chord))
        {
            return held.Summary.WithRemeshed(false);
        }

        return Remember(chord, TessellateAt(chord)).WithRemeshed(true);
    }

    /// <summary>
    /// What this shape was last meshed at (<see cref="Mesh"/> or <see cref="Tessellate(MeshingOptions?)"/>),
    /// meshing nothing. Before any mesh: zero triangles and nodes, <see cref="MeshSummary.FacesTotal"/>
    /// the face count.
    /// </summary>
    public MeshSummary GetMeshSummary()
    {
        MeshState? held = Volatile.Read(ref _mesh);
        return held is not null ? held.Summary : new MeshSummary(0, 0, 0, 0, Counts().Faces, false);
    }

    /// <summary>Records <paramref name="mesh"/> as this shape's current mesh and returns its summary.</summary>
    private MeshSummary Remember(double chord, TriangleMesh mesh)
    {
        MeshFaceRange[] ranges = mesh.GetFaceRanges();
        int meshed = 0;
        foreach (MeshFaceRange r in ranges)
        {
            meshed += r.TriangleCount > 0 ? 1 : 0;
        }

        var summary = new MeshSummary(chord, mesh.TriangleCount, mesh.VertexCount, meshed, ranges.Length, false);
        Volatile.Write(ref _mesh, new MeshState(chord, summary));
        return summary;
    }

    // ------------------------------------------------------------------ bounds

    /// <summary>
    /// The exact box, with MechFaber.CadKernel.OCCT's <c>GetOptimalBoundingBoxFast</c> signature.
    /// </summary>
    /// <param name="maxThreads">0 for all cores, 1 for serial. Ignored: the kernel's box is one call.</param>
    /// <param name="strategy">Ignored: there is nothing to cull; every strategy returns the same box.</param>
    /// <returns>The box (identical to <see cref="GetBoundingBox"/>) and a search record:
    /// every face counted as evaluated (<see cref="BoundsSearch.CullRate"/> 0),
    /// <see cref="BoundsSearch.StrategyUsed"/> <see cref="BoundsStrategy.Flat"/>, one thread,
    /// <see cref="BoundsSearch.FacesAnalytic"/> not computed (0), and the call's time as
    /// <see cref="BoundsSearch.Exact"/>.</returns>
    public (BoundingBox Bounds, BoundsSearch Search) GetOptimalBoundingBoxFast(
        int maxThreads = 0,
        BoundsStrategy strategy = BoundsStrategy.Auto)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(maxThreads);
        _ = strategy;
        long start = Stopwatch.GetTimestamp();
        BoundingBox box = GetBoundingBox();
        TimeSpan exact = Stopwatch.GetElapsedTime(start);
        int faces = Counts().Faces;
        return (box, new BoundsSearch(faces, faces, 0, 1, BoundsStrategy.Flat, TimeSpan.Zero, exact));
    }
}
