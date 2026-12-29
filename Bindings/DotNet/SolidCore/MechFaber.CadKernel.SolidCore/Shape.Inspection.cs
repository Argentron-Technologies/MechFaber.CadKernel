using MechFaber.CadKernel.SolidCore.Interop;

namespace MechFaber.CadKernel.SolidCore;

/// <summary>Inspection queries (inspect.rs): one crossing per query, every index 0-based.</summary>
public sealed unsafe partial class Shape
{
    private ulong _hashLow;
    private ulong _hashHigh;
    private int _hashState; // 0 not computed, 1 content hash, 2 identity (the body was gone)

    /// <summary>
    /// Every face classified in one call (<c>sc_face_map</c>): surface kind, area, centroid,
    /// outward normal, parameter bounds in OCCT's conventions, analytic axis and radius.
    /// <see cref="FaceInfo.Index"/> is the 0-based record index.
    /// </summary>
    public FaceInfo[] GetFaceMap()
    {
        using var l = Lease();
        ScArray a;
        Native.Check(NativeMethods.FaceMap(l.Pointer, &a), nameof(GetFaceMap));
        return a.Take<FaceInfo>(&NativeMethods.FaceInfosFree);
    }

    /// <summary>Every edge with its curve kind and exact length (<c>sc_edge_map</c>); seams once.</summary>
    public EdgeInfo[] GetEdgeMap()
    {
        using var l = Lease();
        ScArray a;
        Native.Check(NativeMethods.EdgeMap(l.Pointer, &a), nameof(GetEdgeMap));
        return a.Take<EdgeInfo>(&NativeMethods.EdgeInfosFree);
    }

    /// <summary>Every face's distinct edges, with a range and perimeter per face (<c>sc_face_edge_map</c>).</summary>
    public FaceEdgeMap GetFaceEdgeMap()
    {
        using var l = Lease();
        ScArray edges;
        ScArray ranges;
        Native.Check(NativeMethods.FaceEdgeMap(l.Pointer, &edges, &ranges), nameof(GetFaceEdgeMap));
        EdgeInfo[] e;
        FaceEdgeRange[] r;
        try
        {
            e = edges.Take<EdgeInfo>(&NativeMethods.EdgeInfosFree);
        }
        finally
        {
            r = ranges.Take<FaceEdgeRange>(&NativeMethods.FaceEdgeRangesFree);
        }

        return new FaceEdgeMap(e, r);
    }

    /// <summary>
    /// Cylindrical faces with a diameter in [<paramref name="minDiameter"/>, <paramref name="maxDiameter"/>]
    /// (<c>sc_bores</c>). Raw input to <see cref="FeatureExtractor"/>.
    /// </summary>
    /// <param name="minDiameter">Smallest diameter of interest.</param>
    /// <param name="maxDiameter">Largest diameter of interest.</param>
    /// <param name="faceBudget">Maximum faces to examine; 0 for all.</param>
    /// <returns>The bores, and how many faces were examined.</returns>
    public (Bore[] Bores, int FacesScanned) GetBores(double minDiameter = 1.4, double maxDiameter = 14.0, int faceBudget = 8000)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(faceBudget);
        using var l = Lease();
        ScArray a;
        uint scanned;
        Native.Check(NativeMethods.Bores(l.Pointer, minDiameter, maxDiameter, (uint)faceBudget, &a, &scanned), nameof(GetBores));
        return (a.Take<Bore>(&NativeMethods.BoresFree), (int)scanned);
    }

    /// <summary>
    /// Sub-shapes of a kind, each an independent shape to dispose.
    /// <list type="bullet">
    /// <item><see cref="ShapeType.Solid"/>: each material region with its cavities
    /// (<c>sc_solids</c>); a sheet has none.</item>
    /// <item><see cref="ShapeType.Shell"/>: each face shell as a body of its own
    /// (<c>sc_shell_sheets</c>), in record order: a box gives one, a solid with a cavity two. An
    /// open shell is a sheet; a closed shell is the solid it bounds (its area is the shell's; a
    /// cavity's wall comes back filled, faces outward), since the kernel has no closed shell that
    /// bounds nothing.</item>
    /// <item><see cref="ShapeType.Face"/>: each face as a one-face sheet body
    /// (<c>sc_face_sheets</c>), in record order, so element <c>i</c> is face index <c>i</c> of
    /// <see cref="GetFaceMap"/> and every other query; oriented as this shape uses it.</item>
    /// </list>
    /// Other kinds (edges, vertices, wires, compounds) are addressed by record index and throw a
    /// <see cref="SolidCoreException"/> with <see cref="SolidCoreErrorKind.InvalidArgument"/>.
    /// </summary>
    /// <param name="type"><see cref="ShapeType.Solid"/>, <see cref="ShapeType.Shell"/> or <see cref="ShapeType.Face"/>.</param>
    public Shape[] GetSubShapes(ShapeType type)
    {
        using var l = Lease();
        ScBodyList list;
        int status = type switch
        {
            ShapeType.Solid => NativeMethods.Solids(l.Pointer, &list),
            ShapeType.Shell => NativeMethods.ShellSheets(l.Pointer, &list),
            ShapeType.Face => NativeMethods.FaceSheets(l.Pointer, &list),
            _ => throw new SolidCoreException(
                SolidCoreErrorKind.InvalidArgument,
                $"GetSubShapes failed: solidcore returns solids, shells and faces as shapes; {type} entities are addressed by record index."),
        };
        Native.Check(status, nameof(GetSubShapes));
        var shapes = new Shape[checked((int)list.Len)];
        try
        {
            for (int i = 0; i < shapes.Length; i++)
            {
                shapes[i] = Adopt(list.Ptr[i]);
            }
        }
        finally
        {
            NativeMethods.BodyListFree(list);
        }

        return shapes;
    }

    /// <summary>
    /// Groups shapes into one body with no boolean (<c>sc_compound</c>): overlapping solids stay
    /// separate solids, so volumes add and shared material counts twice.
    /// </summary>
    /// <param name="shapes">The shapes. Not disposed; the result is independent of them.</param>
    public static Shape Compound(IReadOnlyList<Shape> shapes)
    {
        ArgumentNullException.ThrowIfNull(shapes);
        if (shapes.Count == 0)
        {
            throw new ArgumentException("At least one shape is required.", nameof(shapes));
        }

        using var leases = new LeaseSet(shapes, nameof(shapes));
        nint r;
        fixed (nint* p = leases.Pointers)
        {
            return Produce(NativeMethods.Compound(p, (nuint)leases.Pointers.Length, &r), r, nameof(Compound));
        }
    }

    /// <summary>
    /// Locates edges used by a face count other than two: open boundaries (1) and non-manifold
    /// edges (3+) (<c>sc_topology_defects</c>).
    /// </summary>
    /// <param name="maxDefects">Maximum defects listed. The totals are always complete.</param>
    public TopologyReport CheckTopology(int maxDefects = 12)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(maxDefects);
        using var l = Lease();
        ScArray a;
        uint open;
        uint nonManifold;
        Native.Check(NativeMethods.TopologyDefects(l.Pointer, &a, &open, &nonManifold), nameof(CheckTopology));
        TopologyDefect[] all = a.Take<TopologyDefect>(&NativeMethods.TopoDefectsFree);
        return new TopologyReport(all.Length > maxDefects ? all[..maxDefects] : all, (int)open, (int)nonManifold);
    }

    /// <summary>
    /// Exact section properties at the plane through <paramref name="point"/> normal to
    /// <paramref name="normal"/> (<c>sc_section_props</c>).
    /// </summary>
    /// <param name="point">A point on the plane.</param>
    /// <param name="normal">Plane normal.</param>
    /// <param name="method">Ignored: the section is always exact (see <see cref="SectionMethod"/>).</param>
    /// <exception cref="SolidCoreException">Kind <see cref="SolidCoreErrorKind.EmptyResult"/> when the plane misses.</exception>
    public SectionProperties GetSectionProperties(Point3d point, Vector3d normal, SectionMethod method = SectionMethod.Tessellation)
    {
        _ = method;
        using var l = Lease();
        SectionProperties p;
        Native.Check(NativeMethods.SectionProps(l.Pointer, (double*)&point, (double*)&normal, &p), nameof(GetSectionProperties));
        return p;
    }

    /// <summary>
    /// The weakest of <paramref name="samples"/> sections along <paramref name="axis"/>, over
    /// 8 %–92 % of the body's extent (<c>sc_weakest_section</c>).
    /// </summary>
    /// <param name="axis">Axis to sweep along.</param>
    /// <param name="samples">Number of planes; at least 2.</param>
    /// <param name="method">Ignored: always exact.</param>
    /// <returns>The governing section and its position along the unit axis (a dot product with it).</returns>
    public (SectionProperties Section, double Position) GetWeakestSection(Vector3d axis, int samples = 5, SectionMethod method = SectionMethod.Tessellation)
    {
        _ = method;
        ArgumentOutOfRangeException.ThrowIfLessThan(samples, 2);
        using var l = Lease();
        SectionProperties p;
        double position;
        Native.Check(NativeMethods.WeakestSection(l.Pointer, (double*)&axis, (uint)samples, &p, &position), nameof(GetWeakestSection));
        return (p, position);
    }

    /// <summary>
    /// How much of each face is seen from <paramref name="direction"/> (the viewer infinitely far
    /// along it), as fractions of the face's area (<c>sc_visible_faces</c>).
    /// </summary>
    /// <param name="direction">Where the viewer is.</param>
    /// <param name="samplesPerSide">Sample grid per face, 2–256.</param>
    /// <param name="maxThreads">Threads to spread faces over; 0 for all cores.</param>
    /// <returns>One entry per record face, in face order.</returns>
    public FaceVisibility[] VisibleFaces(Vector3d direction, int samplesPerSide = 12, int maxThreads = 0)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(samplesPerSide, 2);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(samplesPerSide, 256);
        ArgumentOutOfRangeException.ThrowIfNegative(maxThreads);
        using var l = Lease();
        ScArray a;
        Native.Check(NativeMethods.VisibleFaces(l.Pointer, (double*)&direction, (uint)samplesPerSide, (uint)maxThreads, &a), nameof(VisibleFaces));
        return a.Take<FaceVisibility>(&NativeMethods.FaceVisibilitiesFree);
    }

    /// <summary>Total edge length and the centroid of the edges (<c>sc_linear_props</c>).</summary>
    public LinearProperties GetLinearProperties()
    {
        using var l = Lease();
        double* v = stackalloc double[4];
        Native.Check(NativeMethods.LinearProps(l.Pointer, v), nameof(GetLinearProperties));
        return new LinearProperties(v[0], new Point3d(v[1], v[2], v[3]));
    }

    /// <summary>
    /// True when <paramref name="other"/> is the same body: the same handle, or a body with an
    /// identical record (<c>sc_is_same</c>). OCCT compared sub-shape identity; solidcore compares
    /// content.
    /// </summary>
    /// <param name="other">The shape to compare against.</param>
    public bool IsSameAs(Shape other)
    {
        ArgumentNullException.ThrowIfNull(other);
        using var mine = Lease();
        using var theirs = other.Lease();
        byte same;
        Native.Check(NativeMethods.IsSame(mine.Pointer, theirs.Pointer, &same), nameof(IsSameAs));
        return same != 0;
    }

    /// <summary>
    /// A stable 128-bit hash of the body's record (<c>sc_content_hash</c>): equal records give equal
    /// hashes in every run and on every machine. For caches keyed on geometry.
    /// </summary>
    public UInt128 ContentHash()
    {
        using var l = Lease();
        ulong* h = stackalloc ulong[2];
        Native.Check(NativeMethods.ContentHash(l.Pointer, h), nameof(ContentHash));
        return new UInt128(h[1], h[0]);
    }

    /// <summary>
    /// The content hash folded to 32 bits, computed once and cached (a body never changes).
    /// Consistent with <see cref="object.Equals(object?)"/>, which stays reference equality; use
    /// <see cref="IsSameAs"/> for content equality. A shape first hashed after disposal falls back
    /// to its identity hash, and keeps it.
    /// </summary>
    public override int GetHashCode()
    {
        if (Volatile.Read(ref _hashState) == 0)
        {
            ulong lo;
            ulong hi;
            int state;
            try
            {
                UInt128 h = ContentHash();
                lo = (ulong)h;
                hi = (ulong)(h >> 64);
                state = 1;
            }
            catch (ObjectDisposedException)
            {
                lo = (ulong)System.Runtime.CompilerServices.RuntimeHelpers.GetHashCode(this);
                hi = 0;
                state = 2;
            }

            lock (_handle)
            {
                if (_hashState == 0)
                {
                    _hashLow = lo;
                    _hashHigh = hi;
                    Volatile.Write(ref _hashState, state);
                }
            }
        }

        return HashCode.Combine(_hashLow, _hashHigh);
    }

    /// <summary>Reference equality, as before; see <see cref="IsSameAs"/> for content equality.</summary>
    /// <param name="obj">The other object.</param>
    public override bool Equals(object? obj) => ReferenceEquals(this, obj);
}
