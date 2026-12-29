using MechFaber.CadKernel.OCCT.Interop;

namespace MechFaber.CadKernel.OCCT;

/// <summary>
/// A triangulated snapshot of a <see cref="Shape"/>, laid out for direct upload to a GPU
/// buffer or a mesh-processing library.
/// </summary>
/// <remarks>
/// <para>
/// <see cref="Vertices"/>, <see cref="Normals"/> and <see cref="Indices"/> are zero-copy
/// views over native memory owned by this instance. They are invalid once
/// <see cref="Dispose"/> runs — do not let a span outlive the mesh.
/// </para>
/// <para>
/// Vertices are welded per-face only, so a cube has 24 vertices rather than 8. This is
/// deliberate: sharing vertices across faces would average away the hard normals at the
/// seams.
/// </para>
/// </remarks>
public sealed unsafe class TriangleMesh : IDisposable
{
    private readonly MeshHandle _handle;
    private readonly double* _vertices;
    private readonly double* _normals;
    private readonly int* _indices;
    private bool _disposed;

    private TriangleMesh(
        MeshHandle handle,
        int vertexCount,
        int triangleCount,
        double* vertices,
        double* normals,
        int* indices)
    {
        _handle = handle;
        VertexCount = vertexCount;
        TriangleCount = triangleCount;
        _vertices = vertices;
        _normals = normals;
        _indices = indices;
    }

    /// <summary>Number of vertices.</summary>
    public int VertexCount { get; }

    /// <summary>Number of triangles. <see cref="Indices"/> has three entries per triangle.</summary>
    public int TriangleCount { get; }

    /// <summary>True when the kernel supplied per-vertex normals for every face.</summary>
    public bool HasNormals => _normals is not null;

    /// <summary>Vertex positions, in model units.</summary>
    /// <exception cref="ObjectDisposedException">The mesh has been disposed.</exception>
    public ReadOnlySpan<Point3d> Vertices
    {
        get
        {
            ThrowIfDisposed();
            return _vertices is null ? [] : new ReadOnlySpan<Point3d>(_vertices, VertexCount);
        }
    }

    /// <summary>
    /// Outward unit normals, one per vertex and index-aligned with <see cref="Vertices"/>.
    /// Empty when <see cref="HasNormals"/> is false — partial normals are dropped
    /// wholesale, because a consumer indexing them in lockstep would read garbage.
    /// </summary>
    /// <exception cref="ObjectDisposedException">The mesh has been disposed.</exception>
    public ReadOnlySpan<Vector3d> Normals
    {
        get
        {
            ThrowIfDisposed();
            return _normals is null ? [] : new ReadOnlySpan<Vector3d>(_normals, VertexCount);
        }
    }

    /// <summary>
    /// Zero-based triangle indices, three per triangle, wound counter-clockwise when viewed
    /// from outside the solid.
    /// </summary>
    /// <exception cref="ObjectDisposedException">The mesh has been disposed.</exception>
    public ReadOnlySpan<int> Indices
    {
        get
        {
            ThrowIfDisposed();
            return _indices is null ? [] : new ReadOnlySpan<int>(_indices, TriangleCount * 3);
        }
    }

    /// <summary>
    /// Reinterprets the vertex buffer as raw doubles (x, y, z, x, y, z, …), for APIs that
    /// want a flat stream.
    /// </summary>
    /// <exception cref="ObjectDisposedException">The mesh has been disposed.</exception>
    public ReadOnlySpan<double> VertexCoordinates
    {
        get
        {
            ThrowIfDisposed();
            return _vertices is null ? [] : new ReadOnlySpan<double>(_vertices, VertexCount * 3);
        }
    }

    /// <summary>
    /// Which slice of this mesh belongs to each face, so a picked triangle can be resolved
    /// back to a measured face.
    /// </summary>
    /// <remarks>
    /// <see cref="MeshFaceRange.FaceIndex"/> matches <see cref="FaceInfo.Index"/> from
    /// <see cref="Shape.GetFaceMap"/> on the same shape — both walk the same indexed map.
    /// Faces that failed to tessellate are absent rather than zero-length, so a join finds
    /// nothing instead of finding another face's triangles.
    /// </remarks>
    /// <exception cref="ObjectDisposedException">The mesh has been disposed.</exception>
    public MeshFaceRange[] GetFaceRanges()
    {
        ThrowIfDisposed();

        using var lease = new HandleLease(_handle);
        nint pointer = lease.Pointer;

        int count;
        NativeMethods.ThrowIfFailed(
            NativeMethods.MeshFaceRanges(pointer, null, 0, out count), nameof(GetFaceRanges));

        if (count == 0)
        {
            return [];
        }

        var ranges = new MeshFaceRange[count];
        fixed (MeshFaceRange* slot = ranges)
        {
            NativeMethods.ThrowIfFailed(
                NativeMethods.MeshFaceRanges(pointer, slot, count, out _), nameof(GetFaceRanges));
        }

        return ranges;
    }

    /// <summary>Copies the vertex positions into a new array.</summary>
    public Point3d[] ToVertexArray() => Vertices.ToArray();

    /// <summary>Copies the triangle indices into a new array.</summary>
    public int[] ToIndexArray() => Indices.ToArray();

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

    internal static TriangleMesh Adopt(nint pointer)
    {
        MeshHandle handle = MeshHandle.Adopt(pointer);

        try
        {
            // Read the counts and buffer pointers once, up front. They are fixed for the
            // mesh's lifetime because the shim never mutates the vectors after
            // construction, so caching them keeps span access allocation- and
            // P/Invoke-free.
            NativeMethods.ThrowIfFailed(
                NativeMethods.MeshCounts(pointer, out int vertexCount, out int triangleCount),
                nameof(TriangleMesh));

            NativeMethods.ThrowIfFailed(
                NativeMethods.MeshVertices(pointer, out double* vertices), nameof(TriangleMesh));
            NativeMethods.ThrowIfFailed(
                NativeMethods.MeshNormals(pointer, out double* normals), nameof(TriangleMesh));
            NativeMethods.ThrowIfFailed(
                NativeMethods.MeshIndices(pointer, out int* indices), nameof(TriangleMesh));

            return new TriangleMesh(handle, vertexCount, triangleCount, vertices, normals, indices);
        }
        catch
        {
            handle.Dispose();
            throw;
        }
    }

    private void ThrowIfDisposed() => ObjectDisposedException.ThrowIf(_disposed, this);
}

/// <summary>Version information for the loaded native OCCT library.</summary>
public static class Occt
{
    /// <summary>
    /// Version of the OCCT kernel the native shim was compiled against. Touching this is
    /// the cheapest way to confirm the native library resolved for the current RID.
    /// </summary>
    /// <exception cref="DllNotFoundException">The native shim could not be loaded.</exception>
    public static Version KernelVersion
    {
        get
        {
            NativeMethods.Version(out int major, out int minor, out int patch);
            return new Version(major, minor, patch);
        }
    }

    /// <summary>The kernel version as OCCT itself formats it, for example <c>8.0.1</c>.</summary>
    public static string KernelVersionString => NativeMethods.VersionText();

    /// <summary>
    /// Releases the small thread-local diagnostic buffer the shim keeps per thread.
    /// Optional; only worth calling from a thread that will not use the library again.
    /// </summary>
    public static void ReleaseThreadState() => NativeMethods.ThreadCleanup();
}
