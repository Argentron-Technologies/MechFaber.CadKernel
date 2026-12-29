using System.Runtime.InteropServices;
using MechFaber.CadKernel.SolidCore.Interop;

namespace MechFaber.CadKernel.SolidCore;

/// <summary>
/// A triangulated snapshot of a <see cref="Shape"/>: positions, per-vertex normals, triangle
/// indices and the slice of them each face owns.
/// </summary>
/// <remarks>
/// <para>
/// Unlike MechFaber.CadKernel.OCCT's, the buffers are managed copies (the kernel's are freed as soon as
/// they are read), so the spans stay valid after <see cref="Dispose"/>; disposing is kept only so
/// <c>using</c> call sites compile and is free.
/// </para>
/// <para>
/// Vertices are welded per face only (a cube has 24), so normals stay hard at the edges; each
/// face's vertices and triangles are contiguous. Triangles are wound counter-clockwise seen
/// from outside.
/// </para>
/// </remarks>
public sealed class TriangleMesh : IDisposable
{
    private readonly double[] _coordinates;
    private readonly double[] _normals;
    private readonly int[] _indices;
    private readonly MeshFaceRange[] _ranges;

    internal TriangleMesh(double[] coordinates, double[] normals, int[] indices, MeshFaceRange[] ranges)
    {
        _coordinates = coordinates;
        _normals = normals.Length == coordinates.Length ? normals : [];
        _indices = indices;
        _ranges = ranges;
    }

    /// <summary>Number of vertices.</summary>
    public int VertexCount => _coordinates.Length / 3;

    /// <summary>Number of triangles. <see cref="Indices"/> has three entries per triangle.</summary>
    public int TriangleCount => _indices.Length / 3;

    /// <summary>True when every vertex has a normal.</summary>
    public bool HasNormals => _normals.Length > 0;

    /// <summary>Vertex positions, in model units.</summary>
    public ReadOnlySpan<Point3d> Vertices => MemoryMarshal.Cast<double, Point3d>(_coordinates.AsSpan());

    /// <summary>Outward unit normals, one per vertex and index-aligned with <see cref="Vertices"/>;
    /// empty when <see cref="HasNormals"/> is false.</summary>
    public ReadOnlySpan<Vector3d> Normals => MemoryMarshal.Cast<double, Vector3d>(_normals.AsSpan());

    /// <summary>Zero-based triangle indices, three per triangle.</summary>
    public ReadOnlySpan<int> Indices => _indices;

    /// <summary>The vertex buffer as raw doubles (x, y, z, x, y, z, …).</summary>
    public ReadOnlySpan<double> VertexCoordinates => _coordinates;

    /// <summary>
    /// One range per record face, in face order, so a picked triangle resolves to its face.
    /// <see cref="MeshFaceRange.FaceIndex"/> is 0-based and joins <see cref="FaceInfo.Index"/>.
    /// A face the tessellator left without triangles has counts of zero (MechFaber.CadKernel.OCCT omitted it).
    /// </summary>
    public MeshFaceRange[] GetFaceRanges() => (MeshFaceRange[])_ranges.Clone();

    /// <summary>Copies the vertex positions into a new array.</summary>
    public Point3d[] ToVertexArray() => Vertices.ToArray();

    /// <summary>Copies the triangle indices into a new array.</summary>
    public int[] ToIndexArray() => Indices.ToArray();

    /// <summary>Does nothing: the buffers are managed. Kept for MechFaber.CadKernel.OCCT call sites.</summary>
    public void Dispose()
    {
    }
}

/// <summary>Information about the loaded native library.</summary>
public static class SolidCoreNative
{
    /// <summary>The ABI version the bindings were written against.</summary>
    public const uint ExpectedAbiVersion = 1;

    /// <summary>
    /// The loaded library's ABI version (<c>sc_abi_version</c>). Touching this is the cheapest way
    /// to confirm the native library resolved.
    /// </summary>
    /// <exception cref="DllNotFoundException">The native library could not be loaded.</exception>
    public static uint AbiVersion => NativeMethods.AbiVersion();
}
