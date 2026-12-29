using System.Runtime.InteropServices;
using System.Text.Json;
using MechFaber.CadKernel.SolidCore.Interop;

namespace MechFaber.CadKernel.SolidCore;

/// <summary>What <see cref="Shape.MeshForAnalysis"/> meshes to.</summary>
/// <param name="Chord">The farthest a triangle or an edge segment may stand off its surface or curve, in model units.</param>
/// <param name="Size">The longest triangle side asked; null for the kernel's default for the body.</param>
/// <param name="MinAngle">The smallest triangle angle aimed for, in degrees (at most 30); null for the kernel's default (25).</param>
public readonly record struct AnalysisMeshOptions(double Chord, double? Size = null, double? MinAngle = null);

/// <summary>A face or edge the kernel meshed, but short of the options asked.</summary>
/// <param name="IsEdge">True when <paramref name="Index"/> is an edge's, false when it is a face's.</param>
/// <param name="Index">0-based; joins <see cref="FaceInfo.Index"/> or <see cref="EdgeInfo.Index"/>.</param>
/// <param name="SmallestAngle">The face's smallest triangle angle in degrees, when its shape fell short.</param>
/// <param name="Deviation">How far the mesh stands off the face or edge, when that is what fell short.</param>
/// <param name="Reason">What limited it, in the kernel's terms.</param>
public sealed record MeshShortfall(bool IsEdge, int Index, double? SmallestAngle, double? Deviation, string Reason);

/// <summary>
/// A triangle mesh for analysis (<see cref="Shape.MeshForAnalysis"/>): well-shaped triangles, and
/// one vertex for each point that faces share, unlike <see cref="TriangleMesh"/>.
/// </summary>
public sealed class AnalysisMesh
{
    private readonly double[] _coordinates;
    private readonly int[] _indices;
    private readonly int[] _triangleFaces;

    internal AnalysisMesh(double[] coordinates, int[] indices, int[] triangleFaces, MeshShortfall[] shortfalls)
    {
        _coordinates = coordinates;
        _indices = indices;
        _triangleFaces = triangleFaces;
        Shortfalls = shortfalls;
    }

    /// <summary>Number of vertices.</summary>
    public int VertexCount => _coordinates.Length / 3;

    /// <summary>Number of triangles.</summary>
    public int TriangleCount => _indices.Length / 3;

    /// <summary>Vertex positions, in model units.</summary>
    public ReadOnlySpan<Point3d> Vertices => MemoryMarshal.Cast<double, Point3d>(_coordinates.AsSpan());

    /// <summary>The vertex buffer as raw doubles (x, y, z, x, y, z, …).</summary>
    public ReadOnlySpan<double> VertexCoordinates => _coordinates;

    /// <summary>Zero-based vertex indices, three per triangle, counter-clockwise seen from outside.</summary>
    public ReadOnlySpan<int> Indices => _indices;

    /// <summary>The 0-based face of each triangle; joins <see cref="FaceInfo.Index"/>.</summary>
    public ReadOnlySpan<int> TriangleFaces => _triangleFaces;

    /// <summary>
    /// Every face and edge that is not to the options asked, with the kernel's reason; empty when
    /// all are. A sharp corner of the part itself is listed here too: no mesh can widen it.
    /// </summary>
    public IReadOnlyList<MeshShortfall> Shortfalls { get; }
}

public sealed unsafe partial class Shape
{
    /// <summary>
    /// Meshes this shape for analysis (<c>sc_mesh_analysis</c>, solidcore's mesher for FEM and mesh
    /// export). Use this, not <see cref="Tessellate(MeshingOptions?)"/>, for anything that computes
    /// on the triangles: the display mesh may hold needles. Not remembered by the shape.
    /// </summary>
    /// <param name="options">Accuracy and triangle shape, passed to the kernel as given.</param>
    /// <exception cref="SolidCoreException">Kind <see cref="SolidCoreErrorKind.MeshFailed"/> when a face could not be meshed.</exception>
    public AnalysisMesh MeshForAnalysis(AnalysisMeshOptions options)
    {
        using var l = Lease();
        double size = options.Size.GetValueOrDefault();
        double angle = options.MinAngle.GetValueOrDefault();
        ScDoubles positions;
        ScUInts triangles;
        ScUInts triangleFaces;
        byte* shortfalls;
        Native.Check(
            NativeMethods.MeshAnalysis(
                l.Pointer, options.Chord, options.Size is null ? null : &size, options.MinAngle is null ? null : &angle,
                &positions, &triangles, &triangleFaces, &shortfalls),
            nameof(MeshForAnalysis));

        // Each Take frees its buffer; the nesting frees every one even if a copy throws.
        double[] xyz;
        int[] indices;
        int[] faces;
        string json;
        try
        {
            xyz = Native.Take(positions);
        }
        finally
        {
            try
            {
                indices = Native.Take(triangles);
            }
            finally
            {
                try
                {
                    faces = Native.Take(triangleFaces);
                }
                finally
                {
                    json = Native.TakeString(shortfalls) ?? throw new InvalidOperationException("sc_mesh_analysis gave no report");
                }
            }
        }

        using JsonDocument report = JsonDocument.Parse(json);
        return new AnalysisMesh(xyz, indices, faces, [.. report.RootElement.EnumerateArray().Select(ReadShortfall)]);
    }

    private static MeshShortfall ReadShortfall(JsonElement e)
    {
        double? Number(string name) => e.GetProperty(name) is { ValueKind: not JsonValueKind.Null } v ? v.GetDouble() : null;
        return new MeshShortfall(
            e.GetProperty("isEdge").GetBoolean(), e.GetProperty("index").GetInt32(), Number("smallestAngle"), Number("deviation"),
            e.GetProperty("reason").GetString()!);
    }
}
