using System.Runtime.InteropServices;
using System.Text;
using MechFaber.CadKernel.SolidCore.Interop;

namespace MechFaber.CadKernel.SolidCore;

/// <summary>
/// Draco geometry compression for glTF output
/// (<c>KHR_draco_mesh_compression</c>). Same record, presets and field semantics as
/// MechFaber.CadKernel.OCCT's; the fields map one to one onto <c>ScDracoParams</c> (OCCT's
/// <c>RWGltf_DracoParameters</c> layout).
/// </summary>
/// <remarks>
/// <para>
/// Each glTF primitive (one per B-rep face) is compressed separately, so triangle count,
/// primitive count and order are unchanged. On a small file the per-primitive header can make
/// the compressed file larger; the gain grows with triangles per face.
/// </para>
/// <para>
/// <strong>Quantization is lossy:</strong> positions snap to a 2^<see cref="QuantizePositionBits"/>
/// grid over each primitive's box. Measurements come from the B-rep, never from a GLB.
/// </para>
/// <para>
/// Differences from OCCT: <see cref="QuantizeTexcoordBits"/>, <see cref="QuantizeColorBits"/> and
/// <see cref="QuantizeGenericBits"/> are range-checked but unused (no such attributes are
/// written), and <see cref="UnifiedQuantization"/> is accepted but not applied (each primitive is
/// quantized over its own box).
/// </para>
/// </remarks>
public sealed record GltfCompression
{
    /// <summary>OCCT's defaults: level 7, 14-bit positions, 10-bit normals.</summary>
    public static GltfCompression Default { get; } = new();

    /// <summary>Level 0 (Draco's slowest and smallest) with the default quantization.</summary>
    public static GltfCompression Smallest { get; } = new() { CompressionLevel = 0 };

    /// <summary>Default level with 20-bit positions, for output something will measure.</summary>
    public static GltfCompression HighPrecision { get; } = new() { QuantizePositionBits = 20 };

    /// <summary>
    /// Draco's <em>speed</em> setting, 0–10, default 7. <strong>Lower is smaller</strong>: the
    /// value goes straight to <c>SetSpeedOptions</c>, as OCCT passed it.
    /// </summary>
    public int CompressionLevel { get; init; } = 7;

    /// <summary>Position quantization bits, 1–30. Default 14.</summary>
    public int QuantizePositionBits { get; init; } = 14;

    /// <summary>Normal quantization bits, 1–30. Default 10.</summary>
    public int QuantizeNormalBits { get; init; } = 10;

    /// <summary>Texture coordinate bits, 1–30. Default 12. Checked, unused.</summary>
    public int QuantizeTexcoordBits { get; init; } = 12;

    /// <summary>Colour bits, 1–30. Default 8. Checked, unused.</summary>
    public int QuantizeColorBits { get; init; } = 8;

    /// <summary>Generic attribute bits, 1–30. Default 12. Checked, unused.</summary>
    public int QuantizeGenericBits { get; init; } = 12;

    /// <summary>One shared quantization grid for every primitive. Accepted, not applied.</summary>
    public bool UnifiedQuantization { get; init; }

    internal ScDracoParams ToNative() => new()
    {
        Enabled = 1,
        CompressionLevel = CompressionLevel,
        QuantizePositionBits = QuantizePositionBits,
        QuantizeNormalBits = QuantizeNormalBits,
        QuantizeTexcoordBits = QuantizeTexcoordBits,
        QuantizeColorBits = QuantizeColorBits,
        QuantizeGenericBits = QuantizeGenericBits,
        UnifiedQuantization = UnifiedQuantization ? 1 : 0,
    };
}

/// <summary>
/// Writes shapes to glTF 2.0, binary (<c>.glb</c>) or JSON (<c>.gltf</c> with its buffer in
/// <c>&lt;stem&gt;.bin</c>): one root node and one mesh per body, named exactly as given; one
/// primitive per B-rep face in face order; sRGB colours; millimetres and Z up, not converted.
/// </summary>
public static class GltfExporter
{
    /// <summary>True: the native library always has Draco compiled in (<c>sc_has_draco</c>).</summary>
    public static bool IsDracoAvailable => NativeMethods.HasDraco() != 0;

    /// <summary>Writes a single shape.</summary>
    /// <param name="shape">The shape.</param>
    /// <param name="path">Destination path.</param>
    /// <param name="options">Tessellation; null for the kernel's display default.</param>
    /// <param name="binary">Write <c>.glb</c> (true) or <c>.gltf</c> (false).</param>
    /// <param name="compression">Draco settings, or null for plain buffers.</param>
    public static void Write(Shape shape, string path, MeshingOptions? options = null, bool binary = true, GltfCompression? compression = null)
    {
        ArgumentNullException.ThrowIfNull(shape);
        Write([new NamedShape(shape, null)], path, options, binary, compression);
    }

    /// <summary>Writes named, optionally coloured shapes as one scene (<c>sc_glb_write</c>).</summary>
    /// <param name="shapes">The shapes, their node/mesh names and sRGB colours. Not disposed.</param>
    /// <param name="path">Destination path (UTF-8 on every platform).</param>
    /// <param name="options">
    /// Tessellation, passed field for field: <see cref="MeshingOptions.LinearDeflection"/> is the
    /// chord tolerance in mm, or with <see cref="MeshingOptions.Relative"/> a fraction of the
    /// body's largest box side; <see cref="MeshingOptions.AngularDeflection"/> bounds facet turn;
    /// <see cref="MeshingOptions.Parallel"/> is ignored; with options the writer's mesher also bounds
    /// facet turn, so its triangles need not equal <see cref="Shape.Tessellate(MeshingOptions?)"/>'s.
    /// Null, when any shape has been meshed (<see cref="Shape.Mesh"/>, <see cref="Shape.Tessellate(MeshingOptions?)"/>),
    /// writes each shape with exactly the triangles <c>Tessellate</c> gives it at its own last chord
    /// (a shape never meshed: at <see cref="MeshingOptions.Default"/>, as <c>Tessellate(null)</c>),
    /// shapes meshed at different tolerances included, as OCCT wrote each cached triangulation
    /// (<c>sc_glb_write_chords</c>); when none has been meshed, the kernel's display tolerance.
    /// </param>
    /// <param name="binary">Write <c>.glb</c> (true) or <c>.gltf</c> + <c>.bin</c> (false).</param>
    /// <param name="compression">Draco settings, or null for plain buffers.</param>
    public static unsafe void Write(IReadOnlyList<NamedShape> shapes, string path, MeshingOptions? options = null, bool binary = true, GltfCompression? compression = null)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);
        using var batch = new NamedBatch(shapes, nameof(shapes));
        ScDracoParams draco = compression?.ToNative() ?? default;
        byte[] p = Native.ToUtf8(path);
        if (options is null && Chords(shapes) is { } chords)
        {
            fixed (byte* pp = p)
            fixed (double* c = chords)
            {
                Native.Check(
                    NativeMethods.GlbWriteChords(
                        batch.Items, batch.Names, batch.Rgba, (nuint)batch.Count, pp, binary ? 1 : 0,
                        c, compression is null ? null : &draco),
                    nameof(Write));
            }

            return;
        }

        ScMeshParams mp = ToNative(options ?? default);
        fixed (byte* pp = p)
        {
            Native.Check(
                NativeMethods.GlbWrite(
                    batch.Items, batch.Names, batch.Rgba, (nuint)batch.Count, pp, binary ? 1 : 0,
                    options.HasValue ? &mp : null, compression is null ? null : &draco),
                nameof(Write));
        }
    }

    /// <summary>The GLB bytes of a scene, in memory (<c>sc_glb_encode</c>); arguments as <see cref="Write(IReadOnlyList{NamedShape}, string, MeshingOptions?, bool, GltfCompression?)"/>.</summary>
    /// <param name="shapes">The shapes.</param>
    /// <param name="options">Tessellation, or null.</param>
    /// <param name="compression">Draco settings, or null.</param>
    public static unsafe byte[] Encode(IReadOnlyList<NamedShape> shapes, MeshingOptions? options = null, GltfCompression? compression = null)
    {
        using var batch = new NamedBatch(shapes, nameof(shapes));
        ScDracoParams draco = compression?.ToNative() ?? default;
        ScBytes b;
        if (options is null && Chords(shapes) is { } chords)
        {
            fixed (double* c = chords)
            {
                Native.Check(
                    NativeMethods.GlbEncodeChords(
                        batch.Items, batch.Names, batch.Rgba, (nuint)batch.Count,
                        c, compression is null ? null : &draco, &b),
                    nameof(Encode));
            }

            return Native.Take(b);
        }

        ScMeshParams mp = ToNative(options ?? default);
        Native.Check(
            NativeMethods.GlbEncode(
                batch.Items, batch.Names, batch.Rgba, (nuint)batch.Count,
                options.HasValue ? &mp : null, compression is null ? null : &draco, &b),
            nameof(Encode));
        return Native.Take(b);
    }

    /// <summary>
    /// The chord each shape is meshed at when the options are null and at least one shape has been
    /// meshed: its last mesh's chord, or for a shape never meshed the chord
    /// <see cref="Shape.Tessellate(MeshingOptions?)"/> would use (<see cref="MeshingOptions.Default"/>).
    /// Each body is then meshed exactly as <c>Tessellate</c> meshes it (<c>sc_glb_write_chords</c>),
    /// so its triangles are the ones the caller measured, whatever the others' tolerances. Null
    /// when no shape has been meshed (the kernel's display tolerance applies).
    /// </summary>
    internal static double[]? Chords(IReadOnlyList<NamedShape> shapes)
    {
        if (!shapes.Any(s => s.Shape?.MeshedChord is not null))
        {
            return null;
        }

        var chords = new double[shapes.Count];
        for (int i = 0; i < chords.Length; i++)
        {
            Shape s = shapes[i].Shape ?? throw new ArgumentNullException(nameof(shapes));
            chords[i] = s.MeshedChord ?? MeshingOptions.Default.ChordFor(s.GetBoundingBox());
        }

        return chords;
    }

    internal static ScMeshParams ToNative(MeshingOptions o) => new()
    {
        LinearDeflection = o.LinearDeflection,
        AngularDeflection = o.AngularDeflection,
        Relative = o.Relative ? 1 : 0,
        Parallel = o.Parallel ? 1 : 0,
    };
}

/// <summary>One imported glTF node with a mesh, flattened to a world-space triangle soup.</summary>
/// <remarks>Managed copies: a part outlives the read and holds no native memory.</remarks>
public sealed class GltfPart
{
    internal GltfPart(string name, float[] positions, float[] normals, uint[] indices, float[]? colorRgba)
    {
        Name = name;
        Positions = positions;
        Normals = normals;
        Indices = indices;
        ColorRgba = colorRgba;
    }

    /// <summary>The node name (else the mesh name), verbatim; never null, empty when unnamed.</summary>
    public string Name { get; }

    /// <summary>Vertex positions, 3 floats each, in world space (every parent transform applied); units unchanged.</summary>
    public float[] Positions { get; }

    /// <summary>Vertex normals, 3 floats each, one per position; empty when the file authored none.</summary>
    public float[] Normals { get; }

    /// <summary>Triangle indices, 3 per triangle, zero-based within this part.</summary>
    public uint[] Indices { get; }

    /// <summary>sRGB colour and alpha (4 floats), or null when the part has no material colour.</summary>
    public float[]? ColorRgba { get; }

    /// <summary>Number of vertices.</summary>
    public int VertexCount => Positions.Length / 3;

    /// <summary>Number of triangles.</summary>
    public int TriangleCount => Indices.Length / 3;
}

/// <summary>A glTF file read into memory: its parts, in scene order.</summary>
/// <param name="Parts">One entry per node that carries a mesh.</param>
public sealed record GltfScene(IReadOnlyList<GltfPart> Parts)
{
    /// <summary>Total triangles across every part.</summary>
    public int TriangleCount => Parts.Sum(p => p.TriangleCount);
}

/// <summary>
/// Reads glTF 2.0 (<c>.glb</c> or <c>.gltf</c>) into world-space triangle soups: Draco decoded,
/// node transforms applied, names verbatim, colours in sRGB, units unchanged. Triangles, not
/// B-rep: nothing here feeds <see cref="Shape.Measure"/>.
/// </summary>
public static class GltfImporter
{
    /// <summary>True when the native library loads and has the glTF reader.</summary>
    public static bool IsAvailable
    {
        get
        {
            try
            {
                _ = NativeMethods.HasDraco();
                return true;
            }
            catch (Exception e) when (e is DllNotFoundException or EntryPointNotFoundException or BadImageFormatException)
            {
                return false;
            }
        }
    }

    /// <summary>Reads a glTF or GLB file (<c>sc_gltf_read</c>). A .gltf's external buffers are read from its folder.</summary>
    /// <param name="path">Path to the file.</param>
    public static unsafe GltfScene Read(string path)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);
        byte[] p = Native.ToUtf8(path);
        nint scene;
        fixed (byte* pp = p)
        {
            Native.Check(NativeMethods.GltfRead(pp, &scene), nameof(Read));
        }

        return Copy(scene);
    }

    /// <summary>Reads a GLB (or a .gltf with embedded <c>data:</c> buffers) from memory (<c>sc_gltf_decode</c>).</summary>
    /// <param name="data">The file's bytes.</param>
    public static unsafe GltfScene Read(ReadOnlySpan<byte> data)
    {
        nint scene;
        fixed (byte* d = data)
        {
            Native.Check(NativeMethods.GltfDecode(d, (nuint)data.Length, &scene), nameof(Read));
        }

        return Copy(scene);
    }

    private static unsafe GltfScene Copy(nint pointer)
    {
        using GltfSceneHandle handle = GltfSceneHandle.Adopt(pointer);
        nint s = handle.DangerousGetHandle();
        nuint count;
        Native.Check(NativeMethods.GltfSceneCount(s, &count), nameof(Read));
        var parts = new GltfPart[checked((int)count)];
        for (int i = 0; i < parts.Length; i++)
        {
            ScGltfPartInfo info;
            Native.Check(NativeMethods.GltfPart(s, (nuint)i, &info), nameof(Read));
            int vertices = checked((int)info.VertexCount);
            int triangles = checked((int)info.TriangleCount);

            float* pos;
            Native.Check(NativeMethods.GltfPartPositions(s, (nuint)i, &pos), nameof(Read));
            float[] positions = pos is null ? [] : new ReadOnlySpan<float>(pos, 3 * vertices).ToArray();

            float[] normals = [];
            if (info.HasNormals != 0)
            {
                float* nrm;
                Native.Check(NativeMethods.GltfPartNormals(s, (nuint)i, &nrm), nameof(Read));
                normals = nrm is null ? [] : new ReadOnlySpan<float>(nrm, 3 * vertices).ToArray();
            }

            uint* idx;
            Native.Check(NativeMethods.GltfPartIndices(s, (nuint)i, &idx), nameof(Read));
            uint[] indices = idx is null ? [] : new ReadOnlySpan<uint>(idx, 3 * triangles).ToArray();

            float[]? colour = info.HasColor != 0
                ? [(float)info.Color[0], (float)info.Color[1], (float)info.Color[2], (float)info.Color[3]]
                : null;

            byte* name;
            Native.Check(NativeMethods.GltfPartName(s, (nuint)i, &name), nameof(Read));
            parts[i] = new GltfPart(Native.Utf8(name), positions, normals, indices, colour);
        }

        return new GltfScene(parts);
    }

    /// <summary>
    /// Whether a GLB declares <c>KHR_draco_mesh_compression</c>, from its JSON chunk alone
    /// (no native call). False for anything that is not a GLB.
    /// </summary>
    /// <param name="path">Path to a <c>.glb</c> file.</param>
    public static bool IsDracoCompressed(string path)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);
        try
        {
            using FileStream stream = File.OpenRead(path);
            Span<byte> header = stackalloc byte[20];
            if (stream.ReadAtLeast(header, header.Length, throwOnEndOfStream: false) != header.Length
                || header[0] != (byte)'g' || header[1] != (byte)'l' || header[2] != (byte)'T' || header[3] != (byte)'F'
                || BitConverter.ToUInt32(header[16..20]) != 0x4E4F534AU)
            {
                return false;
            }

            int length = (int)Math.Min(BitConverter.ToUInt32(header[12..16]), 4u * 1024 * 1024);
            byte[] json = new byte[length];
            int got = stream.ReadAtLeast(json, length, throwOnEndOfStream: false);
            return Encoding.UTF8.GetString(json, 0, got).Contains("KHR_draco_mesh_compression", StringComparison.Ordinal);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            return false;
        }
    }
}
