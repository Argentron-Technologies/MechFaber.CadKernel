using System.Runtime.InteropServices;
using System.Text;
using MechFaber.CadKernel.OCCT.Interop;

namespace MechFaber.CadKernel.OCCT;

/// <summary>
/// One imported glTF node, flattened to a triangle soup in world space.
/// </summary>
/// <remarks>
/// The arrays are managed copies, so a <see cref="GltfPart"/> outlives the read that
/// produced it and there is no native handle to dispose.
/// </remarks>
public sealed class GltfPart
{
    internal GltfPart(
        string name,
        float[] positions,
        float[] normals,
        uint[] indices,
        float[]? colorRgba)
    {
        Name = name;
        Positions = positions;
        Normals = normals;
        Indices = indices;
        ColorRgba = colorRgba;
    }

    /// <summary>
    /// The glTF node name, verbatim — never null, empty when the node was unnamed.
    /// </summary>
    /// <remarks>
    /// Taken from the instance label first and the product label as fallback, which is the
    /// same rule <see cref="GltfExporter"/> uses for its mesh names. That symmetry is what
    /// makes a write/read round-trip name-stable: reading only the product would bring
    /// every part built from shared geometry back under a single name, collapsing the two
    /// motors of an assembly into one entry.
    /// <para>
    /// Non-ASCII names survive. The bytes are decoded as UTF-8, not narrowed to ASCII.
    /// </para>
    /// </remarks>
    public string Name { get; }

    /// <summary>
    /// Vertex positions, 3 floats each, in <strong>world space</strong>.
    /// </summary>
    /// <remarks>
    /// The node's accumulated transform is already applied — its full chain from the scene
    /// root, not just its own local matrix. Nothing here is in local coordinates, so there
    /// is no separate matrix to apply and none is returned.
    /// <para>
    /// Units are whatever the file carried. Nothing is rescaled on the way in, and
    /// <see cref="GltfExporter"/> rescales nothing on the way out, so a round-trip of a
    /// millimetre model returns millimetres. See the remarks on <see cref="GltfImporter"/>.
    /// </para>
    /// </remarks>
    public float[] Positions { get; }

    /// <summary>
    /// Vertex normals, 3 floats each, matching <see cref="Positions"/> one for one.
    /// Empty when the file authored none.
    /// </summary>
    /// <remarks>
    /// Rotated into world space with the node transform, without its translation. When some
    /// of a node's faces carry normals and others do not, the missing ones are zero-filled
    /// rather than omitted, so this array is either empty or exactly as long as
    /// <see cref="Positions"/> — never a short array a renderer would read past the end of.
    /// </remarks>
    public float[] Normals { get; }

    /// <summary>
    /// Triangle indices, 3 per triangle, zero-based within <em>this part</em>.
    /// </summary>
    public uint[] Indices { get; }

    /// <summary>
    /// sRGB colour and alpha, 4 floats in [0, 1] — or null when the node carries no
    /// authored colour.
    /// </summary>
    /// <remarks>
    /// sRGB, the same space <see cref="ShapeColour"/> takes on the way out. Do not convert
    /// to linear before comparing the two; the export path already documents that
    /// converting twice turns orange brown just as reliably as not converting at all.
    /// </remarks>
    public float[]? ColorRgba { get; }

    /// <summary>Number of vertices, i.e. <c>Positions.Length / 3</c>.</summary>
    public int VertexCount => Positions.Length / 3;

    /// <summary>Number of triangles, i.e. <c>Indices.Length / 3</c>.</summary>
    public int TriangleCount => Indices.Length / 3;
}

/// <summary>A glTF file read into memory: its parts, in file order.</summary>
/// <param name="Parts">One entry per leaf node that carried geometry.</param>
public sealed record GltfScene(IReadOnlyList<GltfPart> Parts)
{
    /// <summary>Total triangles across every part.</summary>
    public int TriangleCount
    {
        get
        {
            int total = 0;
            foreach (GltfPart part in Parts)
            {
                total += part.TriangleCount;
            }

            return total;
        }
    }
}

/// <summary>
/// Reads glTF 2.0 — <c>.glb</c> or <c>.gltf</c> — into world-space triangle soups.
/// </summary>
/// <remarks>
/// <para>
/// The mirror of <see cref="GltfExporter"/>, and deliberately symmetric with it in the four
/// places where an asymmetry would be invisible rather than loud:
/// </para>
/// <list type="number">
///   <item><description>
///     <strong>Draco decodes.</strong> The decoder lives in the same OCCT toolkit as the
///     encoder, behind the same <c>HAVE_DRACO</c>, linked against the same library — so
///     <see cref="GltfExporter.IsDracoAvailable"/> answers for reading too. A compressed
///     file read by a build without Draco fails with a message, not with empty geometry.
///   </description></item>
///   <item><description>
///     <strong>World space.</strong> Node transforms are applied. Local coordinates with the
///     transform dropped would render as every part stacked at the origin, which looks like
///     a real machine and so is worse than an obvious failure.
///   </description></item>
///   <item><description>
///     <strong>Names verbatim.</strong> See <see cref="GltfPart.Name"/>.
///   </description></item>
///   <item><description>
///     <strong>Units unchanged.</strong> Nothing is rescaled. OCCT scales only when both the
///     file unit and the system unit are set, and the system unit is left undefined on
///     purpose — setting it to millimetres is what produces the classic 1000× error, because
///     it would scale a file the writer never scaled on the way out. The Y-up/Z-up
///     conversion <em>is</em> applied by both sides and cancels.
///   </description></item>
/// </list>
/// <para>
/// This returns triangles, not B-rep. A glTF file does not carry one, and geometry
/// reconstructed from triangles would measure differently from the original — so nothing
/// here feeds <see cref="Shape.Measure"/>.
/// </para>
/// </remarks>
public static class GltfImporter
{
    /// <summary>
    /// True if the native library loaded and can read glTF.
    /// </summary>
    /// <remarks>
    /// Probes the shim rather than trusting deployment, so a host can fall back instead of
    /// failing when the native or one of its OCCT toolkits is missing. This does
    /// <em>not</em> report Draco support — ask <see cref="GltfExporter.IsDracoAvailable"/>
    /// for that; it covers both directions.
    /// </remarks>
    public static bool IsAvailable
    {
        get
        {
            try
            {
                // Any cheap export that touches the native. Version is answered by the shim
                // itself, so a successful call proves the library and its dependency closure
                // resolved -- which is the thing a host needs to know before offering a
                // viewport.
                return !string.IsNullOrEmpty(Occt.KernelVersionString);
            }
            catch (DllNotFoundException)
            {
                return false;
            }
            catch (EntryPointNotFoundException)
            {
                // An older shim that predates the importer. Reported as unavailable rather
                // than left to fail at the first Read.
                return false;
            }
            catch (BadImageFormatException)
            {
                return false;
            }
        }
    }

    /// <summary>Reads a glTF or GLB file.</summary>
    /// <param name="path">Path to a <c>.glb</c> or <c>.gltf</c> file.</param>
    /// <returns>The scene's parts, in file order.</returns>
    /// <exception cref="OcctException">
    /// The file is missing, malformed, or Draco-compressed in a build without Draco. The
    /// native message distinguishes those.
    /// </exception>
    public static unsafe GltfScene Read(string path)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);

        NativeMethods.ThrowIfFailed(
            NativeMethods.GltfRead(path, out nint scenePointer), nameof(Read));

        // Adopted immediately, so an exception anywhere below still frees the native scene.
        using var scene = GltfSceneHandle.Adopt(scenePointer);

        bool acquired = false;
        scene.DangerousAddRef(ref acquired);

        try
        {
            nint handle = scene.DangerousGetHandle();

            NativeMethods.ThrowIfFailed(
                NativeMethods.GltfSceneCount(handle, out int count), nameof(Read));

            var parts = new GltfPart[count];

            for (int i = 0; i < count; i++)
            {
                NativeMethods.ThrowIfFailed(
                    NativeMethods.GltfPart(handle, i, out NativeGltfPartInfo info), nameof(Read));

                float[] positions = CopyFloats(
                    handle, i, info.VertexCount * 3, NativeMethods.GltfPartPositions);

                float[] normals = info.HasNormals != 0
                    ? CopyFloats(handle, i, info.VertexCount * 3, NativeMethods.GltfPartNormals)
                    : [];

                NativeMethods.ThrowIfFailed(
                    NativeMethods.GltfPartIndices(handle, i, out uint* indexPointer),
                    nameof(Read));

                int indexCount = info.TriangleCount * 3;
                uint[] indices = indexCount > 0 && indexPointer != null
                    ? new ReadOnlySpan<uint>(indexPointer, indexCount).ToArray()
                    : [];

                float[]? colour = null;
                if (info.HasColor != 0)
                {
                    colour =
                    [
                        (float)info.Color[0],
                        (float)info.Color[1],
                        (float)info.Color[2],
                        (float)info.Color[3],
                    ];
                }

                NativeMethods.ThrowIfFailed(
                    NativeMethods.GltfPartName(handle, i, out byte* namePointer), nameof(Read));

                // Never null on the native side, but decoded defensively: a null here would
                // otherwise surface as an access violation rather than an empty name.
                string name = namePointer != null
                    ? Marshal.PtrToStringUTF8((nint)namePointer) ?? string.Empty
                    : string.Empty;

                parts[i] = new GltfPart(name, positions, normals, indices, colour);
            }

            return new GltfScene(parts);
        }
        finally
        {
            if (acquired)
            {
                scene.DangerousRelease();
            }
        }
    }

    private unsafe delegate OcctStatus FloatView(nint scene, int index, out float* pointer);

    private static unsafe float[] CopyFloats(nint scene, int index, int count, FloatView view)
    {
        NativeMethods.ThrowIfFailed(view(scene, index, out float* pointer), nameof(Read));

        return count > 0 && pointer != null
            ? new ReadOnlySpan<float>(pointer, count).ToArray()
            : [];
    }

    /// <summary>
    /// Reports whether a GLB is Draco-compressed, by reading its JSON chunk header only.
    /// </summary>
    /// <param name="path">Path to a <c>.glb</c> file.</param>
    /// <returns>
    /// True if the file declares <c>KHR_draco_mesh_compression</c>; false for an
    /// uncompressed GLB, and for anything that is not a GLB.
    /// </returns>
    /// <remarks>
    /// Deliberately does not use the native at all, and does not decode: a GLB is a 12-byte
    /// header followed by a chunk header and the JSON, so the extension list is readable
    /// from the first few kilobytes. That makes this answerable when
    /// <see cref="IsAvailable"/> is false — which is exactly when a host needs to explain
    /// why it cannot show a file, rather than when it can.
    /// </remarks>
    public static bool IsDracoCompressed(string path)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);

        try
        {
            using FileStream stream = File.OpenRead(path);

            Span<byte> header = stackalloc byte[12];
            if (stream.Read(header) != header.Length)
            {
                return false;
            }

            // "glTF", little-endian version, total length.
            if (header[0] != (byte)'g' || header[1] != (byte)'l'
                || header[2] != (byte)'T' || header[3] != (byte)'F')
            {
                return false;
            }

            Span<byte> chunk = stackalloc byte[8];
            if (stream.Read(chunk) != chunk.Length)
            {
                return false;
            }

            uint chunkLength = BitConverter.ToUInt32(chunk[..4]);

            // 0x4E4F534A is 'JSON'. The spec requires the JSON chunk to come first, so
            // anything else means a file this cannot answer for.
            if (BitConverter.ToUInt32(chunk[4..]) != 0x4E4F534AU)
            {
                return false;
            }

            // extensionsUsed and extensionsRequired sit at the top level of the JSON, but
            // the spec does not fix their position within it, so the whole chunk is read.
            // Capped: a malformed length field should not turn a probe into an allocation
            // the size of the file.
            int toRead = (int)Math.Min(chunkLength, 4 * 1024 * 1024);
            byte[] json = new byte[toRead];

            int got = stream.ReadAtLeast(json, toRead, throwOnEndOfStream: false);

            return Encoding.UTF8.GetString(json, 0, got)
                .Contains("KHR_draco_mesh_compression", StringComparison.Ordinal);
        }
        catch (IOException)
        {
            return false;
        }
        catch (UnauthorizedAccessException)
        {
            return false;
        }
    }
}
