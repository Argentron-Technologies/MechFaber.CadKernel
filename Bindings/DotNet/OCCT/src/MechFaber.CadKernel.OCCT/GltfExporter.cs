using System.Runtime.InteropServices;
using System.Text;
using MechFaber.CadKernel.OCCT.Interop;

namespace MechFaber.CadKernel.OCCT;

/// <summary>An sRGB colour with alpha, each component in [0, 1].</summary>
/// <param name="R">Red, sRGB.</param>
/// <param name="G">Green, sRGB.</param>
/// <param name="B">Blue, sRGB.</param>
/// <param name="A">Alpha. 1 is opaque.</param>
public readonly record struct ShapeColour(double R, double G, double B, double A = 1.0)
{
    /// <summary>Creates a colour from 0–255 sRGB byte components.</summary>
    /// <param name="r">Red, 0–255.</param>
    /// <param name="g">Green, 0–255.</param>
    /// <param name="b">Blue, 0–255.</param>
    /// <param name="a">Alpha, 0–255.</param>
    public static ShapeColour FromBytes(byte r, byte g, byte b, byte a = 255) =>
        new(r / 255.0, g / 255.0, b / 255.0, a / 255.0);
}

/// <summary>A shape paired with the name it should carry in an exported scene.</summary>
/// <param name="Shape">The shape to export. Not disposed by the exporter.</param>
/// <param name="Name">
/// Name in the output file, applied to <strong>both the node and the mesh</strong>. May be
/// null or empty to leave it unnamed. Non-ASCII names are preserved.
/// <para>
/// The mesh matters more than the node: a viewer resolves a click to the mesh it hit, so the
/// mesh name is the identity a user sees, and any converter or slicer downstream inherits
/// it. OCCT names meshes from the <em>product</em> label by default, which two parts built
/// from the same geometry share — so two motors that are translated copies both reported the
/// shape type and answered to one identity. Fixed by naming meshes from the instance; see
/// the remarks in <c>shim_gltf.cpp</c>.
/// </para>
/// </param>
/// <param name="Colour">
/// sRGB colour and alpha, or null to leave the node uncoloured. Pass the same numbers
/// build123d's <c>Color</c> holds — do <em>not</em> pre-convert to linear. OCCT performs the
/// sRGB transform, and converting twice turns orange brown just as reliably as not
/// converting at all.
/// </param>
public readonly record struct NamedShape(Shape Shape, string? Name, ShapeColour? Colour = null);

/// <summary>
/// Draco geometry compression for glTF output
/// (<a href="https://github.com/KhronosGroup/glTF/tree/main/extensions/2.0/Khronos/KHR_draco_mesh_compression">KHR_draco_mesh_compression</a>).
/// </summary>
/// <remarks>
/// <para>
/// Use <see cref="Default"/> unless you have a reason not to. It costs nothing structural:
/// <strong>triangle count, primitive count, primitive order and the face-to-primitive mapping
/// are unchanged</strong>, because OCCT compresses each glTF primitive separately and emits one
/// primitive per face. Anything keyed on face index or primitive index keeps working, which is
/// what separates this from coarsening the mesh.
/// </para>
/// <para>
/// <strong>The ratio scales with triangles per primitive, and on a small file it can be
/// negative.</strong> Draco's win comes from predicting each vertex from its neighbours, against
/// a fixed per-primitive header. Measured on a curved 12-part fixture with default settings:
/// </para>
/// <list type="table">
///   <item><description>17,000 triangles — 4.4×</description></item>
///   <item><description>47,000 triangles — 6.9×</description></item>
///   <item><description>93,000 triangles — 8.2×</description></item>
///   <item><description>444,000 triangles — 12.5×</description></item>
/// </list>
/// <para>
/// Below roughly a thousand triangles it inverts: a default-meshed bored plate measured
/// 3,504 bytes plain and 3,544 compressed. So compression is worth applying to display exports
/// of real assemblies and not worth applying to single small parts.
/// </para>
/// <para>
/// Requires an OCCT built with <c>USE_DRACO=ON</c>. Ask <see cref="GltfExporter.IsDracoAvailable"/>
/// first if the caller can fall back; without it the write fails cleanly rather than silently
/// producing an uncompressed file.
/// </para>
/// <para>
/// <strong>Quantization is lossy, and it is on by default.</strong> Positions snap to a
/// 2^<see cref="QuantizePositionBits"/> grid spanning the model's bounding box, so the error
/// is extent ÷ 2^bits — at the default 14 bits a 500 mm module resolves to 0.031 mm. That is
/// invisible in a viewer and irrelevant to measurement, because measurements come from the
/// B-rep and never from a GLB. It does mean a compressed GLB is not a faithful carrier of the
/// tessellation; raise the bits if something downstream measures it.
/// </para>
/// </remarks>
public sealed record GltfCompression
{
    /// <summary>
    /// OCCT's defaults: level 7, 14-bit positions. A good balance and the setting the
    /// KHR extension's own tooling assumes.
    /// </summary>
    public static GltfCompression Default { get; } = new();

    /// <summary>
    /// Smallest output this API can produce: level 0 (Draco's slowest and hardest setting)
    /// with the default quantization. Slower to write; use it for assets written once and
    /// served many times.
    /// </summary>
    public static GltfCompression Smallest { get; } = new() { CompressionLevel = 0 };

    /// <summary>
    /// Default quality but 20-bit positions, which resolves a 500 mm module to under a
    /// micron. For output something downstream will measure rather than only display.
    /// </summary>
    public static GltfCompression HighPrecision { get; } = new() { QuantizePositionBits = 20 };

    /// <summary>
    /// Draco's <em>speed</em> setting, 0–10. Default 7.
    /// <para>
    /// <strong>Lower is smaller.</strong> The name is OCCT's, but the value goes straight
    /// into <c>draco::Encoder::SetSpeedOptions</c>, where 0 is the slowest and smallest and
    /// 10 the fastest and largest — the opposite direction to the name, and the opposite
    /// direction to Draco's own <c>-cl</c> command-line flag, which inverts before passing
    /// it on. OCCT does not invert. Verified in <c>RWGltf_CafWriter.cxx</c>.
    /// </para>
    /// </summary>
    public int CompressionLevel { get; init; } = 7;

    /// <summary>Quantization bits for vertex positions, 1–30. Default 14. See the remarks
    /// on <see cref="GltfCompression"/> for what this costs in accuracy.</summary>
    public int QuantizePositionBits { get; init; } = 14;

    /// <summary>Quantization bits for normals, 1–30. Default 10.</summary>
    public int QuantizeNormalBits { get; init; } = 10;

    /// <summary>Quantization bits for texture coordinates, 1–30. Default 12.</summary>
    public int QuantizeTexcoordBits { get; init; } = 12;

    /// <summary>Quantization bits for colours, 1–30. Default 8.</summary>
    public int QuantizeColorBits { get; init; } = 8;

    /// <summary>Quantization bits for skinning and custom attributes, 1–30. Default 12.</summary>
    public int QuantizeGenericBits { get; init; } = 12;

    /// <summary>
    /// Quantize every primitive against one shared grid rather than each primitive's own
    /// bounding box. Default false.
    /// <para>
    /// False gives each face its own grid, so a small face is quantized finely — better
    /// per-face accuracy, but adjacent faces round their shared edge differently and can
    /// crack apart visibly. True trades per-face precision for watertight seams, which is
    /// usually what an assembly viewer wants at a distance.
    /// </para>
    /// </summary>
    public bool UnifiedQuantization { get; init; }

    internal NativeDracoParams ToNative() => new()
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
/// Writes shapes to glTF 2.0, either binary (<c>.glb</c>) or JSON (<c>.gltf</c>).
/// </summary>
/// <remarks>
/// glTF carries triangles rather than B-rep, so shapes are tessellated as part of the
/// export. Under the hood this builds an XCAF document, because OCCT's glTF writer requires
/// one — but that document never crosses the ABI, which is what keeps the binding to a
/// single native handle family.
///
/// One node per body, named exactly as given: a viewer rigs joints by looking those names
/// up, and a GLB holding one node called <c>result</c> is why a machine once "did not move"
/// in simulation.
/// </remarks>
public static class GltfExporter
{
    /// <summary>
    /// True if the loaded native library was built with Draco, so
    /// <see cref="GltfCompression"/> can be used.
    /// </summary>
    /// <remarks>
    /// Reported by the shim from the same <c>HAVE_DRACO</c> macro that gates OCCT's writer, so
    /// it describes what the binary can do rather than what a build script intended. Passing
    /// compression when this is false throws rather than quietly writing full-size output.
    /// </remarks>
    public static bool IsDracoAvailable => NativeMethods.HasDraco() != 0;

    /// <summary>Writes a single shape.</summary>
    /// <param name="shape">The shape to export.</param>
    /// <param name="path">Destination path.</param>
    /// <param name="options">
    /// Tessellation quality. Defaults to <see cref="MeshingOptions.Default"/>.
    /// </param>
    /// <param name="binary">Write <c>.glb</c> (true) or <c>.gltf</c> (false).</param>
    /// <param name="compression">
    /// Draco compression settings, or null for uncompressed output. <see
    /// cref="GltfCompression.Default"/> is a reasonable choice for anything shipped to a
    /// viewer; see <see cref="GltfCompression"/> for the accuracy it costs.
    /// </param>
    public static void Write(
        Shape shape,
        string path,
        MeshingOptions? options = null,
        bool binary = true,
        GltfCompression? compression = null)
    {
        ArgumentNullException.ThrowIfNull(shape);
        Write([new NamedShape(shape, null)], path, options, binary, compression);
    }

    /// <summary>Writes a named shape set as a single scene.</summary>
    /// <param name="shapes">The shapes and their node names. Must not be empty.</param>
    /// <param name="path">Destination path.</param>
    /// <param name="options">
    /// Tessellation quality. Defaults to <see cref="MeshingOptions.Default"/>.
    /// </param>
    /// <param name="binary">Write <c>.glb</c> (true) or <c>.gltf</c> (false).</param>
    /// <param name="compression">
    /// Draco compression settings, or null for uncompressed output. <see
    /// cref="GltfCompression.Default"/> is a reasonable choice for anything shipped to a
    /// viewer; see <see cref="GltfCompression"/> for the accuracy it costs.
    /// </param>
    public static unsafe void Write(
        IReadOnlyList<NamedShape> shapes,
        string path,
        MeshingOptions? options = null,
        bool binary = true,
        GltfCompression? compression = null)
    {
        ArgumentNullException.ThrowIfNull(shapes);
        ArgumentException.ThrowIfNullOrEmpty(path);

        if (shapes.Count == 0)
        {
            throw new ArgumentException("At least one shape is required.", nameof(shapes));
        }

        // Checked here rather than left to the native failure, because the message a caller
        // needs names the build flag and this is the only layer that knows it.
        if (compression is not null && !IsDracoAvailable)
        {
            throw new NotSupportedException(
                "The loaded OCCT was built without Draco, so glTF compression is unavailable. " +
                "Rebuild with -DUSE_DRACO=ON, or check GltfExporter.IsDracoAvailable and pass " +
                "compression: null.");
        }

        MeshingOptions resolved = options ?? MeshingOptions.Default;
        var parameters = new NativeMeshParams
        {
            LinearDeflection = resolved.LinearDeflection,
            AngularDeflection = resolved.AngularDeflection,
            Relative = resolved.Relative ? 1 : 0,
            Parallel = resolved.Parallel ? 1 : 0,
        };

        int count = shapes.Count;

        // Leases must all be held until the native call returns, so they are collected up
        // front and released in reverse in the finally block.
        var leases = new List<HandleLeaseBox>(count);
        nint[] pointers = new nint[count];
        var nameBuffers = new List<nint>(count);

        // A negative red channel is the shim's "leave uncoloured" sentinel, so an absent
        // colour is explicit rather than defaulted to black.
        double[] colours = new double[count * 4];
        bool anyColour = false;

        for (int i = 0; i < count; i++)
        {
            if (shapes[i].Colour is { } colour)
            {
                colours[(i * 4) + 0] = colour.R;
                colours[(i * 4) + 1] = colour.G;
                colours[(i * 4) + 2] = colour.B;
                colours[(i * 4) + 3] = colour.A;
                anyColour = true;
            }
            else
            {
                colours[(i * 4) + 0] = -1.0;
            }
        }

        try
        {
            for (int i = 0; i < count; i++)
            {
                Shape shape = shapes[i].Shape
                    ?? throw new ArgumentException($"Shape at index {i} is null.", nameof(shapes));

                var box = new HandleLeaseBox(shape);
                leases.Add(box);
                pointers[i] = box.Pointer;

                nameBuffers.Add(AllocateUtf8(shapes[i].Name));
            }

            nint pathBuffer = AllocateUtf8(path);
            nameBuffers.Add(pathBuffer);

            fixed (nint* pointerBlock = pointers)
            {
                nint namesBlock = Marshal.AllocHGlobal(sizeof(nint) * count);
                try
                {
                    var namesSpan = new Span<nint>((void*)namesBlock, count);
                    for (int i = 0; i < count; i++)
                    {
                        namesSpan[i] = nameBuffers[i];
                    }

                    NativeDracoParams draco =
                        compression?.ToNative() ?? default;

                    fixed (double* colourBlock = colours)
                    {
                        NativeMethods.ThrowIfFailed(
                            NativeMethods.GlbWrite(
                                pointerBlock,
                                (byte**)namesBlock,
                                anyColour ? colourBlock : null,
                                count,
                                (byte*)pathBuffer,
                                binary ? 1 : 0,
                                in parameters,
                                compression is null ? null : &draco),
                            nameof(Write));
                    }
                }
                finally
                {
                    Marshal.FreeHGlobal(namesBlock);
                }
            }
        }
        finally
        {
            foreach (nint buffer in nameBuffers)
            {
                if (buffer != nint.Zero)
                {
                    Marshal.FreeHGlobal(buffer);
                }
            }

            for (int i = leases.Count - 1; i >= 0; i--)
            {
                leases[i].Dispose();
            }
        }
    }

    /// <summary>
    /// Allocates a NUL-terminated UTF-8 copy, or <see cref="nint.Zero"/> for a null/empty
    /// string so the native side sees a null pointer and skips naming.
    /// </summary>
    private static unsafe nint AllocateUtf8(string? value)
    {
        if (string.IsNullOrEmpty(value))
        {
            return nint.Zero;
        }

        int byteCount = Encoding.UTF8.GetByteCount(value);
        nint buffer = Marshal.AllocHGlobal(byteCount + 1);

        var span = new Span<byte>((void*)buffer, byteCount + 1);
        Encoding.UTF8.GetBytes(value, span);
        span[byteCount] = 0;

        return buffer;
    }

    /// <summary>
    /// Heap-allocatable wrapper around <see cref="HandleLease"/>, which is a ref struct and
    /// so cannot live in a <see cref="List{T}"/>.
    /// </summary>
    private sealed class HandleLeaseBox : IDisposable
    {
        private readonly SafeHandle _handle;
        private bool _acquired;

        internal HandleLeaseBox(Shape shape)
        {
            _handle = shape.AcquireHandle();

            bool acquired = false;
            _handle.DangerousAddRef(ref acquired);
            _acquired = acquired;

            ObjectDisposedException.ThrowIf(!acquired, typeof(Shape));
        }

        internal nint Pointer => _handle.DangerousGetHandle();

        public void Dispose()
        {
            if (_acquired)
            {
                _acquired = false;
                _handle.DangerousRelease();
            }
        }
    }
}
