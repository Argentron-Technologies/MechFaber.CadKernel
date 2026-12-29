using System.Buffers.Binary;
using System.Text;
using System.Text.Json;
using MechFaber.CadKernel.SolidCore.Interop;

namespace MechFaber.CadKernel.SolidCore;

/// <summary>
/// Bodies read from a STEP or IGES file. Owns its shapes: dispose it, or take shapes out with
/// <see cref="Detach"/> and dispose them yourself.
/// </summary>
public sealed class ImportResult : IDisposable
{
    private readonly Shape?[] _shapes;

    internal ImportResult(Shape[] shapes, string?[] names, string[] messages)
    {
        _shapes = shapes;
        Names = names;
        Messages = messages;
    }

    /// <summary>Number of solids read.</summary>
    public int Count => _shapes.Length;

    /// <summary>The solids' names, by position (null when unnamed).</summary>
    public IReadOnlyList<string?> Names { get; }

    /// <summary>What the reader reported: for STEP, the solids it could not convert
    /// (<c>#entity: message</c>); for IGES, its warnings.</summary>
    public IReadOnlyList<string> Messages { get; }

    /// <summary>The solid at <paramref name="index"/>, still owned by this result.</summary>
    /// <param name="index">Position.</param>
    public Shape this[int index] =>
        _shapes[index] ?? throw new InvalidOperationException($"Shape {index} was detached.");

    /// <summary>Takes ownership of the solid at <paramref name="index"/>.</summary>
    /// <param name="index">Position.</param>
    public Shape Detach(int index)
    {
        Shape s = this[index];
        _shapes[index] = null;
        return s;
    }

    /// <summary>The named shapes (still owned by this result).</summary>
    public NamedShape[] ToNamedShapes() => [.. Enumerable.Range(0, Count).Select(i => new NamedShape(this[i], Names[i]))];

    /// <inheritdoc />
    public void Dispose()
    {
        for (int i = 0; i < _shapes.Length; i++)
        {
            _shapes[i]?.Dispose();
            _shapes[i] = null;
        }
    }
}

/// <summary>File exchange: STEP, solidcore's native B-rep, triangle meshes.</summary>
public sealed unsafe partial class Shape
{
    // ------------------------------------------------------------------ STEP

    /// <summary>
    /// Reads a STEP file as one shape. Several solids are united into one body (with one lump per
    /// disjoint solid): solidcore has no compound. Use <see cref="LoadStepAll"/> to keep them
    /// apart with their names.
    /// </summary>
    /// <param name="path">Path to the file (any characters; read as UTF-8 text by .NET).</param>
    /// <exception cref="SolidCoreException">Kind <see cref="SolidCoreErrorKind.Io"/> when the file holds no readable solid.</exception>
    public static Shape LoadStep(string path)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);
        using ImportResult read = LoadStepAll(path);
        return OneShape(read, path, nameof(LoadStep));
    }

    /// <summary>Reads every solid of a STEP file with its name.</summary>
    /// <param name="path">Path to the file.</param>
    public static ImportResult LoadStepAll(string path)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);
        return ReadStep(SolidCoreException.ReadFile(path, nameof(LoadStepAll), p => File.ReadAllText(p, Encoding.UTF8)));
    }

    /// <summary>Reads solids from STEP text (<c>sc_step_import</c>).</summary>
    /// <param name="stepText">The whole STEP (ISO 10303-21) text.</param>
    /// <returns>The solids, their product names, and the solids that failed in <see cref="ImportResult.Messages"/>.</returns>
    public static ImportResult ReadStep(string stepText)
    {
        ArgumentNullException.ThrowIfNull(stepText);
        byte[] text = Native.ToUtf8(stepText);
        ScBodyList list;
        byte* info;
        fixed (byte* t = text)
        {
            Native.Check(NativeMethods.StepImport(t, &list, &info), nameof(ReadStep));
        }

        return TakeBodies(list, info, "failures");
    }

    /// <summary>One shape from an import: the only solid, or the union of several.</summary>
    private static Shape OneShape(ImportResult read, string path, string operation)
    {
        if (read.Count == 0)
        {
            string why = read.Messages.Count > 0 ? string.Join("; ", read.Messages) : "no solids";
            throw new SolidCoreException(SolidCoreErrorKind.Io, $"{operation} failed: {path}: {why}");
        }

        return read.Count == 1 ? read.Detach(0) : UnionAll(Enumerable.Range(0, read.Count).Select(i => read[i]));
    }

    /// <summary>Adopts a body list and its JSON info (<c>{"names": [...], "&lt;messages&gt;": [...]}</c>).</summary>
    private static ImportResult TakeBodies(ScBodyList list, byte* info, string messagesKey)
    {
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

        string json = Native.TakeString(info) ?? "{}";
        var names = new string?[shapes.Length];
        var messages = new List<string>();
        using (JsonDocument doc = JsonDocument.Parse(json))
        {
            if (doc.RootElement.TryGetProperty("names", out JsonElement n))
            {
                int i = 0;
                foreach (JsonElement e in n.EnumerateArray())
                {
                    if (i < names.Length)
                    {
                        names[i] = e.ValueKind == JsonValueKind.String && e.GetString() is { Length: > 0 } s ? s : null;
                    }

                    i++;
                }
            }

            if (doc.RootElement.TryGetProperty(messagesKey, out JsonElement f))
            {
                foreach (JsonElement e in f.EnumerateArray())
                {
                    messages.Add(e.ValueKind == JsonValueKind.String ? e.GetString() ?? string.Empty : e.GetRawText());
                }
            }
        }

        return new ImportResult(shapes, names, [.. messages]);
    }

    // ------------------------------------------------------------------ IGES

    /// <summary>
    /// Reads an IGES file as one shape (several solids are united, as <see cref="LoadStep"/>).
    /// Manifold solid B-reps (186) and trimmed or bounded surfaces sewn into closed shells are
    /// read, in the file's units scaled to millimetres.
    /// </summary>
    /// <param name="path">Path to the file.</param>
    public static Shape LoadIges(string path)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);
        using ImportResult read = LoadIgesAll(path);
        return OneShape(read, path, nameof(LoadIges));
    }

    /// <summary>Reads every solid of an IGES file with its name and the reader's warnings (<c>sc_iges_read</c>).</summary>
    /// <param name="path">Path to the file (UTF-8 on every platform; the text may be Latin-1).</param>
    public static ImportResult LoadIgesAll(string path)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);
        byte[] p = Native.ToUtf8(path);
        ScBodyList list;
        byte* info;
        fixed (byte* pp = p)
        {
            Native.Check(NativeMethods.IgesRead(pp, &list, &info), nameof(LoadIgesAll));
        }

        return TakeBodies(list, info, "warnings");
    }

    /// <summary>Reads solids from IGES text (<c>sc_iges_import</c>).</summary>
    /// <param name="igesText">The whole IGES text.</param>
    public static ImportResult ReadIges(string igesText)
    {
        ArgumentNullException.ThrowIfNull(igesText);
        byte[] text = Native.ToUtf8(igesText);
        ScBodyList list;
        byte* info;
        fixed (byte* t = text)
        {
            Native.Check(NativeMethods.IgesImport(t, &list, &info), nameof(ReadIges));
        }

        return TakeBodies(list, info, "warnings");
    }

    /// <summary>Writes this shape as IGES 5.3 (millimetres; a solid as a manifold solid B-rep, 186).</summary>
    /// <param name="path">Destination path.</param>
    /// <param name="name">Entity name, or null.</param>
    public void SaveIges(string path, string? name = null)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);
        SaveIges([new NamedShape(this, name)], path);
    }

    /// <summary>Writes several named, optionally coloured shapes to one IGES 5.3 file (<c>sc_iges_write</c>).</summary>
    /// <param name="shapes">The shapes.</param>
    /// <param name="path">Destination path.</param>
    public static void SaveIges(IReadOnlyList<NamedShape> shapes, string path)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);
        using var batch = new NamedBatch(shapes, nameof(shapes));
        byte[] p = Native.ToUtf8(path);
        fixed (byte* pp = p)
        {
            Native.Check(NativeMethods.IgesWrite(batch.Items, batch.Names, batch.Rgba, (nuint)batch.Count, pp), nameof(SaveIges));
        }
    }

    /// <summary>IGES 5.3 text for several named, optionally coloured shapes (<c>sc_iges_export</c>).</summary>
    /// <param name="shapes">The shapes.</param>
    /// <param name="fileName">The file name recorded in the global section.</param>
    public static string WriteIges(IReadOnlyList<NamedShape> shapes, string fileName = "solidcore.igs")
    {
        ArgumentNullException.ThrowIfNull(fileName);
        using var batch = new NamedBatch(shapes, nameof(shapes));
        byte[] fn = Native.ToUtf8(fileName);
        byte* result;
        fixed (byte* f = fn)
        {
            Native.Check(NativeMethods.IgesExport(batch.Items, batch.Names, batch.Rgba, (nuint)batch.Count, f, &result), nameof(WriteIges));
        }

        return Native.TakeString(result) ?? string.Empty;
    }

    // ------------------------------------------------------------------ STL

    /// <summary>
    /// Tessellates and writes this shape as STL: binary (84 + 50 bytes per triangle) unless
    /// <paramref name="ascii"/>. A shape already meshed (<see cref="Mesh"/>,
    /// <see cref="Tessellate(MeshingOptions?)"/>) is written with exactly that mesh's triangles
    /// (<c>sc_stl_write_chord</c> at its chord), as MechFaber.CadKernel.OCCT wrote the cached triangulation;
    /// a shape never meshed is meshed at the kernel's display tolerance. Unlike MechFaber.CadKernel.OCCT,
    /// no prior mesh is needed.
    /// </summary>
    /// <param name="path">Destination path.</param>
    /// <param name="ascii">Write text STL.</param>
    public void SaveStl(string path, bool ascii = false) => SaveStl(path, null, ascii);

    /// <summary>Tessellates with <paramref name="options"/> and writes STL (<c>sc_stl_write</c>).</summary>
    /// <param name="path">Destination path.</param>
    /// <param name="options">Tessellation, passed to the kernel field for field (see
    /// <see cref="GltfExporter.Write(IReadOnlyList{NamedShape}, string, MeshingOptions?, bool, GltfCompression?)"/>);
    /// null for the last mesh's triangles (see <see cref="SaveStl(string, bool)"/>).</param>
    /// <param name="ascii">Write text STL.</param>
    public void SaveStl(string path, MeshingOptions? options, bool ascii = false)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);
        byte[] p = Native.ToUtf8(path);
        using var l = Lease();
        if (options is null && MeshedChord is double chord)
        {
            fixed (byte* pp = p)
            {
                Native.Check(NativeMethods.StlWriteChord(l.Pointer, pp, ascii ? 1 : 0, chord), nameof(SaveStl));
            }

            return;
        }

        ScMeshParams mp = GltfExporter.ToNative(options ?? default);
        fixed (byte* pp = p)
        {
            Native.Check(NativeMethods.StlWrite(l.Pointer, pp, ascii ? 1 : 0, options.HasValue ? &mp : null), nameof(SaveStl));
        }
    }

    /// <summary>The STL bytes (<c>sc_stl_encode</c>; null options as <see cref="SaveStl(string, bool)"/>).</summary>
    /// <param name="options">Tessellation; null for the last mesh's triangles, else the display default.</param>
    /// <param name="ascii">Text STL.</param>
    public byte[] ToStlBytes(MeshingOptions? options = null, bool ascii = false)
    {
        using var l = Lease();
        ScBytes b;
        if (options is null && MeshedChord is double chord)
        {
            Native.Check(NativeMethods.StlEncodeChord(l.Pointer, ascii ? 1 : 0, chord, &b), nameof(ToStlBytes));
            return Native.Take(b);
        }

        ScMeshParams mp = GltfExporter.ToNative(options ?? default);
        Native.Check(NativeMethods.StlEncode(l.Pointer, ascii ? 1 : 0, options.HasValue ? &mp : null, &b), nameof(ToStlBytes));
        return Native.Take(b);
    }

    /// <summary>Writes this shape as STEP AP242.</summary>
    /// <param name="path">Destination path.</param>
    /// <param name="name">Product name; defaults to the file name without extension.</param>
    public void SaveStep(string path, string? name = null)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);
        SaveStep([new NamedShape(this, name ?? Path.GetFileNameWithoutExtension(path))], path);
    }

    /// <summary>Writes several named shapes to one STEP AP242 file.</summary>
    /// <param name="shapes">The shapes and their product names.</param>
    /// <param name="path">Destination path.</param>
    public static void SaveStep(IEnumerable<NamedShape> shapes, string path)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);
        File.WriteAllText(path, WriteStep(shapes, Path.GetFileName(path)), new UTF8Encoding(false));
    }

    /// <summary>STEP AP242 text for several named shapes (<c>sc_step_export</c>).</summary>
    /// <param name="shapes">The shapes and their product names (null names become <c>body N</c>).</param>
    /// <param name="fileName">The file name recorded in the STEP header.</param>
    public static string WriteStep(IEnumerable<NamedShape> shapes, string fileName = "solidcore.step")
    {
        ArgumentNullException.ThrowIfNull(shapes);
        ArgumentNullException.ThrowIfNull(fileName);
        NamedShape[] items = [.. shapes];
        using var leases = new LeaseSet(items.Select(s => s.Shape), nameof(shapes));
        byte[][] names = [.. items.Select((s, i) => Native.ToUtf8(s.Name ?? $"body {i + 1}"))];
        var handles = new System.Runtime.InteropServices.GCHandle[names.Length];
        try
        {
            var namePointers = new nint[names.Length];
            for (int i = 0; i < names.Length; i++)
            {
                handles[i] = System.Runtime.InteropServices.GCHandle.Alloc(names[i], System.Runtime.InteropServices.GCHandleType.Pinned);
                namePointers[i] = handles[i].AddrOfPinnedObject();
            }

            byte[] file = Native.ToUtf8(fileName);
            byte* result;
            fixed (nint* bodies = leases.Pointers)
            fixed (nint* np = namePointers)
            fixed (byte* fn = file)
            {
                Native.Check(NativeMethods.StepExport(bodies, (byte**)np, (nuint)items.Length, fn, &result), nameof(WriteStep));
            }

            return Native.TakeString(result) ?? string.Empty;
        }
        finally
        {
            foreach (System.Runtime.InteropServices.GCHandle h in handles)
            {
                if (h.IsAllocated)
                {
                    h.Free();
                }
            }
        }
    }

    /// <summary>This shape as STEP AP242 text.</summary>
    /// <param name="name">Product name.</param>
    public string ToStepText(string name = "body") => WriteStep([new NamedShape(this, name)]);

    // ------------------------------------------------------------------ native B-rep

    /// <summary>solidcore's native exact B-rep bytes (<c>sc_brep_encode</c>): lossless, no
    /// tessellation, no unit guessing.</summary>
    public byte[] ToBrepBytes()
    {
        using var l = Lease();
        ScBytes b;
        Native.Check(NativeMethods.BrepEncode(l.Pointer, &b), nameof(ToBrepBytes));
        return Native.Take(b);
    }

    /// <summary>
    /// The file extension for solidcore's native B-rep format, <c>.scbrep</c>. The format is
    /// self-identifying (it starts with the magic <c>SCBREP</c> and a version), so
    /// <see cref="LoadBrep"/> reads it under any name: a build that keeps its old <c>.bbrep</c>
    /// names still works, but new files should use this extension so that a native file is never
    /// mistaken for an OpenCascade one.
    /// </summary>
    public const string NativeBrepExtension = ".scbrep";

    /// <summary>A body from native B-rep bytes (<c>sc_brep_decode</c>). OpenCascade BREP bytes
    /// (text or binary) are refused with <see cref="SolidCoreException.Code"/> <c>OcctBrep</c>
    /// (<see cref="SolidCoreErrorKind.Io"/>); regenerate such files with solidcore.</summary>
    /// <param name="data">Bytes from <see cref="ToBrepBytes"/> or <see cref="SaveBrep"/>.</param>
    public static Shape FromBrepBytes(ReadOnlySpan<byte> data)
    {
        BrepFormat format = DetectBrepFormat(data);
        if (format is BrepFormat.OcctText or BrepFormat.OcctBinary)
        {
            throw OcctBrepRefused(nameof(FromBrepBytes), format, "the data");
        }

        ReadOnlySpan<byte> payload = UnwrapTagged(data, nameof(FromBrepBytes), "the data");
        nint r;
        fixed (byte* p = payload)
        {
            return Produce(NativeMethods.BrepDecode(p, (nuint)payload.Length, &r), r, nameof(FromBrepBytes));
        }
    }

    /// <summary>The magic of a cadkernel-tagged native file: what <c>export_native</c> writes (the
    /// kernel-neutral handoff). Layout: the magic, a 4-byte little-endian header length, the header
    /// <c>"&lt;kernel id&gt;\n&lt;kernel version&gt;\n"</c> (UTF-8), then the kernel's own native bytes.</summary>
    private static ReadOnlySpan<byte> TaggedMagic => "CADKNB1\n"u8;

    /// <summary>The kernel id of a cadkernel-tagged native file, or null for untagged (or malformed) bytes.</summary>
    private static string? TaggedKernelId(ReadOnlySpan<byte> data, out string version, out int payloadStart)
    {
        version = "";
        payloadStart = 0;
        if (!data.StartsWith(TaggedMagic) || data.Length < TaggedMagic.Length + 4)
        {
            return null;
        }

        int m = TaggedMagic.Length;
        uint n = BinaryPrimitives.ReadUInt32LittleEndian(data.Slice(m, 4));
        if (n > (uint)(data.Length - m - 4))
        {
            return null;
        }

        string[] head = Encoding.UTF8.GetString(data.Slice(m + 4, (int)n)).Split('\n');
        version = head.Length > 1 ? head[1] : "";
        payloadStart = m + 4 + (int)n;
        return head[0];
    }

    /// <summary>The kernel's own native bytes: a cadkernel-tagged file written by solidcore is
    /// unwrapped; one written by another kernel is refused by name (code <c>ForeignKernel</c>,
    /// <see cref="SolidCoreErrorKind.Io"/>); untagged bytes pass through unchanged.</summary>
    private static ReadOnlySpan<byte> UnwrapTagged(ReadOnlySpan<byte> data, string operation, string what)
    {
        if (!data.StartsWith(TaggedMagic))
        {
            return data;
        }

        string? id = TaggedKernelId(data, out string version, out int start);
        if (id is null)
        {
            throw new SolidCoreException(1, "Io", operation, $"{what} has a malformed cadkernel native header");
        }

        if (id != KernelId)
        {
            throw new SolidCoreException(1, "ForeignKernel", operation,
                $"{what} was written by kernel '{id}' ({version}), not {KernelId}: read it with that kernel, or exchange it as STEP");
        }

        return data[start..];
    }

    /// <summary>This library's kernel id in cadkernel's tagged native files (<c>"solidcore"</c>);
    /// the handoff format id is <c>"solidcore-native"</c>.</summary>
    public const string KernelId = "solidcore";

    /// <summary>What a B-rep byte stream is, read from its first bytes: solidcore's native
    /// format, an OpenCascade text BREP (<c>BRepTools::Write</c>), an OpenCascade binary BREP
    /// (<c>BinTools::Write</c>), or none of these.</summary>
    /// <param name="data">The file's bytes (the first 256 are enough).</param>
    public static BrepFormat DetectBrepFormat(ReadOnlySpan<byte> data)
    {
        if (data.StartsWith("SCBREP"u8))
        {
            return BrepFormat.Native;
        }

        if (data.StartsWith(TaggedMagic))
        {
            string? id = TaggedKernelId(data, out _, out _);
            return id == KernelId ? BrepFormat.Native : id is null ? BrepFormat.Unknown : BrepFormat.ForeignKernel;
        }

        ReadOnlySpan<byte> head = data[..Math.Min(data.Length, 256)];
        if (head.IndexOf("Open CASCADE Topology"u8) >= 0)
        {
            return BrepFormat.OcctBinary;
        }

        return head.IndexOf("CASCADE Topology"u8) >= 0 ? BrepFormat.OcctText : BrepFormat.Unknown;
    }

    /// <summary>What the B-rep file at <paramref name="path"/> is (see
    /// <see cref="DetectBrepFormat(ReadOnlySpan{byte})"/>); reads only its first 256 bytes.</summary>
    /// <param name="path">Path to the file.</param>
    public static BrepFormat DetectBrepFormat(string path)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);
        Span<byte> head = stackalloc byte[256];
        int n;
        try
        {
            using var f = File.OpenRead(path);
            n = f.ReadAtLeast(head, head.Length, throwOnEndOfStream: false);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            throw new SolidCoreException(SolidCoreErrorKind.Io, $"{nameof(DetectBrepFormat)} failed: {e.Message}");
        }

        return DetectBrepFormat(head[..n]);
    }

    private static SolidCoreException OcctBrepRefused(string operation, BrepFormat format, string what) =>
        new(1, "OcctBrep", operation,
            $"{what} is an OpenCascade {(format == BrepFormat.OcctText ? "text" : "binary")} BREP, not solidcore's native B-rep; solidcore does not read OpenCascade's formats: regenerate it (or exchange it as STEP)");

    /// <summary>Writes solidcore's native B-rep format (the counterpart of OCCT's BREP: the
    /// cheapest lossless handoff, exact, bit for bit on a round trip). Not readable by
    /// OpenCascade; use <see cref="SaveStep(string, string?)"/> for tools that need OpenCascade's
    /// formats (gmsh reads STEP). Name the file with <see cref="NativeBrepExtension"/>.</summary>
    /// <param name="path">Destination path.</param>
    public void SaveBrep(string path)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);
        byte[] bytes = ToBrepBytes();
        try
        {
            File.WriteAllBytes(path, bytes);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            throw new SolidCoreException(1, "Io", nameof(SaveBrep), e.Message);
        }
    }

    /// <summary>Reads solidcore's native B-rep format, whatever the file's extension. A missing
    /// or unreadable file, a corrupt one and an OpenCascade BREP (code <c>OcctBrep</c>) all throw
    /// <see cref="SolidCoreException"/> with <see cref="SolidCoreErrorKind.Io"/>, as
    /// MechFaber.CadKernel.OCCT threw <c>OcctException</c>.</summary>
    /// <param name="path">Path to the file.</param>
    public static Shape LoadBrep(string path) => LoadNative(path, nameof(LoadBrep));

    /// <summary>The same native format as <see cref="SaveBrep"/> (solidcore has one native format;
    /// it is binary). Kept for MechFaber.CadKernel.OCCT call sites.</summary>
    /// <param name="path">Destination path.</param>
    /// <param name="withTriangles">Ignored: no triangulation is stored. The kernel's mesher is
    /// deterministic, so meshing the read body at the writer's chord tolerance gives the same
    /// triangles.</param>
    public void SaveBinBrep(string path, bool withTriangles = true)
    {
        _ = withTriangles;
        SaveBrep(path);
    }

    /// <summary>The same native format as <see cref="LoadBrep"/>.</summary>
    /// <param name="path">Path to the file.</param>
    public static Shape LoadBinBrep(string path) => LoadNative(path, nameof(LoadBinBrep));

    private static Shape LoadNative(string path, string operation)
    {
        ArgumentException.ThrowIfNullOrEmpty(path);
        byte[] bytes;
        try
        {
            bytes = File.ReadAllBytes(path);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            throw new SolidCoreException(1, "Io", operation, e.Message);
        }

        BrepFormat format = DetectBrepFormat(bytes);
        if (format is BrepFormat.OcctText or BrepFormat.OcctBinary)
        {
            throw OcctBrepRefused(operation, format, Path.GetFileName(path));
        }

        ReadOnlySpan<byte> payload = UnwrapTagged(bytes, operation, Path.GetFileName(path));
        nint r;
        fixed (byte* p = payload)
        {
            return Produce(NativeMethods.BrepDecode(p, (nuint)payload.Length, &r), r, operation);
        }
    }

    // ------------------------------------------------------------------ meshes

    /// <summary>
    /// A solid from a closed triangle mesh (<c>sc_mesh_to_body</c>): planes and cylinders are
    /// recognised where certified, the rest stays faceted.
    /// </summary>
    /// <param name="positions">Vertex positions.</param>
    /// <param name="triangles">Three indices per triangle, wound counter-clockwise seen from outside.</param>
    /// <param name="tolerance">Recognition tolerance.</param>
    public static Shape FromMesh(ReadOnlySpan<Point3d> positions, ReadOnlySpan<int> triangles, double tolerance = 1e-6)
    {
        if (triangles.Length % 3 != 0)
        {
            throw new ArgumentException("Triangles need three indices each.", nameof(triangles));
        }

        foreach (int i in triangles)
        {
            if ((uint)i >= (uint)positions.Length)
            {
                throw new ArgumentOutOfRangeException(nameof(triangles), $"Index {i} is outside the {positions.Length} positions.");
            }
        }

        nint r;
        fixed (Point3d* p = positions)
        fixed (int* t = triangles)
        {
            return Produce(
                NativeMethods.MeshToBody((double*)p, (nuint)positions.Length, (uint*)t, (nuint)(triangles.Length / 3), tolerance, &r),
                r, nameof(FromMesh));
        }
    }

    /// <summary>A solid from a triangle mesh; see <see cref="FromMesh(ReadOnlySpan{Point3d}, ReadOnlySpan{int}, double)"/>.</summary>
    /// <param name="mesh">The mesh.</param>
    /// <param name="tolerance">Recognition tolerance.</param>
    public static Shape FromMesh(TriangleMesh mesh, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        return FromMesh(mesh.Vertices, mesh.Indices, tolerance);
    }
}
