using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using MechFaber.CadKernel.OCCT.Interop;

namespace MechFaber.CadKernel.OCCT;

/// <summary>How much OCCT writes to the host process's standard output.</summary>
public enum OcctVerbosity
{
    /// <summary>Failures only.</summary>
    Failures = 0,

    /// <summary>
    /// Warnings and failures. Set by <see cref="OcctRuntime.Initialize"/>, and the right
    /// choice for a library: OCCT's warnings report degraded results, not progress.
    /// </summary>
    Warnings = 1,

    /// <summary>Informational messages as well. OCCT's own default.</summary>
    Informational = 2,

    /// <summary>Everything, including trace.</summary>
    Trace = 3,
}

/// <summary>
/// Everything one measurement pass produces. Blittable; layout matches
/// <c>occt_measure_t</c>, so the whole thing crosses the ABI in one call.
/// </summary>
/// <remarks>
/// A composite for a measured reason: three separate topology traversals cost roughly
/// 56 ms of a 250 ms per-part budget. Counting natively and returning integers removes it.
/// </remarks>
[StructLayout(LayoutKind.Sequential)]
public readonly struct Measurement
{
    private readonly double _volume;
    private readonly double _area;
    private readonly Point3d _centroid;
    private readonly BoundingBox _bounds;
    private readonly double _ixx;
    private readonly double _iyy;
    private readonly double _izz;
    private readonly double _ixy;
    private readonly double _ixz;
    private readonly double _iyz;
    private readonly int _solidCount;
    private readonly int _faceCount;
    private readonly int _edgeCount;
    private readonly int _triangleCount;

    /// <summary>Enclosed volume. Meaningful only for closed solids.</summary>
    public double Volume => _volume;

    /// <summary>Total surface area.</summary>
    public double Area => _area;

    /// <summary>Centre of mass, assuming uniform density.</summary>
    public Point3d Centroid => _centroid;

    /// <summary>Axis-aligned bounds, with the box gap zeroed.</summary>
    public BoundingBox Bounds => _bounds;

    /// <summary>Moment of inertia about the X axis through the centre of mass.</summary>
    public double Ixx => _ixx;

    /// <summary>Moment of inertia about the Y axis through the centre of mass.</summary>
    public double Iyy => _iyy;

    /// <summary>Moment of inertia about the Z axis through the centre of mass.</summary>
    public double Izz => _izz;

    /// <summary>
    /// XY product of inertia. Zero for a shape symmetric about both axes — a non-zero value
    /// on a cube is the signature of inertia referenced to the wrong point.
    /// </summary>
    public double Ixy => _ixy;

    /// <summary>XZ product of inertia.</summary>
    public double Ixz => _ixz;

    /// <summary>YZ product of inertia.</summary>
    public double Iyz => _iyz;

    /// <summary>Number of distinct solids.</summary>
    public int SolidCount => _solidCount;

    /// <summary>Number of distinct faces.</summary>
    public int FaceCount => _faceCount;

    /// <summary>Number of distinct edges. Shared seam edges are counted once.</summary>
    public int EdgeCount => _edgeCount;

    /// <summary>
    /// Triangles in the currently cached triangulation. Zero means the shape has not been
    /// tessellated — this never meshes as a side effect.
    /// </summary>
    public int TriangleCount => _triangleCount;

    /// <inheritdoc />
    public override string ToString() =>
        $"vol={_volume:G6} area={_area:G6} solids={_solidCount} faces={_faceCount} tris={_triangleCount}";
}

/// <summary>Process-wide OCCT runtime configuration.</summary>
public static class OcctRuntime
{
    private static readonly object Gate = new();
    private static bool _initialised;

    /// <summary>
    /// Selects OCCT's scalable memory allocator before the native libraries load.
    /// </summary>
    /// <remarks>
    /// <para>
    /// OCCT reads <c>MMGT_OPT</c> with <c>getenv</c>. The MSVC CRT snapshots its
    /// environment when it initialises, which happens when the native DLL loads — so
    /// setting this after the first P/Invoke has no effect. A module initializer runs
    /// before any P/Invoke resolves, which is the one place it reliably lands.
    /// </para>
    /// <para>
    /// The default allocator serialises on a global mutex, the wrong choice for threaded
    /// work. Set <c>MMGT_OPT=0</c> in the environment before starting the process to opt
    /// out.
    /// </para>
    /// </remarks>
    // CA2255 discourages ModuleInitializer in libraries, and normally it is right. This is
    // the documented exception: MMGT_OPT must be in the environment before the native
    // DLL's CRT snapshots it, which happens at the first P/Invoke. A module initializer is
    // the only hook that runs earlier; deferring to an explicit call would be too late.
#pragma warning disable CA2255
    [ModuleInitializer]
#pragma warning restore CA2255
    internal static void ConfigureAllocator()
    {
        if (Environment.GetEnvironmentVariable("MMGT_OPT") is null)
        {
            Environment.SetEnvironmentVariable("MMGT_OPT", "2");
        }
    }

    /// <summary>
    /// Performs the one-time native warm-up. Call once, from a single thread, before any
    /// parallel work. Idempotent and thread-safe.
    /// </summary>
    /// <remarks>
    /// <para>
    /// OCCT's meshing libraries load lazily. Several threads racing into that first load
    /// produces a bimodal outcome: the job either runs normally or stalls for about
    /// 20 seconds — the same duration every time. Meshing one small box single-threaded
    /// first costs roughly 80 ms and eliminates it.
    /// </para>
    /// <para>
    /// This is not optional in a multi-threaded host. It is a latency bug that looks like a
    /// hang.
    /// </para>
    /// </remarks>
    public static void Initialize()
    {
        if (_initialised)
        {
            return;
        }

        lock (Gate)
        {
            if (_initialised)
            {
                return;
            }

            NativeMethods.ThrowIfFailed(NativeMethods.Init(), nameof(Initialize));
            _initialised = true;
        }
    }

    /// <summary>True once <see cref="Initialize"/> has completed.</summary>
    public static bool IsWarmedUp => NativeMethods.IsWarmedUp() != 0;

    /// <summary>How much OCCT writes to the host process's standard output.</summary>
    /// <remarks>
    /// <see cref="Initialize"/> sets <see cref="OcctVerbosity.Warnings"/>, because OCCT's own
    /// default prints informational chatter into whatever the host was writing — one line per
    /// glTF write with compression, more from the STEP writer. Warnings are kept deliberately:
    /// several of them report a <em>degraded result</em> rather than an event, such as a mesh
    /// that could not be Draco-encoded and was stored full size.
    /// <para>
    /// Process-wide, and only takes effect after <see cref="Initialize"/> has run, because
    /// OCCT creates its default printer lazily.
    /// </para>
    /// </remarks>
    /// <param name="verbosity">How much to print.</param>
    public static void SetVerbosity(OcctVerbosity verbosity)
    {
        NativeMethods.ThrowIfFailed(
            NativeMethods.SetMessageLevel((int)verbosity), nameof(SetVerbosity));
    }

    /// <summary>
    /// Guidance on threading, from measured behaviour: parallelise at exactly one level.
    /// </summary>
    /// <remarks>
    /// <list type="table">
    ///   <item><description>1 thread, OCCT threading on — 585 ms</description></item>
    ///   <item><description>N threads, OCCT threading off — 250 ms (best)</description></item>
    ///   <item><description>N threads, OCCT threading on — 20,400 ms</description></item>
    /// </list>
    /// This is why <see cref="MeshingOptions.Parallel"/> defaults to
    /// <see langword="false"/>: parts-in-parallel wins once there is more than one part,
    /// and the two must not be combined.
    /// </remarks>
    public const string ThreadingGuidance =
        "Parallelise over parts OR set MeshingOptions.Parallel, never both.";
}
