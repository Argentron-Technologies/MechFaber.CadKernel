using System.Runtime.InteropServices;
using MechFaber.CadKernel.SolidCore.Interop;

namespace MechFaber.CadKernel.SolidCore;

/// <summary>Process-wide information about, and the one-time check of, the native library.</summary>
public static class SolidCoreRuntime
{
    private static readonly Lock Gate = new();
    private static volatile bool _initialized;
    private static string? _version;

    /// <summary>The ABI version these bindings were written against.</summary>
    public const uint ExpectedAbiVersion = SolidCoreNative.ExpectedAbiVersion;

    /// <summary>The native library's version (<c>sc_version</c>, "MAJOR.MINOR.PATCH").</summary>
    /// <exception cref="DllNotFoundException">The native library could not be loaded.</exception>
    public static unsafe string Version =>
        _version ??= Marshal.PtrToStringUTF8((nint)NativeMethods.Version()) ?? string.Empty;

    /// <summary>The loaded library's ABI version (<c>sc_abi_version</c>).</summary>
    /// <exception cref="DllNotFoundException">The native library could not be loaded.</exception>
    public static uint AbiVersion => NativeMethods.AbiVersion();

    /// <summary>Whether glTF export can Draco-compress (<c>sc_has_draco</c>): always true, Draco is
    /// compiled into the library. Same as <see cref="GltfExporter.IsDracoAvailable"/>.</summary>
    public static bool HasDraco => NativeMethods.HasDraco() != 0;

    /// <summary>True once <see cref="Initialize"/> has completed.</summary>
    public static bool IsInitialized => _initialized;

    /// <summary>
    /// Loads the native library and checks its ABI. Optional (any first call loads the library;
    /// there is no warm-up to do: the kernel state is per thread and made on first use), but it
    /// turns a missing or mismatched library into one clear failure at start-up. Idempotent and
    /// thread-safe.
    /// </summary>
    /// <exception cref="DllNotFoundException">The native library could not be loaded.</exception>
    /// <exception cref="SolidCoreException">Kind <see cref="SolidCoreErrorKind.Unknown"/> when the
    /// library's ABI is not <see cref="ExpectedAbiVersion"/>.</exception>
    public static void Initialize()
    {
        if (_initialized)
        {
            return;
        }

        lock (Gate)
        {
            if (_initialized)
            {
                return;
            }

            uint abi = AbiVersion;
            if (abi != ExpectedAbiVersion)
            {
                throw new SolidCoreException(
                    SolidCoreErrorKind.Unknown,
                    $"solidcore_native has ABI {abi}; MechFaber.CadKernel.SolidCore expects {ExpectedAbiVersion}.");
            }

            _ = Version;
            _initialized = true;
        }
    }
}

/// <summary>
/// MechFaber.CadKernel.OCCT's static <c>Occt</c> class, kept so code reading the kernel version compiles
/// unchanged. The "kernel" is now solidcore_native: both members report <see cref="SolidCoreRuntime.Version"/>.
/// </summary>
public static class Occt
{
    /// <summary>The native library's version (<see cref="SolidCoreRuntime.Version"/>) as a <see cref="System.Version"/>.</summary>
    /// <exception cref="DllNotFoundException">The native library could not be loaded.</exception>
    public static Version KernelVersion => System.Version.Parse(SolidCoreRuntime.Version);

    /// <summary>The native library's version text, for example <c>0.0.1</c>.</summary>
    /// <exception cref="DllNotFoundException">The native library could not be loaded.</exception>
    public static string KernelVersionString => SolidCoreRuntime.Version;

    /// <summary>Does nothing: the last-error strings solidcore keeps per thread are two small
    /// strings, freed with the thread. Kept for MechFaber.CadKernel.OCCT call sites.</summary>
    public static void ReleaseThreadState()
    {
    }
}

/// <summary>How much OCCT wrote to standard output. Kept for <see cref="OcctRuntime.SetVerbosity"/>
/// call sites; solidcore writes nothing to standard output at any level.</summary>
public enum OcctVerbosity
{
    /// <summary>Failures only.</summary>
    Failures = 0,

    /// <summary>Warnings and failures.</summary>
    Warnings = 1,

    /// <summary>Informational messages as well.</summary>
    Informational = 2,

    /// <summary>Everything, including trace.</summary>
    Trace = 3,
}

/// <summary>
/// MechFaber.CadKernel.OCCT's <c>OcctRuntime</c>, kept so code calling it compiles against MechFaber.CadKernel.SolidCore
/// unchanged. Everything forwards to <see cref="SolidCoreRuntime"/>; new code should use that.
/// </summary>
public static class OcctRuntime
{
    private static int _verbosity = (int)OcctVerbosity.Warnings;

    /// <summary>
    /// <see cref="SolidCoreRuntime.Initialize"/>: loads the library and checks its ABI. OCCT needed
    /// a single-threaded mesher warm-up here; solidcore has none, so calling it is optional.
    /// Idempotent and thread-safe.
    /// </summary>
    public static void Initialize() => SolidCoreRuntime.Initialize();

    /// <summary>True once <see cref="Initialize"/> has completed.</summary>
    public static bool IsWarmedUp => SolidCoreRuntime.IsInitialized;

    /// <summary>The level last set (default <see cref="OcctVerbosity.Warnings"/>). Has no effect.</summary>
    public static OcctVerbosity Verbosity => (OcctVerbosity)Volatile.Read(ref _verbosity);

    /// <summary>Records the level; solidcore writes nothing to standard output, so it changes nothing.</summary>
    /// <param name="verbosity">How much to print.</param>
    public static void SetVerbosity(OcctVerbosity verbosity)
    {
        if (!Enum.IsDefined(verbosity))
        {
            throw new ArgumentOutOfRangeException(nameof(verbosity), verbosity, "Unknown verbosity.");
        }

        Volatile.Write(ref _verbosity, (int)verbosity);
    }

    /// <summary>
    /// Threading guidance. solidcore meshes on the calling thread and every <see cref="Shape"/>
    /// is thread-safe for reads, so parallelise over parts.
    /// </summary>
    public const string ThreadingGuidance =
        "Parallelise over parts; MeshingOptions.Parallel is ignored (solidcore meshes on the calling thread).";
}
