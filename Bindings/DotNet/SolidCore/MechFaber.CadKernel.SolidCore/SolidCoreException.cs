namespace MechFaber.CadKernel.SolidCore;

/// <summary>Why a solidcore operation failed. The raw kernel code is
/// <see cref="SolidCoreException.Code"/>; this is its category.</summary>
public enum SolidCoreErrorKind
{
    /// <summary>An argument was null, out of range, or otherwise unusable (code <c>Argument</c>).</summary>
    InvalidArgument,

    /// <summary>
    /// A boolean or section left no material (code <c>EmptyResult</c>). OpenCascade returns an
    /// empty compound here; solidcore refuses, so a disjoint intersection is an exception, not a
    /// shape with no solids. <see cref="Shape.TryIntersect"/> turns it back into a null.
    /// </summary>
    EmptyResult,

    /// <summary>An up-to-next extrusion whose stop the kernel could not prove (code <c>NoStop</c>).</summary>
    NoStop,

    /// <summary>A file or byte stream could not be read, written or parsed (STEP, native B-rep, I/O).</summary>
    Io,

    /// <summary>Tessellation refused one or more faces (code <c>MeshFailed</c>).</summary>
    MeshFailed,

    /// <summary>A thread designation is not in the catalogue (code <c>UnknownThread</c>).</summary>
    UnknownThread,

    /// <summary>The kernel refused or could not build the result; <see cref="SolidCoreException.Code"/>
    /// names its error variant.</summary>
    KernelFailure,

    /// <summary>The kernel panicked (code <c>Panic</c>): a kernel bug, caught at the ABI.</summary>
    Panic,

    /// <summary>An unrecognised failure, or a managed-side consistency failure.</summary>
    Unknown,
}

/// <summary>
/// Thrown when a solidcore operation fails. <see cref="Exception.Message"/> combines the managed
/// operation name with the kernel's own diagnostic. The counterpart of MechFaber.CadKernel.OCCT's
/// <c>OcctException</c>: <see cref="Kind"/>, <see cref="Operation"/> and
/// <see cref="NativeMessage"/> carry over, and <see cref="Code"/> adds the kernel's stable error
/// code (its error variant name, for example <c>EmptyResult</c>, <c>Argument</c>,
/// <c>SelfIntersecting</c>).
/// </summary>
public sealed class SolidCoreException : Exception
{
    internal SolidCoreException(int status, string code, string operation, string nativeMessage)
        : base(Format(operation, nativeMessage))
    {
        Status = status;
        Code = code;
        Kind = status == 2 ? SolidCoreErrorKind.Panic : Map(code);
        Operation = operation;
        NativeMessage = nativeMessage;
    }

    /// <summary>Creates an exception with an explicit kind and message.</summary>
    /// <param name="kind">Category of the failure.</param>
    /// <param name="message">Human-readable description.</param>
    public SolidCoreException(SolidCoreErrorKind kind, string message)
        : base(message)
    {
        Kind = kind;
        Code = kind.ToString();
        Operation = string.Empty;
        NativeMessage = string.Empty;
    }

    /// <summary>Creates an exception with an explicit kind, message and the exception that caused it.</summary>
    /// <param name="kind">Category of the failure.</param>
    /// <param name="message">Human-readable description.</param>
    /// <param name="inner">The underlying exception (e.g. the file system's).</param>
    public SolidCoreException(SolidCoreErrorKind kind, string message, Exception inner)
        : base(message, inner)
    {
        Kind = kind;
        Code = kind.ToString();
        Operation = string.Empty;
        NativeMessage = string.Empty;
    }

    /// <summary>Reads a whole file, reporting a missing or unreadable file as <see cref="SolidCoreErrorKind.Io"/>
    /// (as the kernel's own read failures are), with the file system's exception inside.</summary>
    internal static T ReadFile<T>(string path, string operation, Func<string, T> read)
    {
        try
        {
            return read(path);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            throw new SolidCoreException(SolidCoreErrorKind.Io, $"{operation}: cannot read '{path}': {e.Message}", e);
        }
    }

    /// <summary>Category of the failure.</summary>
    public SolidCoreErrorKind Kind { get; }

    /// <summary>The kernel's error code (<c>sc_last_error_code</c>), for example <c>EmptyResult</c>.</summary>
    public string Code { get; }

    /// <summary>The ABI status: 1 the kernel refused or failed, 2 a caught panic, 0 for a managed-side error.</summary>
    public int Status { get; }

    /// <summary>The managed operation that failed, for example <c>Intersect</c>.</summary>
    public string Operation { get; }

    /// <summary>The kernel's message (<c>sc_last_error_message</c>), or empty.</summary>
    public string NativeMessage { get; }

    private static string Format(string operation, string nativeMessage) =>
        string.IsNullOrEmpty(nativeMessage) ? $"{operation} failed." : $"{operation} failed: {nativeMessage}";

    /// <summary>The single place kernel codes become kinds.</summary>
    internal static SolidCoreErrorKind Map(string code) => code switch
    {
        "Argument" or "InvalidArgument" or "BadInput" => SolidCoreErrorKind.InvalidArgument,
        "EmptyResult" => SolidCoreErrorKind.EmptyResult,
        "NoStop" => SolidCoreErrorKind.NoStop,
        "StepParse" or "StepExport" or "BrepImport" or "BrepExport" or "OcctBrep" or "ForeignKernel" or "Io" => SolidCoreErrorKind.Io,
        "MeshFailed" => SolidCoreErrorKind.MeshFailed,
        "UnknownThread" => SolidCoreErrorKind.UnknownThread,
        "Panic" => SolidCoreErrorKind.Panic,
        "" => SolidCoreErrorKind.Unknown,
        _ => SolidCoreErrorKind.KernelFailure,
    };
}
