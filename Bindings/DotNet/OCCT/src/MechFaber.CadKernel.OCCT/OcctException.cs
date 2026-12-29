using MechFaber.CadKernel.OCCT.Interop;

namespace MechFaber.CadKernel.OCCT;

/// <summary>Why an OCCT operation failed.</summary>
public enum OcctErrorKind
{
    /// <summary>An argument was null, out of range, or otherwise unusable.</summary>
    InvalidArgument,

    /// <summary>The operation needed real geometry but the shape was null.</summary>
    NullShape,

    /// <summary>OCCT raised a <c>Standard_Failure</c> internally.</summary>
    KernelFailure,

    /// <summary>A file could not be read, written, or parsed.</summary>
    Io,

    /// <summary>The algorithm ran to completion but could not produce a result.</summary>
    NotDone,

    /// <summary>Allocation failed in native code.</summary>
    OutOfMemory,

    /// <summary>An unrecognised native failure.</summary>
    Unknown,
}

/// <summary>
/// Thrown when a native OCCT operation fails. <see cref="Exception.Message"/> combines
/// the managed operation name with the kernel's own diagnostic, which is usually the
/// more informative half.
/// </summary>
public sealed class OcctException : Exception
{
    internal OcctException(OcctStatus status, string operation, string nativeMessage)
        : base(Format(operation, nativeMessage))
    {
        Kind = Map(status);
        Operation = operation;
        NativeMessage = nativeMessage;
    }

    /// <summary>Creates an exception with an explicit kind and message.</summary>
    /// <param name="kind">Category of the failure.</param>
    /// <param name="message">Human-readable description.</param>
    public OcctException(OcctErrorKind kind, string message)
        : base(message)
    {
        Kind = kind;
        Operation = string.Empty;
        NativeMessage = string.Empty;
    }

    /// <summary>Category of the failure.</summary>
    public OcctErrorKind Kind { get; }

    /// <summary>The managed operation that failed, for example <c>Shape.Union</c>.</summary>
    public string Operation { get; }

    /// <summary>The raw diagnostic from OCCT, or empty if it did not supply one.</summary>
    public string NativeMessage { get; }

    private static string Format(string operation, string nativeMessage) =>
        string.IsNullOrEmpty(nativeMessage)
            ? $"{operation} failed."
            : $"{operation} failed: {nativeMessage}";

    private static OcctErrorKind Map(OcctStatus status) => status switch
    {
        OcctStatus.InvalidArgument => OcctErrorKind.InvalidArgument,
        OcctStatus.NullShape => OcctErrorKind.NullShape,
        OcctStatus.Failure => OcctErrorKind.KernelFailure,
        OcctStatus.Io => OcctErrorKind.Io,
        OcctStatus.NotDone => OcctErrorKind.NotDone,
        OcctStatus.OutOfMemory => OcctErrorKind.OutOfMemory,
        _ => OcctErrorKind.Unknown,
    };
}
