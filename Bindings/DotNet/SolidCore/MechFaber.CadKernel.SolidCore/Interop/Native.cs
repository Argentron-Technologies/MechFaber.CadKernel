using System.Runtime.InteropServices;
using System.Text;

namespace MechFaber.CadKernel.SolidCore.Interop;

/// <summary>
/// Status checking and ownership transfer of native buffers. Every status the ABI returns goes
/// through <see cref="Check"/>, the one place errors are read and mapped.
/// </summary>
internal static unsafe class Native
{
    /// <summary>
    /// Throws <see cref="SolidCoreException"/> for a nonzero status. The last error is
    /// per thread and valid until the next call on this thread, so it is read here, at once.
    /// </summary>
    internal static void Check(int status, string operation)
    {
        if (status == 0)
        {
            return;
        }

        string code = Utf8(NativeMethods.LastErrorCode());
        string message = Utf8(NativeMethods.LastErrorMessage());
        throw new SolidCoreException(status, code, operation, message);
    }

    /// <summary>Reads a borrowed NUL-terminated UTF-8 string (not freed).</summary>
    internal static string Utf8(byte* s) =>
        s is null ? string.Empty : Marshal.PtrToStringUTF8((nint)s) ?? string.Empty;

    /// <summary>Reads and frees a string the library returned (<c>sc_string_free</c>).</summary>
    internal static string? TakeString(byte* s)
    {
        if (s is null)
        {
            return null;
        }

        try
        {
            return Marshal.PtrToStringUTF8((nint)s);
        }
        finally
        {
            NativeMethods.StringFree(s);
        }
    }

    /// <summary>Copies and frees an <see cref="ScDoubles"/>.</summary>
    internal static double[] Take(ScDoubles d)
    {
        try
        {
            return d.Ptr is null ? [] : new ReadOnlySpan<double>(d.Ptr, checked((int)d.Len)).ToArray();
        }
        finally
        {
            NativeMethods.DoublesFree(d);
        }
    }

    /// <summary>Copies and frees an <see cref="ScUInts"/> as signed indices.</summary>
    internal static int[] Take(ScUInts d)
    {
        try
        {
            if (d.Ptr is null)
            {
                return [];
            }

            var result = new int[checked((int)d.Len)];
            new ReadOnlySpan<uint>(d.Ptr, result.Length).CopyTo(MemoryMarshal.Cast<int, uint>(result.AsSpan()));
            return result;
        }
        finally
        {
            NativeMethods.UIntsFree(d);
        }
    }

    /// <summary>Copies and frees an <see cref="ScBytes"/>.</summary>
    internal static byte[] Take(ScBytes d)
    {
        try
        {
            return d.Ptr is null ? [] : new ReadOnlySpan<byte>(d.Ptr, checked((int)d.Len)).ToArray();
        }
        finally
        {
            NativeMethods.BytesFree(d);
        }
    }

    /// <summary>A NUL-terminated UTF-8 copy of <paramref name="s"/>, for pinning.</summary>
    internal static byte[] ToUtf8(string s)
    {
        int n = Encoding.UTF8.GetByteCount(s);
        var bytes = new byte[n + 1];
        Encoding.UTF8.GetBytes(s, bytes);
        return bytes;
    }

    /// <summary>Indices as the ABI's u32, refusing negatives.</summary>
    internal static uint[] Indices(IEnumerable<int> indices, string name)
    {
        ArgumentNullException.ThrowIfNull(indices, name);
        var list = new List<uint>();
        foreach (int i in indices)
        {
            ArgumentOutOfRangeException.ThrowIfNegative(i, name);
            list.Add((uint)i);
        }

        return [.. list];
    }

    internal static byte Bool(bool b) => b ? (byte)1 : (byte)0;
}
