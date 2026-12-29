using System.Runtime.InteropServices;
using System.Text;

namespace MechFaber.CadKernel.SolidCore.Interop;

/// <summary>
/// Named, optionally coloured bodies laid out for the exporters' <c>(items, names, rgba, n)</c>
/// arguments: borrowed body pointers, UTF-8 names (null for a null or empty name) and sRGB+alpha
/// colours (null when no body has one; a negative red leaves one body uncoloured). Everything is
/// in native memory, valid until disposed.
/// </summary>
internal sealed unsafe class NamedBatch : IDisposable
{
    private readonly LeaseSet _leases;
    private readonly byte*[] _nameBuffers;
    private nint* _items;
    private byte** _names;
    private double* _rgba;

    internal NamedBatch(IReadOnlyList<NamedShape> shapes, string parameterName)
    {
        ArgumentNullException.ThrowIfNull(shapes, parameterName);
        if (shapes.Count == 0)
        {
            throw new ArgumentException("At least one shape is required.", parameterName);
        }

        Count = shapes.Count;
        _leases = new LeaseSet(shapes.Select(s => s.Shape), parameterName);
        _nameBuffers = new byte*[Count];
        try
        {
            _items = (nint*)NativeMemory.Alloc((nuint)Count, (nuint)sizeof(nint));
            _names = (byte**)NativeMemory.AllocZeroed((nuint)Count, (nuint)sizeof(nint));
            for (int i = 0; i < Count; i++)
            {
                _items[i] = _leases.Pointers[i];
                _nameBuffers[i] = Utf8OrNull(shapes[i].Name);
                _names[i] = _nameBuffers[i];
            }

            if (shapes.Any(s => s.Colour.HasValue))
            {
                _rgba = (double*)NativeMemory.Alloc((nuint)(4 * Count), sizeof(double));
                for (int i = 0; i < Count; i++)
                {
                    ShapeColour c = shapes[i].Colour ?? new ShapeColour(-1, 0, 0, 0);
                    _rgba[4 * i] = c.R;
                    _rgba[(4 * i) + 1] = c.G;
                    _rgba[(4 * i) + 2] = c.B;
                    _rgba[(4 * i) + 3] = c.A;
                }
            }
        }
        catch
        {
            Dispose();
            throw;
        }
    }

    internal int Count { get; }

    internal nint* Items => _items;

    internal byte** Names => _names;

    internal double* Rgba => _rgba;

    /// <summary>A NUL-terminated UTF-8 copy in native memory, or null for a null or empty string.
    /// Free with <see cref="NativeMemory.Free"/>.</summary>
    internal static byte* Utf8OrNull(string? s)
    {
        if (string.IsNullOrEmpty(s))
        {
            return null;
        }

        int n = Encoding.UTF8.GetByteCount(s);
        byte* p = (byte*)NativeMemory.Alloc((nuint)(n + 1));
        Encoding.UTF8.GetBytes(s, new Span<byte>(p, n));
        p[n] = 0;
        return p;
    }

    public void Dispose()
    {
        foreach (byte* p in _nameBuffers)
        {
            NativeMemory.Free(p);
        }

        Array.Clear(_nameBuffers);
        NativeMemory.Free(_items);
        NativeMemory.Free(_names);
        NativeMemory.Free(_rgba);
        _items = null;
        _names = null;
        _rgba = null;
        _leases.Dispose();
    }
}
