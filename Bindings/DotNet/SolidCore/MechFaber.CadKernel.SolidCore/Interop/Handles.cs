using System.Runtime.InteropServices;

namespace MechFaber.CadKernel.SolidCore.Interop;

/// <summary>
/// Owns one native <c>ScBody*</c>. A SafeHandle so a dropped <see cref="Shape"/> still frees
/// native memory through the finalizer, and so a handle cannot be freed while a call that
/// borrowed it is in flight on another thread (the borrow holds a ref-count).
/// </summary>
internal sealed class ShapeHandle : SafeHandle
{
    internal ShapeHandle()
        : base(nint.Zero, ownsHandle: true)
    {
    }

    public override bool IsInvalid => handle == nint.Zero;

    /// <summary>Adopts a pointer the library returned.</summary>
    /// <param name="pointer">The native handle to take ownership of.</param>
    internal static ShapeHandle Adopt(nint pointer)
    {
        var wrapper = new ShapeHandle();
        wrapper.SetHandle(pointer);
        return wrapper;
    }

    protected override bool ReleaseHandle()
    {
        NativeMethods.BodyFree(handle);
        return true;
    }
}

/// <summary>
/// Owns one native <c>ScGltfScene*</c> (<c>sc_gltf_scene_free</c>). The managed
/// <see cref="GltfPart"/> arrays are copies, so <see cref="GltfImporter"/> frees it as soon as
/// the read finishes and never hands it out.
/// </summary>
internal sealed class GltfSceneHandle : SafeHandle
{
    internal GltfSceneHandle()
        : base(nint.Zero, ownsHandle: true)
    {
    }

    public override bool IsInvalid => handle == nint.Zero;

    /// <summary>Adopts a pointer the library returned.</summary>
    /// <param name="pointer">The native scene to take ownership of.</param>
    internal static GltfSceneHandle Adopt(nint pointer)
    {
        var wrapper = new GltfSceneHandle();
        wrapper.SetHandle(pointer);
        return wrapper;
    }

    protected override bool ReleaseHandle()
    {
        NativeMethods.GltfSceneFree(handle);
        return true;
    }
}

/// <summary>
/// Scoped ref-count on a SafeHandle. The native pointer crosses the ABI as a raw
/// <see cref="nint"/>; this ref-count stops a concurrent Dispose from freeing it mid-call.
/// </summary>
internal ref struct HandleLease
{
    private readonly SafeHandle _handle;
    private bool _acquired;

    internal HandleLease(SafeHandle handle)
    {
        _handle = handle;
        bool acquired = false;
        handle.DangerousAddRef(ref acquired);
        _acquired = acquired;
        ObjectDisposedException.ThrowIf(!acquired, handle.GetType());
    }

    /// <summary>The borrowed native pointer, valid for the lease's lifetime.</summary>
    internal readonly nint Pointer => _handle.DangerousGetHandle();

    internal void Dispose()
    {
        if (_acquired)
        {
            _acquired = false;
            _handle.DangerousRelease();
        }
    }
}

/// <summary>
/// Leases on several shapes at once, for the calls that take an array of bodies (a ref struct
/// cannot sit in a collection). <see cref="Pointers"/> holds the borrowed pointers in order.
/// </summary>
internal sealed class LeaseSet : IDisposable
{
    private readonly List<SafeHandle> _held = [];

    internal LeaseSet(IEnumerable<Shape> shapes, string name)
    {
        ArgumentNullException.ThrowIfNull(shapes, name);
        var pointers = new List<nint>();
        try
        {
            int i = 0;
            foreach (Shape? shape in shapes)
            {
                if (shape is null)
                {
                    throw new ArgumentException($"Shape at index {i} is null.", name);
                }

                SafeHandle handle = shape.AcquireHandle();
                bool taken = false;
                handle.DangerousAddRef(ref taken);
                ObjectDisposedException.ThrowIf(!taken, typeof(Shape));
                _held.Add(handle);
                pointers.Add(handle.DangerousGetHandle());
                i++;
            }
        }
        catch
        {
            Dispose();
            throw;
        }

        Pointers = [.. pointers];
    }

    internal nint[] Pointers { get; } = [];

    public void Dispose()
    {
        for (int i = _held.Count - 1; i >= 0; i--)
        {
            _held[i].DangerousRelease();
        }

        _held.Clear();
    }
}
