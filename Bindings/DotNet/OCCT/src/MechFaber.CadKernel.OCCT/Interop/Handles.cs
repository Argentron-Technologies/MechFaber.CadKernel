using System.Runtime.InteropServices;

namespace MechFaber.CadKernel.OCCT.Interop;

/// <summary>
/// Owns one native <c>occt_shape_t</c>. A SafeHandle rather than a raw pointer so that
/// a dropped <see cref="Shape"/> still releases native memory via the finalizer queue,
/// and so a handle cannot be freed while a P/Invoke is in flight on another thread.
/// </summary>
internal sealed class ShapeHandle : SafeHandle
{
    // Must be as visible as the type itself (CA1419) so source-generated marshalling
    // could construct one for an out/return SafeHandle parameter.
    internal ShapeHandle()
        : base(nint.Zero, ownsHandle: true)
    {
    }

    public override bool IsInvalid => handle == nint.Zero;

    /// <summary>Adopts a pointer returned by the shim.</summary>
    /// <param name="pointer">The native handle to take ownership of.</param>
    internal static ShapeHandle Adopt(nint pointer)
    {
        var wrapper = new ShapeHandle();
        wrapper.SetHandle(pointer);
        return wrapper;
    }

    protected override bool ReleaseHandle()
    {
        NativeMethods.ShapeDestroy(handle);
        return true;
    }
}

/// <summary>Owns one native <c>occt_mesh_t</c>.</summary>
internal sealed class MeshHandle : SafeHandle
{
    internal MeshHandle()
        : base(nint.Zero, ownsHandle: true)
    {
    }

    public override bool IsInvalid => handle == nint.Zero;

    /// <summary>Adopts a pointer returned by the shim.</summary>
    /// <param name="pointer">The native handle to take ownership of.</param>
    internal static MeshHandle Adopt(nint pointer)
    {
        var wrapper = new MeshHandle();
        wrapper.SetHandle(pointer);
        return wrapper;
    }

    protected override bool ReleaseHandle()
    {
        NativeMethods.MeshDestroy(handle);
        return true;
    }
}

/// <summary>
/// Owns one native <c>occt_scene_s</c>, and with it every part's BVH. This is the one
/// handle in the binding that owns a substantial amount of native memory — a triangle set
/// per part — so dropping a <see cref="Scene"/> without disposing it costs real bytes
/// until the finalizer runs.
/// </summary>
internal sealed class SceneHandle : SafeHandle
{
    internal SceneHandle()
        : base(nint.Zero, ownsHandle: true)
    {
    }

    public override bool IsInvalid => handle == nint.Zero;

    /// <summary>Adopts a pointer returned by the shim.</summary>
    /// <param name="pointer">The native handle to take ownership of.</param>
    internal static SceneHandle Adopt(nint pointer)
    {
        var wrapper = new SceneHandle();
        wrapper.SetHandle(pointer);
        return wrapper;
    }

    protected override bool ReleaseHandle()
    {
        NativeMethods.SceneDestroy(handle);
        return true;
    }
}

/// <summary>
/// Owns one native <c>occt_gltf_scene_s</c> — every imported part's vertex, normal and
/// index arrays. The managed <see cref="GltfPart"/> arrays are copies, so this can be
/// released as soon as the read finishes; <see cref="GltfImporter.Read"/> does exactly
/// that and never hands the handle out.
/// </summary>
internal sealed class GltfSceneHandle : SafeHandle
{
    internal GltfSceneHandle()
        : base(nint.Zero, ownsHandle: true)
    {
    }

    public override bool IsInvalid => handle == nint.Zero;

    /// <summary>Adopts a pointer returned by the shim.</summary>
    /// <param name="pointer">The native handle to take ownership of.</param>
    internal static GltfSceneHandle Adopt(nint pointer)
    {
        var wrapper = new GltfSceneHandle();
        wrapper.SetHandle(pointer);
        return wrapper;
    }

    protected override bool ReleaseHandle()
    {
        NativeMethods.GltfSceneDestroy(handle);
        return true;
    }
}

/// <summary>
/// Scoped ref-count on a SafeHandle. The native pointer crosses the ABI as a raw
/// <see cref="nint"/>, so this ref-count is what stops a concurrent Dispose from
/// freeing memory mid-call.
/// </summary>
internal ref struct HandleLease
{
    private readonly SafeHandle _handle;
    private bool _acquired;

    internal HandleLease(SafeHandle handle)
    {
        ArgumentNullException.ThrowIfNull(handle);

        _handle = handle;

        // DangerousAddRef needs a writable local; a readonly field cannot be passed
        // by ref, which is why this struct is not `readonly`.
        bool acquired = false;
        handle.DangerousAddRef(ref acquired);
        _acquired = acquired;

        ObjectDisposedException.ThrowIf(!acquired, handle.GetType());
    }

    /// <summary>The borrowed native pointer. Valid for the lifetime of this lease.</summary>
    internal nint Pointer => _handle.DangerousGetHandle();

    internal void Dispose()
    {
        if (_acquired)
        {
            _acquired = false;
            _handle.DangerousRelease();
        }
    }
}
