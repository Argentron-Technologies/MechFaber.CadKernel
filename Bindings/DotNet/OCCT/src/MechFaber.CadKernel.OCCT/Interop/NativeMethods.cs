using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

// Runtime marshalling is off assembly-wide: every P/Invoke below is source-generated
// and passes blittable types only. This is what keeps the binding NativeAOT-clean and,
// crucially, makes it impossible to accidentally reintroduce platform-ANSI string
// conversion -- the root cause of the classic "Windows mangles non-ASCII paths" bug.
[assembly: DisableRuntimeMarshalling]

namespace MechFaber.CadKernel.OCCT.Interop;

/// <summary>Status codes returned by every shim entry point.</summary>
internal enum OcctStatus
{
    Ok = 0,
    InvalidArgument = 1,
    NullShape = 2,
    Failure = 3,
    Io = 4,
    NotDone = 5,
    OutOfMemory = 6,
    Unknown = 7,
}

internal enum BooleanOp
{
    Fuse = 0,
    Cut = 1,
    Common = 2,
    Section = 3,
}

/// <summary>Blittable mirror of <c>occt_bbox_stats</c>.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct BoundsStatistics
{
    public int FacesTotal;
    public int FacesEvaluated;
    public int FacesAnalytic;
    public int ThreadsUsed;
    public int StrategyUsed;
    public double PrefilterMs;
    public double ExactMs;
}

/// <summary>Blittable mirror of <c>occt_mesh_params</c>.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct NativeMeshParams
{
    public double LinearDeflection;
    public double AngularDeflection;
    public int Relative;
    public int Parallel;
}

/// <summary>Blittable mirror of <c>occt_sweep_params</c>.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct NativeSweepParams
{
    public Point3d Origin;
    public Point3d Axis;
    public double Start;
    public double End;
    public double Threshold;
    public double Tolerance;
    public double MaxStep;
    public double MinStep;
    public double ContactVolume;
    public int Motion;
    public int MaxSteps;
    public int StopAtFirstHit;
    public int RefineMinimum;
}

/// <summary>Blittable mirror of <c>occt_gltf_part_info</c>.</summary>
[StructLayout(LayoutKind.Sequential)]
internal unsafe struct NativeGltfPartInfo
{
    public int VertexCount;
    public int TriangleCount;
    public int HasNormals;
    public int HasColor;
    public fixed double Color[4];
}

/// <summary>Blittable mirror of <c>occt_draco_params</c>.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct NativeDracoParams
{
    public int Enabled;
    public int CompressionLevel;
    public int QuantizePositionBits;
    public int QuantizeNormalBits;
    public int QuantizeTexcoordBits;
    public int QuantizeColorBits;
    public int QuantizeGenericBits;
    public int UnifiedQuantization;
}

/// <summary>
/// One-to-one mapping of <c>shim/include/occt_shim.h</c>. Nothing here is public; the
/// idiomatic surface lives in <see cref="MechFaber.CadKernel.OCCT"/>.
/// </summary>
internal static unsafe partial class NativeMethods
{
    /// <summary>
    /// Base name only. The host expands this to <c>occt_shim.dll</c>,
    /// <c>libocct_shim.so</c> or <c>libocct_shim.dylib</c> and resolves it out of
    /// <c>runtimes/&lt;rid&gt;/native/</c>.
    /// </summary>
    internal const string Library = "occt_shim";

    // ---------------------------------------------------------------- core

    [LibraryImport(Library, EntryPoint = "occt_init")]
    internal static partial OcctStatus Init();

    [LibraryImport(Library, EntryPoint = "occt_is_warmed_up")]
    internal static partial int IsWarmedUp();

    [LibraryImport(Library, EntryPoint = "occt_set_message_level")]
    internal static partial OcctStatus SetMessageLevel(int level);

    [LibraryImport(Library, EntryPoint = "occt_version")]
    internal static partial void Version(out int major, out int minor, out int patch);

    [LibraryImport(Library, EntryPoint = "occt_version_string")]
    internal static partial byte* VersionString();

    [LibraryImport(Library, EntryPoint = "occt_last_error")]
    internal static partial byte* LastError();

    [LibraryImport(Library, EntryPoint = "occt_thread_cleanup")]
    internal static partial void ThreadCleanup();

    // -------------------------------------------------------------- shapes

    [LibraryImport(Library, EntryPoint = "occt_shape_destroy")]
    internal static partial void ShapeDestroy(nint shape);

    [LibraryImport(Library, EntryPoint = "occt_shape_clone")]
    internal static partial OcctStatus ShapeClone(nint shape, out nint result);

    [LibraryImport(Library, EntryPoint = "occt_shape_type_of")]
    internal static partial OcctStatus ShapeTypeOf(nint shape, out int type);

    [LibraryImport(Library, EntryPoint = "occt_shape_is_null")]
    internal static partial OcctStatus ShapeIsNull(nint shape, out int isNull);

    [LibraryImport(Library, EntryPoint = "occt_shape_is_same")]
    internal static partial OcctStatus ShapeIsSame(nint a, nint b, out int same);

    [LibraryImport(Library, EntryPoint = "occt_shape_bbox")]
    internal static partial OcctStatus ShapeBBox(nint shape, out BoundingBox box);

    [LibraryImport(Library, EntryPoint = "occt_shape_bbox_optimal_fast")]
    internal static partial OcctStatus ShapeBBoxOptimalFast(
        nint shape, int strategy, int maxThreads, out BoundingBox box, out BoundsStatistics stats);

    [LibraryImport(Library, EntryPoint = "occt_shape_volume_exact")]
    internal static partial OcctStatus ShapeVolumeExact(
        nint shape, int maxThreads, out MassProperties props, double* inertia6);

    [LibraryImport(Library, EntryPoint = "occt_shape_volume_adaptive")]
    internal static partial OcctStatus ShapeVolumeAdaptive(
        nint shape, double eps, out double volume, out double achieved);

    [LibraryImport(Library, EntryPoint = "occt_shape_mass_props")]
    internal static partial OcctStatus ShapeMassProps(nint shape, out MassProperties props);

    [LibraryImport(Library, EntryPoint = "occt_shape_count")]
    internal static partial OcctStatus ShapeCount(nint shape, int type, out int count);

    [LibraryImport(Library, EntryPoint = "occt_shape_sub_shapes")]
    internal static partial OcctStatus ShapeSubShapes(
        nint shape, int type, nint* results, int capacity, out int written);

    [LibraryImport(Library, EntryPoint = "occt_shape_translate")]
    internal static partial OcctStatus ShapeTranslate(nint shape, Point3d offset, out nint result);

    [LibraryImport(Library, EntryPoint = "occt_shape_rotate")]
    internal static partial OcctStatus ShapeRotate(
        nint shape, Point3d origin, Point3d direction, double angle, out nint result);

    // ---------------------------------------------------------- primitives

    [LibraryImport(Library, EntryPoint = "occt_make_box")]
    internal static partial OcctStatus MakeBox(
        Point3d corner, double dx, double dy, double dz, out nint result);

    [LibraryImport(Library, EntryPoint = "occt_make_cylinder")]
    internal static partial OcctStatus MakeCylinder(double radius, double height, out nint result);

    [LibraryImport(Library, EntryPoint = "occt_make_sphere")]
    internal static partial OcctStatus MakeSphere(double radius, out nint result);

    [LibraryImport(Library, EntryPoint = "occt_make_cone")]
    internal static partial OcctStatus MakeCone(
        double radius1, double radius2, double height, out nint result);

    [LibraryImport(Library, EntryPoint = "occt_make_torus")]
    internal static partial OcctStatus MakeTorus(
        double majorRadius, double minorRadius, out nint result);

    [LibraryImport(Library, EntryPoint = "occt_boolean")]
    internal static partial OcctStatus Boolean(int op, nint a, nint b, out nint result);

    [LibraryImport(Library, EntryPoint = "occt_fillet_all")]
    internal static partial OcctStatus FilletAll(nint shape, double radius, out nint result);

    [LibraryImport(Library, EntryPoint = "occt_make_nurbs")]
    internal static partial OcctStatus MakeNurbs(nint shape, out nint result);

    [LibraryImport(Library, EntryPoint = "occt_make_revolution")]
    internal static partial OcctStatus MakeRevolution(
        nint profile, Point3d origin, Point3d axis, double radians, out nint result);

    [LibraryImport(Library, EntryPoint = "occt_make_compound")]
    internal static partial OcctStatus MakeCompound(nint* shapes, int count, out nint result);

    [LibraryImport(Library, EntryPoint = "occt_make_slab")]
    internal static partial OcctStatus MakeSlab(
        Point3d point, Point3d axis, double span, double thickness, out nint result);

    // ------------------------------------------------------------- meshing

    [LibraryImport(Library, EntryPoint = "occt_mesh_create")]
    internal static partial OcctStatus MeshCreate(
        nint shape, in NativeMeshParams parameters, out nint result);

    [LibraryImport(Library, EntryPoint = "occt_mesh_destroy")]
    internal static partial void MeshDestroy(nint mesh);

    [LibraryImport(Library, EntryPoint = "occt_mesh_counts")]
    internal static partial OcctStatus MeshCounts(
        nint mesh, out int vertexCount, out int triangleCount);

    [LibraryImport(Library, EntryPoint = "occt_mesh_vertices")]
    internal static partial OcctStatus MeshVertices(nint mesh, out double* pointer);

    [LibraryImport(Library, EntryPoint = "occt_mesh_normals")]
    internal static partial OcctStatus MeshNormals(nint mesh, out double* pointer);

    [LibraryImport(Library, EntryPoint = "occt_mesh_indices")]
    internal static partial OcctStatus MeshIndices(nint mesh, out int* pointer);

    [LibraryImport(Library, EntryPoint = "occt_mesh_face_ranges")]
    internal static partial OcctStatus MeshFaceRanges(
        nint mesh, MeshFaceRange* ranges, int capacity, out int written);

    [LibraryImport(Library, EntryPoint = "occt_shape_mesh")]
    internal static partial OcctStatus ShapeMesh(
        nint shape, in NativeMeshParams parameters, int force, out MeshSummary summary);

    [LibraryImport(Library, EntryPoint = "occt_shape_mesh_summary")]
    internal static partial OcctStatus ShapeMeshSummary(nint shape, out MeshSummary summary);

    // ---------------------------------------------------------- exact rays

    [LibraryImport(Library, EntryPoint = "occt_shape_intersect_rays")]
    internal static partial OcctStatus ShapeIntersectRays(
        nint shape,
        Point3d* origins,
        Point3d* directions,
        int count,
        double minDistance,
        double maxDistance,
        RayHit* hits);

    [LibraryImport(Library, EntryPoint = "occt_shape_visible_faces")]
    internal static partial OcctStatus ShapeVisibleFaces(
        nint shape,
        Point3d direction,
        int samples,
        int maxThreads,
        FaceVisibility* faces,
        int capacity,
        out int written);

    // ----------------------------------------------------------- metrology

    [LibraryImport(Library, EntryPoint = "occt_measure")]
    internal static partial OcctStatus Measure(
        nint shape, int optimalBounds, out Measurement result);

    [LibraryImport(Library, EntryPoint = "occt_shape_bbox_optimal")]
    internal static partial OcctStatus ShapeBBoxOptimal(
        nint shape, int useTriangulation, out BoundingBox box);

    [LibraryImport(Library, EntryPoint = "occt_shape_linear_props")]
    internal static partial OcctStatus ShapeLinearProps(nint shape, out MassProperties props);

    [LibraryImport(Library, EntryPoint = "occt_shape_surface_area")]
    internal static partial OcctStatus ShapeSurfaceArea(nint shape, out double area);

    [LibraryImport(Library, EntryPoint = "occt_distance")]
    internal static partial OcctStatus Distance(
        nint a, nint b, out double distance, out Point3d pointOnA, out Point3d pointOnB);

    [LibraryImport(Library, EntryPoint = "occt_shape_is_valid")]
    internal static partial OcctStatus ShapeIsValid(nint shape, out int isValid);

    [LibraryImport(Library, EntryPoint = "occt_topology_defects")]
    internal static partial OcctStatus TopologyDefects(
        nint shape,
        TopologyDefect* defects,
        int capacity,
        out int written,
        out int open,
        out int nonManifold);

    [LibraryImport(Library, EntryPoint = "occt_section_plane")]
    internal static partial OcctStatus SectionPlane(
        nint shape, Point3d origin, Point3d normal, out nint result);

    [LibraryImport(Library, EntryPoint = "occt_section_props")]
    internal static partial OcctStatus SectionProps(
        nint shape, Point3d point, Point3d axis, out SectionProperties result);

    [LibraryImport(Library, EntryPoint = "occt_weakest_section")]
    internal static partial OcctStatus WeakestSection(
        nint shape, Point3d axis, int samples, out SectionProperties result, out double position);

    [LibraryImport(Library, EntryPoint = "occt_section_props_mesh")]
    internal static partial OcctStatus SectionPropsMesh(
        nint shape, Point3d point, Point3d axis, out SectionProperties result);

    [LibraryImport(Library, EntryPoint = "occt_weakest_section_mesh")]
    internal static partial OcctStatus WeakestSectionMesh(
        nint shape, Point3d axis, int samples, out SectionProperties result, out double position);

    // --------------------------------------------------------------- scenes

    [LibraryImport(Library, EntryPoint = "occt_scene_create")]
    internal static partial OcctStatus SceneCreate(out nint scene);

    [LibraryImport(Library, EntryPoint = "occt_scene_destroy")]
    internal static partial void SceneDestroy(nint scene);

    [LibraryImport(Library, EntryPoint = "occt_scene_add")]
    internal static partial OcctStatus SceneAdd(
        nint scene, nint shape, NativeMeshParams* parameters, double padding, out int index);

    [LibraryImport(Library, EntryPoint = "occt_scene_count")]
    internal static partial OcctStatus SceneCount(nint scene, out int count);

    [LibraryImport(Library, EntryPoint = "occt_scene_part_info")]
    internal static partial OcctStatus ScenePartInfo(nint scene, int index, out ScenePart part);

    [LibraryImport(Library, EntryPoint = "occt_scene_overlaps")]
    internal static partial OcctStatus SceneOverlaps(
        nint scene,
        double tolerance,
        Interference* results,
        int capacity,
        out int written,
        SceneStatistics* stats);

    [LibraryImport(Library, EntryPoint = "occt_scene_clearances")]
    internal static partial OcctStatus SceneClearances(
        nint scene,
        double maxDistance,
        Clearance* results,
        int capacity,
        out int written,
        SceneStatistics* stats);

    [LibraryImport(Library, EntryPoint = "occt_scene_set_placement")]
    internal static partial OcctStatus SceneSetPlacement(
        nint scene, int part, Point3d origin, Point3d axis, double radians, Point3d translation);

    [LibraryImport(Library, EntryPoint = "occt_scene_reset_placement")]
    internal static partial OcctStatus SceneResetPlacement(nint scene, int part);

    [LibraryImport(Library, EntryPoint = "occt_scene_refit")]
    internal static partial OcctStatus SceneRefit(nint scene, out int rebuilt);

    [LibraryImport(Library, EntryPoint = "occt_scene_overlap_volume")]
    internal static partial OcctStatus SceneOverlapVolume(
        nint scene, int first, int second, int resolution, out OverlapVolume result);

    [LibraryImport(Library, EntryPoint = "occt_scene_distance")]
    internal static partial OcctStatus SceneDistance(
        nint scene,
        int first,
        int second,
        double maxDistance,
        out double distance,
        out Point3d onFirst,
        out Point3d onSecond);

    [LibraryImport(Library, EntryPoint = "occt_scene_clearances_between")]
    internal static partial OcctStatus SceneClearancesBetween(
        nint scene,
        int* moving,
        int movingCount,
        int* stationary,
        int stationaryCount,
        double maxDistance,
        Clearance* results,
        int capacity,
        out int written,
        SceneStatistics* stats);

    [LibraryImport(Library, EntryPoint = "occt_scene_sweep")]
    internal static partial OcctStatus SceneSweep(
        nint scene,
        int* moving,
        int movingCount,
        int* stationary,
        int stationaryCount,
        in NativeSweepParams parameters,
        out SweepResult result);

    [LibraryImport(Library, EntryPoint = "occt_scene_cast")]
    internal static partial OcctStatus SceneCast(
        nint scene,
        int* moving,
        int movingCount,
        int* stationary,
        int stationaryCount,
        Point3d direction,
        double maxTravel,
        out CastResult result);

    // ----------------------------------------------------- bores and edges

    [LibraryImport(Library, EntryPoint = "occt_bores")]
    internal static partial OcctStatus Bores(
        nint shape,
        double minDiameter,
        double maxDiameter,
        int faceBudget,
        Bore* bores,
        int capacity,
        out int written,
        out int facesScanned);

    [LibraryImport(Library, EntryPoint = "occt_edge_map")]
    internal static partial OcctStatus EdgeMap(
        nint shape, EdgeInfo* edges, int capacity, out int written);

    // ------------------------------------------------------------ face map

    [LibraryImport(Library, EntryPoint = "occt_face_count")]
    internal static partial OcctStatus FaceCount(nint shape, out int count);

    [LibraryImport(Library, EntryPoint = "occt_face_edge_map")]
    internal static partial OcctStatus FaceEdgeMap(
        nint shape,
        EdgeInfo* edges,
        int edgeCapacity,
        out int edgesTotal,
        FaceEdgeRange* ranges,
        int rangeCapacity,
        out int rangesTotal);

    [LibraryImport(Library, EntryPoint = "occt_face_map")]
    internal static partial OcctStatus FaceMap(
        nint shape, FaceInfo* faces, int capacity, out int written);

    // ------------------------------------------------------------ exchange
    // StringMarshalling.Utf8 is the whole point: the generator emits an explicit
    // UTF-8 transcode, so non-ASCII paths work identically on Windows, Linux and
    // macOS. The platform-ANSI path is no longer reachable.

    [LibraryImport(Library, EntryPoint = "occt_step_read", StringMarshalling = StringMarshalling.Utf8)]
    internal static partial OcctStatus StepRead(string path, out nint result);

    [LibraryImport(Library, EntryPoint = "occt_step_write", StringMarshalling = StringMarshalling.Utf8)]
    internal static partial OcctStatus StepWrite(nint shape, string path);

    [LibraryImport(Library, EntryPoint = "occt_iges_read", StringMarshalling = StringMarshalling.Utf8)]
    internal static partial OcctStatus IgesRead(string path, out nint result);

    [LibraryImport(Library, EntryPoint = "occt_stl_write", StringMarshalling = StringMarshalling.Utf8)]
    internal static partial OcctStatus StlWrite(nint shape, string path, int ascii);

    [LibraryImport(Library, EntryPoint = "occt_brep_read", StringMarshalling = StringMarshalling.Utf8)]
    internal static partial OcctStatus BrepRead(string path, out nint result);

    [LibraryImport(Library, EntryPoint = "occt_brep_write", StringMarshalling = StringMarshalling.Utf8)]
    internal static partial OcctStatus BrepWrite(nint shape, string path);

    [LibraryImport(Library, EntryPoint = "occt_binbrep_read", StringMarshalling = StringMarshalling.Utf8)]
    internal static partial OcctStatus BinBrepRead(string path, out nint result);

    [LibraryImport(Library, EntryPoint = "occt_binbrep_write", StringMarshalling = StringMarshalling.Utf8)]
    internal static partial OcctStatus BinBrepWrite(nint shape, string path, int withTriangles);

    // Names are marshalled by hand rather than via StringMarshalling, because the
    // source generator has no marshaller for an array of UTF-8 strings.
    [LibraryImport(Library, EntryPoint = "occt_glb_write")]
    internal static partial OcctStatus GlbWrite(
        nint* shapes,
        byte** names,
        double* rgba,
        int count,
        byte* path,
        int binary,
        in NativeMeshParams parameters,
        NativeDracoParams* draco);

    [LibraryImport(Library, EntryPoint = "occt_has_draco")]
    internal static partial int HasDraco();

    [LibraryImport(Library, EntryPoint = "occt_gltf_read", StringMarshalling = StringMarshalling.Utf8)]
    internal static partial OcctStatus GltfRead(string path, out nint scene);

    [LibraryImport(Library, EntryPoint = "occt_gltf_scene_destroy")]
    internal static partial void GltfSceneDestroy(nint scene);

    [LibraryImport(Library, EntryPoint = "occt_gltf_scene_count")]
    internal static partial OcctStatus GltfSceneCount(nint scene, out int count);

    [LibraryImport(Library, EntryPoint = "occt_gltf_part")]
    internal static partial OcctStatus GltfPart(nint scene, int index, out NativeGltfPartInfo info);

    [LibraryImport(Library, EntryPoint = "occt_gltf_part_positions")]
    internal static partial OcctStatus GltfPartPositions(nint scene, int index, out float* pointer);

    [LibraryImport(Library, EntryPoint = "occt_gltf_part_normals")]
    internal static partial OcctStatus GltfPartNormals(nint scene, int index, out float* pointer);

    [LibraryImport(Library, EntryPoint = "occt_gltf_part_indices")]
    internal static partial OcctStatus GltfPartIndices(nint scene, int index, out uint* pointer);

    [LibraryImport(Library, EntryPoint = "occt_gltf_part_name")]
    internal static partial OcctStatus GltfPartName(nint scene, int index, out byte* pointer);

    // ------------------------------------------------------------- helpers

    /// <summary>
    /// Reads the thread-local error message left by the last failing call.
    /// </summary>
    internal static string LastErrorMessage()
    {
        byte* raw = LastError();
        return raw is null ? string.Empty : (Utf8ToString(raw) ?? string.Empty);
    }

    internal static string VersionText()
    {
        byte* raw = VersionString();
        return raw is null ? "unknown" : (Utf8ToString(raw) ?? "unknown");
    }

    /// <summary>
    /// Borrowing conversion for shim-owned UTF-8 storage. Deliberately does not free:
    /// these pointers belong to static or thread-local native storage.
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static string? Utf8ToString(byte* pointer) => Marshal.PtrToStringUTF8((nint)pointer);

    /// <summary>Throws when <paramref name="status"/> is not <see cref="OcctStatus.Ok"/>.</summary>
    /// <param name="status">The status returned by the shim.</param>
    /// <param name="operation">Managed operation name, for the message.</param>
    internal static void ThrowIfFailed(OcctStatus status, string operation)
    {
        if (status != OcctStatus.Ok)
        {
            throw new OcctException(status, operation, LastErrorMessage());
        }
    }
}
