using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

// Runtime marshalling is off assembly-wide: every P/Invoke below is source-generated and passes
// blittable types only (pointers, integers, doubles, the Sc* structs). Strings cross as UTF-8
// byte pointers, never through platform-ANSI conversion, and Rust `bool` crosses as `byte`.
[assembly: DisableRuntimeMarshalling]

namespace MechFaber.CadKernel.SolidCore.Interop;

/// <summary><c>ScDoubles</c>: a caller-freed array of doubles (<c>sc_doubles_free</c>).</summary>
[StructLayout(LayoutKind.Sequential)]
internal unsafe struct ScDoubles
{
    public double* Ptr;
    public nuint Len;
}

/// <summary><c>ScUInts</c>: a caller-freed array of u32 (<c>sc_uints_free</c>).</summary>
[StructLayout(LayoutKind.Sequential)]
internal unsafe struct ScUInts
{
    public uint* Ptr;
    public nuint Len;
}

/// <summary><c>ScBytes</c>: a caller-freed byte buffer (<c>sc_bytes_free</c>).</summary>
[StructLayout(LayoutKind.Sequential)]
internal unsafe struct ScBytes
{
    public byte* Ptr;
    public nuint Len;
}

/// <summary><c>ScBodyList</c>: a caller-freed list of body handles (<c>sc_body_list_free</c>
/// frees the list; each body is freed on its own).</summary>
[StructLayout(LayoutKind.Sequential)]
internal unsafe struct ScBodyList
{
    public nint* Ptr;
    public nuint Len;
}

/// <summary><c>ScCurve { int kind; const double* data; size_t len; }</c>.</summary>
[StructLayout(LayoutKind.Sequential)]
internal unsafe struct ScCurve
{
    public int Kind;
    public double* Data;
    public nuint Len;
}

/// <summary>
/// One-to-one mapping of <c>Bindings/DotNet/SolidCore/native</c> (lib.rs conventions, api.rs exports). The
/// only file with P/Invoke declarations; nothing here is public. Every function returning
/// <see cref="int"/> returns a status: 0 success, 1 the kernel refused, 2 a caught panic; see
/// <see cref="Native.Check"/>. Bodies are <c>ScBody*</c> as <see cref="nint"/>.
/// </summary>
internal static unsafe partial class NativeMethods
{
    /// <summary>Base name; the host expands it to <c>solidcore_native.dll</c>,
    /// <c>libsolidcore_native.so</c> or <c>libsolidcore_native.dylib</c>.</summary>
    internal const string Library = "solidcore_native";

    // ------------------------------------------------------------------ errors, buffers

    [LibraryImport(Library, EntryPoint = "sc_last_error_code")]
    internal static partial byte* LastErrorCode();

    [LibraryImport(Library, EntryPoint = "sc_last_error_message")]
    internal static partial byte* LastErrorMessage();

    [LibraryImport(Library, EntryPoint = "sc_abi_version")]
    internal static partial uint AbiVersion();

    /// <summary>A static UTF-8 string; never freed. Not a status.</summary>
    [LibraryImport(Library, EntryPoint = "sc_version")]
    internal static partial byte* Version();

    [LibraryImport(Library, EntryPoint = "sc_body_free")]
    internal static partial void BodyFree(nint body);

    [LibraryImport(Library, EntryPoint = "sc_string_free")]
    internal static partial void StringFree(byte* s);

    [LibraryImport(Library, EntryPoint = "sc_doubles_free")]
    internal static partial void DoublesFree(ScDoubles d);

    [LibraryImport(Library, EntryPoint = "sc_uints_free")]
    internal static partial void UIntsFree(ScUInts d);

    [LibraryImport(Library, EntryPoint = "sc_bytes_free")]
    internal static partial void BytesFree(ScBytes d);

    [LibraryImport(Library, EntryPoint = "sc_body_list_free")]
    internal static partial void BodyListFree(ScBodyList d);

    // ------------------------------------------------------------------ primitives

    [LibraryImport(Library, EntryPoint = "sc_box")]
    internal static partial int Box(double* corner, double* size, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_cylinder")]
    internal static partial int Cylinder(double* @base, double r, double h, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_cone")]
    internal static partial int Cone(double* @base, double r1, double r2, double h, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_sphere")]
    internal static partial int Sphere(double* center, double r, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_torus")]
    internal static partial int Torus(double* center, double major, double minor, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_wedge")]
    internal static partial int Wedge(double* corner, double* dims, double* topX, double* topZ, nint* result);

    // ------------------------------------------------------------------ from curves

    [LibraryImport(Library, EntryPoint = "sc_planar_face")]
    internal static partial int PlanarFace(ScCurve* loops, nuint n, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_extrude")]
    internal static partial int Extrude(ScCurve* profile, nuint n, double* dir, double dist, double draft, byte cap, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_revolve")]
    internal static partial int Revolve(ScCurve* profile, nuint n, double* origin, double* axis, double angle, byte cap, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_revolve_body")]
    internal static partial int RevolveBody(nint b, double* origin, double* axis, double angle, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_sweep")]
    internal static partial int Sweep(ScCurve* profile, nuint n, ScCurve* path, nuint m, int frame, double* up, byte cap, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_loft")]
    internal static partial int Loft(ScCurve* all, uint* counts, nuint sections, uint degree, byte cap, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_ruled")]
    internal static partial int Ruled(ScCurve a, ScCurve b, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_fill")]
    internal static partial int Fill(ScCurve* boundary, nuint n, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_network")]
    internal static partial int Network(ScCurve* us, nuint nu, ScCurve* vs, nuint nv, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_grid_surface")]
    internal static partial int GridSurface(double* points, ulong rows, ulong cols, byte interpolate, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_spline_through")]
    internal static partial int SplineThrough(double* points, nuint n, uint degree, double* start, double* end, ScDoubles* result);

    [LibraryImport(Library, EntryPoint = "sc_offset_curve")]
    internal static partial int OffsetCurve(ScCurve c, double distance, byte left, double tolerance, ScDoubles* result, double* normal);

    [LibraryImport(Library, EntryPoint = "sc_screw")]
    internal static partial int Screw(double* section, nuint n, double* origin, double* axis, double* radial, double pitch, double turns, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_thread_section")]
    internal static partial int ThreadSection(byte* designation, byte @internal, double faceR, ScDoubles* result, double* pitch);

    // ------------------------------------------------------------------ booleans

    [LibraryImport(Library, EntryPoint = "sc_boolean")]
    internal static partial int Boolean(nint a, nint b, int op, byte proved, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_union_all")]
    internal static partial int UnionAll(nint* items, nuint n, nint* result);

    // ------------------------------------------------------------------ queries

    [LibraryImport(Library, EntryPoint = "sc_volume")]
    internal static partial int Volume(nint b, double* result);

    [LibraryImport(Library, EntryPoint = "sc_mass_properties")]
    internal static partial int MassProperties(nint b, double* result5);

    [LibraryImport(Library, EntryPoint = "sc_inertia")]
    internal static partial int Inertia(nint b, double* result9);

    [LibraryImport(Library, EntryPoint = "sc_bounds")]
    internal static partial int Bounds(nint b, double* result6);

    [LibraryImport(Library, EntryPoint = "sc_counts")]
    internal static partial int Counts(nint b, uint* result3);

    [LibraryImport(Library, EntryPoint = "sc_check")]
    internal static partial int Check(nint b, byte** reason);

    [LibraryImport(Library, EntryPoint = "sc_check_valid")]
    internal static partial int CheckValid(nint b, byte** reason);

    [LibraryImport(Library, EntryPoint = "sc_solid_count")]
    internal static partial int SolidCount(nint b, uint* result);

    [LibraryImport(Library, EntryPoint = "sc_shell_and_loop_counts")]
    internal static partial int ShellAndLoopCounts(nint b, uint* result2);

    [LibraryImport(Library, EntryPoint = "sc_is_solid")]
    internal static partial int IsSolid(nint b, byte* result);

    [LibraryImport(Library, EntryPoint = "sc_classify")]
    internal static partial int Classify(nint b, double* p, int* result);

    [LibraryImport(Library, EntryPoint = "sc_record_json")]
    internal static partial int RecordJson(nint b, byte** result);

    [LibraryImport(Library, EntryPoint = "sc_face_props")]
    internal static partial int FaceProps(nint b, ScDoubles* result);

    [LibraryImport(Library, EntryPoint = "sc_edge_props")]
    internal static partial int EdgeProps(nint b, ScDoubles* result);

    [LibraryImport(Library, EntryPoint = "sc_face_normal_at_edge")]
    internal static partial int FaceNormalAtEdge(nint b, uint edge, uint face, double* result3);

    [LibraryImport(Library, EntryPoint = "sc_edge_curves")]
    internal static partial int EdgeCurves(nint b, ScDoubles* result);

    [LibraryImport(Library, EntryPoint = "sc_ray_hits")]
    internal static partial int RayHits(nint b, double* origin, double* dir, ScDoubles* result);

    // ------------------------------------------------------------------ contact

    [LibraryImport(Library, EntryPoint = "sc_meets")]
    internal static partial int Meets(nint a, nint b, double tol, byte** verdict, double* numbers8);

    [LibraryImport(Library, EntryPoint = "sc_distance")]
    internal static partial int Distance(nint a, nint b, double width, byte** verdict, double* numbers8);

    [LibraryImport(Library, EntryPoint = "sc_interiors_disjoint")]
    internal static partial int InteriorsDisjoint(nint a, nint b, byte** verdict);

    // ------------------------------------------------------------------ transforms, features

    [LibraryImport(Library, EntryPoint = "sc_transformed")]
    internal static partial int Transformed(nint b, double* matrix16, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_copy")]
    internal static partial int Copy(nint b, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_to_nurbs")]
    internal static partial int ToNurbs(nint b, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_fillet")]
    internal static partial int Fillet(nint b, uint* edges, nuint n, double r, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_fillet_variable")]
    internal static partial int FilletVariable(nint b, uint edge, double* start, double* radii, nuint n, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_chamfer")]
    internal static partial int Chamfer(nint b, uint* edges, nuint n, double d1, double d2, uint* along, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_chamfer_angle")]
    internal static partial int ChamferAngle(nint b, uint* edges, uint* along, nuint n, double d, double angle, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_shell")]
    internal static partial int Shell(nint b, uint* open, nuint n, double t, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_shell_join")]
    internal static partial int ShellJoin(nint b, uint* open, nuint n, double t, uint join, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_offset")]
    internal static partial int Offset(nint b, double d, byte round, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_offset_join")]
    internal static partial int OffsetJoin(nint b, double d, uint join, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_draft")]
    internal static partial int Draft(nint b, uint* faces, nuint n, double* origin, double* normal, double* pull, double angle, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_split")]
    internal static partial int Split(nint b, double* origin, double* u, double* v, double extent, byte* found, nint* behind, nint* front);

    [LibraryImport(Library, EntryPoint = "sc_thicken")]
    internal static partial int Thicken(nint b, double t, byte symmetric, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_offset_sheet")]
    internal static partial int OffsetSheet(nint b, double d, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_sew")]
    internal static partial int Sew(nint* items, nuint n, double tolerance, byte* closed, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_section")]
    internal static partial int Section(nint b, double* origin, double* x, double* y, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_project_curves")]
    internal static partial int ProjectCurves(nint b, uint face, ScCurve* curves, nuint n, double* dir, ScDoubles* result);

    [LibraryImport(Library, EntryPoint = "sc_split_face")]
    internal static partial int SplitFace(nint b, uint face, ScCurve* curves, nuint n, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_remove_faces")]
    internal static partial int RemoveFaces(nint b, uint* faces, nuint n, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_extrude_to_next")]
    internal static partial int ExtrudeToNext(nint prism, nint* targets, nuint n, double* along, nint* result);

    // ------------------------------------------------------------------ output, exchange

    [LibraryImport(Library, EntryPoint = "sc_mesh")]
    internal static partial int Mesh(nint b, double chord, ScDoubles* positions, ScUInts* triangles);

    [LibraryImport(Library, EntryPoint = "sc_hlr_json")]
    internal static partial int HlrJson(nint b, double* dir, double* up, byte** result);

    [LibraryImport(Library, EntryPoint = "sc_hlr_scene_json")]
    internal static partial int HlrSceneJson(nint* items, nuint n, double* dir, double* up, byte** result);

    [LibraryImport(Library, EntryPoint = "sc_mesh_to_body")]
    internal static partial int MeshToBody(double* positions, nuint nv, uint* triangles, nuint nt, double tolerance, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_brep_encode")]
    internal static partial int BrepEncode(nint b, ScBytes* result);

    [LibraryImport(Library, EntryPoint = "sc_brep_decode")]
    internal static partial int BrepDecode(byte* data, nuint len, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_step_export")]
    internal static partial int StepExport(nint* items, byte** names, nuint n, byte* fileName, byte** result);

    [LibraryImport(Library, EntryPoint = "sc_step_import")]
    internal static partial int StepImport(byte* step, ScBodyList* result, byte** info);

    [LibraryImport(Library, EntryPoint = "sc_flatten_faces")]
    internal static partial int FlattenFaces(nint b, uint* faces, nuint n, double depth, double target, byte** result);

    // ------------------------------------------------------------------ file exchange (exchange.rs)

    /// <summary>1 when Draco is compiled in. Not a status.</summary>
    [LibraryImport(Library, EntryPoint = "sc_has_draco")]
    internal static partial int HasDraco();

    [LibraryImport(Library, EntryPoint = "sc_glb_write")]
    internal static partial int GlbWrite(nint* items, byte** names, double* rgba, nuint n, byte* path, int binary, ScMeshParams* parameters, ScDracoParams* draco);

    [LibraryImport(Library, EntryPoint = "sc_glb_encode")]
    internal static partial int GlbEncode(nint* items, byte** names, double* rgba, nuint n, ScMeshParams* parameters, ScDracoParams* draco, ScBytes* result);

    [LibraryImport(Library, EntryPoint = "sc_gltf_read")]
    internal static partial int GltfRead(byte* path, nint* scene);

    [LibraryImport(Library, EntryPoint = "sc_gltf_decode")]
    internal static partial int GltfDecode(byte* data, nuint len, nint* scene);

    [LibraryImport(Library, EntryPoint = "sc_gltf_scene_free")]
    internal static partial void GltfSceneFree(nint scene);

    [LibraryImport(Library, EntryPoint = "sc_gltf_scene_count")]
    internal static partial int GltfSceneCount(nint scene, nuint* count);

    [LibraryImport(Library, EntryPoint = "sc_gltf_part")]
    internal static partial int GltfPart(nint scene, nuint index, ScGltfPartInfo* info);

    [LibraryImport(Library, EntryPoint = "sc_gltf_part_positions")]
    internal static partial int GltfPartPositions(nint scene, nuint index, float** result);

    [LibraryImport(Library, EntryPoint = "sc_gltf_part_normals")]
    internal static partial int GltfPartNormals(nint scene, nuint index, float** result);

    [LibraryImport(Library, EntryPoint = "sc_gltf_part_indices")]
    internal static partial int GltfPartIndices(nint scene, nuint index, uint** result);

    [LibraryImport(Library, EntryPoint = "sc_gltf_part_name")]
    internal static partial int GltfPartName(nint scene, nuint index, byte** result);

    [LibraryImport(Library, EntryPoint = "sc_stl_write")]
    internal static partial int StlWrite(nint b, byte* path, int ascii, ScMeshParams* parameters);

    [LibraryImport(Library, EntryPoint = "sc_stl_encode")]
    internal static partial int StlEncode(nint b, int ascii, ScMeshParams* parameters, ScBytes* result);

    [LibraryImport(Library, EntryPoint = "sc_stl_write_chord")]
    internal static partial int StlWriteChord(nint b, byte* path, int ascii, double chord);

    [LibraryImport(Library, EntryPoint = "sc_stl_encode_chord")]
    internal static partial int StlEncodeChord(nint b, int ascii, double chord, ScBytes* result);

    [LibraryImport(Library, EntryPoint = "sc_glb_write_chords")]
    internal static partial int GlbWriteChords(nint* items, byte** names, double* rgba, nuint n, byte* path, int binary, double* chords, ScDracoParams* draco);

    [LibraryImport(Library, EntryPoint = "sc_glb_encode_chords")]
    internal static partial int GlbEncodeChords(nint* items, byte** names, double* rgba, nuint n, double* chords, ScDracoParams* draco, ScBytes* result);

    [LibraryImport(Library, EntryPoint = "sc_iges_read")]
    internal static partial int IgesRead(byte* path, ScBodyList* result, byte** info);

    [LibraryImport(Library, EntryPoint = "sc_iges_import")]
    internal static partial int IgesImport(byte* iges, ScBodyList* result, byte** info);

    [LibraryImport(Library, EntryPoint = "sc_iges_export")]
    internal static partial int IgesExport(nint* items, byte** names, double* rgba, nuint n, byte* fileName, byte** result);

    [LibraryImport(Library, EntryPoint = "sc_iges_write")]
    internal static partial int IgesWrite(nint* items, byte** names, double* rgba, nuint n, byte* path);

    // ------------------------------------------------------------------ inspection (inspect.rs)
    // Every Sc*s array there is { T* ptr; size_t len; }; they cross as ScArray and are freed by
    // their own sc_*_free, which takes the same layout by value.

    [LibraryImport(Library, EntryPoint = "sc_face_infos_free")]
    internal static partial void FaceInfosFree(ScArray a);

    [LibraryImport(Library, EntryPoint = "sc_edge_infos_free")]
    internal static partial void EdgeInfosFree(ScArray a);

    [LibraryImport(Library, EntryPoint = "sc_face_edge_ranges_free")]
    internal static partial void FaceEdgeRangesFree(ScArray a);

    [LibraryImport(Library, EntryPoint = "sc_bores_free")]
    internal static partial void BoresFree(ScArray a);

    [LibraryImport(Library, EntryPoint = "sc_topo_defects_free")]
    internal static partial void TopoDefectsFree(ScArray a);

    [LibraryImport(Library, EntryPoint = "sc_face_ranges_free")]
    internal static partial void FaceRangesFree(ScArray a);

    [LibraryImport(Library, EntryPoint = "sc_face_visibilities_free")]
    internal static partial void FaceVisibilitiesFree(ScArray a);

    [LibraryImport(Library, EntryPoint = "sc_face_map")]
    internal static partial int FaceMap(nint b, ScArray* result);

    [LibraryImport(Library, EntryPoint = "sc_edge_map")]
    internal static partial int EdgeMap(nint b, ScArray* result);

    [LibraryImport(Library, EntryPoint = "sc_face_edge_map")]
    internal static partial int FaceEdgeMap(nint b, ScArray* edges, ScArray* ranges);

    [LibraryImport(Library, EntryPoint = "sc_bores")]
    internal static partial int Bores(nint b, double minD, double maxD, uint budget, ScArray* result, uint* scanned);

    [LibraryImport(Library, EntryPoint = "sc_solids")]
    internal static partial int Solids(nint b, ScBodyList* result);

    [LibraryImport(Library, EntryPoint = "sc_face_sheets")]
    internal static partial int FaceSheets(nint b, ScBodyList* result);

    [LibraryImport(Library, EntryPoint = "sc_face_sheet")]
    internal static partial int FaceSheet(nint b, uint face, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_shell_sheets")]
    internal static partial int ShellSheets(nint b, ScBodyList* result);

    [LibraryImport(Library, EntryPoint = "sc_compound")]
    internal static partial int Compound(nint* items, nuint n, nint* result);

    [LibraryImport(Library, EntryPoint = "sc_topology_defects")]
    internal static partial int TopologyDefects(nint b, ScArray* result, uint* open, uint* nonManifold);

    [LibraryImport(Library, EntryPoint = "sc_section_props")]
    internal static partial int SectionProps(nint b, double* point, double* axis, SectionProperties* result);

    [LibraryImport(Library, EntryPoint = "sc_weakest_section")]
    internal static partial int WeakestSection(nint b, double* axis, uint samples, SectionProperties* result, double* position);

    [LibraryImport(Library, EntryPoint = "sc_mesh_full")]
    internal static partial int MeshFull(nint b, double chord, ScDoubles* positions, ScDoubles* normals, ScUInts* triangles, ScArray* ranges);

    [LibraryImport(Library, EntryPoint = "sc_mesh_analysis")]
    internal static partial int MeshAnalysis(nint b, double chord, double* size, double* minAngle, ScDoubles* positions, ScUInts* triangles, ScUInts* triangleFaces, byte** shortfalls);

    [LibraryImport(Library, EntryPoint = "sc_intersect_rays")]
    internal static partial int IntersectRays(nint b, double* origins, double* directions, nuint count, double min, double max, RayHit* result);

    [LibraryImport(Library, EntryPoint = "sc_visible_faces")]
    internal static partial int VisibleFaces(nint b, double* dir, uint samples, uint maxThreads, ScArray* result);

    [LibraryImport(Library, EntryPoint = "sc_linear_props")]
    internal static partial int LinearProps(nint b, double* result4);

    [LibraryImport(Library, EntryPoint = "sc_is_same")]
    internal static partial int IsSame(nint a, nint b, byte* result);

    [LibraryImport(Library, EntryPoint = "sc_content_hash")]
    internal static partial int ContentHash(nint b, ulong* result2);

    // ------------------------------------------------------------------ assembly scene (scene.rs)

    [LibraryImport(Library, EntryPoint = "sc_scene_create")]
    internal static partial int SceneCreate(nint* result);

    [LibraryImport(Library, EntryPoint = "sc_scene_destroy")]
    internal static partial void SceneDestroy(nint scene);

    [LibraryImport(Library, EntryPoint = "sc_scene_add_body")]
    internal static partial int SceneAddBody(nint scene, nint body, double chord, double padding, uint* index);

    [LibraryImport(Library, EntryPoint = "sc_scene_add_mesh")]
    internal static partial int SceneAddMesh(nint scene, double* positions, nuint nv, uint* triangles, nuint nt, uint* triFace, double padding, uint* index);

    [LibraryImport(Library, EntryPoint = "sc_scene_add_instance")]
    internal static partial int SceneAddInstance(nint scene, uint source, double* origin, double* axis, double radians, double* translation, double padding, uint* index);

    [LibraryImport(Library, EntryPoint = "sc_scene_count")]
    internal static partial int SceneCount(nint scene, uint* count);

    [LibraryImport(Library, EntryPoint = "sc_scene_part_info")]
    internal static partial int ScenePartInfo(nint scene, uint part, ScenePart* result);

    [LibraryImport(Library, EntryPoint = "sc_scene_overlaps")]
    internal static partial int SceneOverlaps(nint scene, double tolerance, Interference* result, nuint capacity, nuint* written, SceneStatistics* stats);

    [LibraryImport(Library, EntryPoint = "sc_scene_clearances")]
    internal static partial int SceneClearances(nint scene, double maxDistance, Clearance* result, nuint capacity, nuint* written, SceneStatistics* stats);

    [LibraryImport(Library, EntryPoint = "sc_scene_clearances_between")]
    internal static partial int SceneClearancesBetween(nint scene, uint* moving, nuint movingCount, uint* stationary, nuint stationaryCount, double maxDistance, Clearance* result, nuint capacity, nuint* written, SceneStatistics* stats);

    [LibraryImport(Library, EntryPoint = "sc_scene_set_placement")]
    internal static partial int SceneSetPlacement(nint scene, uint part, double* origin, double* axis, double radians, double* translation);

    [LibraryImport(Library, EntryPoint = "sc_scene_reset_placement")]
    internal static partial int SceneResetPlacement(nint scene, uint part);

    [LibraryImport(Library, EntryPoint = "sc_scene_refit")]
    internal static partial int SceneRefit(nint scene, uint* refitted);

    [LibraryImport(Library, EntryPoint = "sc_scene_overlap_volume")]
    internal static partial int SceneOverlapVolume(nint scene, uint first, uint second, uint resolution, OverlapVolume* result);

    [LibraryImport(Library, EntryPoint = "sc_scene_distance")]
    internal static partial int SceneDistance(nint scene, uint first, uint second, double maxDistance, double* distance, double* onFirst, double* onSecond);

    [LibraryImport(Library, EntryPoint = "sc_scene_sweep")]
    internal static partial int SceneSweep(nint scene, uint* moving, nuint movingCount, uint* stationary, nuint stationaryCount, ScSweepParams* parameters, SweepResult* result);

    [LibraryImport(Library, EntryPoint = "sc_scene_cast")]
    internal static partial int SceneCast(nint scene, uint* moving, nuint movingCount, uint* stationary, nuint stationaryCount, double* direction, double maxTravel, CastResult* result);
}

/// <summary><c>ScSceneStats</c> (40 bytes), OCCT's <c>occt_scene_stats</c> layout.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct SceneStatistics
{
    public int Parts;
    public int Triangles;
    public int PairsTotal;
    public int PairsRejected;
    public int PairsTested;
    public int ResultsFound;
    public double BroadMs;
    public double NarrowMs;
}

/// <summary><c>ScSweepParams</c> (120 bytes), OCCT's <c>occt_sweep_params</c> layout.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct ScSweepParams
{
    public Point3d Origin;
    public Vector3d Axis;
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

/// <summary>Any of inspect.rs's <c>{ T* ptr; size_t len; }</c> result arrays.</summary>
[StructLayout(LayoutKind.Sequential)]
internal unsafe struct ScArray
{
    public void* Ptr;
    public nuint Len;

    /// <summary>Copies the items, then frees the array with <paramref name="free"/>.</summary>
    internal T[] Take<T>(delegate*<ScArray, void> free)
        where T : unmanaged
    {
        try
        {
            return Ptr is null ? [] : new ReadOnlySpan<T>(Ptr, checked((int)Len)).ToArray();
        }
        finally
        {
            free(this);
        }
    }
}

/// <summary><c>ScMeshParams</c>, field for field OCCT's <c>occt_mesh_params</c>.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct ScMeshParams
{
    public double LinearDeflection;
    public double AngularDeflection;
    public int Relative;
    public int Parallel;
}

/// <summary><c>ScDracoParams</c>, field for field OCCT's <c>occt_draco_params</c>.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct ScDracoParams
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

/// <summary><c>ScGltfPartInfo { size_t vertex_count, triangle_count; int has_normals, has_color; double color[4]; }</c>.</summary>
[StructLayout(LayoutKind.Sequential)]
internal unsafe struct ScGltfPartInfo
{
    public nuint VertexCount;
    public nuint TriangleCount;
    public int HasNormals;
    public int HasColor;
    public fixed double Color[4];
}
