# MechFaber.CadKernel.SolidCore

.NET 11 bindings for the solidcore B-rep kernel, over its C interface (`native`, library `solidcore_native`).
The public names match `MechFaber.CadKernel.OCCT`, so code moves from one to the other by namespace, plus the
differences below.

Build the native library first (`cargo build --release -p solidcore-ffi` in the repository root). The .NET build
takes it from `artifacts/cargo/release`, or from `-p:SolidCoreNativePath=...`.

## Differences from MechFaber.CadKernel.OCCT

| Area | MechFaber.CadKernel.OCCT | MechFaber.CadKernel.SolidCore | Why |
|---|---|---|---|
| Namespace, exception | `MechFaber.CadKernel.OCCT`, `OcctException` (`Kind`: `OcctErrorKind`) | `MechFaber.CadKernel.SolidCore`, `SolidCoreException` (`Kind`: `SolidCoreErrorKind`, plus `Code`, the kernel's error variant, and `Status` 1 refused / 2 panic) | solidcore reports a stable string code per failure; the kinds are mapped from it in one place. |
| Mutability | Some operations cache on shared geometry (tessellation) | Bodies are immutable; every operation returns a new `Shape`; `Dispose` frees the handle | The kernel's bodies are values. |
| Threading | Not thread-safe per shape | Thread-safe for reads: any number of threads may query or build from one `Shape` | The native body is `Send + Sync`; kernel state is per thread. `OcctRuntime.Initialize` is kept but only loads the library and checks its ABI: there is no warm-up. |
| Runtime | `OcctRuntime` (`Initialize`, `IsWarmedUp`, `SetVerbosity`, `ThreadingGuidance`), `Occt.KernelVersion(String)`, `ReleaseThreadState` | `SolidCoreRuntime` (`Version`, `AbiVersion`, `ExpectedAbiVersion`, `HasDraco`, `Initialize`, `IsInitialized`); `OcctRuntime`, `OcctVerbosity` and `Occt` kept as shims forwarding to it. `SetVerbosity` is recorded and has no effect; `Occt.KernelVersion` is the library's version | solidcore writes nothing to stdout and needs no allocator or mesher warm-up. |
| Empty booleans | `Intersect` of disjoint shapes returns a shape with 0 solids | Throws `SolidCoreException` with `Kind == EmptyResult`; `TryIntersect` returns null | The kernel refuses an empty result instead of returning an empty body. Replace `common.Count(ShapeType.Solid) == 0` with `a.TryIntersect(b) is null`. |
| Bounding boxes | `GetBoundingBox` loose (could be a mesh hull), `GetOptimalBoundingBox` tight, `GetOptimalBoundingBoxFast` (culling search with `BoundsSearch` statistics) | `GetBoundingBox`, `GetOptimalBoundingBox` and `GetOptimalBoundingBoxFast` give the same exact box; `Measure(optimalBounds)` ignores the flag. `GetOptimalBoundingBoxFast` ignores `maxThreads`/`strategy` and reports every face evaluated (`CullRate` 0, `StrategyUsed` `Flat`, 1 thread, `FacesAnalytic` 0 = not computed, `Exact` the call's time) | solidcore's box is always exact and one call. |
| Volume | `Measure`/`GetMassProperties` fixed quadrature; `GetVolumeAdaptive`, `GetVolumeExact` | One certified volume (relative 1e-9); `GetVolumeAdaptive`/`GetVolumeExact` kept as thin wrappers; `GetVolume` added | The kernel certifies its integrals and they do not depend on placement. |
| `Measurement` | Blittable struct with private fields; `TriangleCount` = cached triangles | `record struct`, same property names; `TriangleCount` = triangles of the last `Mesh`/`Tessellate` of this `Shape` object (0 before) | See "Tessellation". |
| Indices | 1-based OCCT map indices (`FaceInfo.Index`, `EdgeInfo.Index`, `MeshFaceRange.FaceIndex`, `Bore.FaceIndex`, `TopologyDefect.EdgeIndex`, `FaceVisibility.FaceIndex`, `RayHit.FaceIndex` with 0 = miss) | The same members, 0-based kernel record indices (`RecordJson` order); `RayHit.FaceIndex` -1 on a miss | Every solidcore query and feature (fillet, chamfer, shell, draft, split face) takes record indices. Code that subtracts 1 to index an array must stop doing so. |
| `RayHit` | Exact hit and normal | Same layout and members, exact (`sc_intersect_rays`); range is (min, max] | |
| Face map | `GetFaceMap` normal at the UV rectangle's middle (can lie in a hole) | Normal at an interior point of the trimmed face; UV bounds in OCCT's conventions for analytic surfaces; blends and screw sweeps report `BSpline` | |
| Bores | `GetBores` | Same, plus `Bore.IsFull` (the wall closes round its axis: a full hole may be one face); the `Bore` struct's field order differs (public members unchanged) | `FeatureExtractor`/`FastenerDetector` are ported unchanged and deduplicate half walls as before. |
| Section properties | `SectionMethod.Tessellation` (mesh clip), `Exact` (0.5 mm boolean slab), `Auto` | Always exact (Green's theorem over the kernel's plane section); `method` is ignored; `SectionProperties.Centroid` added | Closed-form integrals on lines and arcs. |
| `GetSubShapes`, `Compound`, `IsSameAs` | Any sub-shape kind; compound of references; OCCT `IsSame` | `GetSubShapes(Solid)` (lumps), `GetSubShapes(Face)` (each face a one-face sheet, element `i` = record face `i`, so it lines up with `GetFaceMap`; oriented as the body uses it) and `GetSubShapes(Shell)` (each face shell: an open shell a sheet, a closed shell the solid it bounds, a cavity's wall filled with outward faces; same area and faces as the shell). Other kinds throw `SolidCoreException` (`InvalidArgument`). `Compound` makes one multi-lump body; `IsSameAs` is record equality; `ContentHash()` and `GetHashCode` (cached content hash; `Equals` stays reference) | Edges, vertices and wires are addressed by record index; the record has no closed shell that bounds nothing, so a closed shell comes back as its solid. |
| `CheckTopology` | Caller buffer capped at `maxDefects` | Same result; the cap is applied managed-side | |
| `Count(ShapeType)` | Any kind | `Solid` (lumps), `Shell`, `Face`, `Wire` (face loops), `Edge`, `Vertex`; `Compound`/`CompSolid`/`Shape` throw `NotSupportedException` | solidcore has no compound entity. |
| `SectionAt` | Compound of section edges | Planar sheet faces (their edges are the section curves); `EmptyResult` when the plane misses | The kernel's section returns regions. |
| `Fillet(r)` | All edges | All edges; plus `Fillet(r, edges)` and `FilletVariable` | |
| `Rotated`/`Translated` | `Point3d` as a vector | Same overloads, plus `Vector3d` overloads and `Transformed(matrix)` | |
| `Slab` | `Slab(point, axis, span, thickness = 0.5)` cutting box | Same signature and box (square side `span`, thickness along `axis`, centred on `point`); built as a placed `Box` | |
| `ToNurbs` | OCCT's exact B-spline conversion | Same (`sc_to_nurbs`, the kernel's `turn_to_nurbs`): volume, bounds unchanged, every face `BSpline`. The area of rational-spline faces is integrated to about 3e-7 relative (volume 1e-9) | |
| `Revolved(origin, axis, radians)` | Face → solid, wire → shell; result faces are surfaces of revolution, not recognised analytic types | Face or sheet → solid (`sc_revolve_body`: its boundary edges as the profile, partial turns capped); 0 or ≥ 2π is a full turn, negative turns the other way; a closed solid throws `InvalidArgument`. Revolving a disc gives a face the kernel knows as a torus (call `ToNurbs` for free-form faces) | solidcore shapes are never wires. |
| Tessellation | `MeshingOptions` linear + angular deflection, normals, face ranges, cached `Mesh()` | `LinearDeflection` is the chord tolerance (absolute, or % of the box diagonal when `Relative`); angular deflection and `Parallel` ignored; per-vertex normals and `GetFaceRanges` (one range per record face, zero counts for an unmeshed face rather than omitted); `TriangleMesh` is a managed copy and stays valid after `Dispose`. No triangles are kept on the body: a `Shape` object remembers its last mesh's chord tolerance and `MeshSummary`. `Mesh(options, force)` keeps the last mesh by OCCT's rules (chord ≤ 1.1× the request; with `force` also ≥ 0.9×) and otherwise meshes; `GetMeshSummary` reads it; `MeshSummary.MaxDeflection` is the chord tolerance (not OCCT's per-face estimate), `NodeCount` the per-face-welded vertex count. Null options (`Tessellate(null)`, `Scene.Add(shape, null)`, `SaveStl(path)`, `ToStlBytes()`, `GltfExporter.Write/Encode(..., null)`, each shape at its own) re-mesh at that remembered tolerance, giving the same triangles, standing in for OCCT's cached triangulation; a shape never meshed gets `MeshingOptions.Default` (glTF/STL: the display tolerance). `Tessellate(options)` returns exactly what is asked (OCCT could hand back an older, finer mesh). The memory is per object: clones, reloads and files carry none | The kernel's mesher (`sc_mesh_full`) takes one chord tolerance and is deterministic, so the same tolerance gives the same triangles. |
| STEP | `LoadStep` (one compound), `SaveStep` (AP214) | `LoadStep` unites several solids into one multi-lump body; `LoadStepAll`/`ReadStep` return an `ImportResult` (bodies, names, messages); `SaveStep` writes AP242; `SaveStep(NamedShape[], path)`/`WriteStep` write several named bodies | No compound; the kernel's STEP writer is AP242. |
| glTF / GLB | `GltfExporter.Write` (OCCT XCAF writer), `GltfImporter.Read`, `GltfCompression` presets; `IsDracoAvailable` depends on the OCCT build | Same types and names. `IsDracoAvailable` is always true (Draco is compiled in); `GltfExporter.Encode` and `GltfImporter.Read(bytes)` work in memory. `MeshingOptions` pass field for field, but `Relative` means a fraction of the body's largest box side, and null options write each shape with exactly the triangles `Tessellate` gives it at its own last chord (shapes meshed at different tolerances included; a never-meshed shape in the set as `Tessellate(null)`; `sc_glb_write_chords`), or the kernel's display tolerance when no shape has been meshed. Draco texcoord/colour/generic bits are checked but unused, and `UnifiedQuantization` is not applied (each primitive is quantized over its own box) | The kernel's writer emits one primitive per B-rep face with positions and normals only. |
| STL | `SaveStl` needs a prior `Tessellate` (cached triangulation) | `SaveStl(path, ascii)` and `ToStlBytes()` write exactly the last `Tessellate`/`Mesh` triangles of the shape (`sc_stl_write_chord` at its chord), else mesh at the display tolerance; `SaveStl(path, MeshingOptions, ascii)`; `ToStlBytes` | Nothing is cached on a body. |
| IGES | `LoadIges` (read only) | `LoadIges` (several solids united), `LoadIgesAll`/`ReadIges` (`ImportResult` with names and warnings), `SaveIges` (one or several named, coloured bodies), `WriteIges` (text) | IGES 5.3 export as manifold solid B-reps (186). |
| Assembly `Scene` | `Scene.Create`, `Add(shape, options, padding)` (null options reuse a cached triangulation), `AddRange`, placements, overlaps, clearances, `OverlapVolume`, `DistanceBetween`, sweeps, `CastTranslation`; not thread-safe | Same members and result structs (`ScenePart`, `Interference`, `Clearance`, `OverlapVolume`, `SceneStats`, `SweepResult` with NaN/-1 "none", `CastResult`, `ContactFeature`). Face indices in `Interference` are 0-based. Null options reuse the shape's last mesh tolerance, else `MeshingOptions.Default` (meshed exactly as `Tessellate`). `SetPlacement(..., default)` binds the `Point3d` overload. Adding the same `Shape` again with the same options adds an instance of its first part (`AddInstance`, sharing the BVH); `AddInstance` and `AddMesh` are public; `SetPlacement` also takes a `Vector3d` translation. Calls on one scene are serialised natively, so a scene may be shared across threads. `DistanceBetween` returns the mesh distance with `Verdict` undecided | `solidcore-scene` over `sc_scene_*`. |
| Native format | OCCT ASCII `LoadBrep`/`SaveBrep`, binary `LoadBinBrep`/`SaveBinBrep(path, withTriangles)` | Same four members, all reading/writing solidcore's one native format (exact; decode then encode gives the same bytes), extension `Shape.NativeBrepExtension` = `.scbrep` (read under any name: the file starts with the magic `SCBREP`); `ToBrepBytes`/`FromBrepBytes` in memory; `DetectBrepFormat(path or bytes)` → `BrepFormat.Native/OcctText/OcctBinary/Unknown`. OCCT `.brep`/`.bbrep` files are recognised and refused with `SolidCoreException` (`Kind` `Io`, `Code` `OcctBrep`): regenerate them. A missing or unreadable file is a `SolidCoreException` (`Io`) too, as it was an `OcctException`. `withTriangles` is ignored (no triangulation is stored; the mesher is deterministic, so meshing at the writer's chord gives the same triangles). | The build is OCCT-free; solidcore has one (binary) native format. |
| `IsNull`, `IsValid`, `Type` | OCCT checks | `IsNull` always false; `IsValid` is the kernel validity check; `Check()` / `CheckValid()` return the reason | |
| `DistanceTo` | One distance and two points | `DistanceResult` with the middle of a certified bracket, plus `Lower`, `Upper`, `Verdict`; `Distance`, `Meets`, `InteriorsDisjoint` | The kernel proves a bracket. |

### Added by MechFaber.CadKernel.SolidCore (not in MechFaber.CadKernel.OCCT)

- **Curves**: `Curve` records `Line`, `Arc` (with exact `ToNurbs`), `Nurbs`; `Curve.Polygon`,
  `Curve.Rectangle`, `Curve.Circle`, `Curve.SplineThrough`, `curve.OffsetInPlane`.
- **Modelling from curves**: `PlanarFace`, `Extrude` (with draft), `Revolve`, `Sweep`
  (`SweepFrame`), `Loft`, `Ruled`, `Fill`, `Network`, `GridSurface`, `Screw` +
  `ThreadSection.Find` (catalogue threads), `Wedge`, `UnionAll`, `Boolean(..., proved)`.
- **Features**: `Chamfer` (equal, two-distance, `ChamferAngle`), `Shell`, `Offset`,
  `OffsetSheet`, `Draft`, `Split`, `Thicken`, `Sew`, `ProjectCurves`, `SplitFace`, `RemoveFaces`
  (leaves a sheet), `ExtrudeToNext`.
- **Queries**: `Check`, `CheckValid`, `IsSolid`, `SolidCount`, `Classify`, `GetInertia`,
  `RecordJson`, `GetFaceProperties`, `GetEdgeProperties`, `FaceNormalAtEdge`, `EdgeCurves`,
  `RayHits`, `Meets`, `Distance`, `InteriorsDisjoint`, `HiddenLines` (JSON), `FlattenFaces` (JSON).
- **Exchange**: STEP export of several named shapes, `FromMesh` (mesh import).

## API mapping: MechFaber.CadKernel.OCCT -> MechFaber.CadKernel.SolidCore

Every public member of MechFaber.CadKernel.OCCT has a counterpart under the same name and signature
(`using MechFaber.CadKernel.OCCT;` -> `using MechFaber.CadKernel.SolidCore;`, `OcctException` -> `SolidCoreException`); the rows
below are the members whose meaning or implementation differs. Details are in the table above.

| MechFaber.CadKernel.OCCT | MechFaber.CadKernel.SolidCore | Native call |
|---|---|---|
| `Shape.Box/Cylinder/Sphere/Cone/Torus` | same (plus placed overloads) | `sc_box`, `sc_cylinder`, ... |
| `Shape.Slab(point, axis, span, thickness)` | same | `sc_box` + `sc_transformed` |
| `Shape.ToNurbs()` | same | `sc_to_nurbs` |
| `Shape.Revolved(origin, axis, radians)` | same (faces/sheets only) | `sc_revolve_body` |
| `Shape.Compound(list)` | same (one multi-lump body) | `sc_compound` |
| `Union/Subtract/Intersect`, `|`, `-`, `&` | same; empty `Intersect` throws `EmptyResult`, use `TryIntersect` | `sc_boolean` |
| `Section(other)` (curves) | `SectionAt(origin, normal)` / `Section(origin, x, y)` (planar regions) | `sc_section` |
| `Fillet(r)` | same | `sc_fillet` |
| `Clone`, `Translated`, `Rotated` | same | `sc_copy`, `sc_transformed` |
| `Measure`, `GetMassProperties`, `GetSurfaceArea`, `GetLinearProperties` | same | `sc_mass_properties`, `sc_inertia`, `sc_bounds`, `sc_counts`, `sc_linear_props` |
| `GetVolumeExact`, `GetVolumeAdaptive` | same (one certified volume) | `sc_volume`, `sc_inertia` |
| `GetBoundingBox`, `GetOptimalBoundingBox`, `GetOptimalBoundingBoxFast` | same (all exact; no cull statistics) | `sc_bounds` |
| `Count`, `GetSubShapes` | same for Solid/Shell/Face/Wire/Edge/Vertex counts; `GetSubShapes(Solid/Shell/Face)` | `sc_counts`, `sc_solids`, `sc_shell_sheets`, `sc_face_sheets` (`sc_face_sheet` for one face), `sc_record_json` |
| `IsSameAs`, `DistanceTo`, `CheckTopology` | same | `sc_is_same`, `sc_distance`, `sc_topology_defects` |
| `SectionAt`, `GetSectionProperties`, `GetWeakestSection` | same (always exact) | `sc_section`, `sc_section_props`, `sc_weakest_section` |
| `GetFaceMap`, `GetEdgeMap`, `GetFaceEdgeMap`, `GetBores` | same, 0-based | `sc_face_map`, `sc_edge_map`, `sc_face_edge_map`, `sc_bores` |
| `Intersect(origins, directions, max, min)`, `VisibleFaces` | same, 0-based | `sc_intersect_rays`, `sc_visible_faces` |
| `Tessellate(options[, force])` | same; null reuses the last mesh tolerance | `sc_mesh_full` |
| (new) | `MeshForAnalysis(options)`: solidcore's mesher for FEM and mesh export; shared vertices, shaped triangles, `Shortfalls` names what fell short | `sc_mesh_analysis` |
| `Mesh(options, force)`, `GetMeshSummary()`, `MeshSummary` | same members; summary of the last mesh of the object | `sc_mesh_full` |
| `LoadStep/SaveStep`, `LoadIges`, `SaveStl` | same (+ `ImportResult`, named export, IGES export) | `sc_step_*`, `sc_iges_*`, `sc_stl_*` (`sc_stl_write_chord`/`sc_stl_encode_chord` for null options) |
| `LoadBrep/SaveBrep/LoadBinBrep/SaveBinBrep` | same names, solidcore native format only (`.scbrep`); `DetectBrepFormat`, `NativeBrepExtension` added | `sc_brep_encode/decode` |
| `GltfExporter`, `GltfImporter`, `GltfCompression` | same | `sc_glb_*` (`sc_glb_write_chords`/`sc_glb_encode_chords`: one chord per body), `sc_gltf_*` |
| `Scene` and its results | same | `sc_scene_*` |
| `FeatureExtractor`, `FastenerDetector`, `Features` | ported unchanged | (managed) |
| `OcctRuntime.Initialize/IsWarmedUp/SetVerbosity/ThreadingGuidance`, `OcctVerbosity` | shims over `SolidCoreRuntime` | `sc_abi_version`, `sc_version` |
| `Occt.KernelVersion/KernelVersionString/ReleaseThreadState` | shim: the library's version; release is a no-op | `sc_version` |
| `OcctException`, `OcctErrorKind` | `SolidCoreException`, `SolidCoreErrorKind` | `sc_last_error_code/message` |

### Still missing (needs kernel or ABI work)

| MechFaber.CadKernel.OCCT behaviour | What it needs |
|---|---|
| `GetSubShapes(Edge/Vertex/Wire)` as standalone shapes; a closed shell as a sheet | Edges would need a wire-body export; a closed shell that bounds nothing is not a record the kernel accepts (a kernel change), so `GetSubShapes(Shell)` returns its solid. |
| Reading and writing OCCT `.brep`/`.bbrep` files | Out of scope by decision (the build is OCCT-free): solids are kept in solidcore's native format (`.scbrep`), and tools that need an OpenCascade format get STEP (gmsh reads STEP). Old OCCT files are detected (`DetectBrepFormat`) and refused with code `OcctBrep`. |
| A triangulation stored on the body / in files (`SaveBinBrep(withTriangles)`, meshes shared by clones and reloads) | Kernel or ABI support for an attached triangulation; MechFaber.CadKernel.SolidCore remembers only the last tolerance per `Shape` object. |
| `GetOptimalBoundingBoxFast` statistics (`FacesAnalytic`, a real `CullRate`) | Nothing to cull (the kernel's box is exact in one call); the census would need a cheap per-face surface-kind export. |
| `MeshSummary.MaxDeflection` as a measured deviation | A per-face achieved-deviation output from `solidcore_tess`; it is reported as the requested chord. |

