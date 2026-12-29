/*
 * occt_shim.h -- flat C ABI over Open CASCADE Technology 8.0.1
 *
 * Single source of truth for the managed binding layer, and the input to
 * ClangSharpPInvokeGenerator (see generator/).
 *
 * ABI CONTRACT -- every export obeys all of the following:
 *   1. C linkage, no C++ types, no exceptions cross this boundary.
 *   2. Returns `occt_status` (0 == OCCT_OK). Out-parameters are written only
 *      on success.
 *   3. All aggregates are blittable: fixed-width scalars only, no bitfields,
 *      no bool, no char. This lets the C# side compile under
 *      [assembly: DisableRuntimeMarshalling].
 *   4. Strings are UTF-8, never platform-ANSI. Inbound strings are borrowed
 *      for the call; outbound strings point at thread-local storage valid
 *      until the next call on the same thread.
 *   5. Every function returning a handle has exactly one matching *_destroy.
 *      Destroy functions are null-tolerant and never fail.
 */

#ifndef OCCT_SHIM_H
#define OCCT_SHIM_H

#include <stdint.h>

#if defined(_WIN32)
#  if defined(OCCT_SHIM_BUILD)
#    define OCCT_API __declspec(dllexport)
#  else
#    define OCCT_API __declspec(dllimport)
#  endif
#else
#  if defined(OCCT_SHIM_BUILD)
#    define OCCT_API __attribute__((visibility("default")))
#  else
#    define OCCT_API
#  endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------- status */

typedef enum occt_status
{
  OCCT_OK = 0,
  OCCT_ERR_INVALID_ARG = 1, /* null or out-of-range argument          */
  OCCT_ERR_NULL_SHAPE = 2,  /* operation requires a non-null shape    */
  OCCT_ERR_FAILURE = 3,     /* Standard_Failure escaped an OCCT call  */
  OCCT_ERR_IO = 4,          /* file could not be read/written/parsed  */
  OCCT_ERR_NOT_DONE = 5,    /* algorithm ran but reported !IsDone()   */
  OCCT_ERR_OUT_OF_MEMORY = 6,
  OCCT_ERR_UNKNOWN = 7
} occt_status;

/* Values match TopAbs_ShapeEnum in
 * src/ModelingData/TKG3d/TopAbs/TopAbs_ShapeEnum.hxx -- verified, do not
 * reorder. Note TopAbs lives in TKG3d, not TKBRep. */
typedef enum occt_shape_type
{
  OCCT_SHAPE_COMPOUND = 0,
  OCCT_SHAPE_COMPSOLID = 1,
  OCCT_SHAPE_SOLID = 2,
  OCCT_SHAPE_SHELL = 3,
  OCCT_SHAPE_FACE = 4,
  OCCT_SHAPE_WIRE = 5,
  OCCT_SHAPE_EDGE = 6,
  OCCT_SHAPE_VERTEX = 7,
  OCCT_SHAPE_SHAPE = 8
} occt_shape_type;

typedef enum occt_bool_op
{
  OCCT_BOOL_FUSE = 0,
  OCCT_BOOL_CUT = 1,
  OCCT_BOOL_COMMON = 2,
  OCCT_BOOL_SECTION = 3
} occt_bool_op;

/* Values match GeomAbs_SurfaceType -- verified, do not reorder. */
typedef enum occt_surface_type
{
  OCCT_SURFACE_PLANE = 0,
  OCCT_SURFACE_CYLINDER = 1,
  OCCT_SURFACE_CONE = 2,
  OCCT_SURFACE_SPHERE = 3,
  OCCT_SURFACE_TORUS = 4,
  OCCT_SURFACE_BEZIER = 5,
  OCCT_SURFACE_BSPLINE = 6,
  OCCT_SURFACE_REVOLUTION = 7,
  OCCT_SURFACE_EXTRUSION = 8,
  OCCT_SURFACE_OFFSET = 9,
  OCCT_SURFACE_OTHER = 10
} occt_surface_type;

/* Values match GeomAbs_CurveType -- verified. */
typedef enum occt_curve_type
{
  OCCT_CURVE_LINE = 0,
  OCCT_CURVE_CIRCLE = 1,
  OCCT_CURVE_ELLIPSE = 2,
  OCCT_CURVE_HYPERBOLA = 3,
  OCCT_CURVE_PARABOLA = 4,
  OCCT_CURVE_BEZIER = 5,
  OCCT_CURVE_BSPLINE = 6,
  OCCT_CURVE_OFFSET = 7,
  OCCT_CURVE_OTHER = 8
} occt_curve_type;

/* --------------------------------------------------------------- handles */

typedef struct occt_shape_s occt_shape_t; /* owns one TopoDS_Shape        */
typedef struct occt_mesh_s occt_mesh_t;   /* owns a triangle soup snapshot */
typedef struct occt_scene_s occt_scene_t; /* owns N parts and their BVHs   */
typedef struct occt_gltf_scene_s occt_gltf_scene_t; /* owns N imported parts   */

/* --------------------------------------------------------- value structs */

typedef struct occt_pnt
{
  double x, y, z;
} occt_pnt;

typedef struct occt_bbox
{
  double xmin, ymin, zmin;
  double xmax, ymax, zmax;
} occt_bbox;

typedef struct occt_mass_props
{
  double   volume;
  double   area;
  occt_pnt centroid;
} occt_mass_props;

typedef struct occt_mesh_params
{
  double  linear_deflection;
  double  angular_deflection; /* radians */
  int32_t relative;           /* 0/1 -- deflection relative to shape size */
  int32_t parallel;           /* 0/1 -- mesh faces on multiple threads    */
} occt_mesh_params;

/* Draco geometry compression for glTF (KHR_draco_mesh_compression). Blittable.
 *
 * Mirrors RWGltf_DracoParameters field for field, with the bools widened to
 * int32_t because a C++ `bool` has no guaranteed size across the ABI.
 *
 * TWO THINGS ARE COUNTER-INTUITIVE HERE, both verified against OCCT's source and
 * Draco's:
 *
 * 1. `compression_level` is DRACO'S SPEED SETTING, not a compression amount.
 *    RWGltf_CafWriter.cxx calls SetSpeedOptions(level, level), and in Draco a
 *    speed of 0 is the slowest and smallest while 10 is the fastest and largest --
 *    the opposite direction to the name, and the opposite direction to draco's own
 *    command-line -cl flag, which inverts the value before passing it on. OCCT does
 *    not invert. So LOWER compresses harder.
 *
 * 2. Quantization is LOSSY, and it is on by default. Positions are snapped to a
 *    2^quantize_position_bits grid spanning the model's bounding box, so the error
 *    is extent/2^bits: at the default 14 bits a 500 mm module quantizes to 0.031 mm.
 *    That is invisible in a viewer and irrelevant to any measurement, because
 *    measurements come from the B-rep and never from a GLB -- but it means a GLB is
 *    not a lossless carrier of the tessellation, and it never was worth pretending
 *    otherwise. Raise the bits if the file is going somewhere that measures it.
 *
 * Draco compresses each glTF primitive separately, and RWGltf_CafWriter emits one
 * primitive per RWGltf_GltfFace. Primitive count, primitive order and the
 * face-to-primitive mapping are therefore untouched by compression; only the bytes
 * inside each primitive change. Triangle counts are preserved. */
typedef struct occt_draco_params
{
  int32_t enabled;                 /* 0/1 -- everything else is ignored when 0     */
  int32_t compression_level;       /* Draco SPEED, 0-10; lower = smaller + slower  */
  int32_t quantize_position_bits;  /* 14 = OCCT default                            */
  int32_t quantize_normal_bits;    /* 10                                           */
  int32_t quantize_texcoord_bits;  /* 12                                           */
  int32_t quantize_color_bits;     /* 8                                            */
  int32_t quantize_generic_bits;   /* 12                                           */
  int32_t unified_quantization;    /* 0/1 -- one grid for all primitives            */
} occt_draco_params;

/* One entry of the face map. Blittable. */
typedef struct occt_face_info
{
  int32_t  index;        /* 1-based, matches occt_shape_sub_shapes ordering */
  int32_t  surface_type; /* occt_surface_type                              */
  double   area;
  occt_pnt centroid;
  occt_pnt normal; /* outward, sampled at the UV midpoint */
  double   umin, umax, vmin, vmax;

  /* Analytic parameters; zero for free-form surfaces where they do not exist.
   * radius       -- cylinder/sphere radius, cone reference radius, torus major
   * radius_minor -- torus minor radius, cone semi-angle (radians) */
  double   radius;
  double   radius_minor;
  occt_pnt axis_location;
  occt_pnt axis_direction;
} occt_face_info;

typedef struct occt_edge_info
{
  int32_t index;      /* 1-based; seam edges appear once */
  int32_t curve_type; /* occt_curve_type                */
  double  length;     /* exact, from LinearProperties   */
} occt_edge_info;

/* Everything one measure call produces, in one crossing. */
typedef struct occt_measure_t
{
  double    volume;
  double    area;
  occt_pnt  centroid;
  occt_bbox bbox;
  /* Inertia about the centre of mass: Ixx, Iyy, Izz, Ixy, Ixz, Iyz. */
  double    inertia[6];
  int32_t   solid_count;
  int32_t   face_count;
  int32_t   edge_count;
  /* Triangles in the CURRENTLY CACHED triangulation. Zero means unmeshed;
   * occt_measure never meshes as a side effect. */
  int32_t   triangle_count;
} occt_measure_t;

/* Section properties from integrating a thin slab's volume.
 * i1/i2 are the two bending second moments (ascending), `polar` is about the
 * section normal, z1/z2 the matching section moduli. */
typedef struct occt_section_props_t
{
  double area;
  double i1, i2;
  double polar;
  double c1, c2; /* half-depths, paired with i1/i2 respectively */
  double z1, z2; /* i1/c1 and i2/c2                            */
} occt_section_props_t;

/* One cylindrical face, characterised. Pattern fitting is NOT done natively --
 * see shim_bores.cpp. */
typedef struct occt_bore
{
  int32_t  face_index;
  double   radius;
  double   height;  /* du*dv/(2*pi); exact, no area integration */
  occt_pnt axis;    /* unit direction                          */
  occt_pnt on_axis; /* wall point PROJECTED onto the axis      */
  int32_t  is_hole; /* 0 = boss, 1 = hole                      */
  int32_t  through;
} occt_bore;

/* One edge whose face count is not 2, i.e. a topology defect.
 *
 * BRepCheck_Analyzer answers "is this valid" with one bool, which on a 274-face
 * import sends someone hunting. This says WHERE: an edge owned by one face is an
 * open boundary, by three or more is non-manifold. Both render perfectly and
 * both break printing. */
typedef struct occt_topo_defect
{
  int32_t  edge_index; /* 1-based, joins to occt_edge_info.index */
  int32_t  face_count; /* 1 = open boundary, >=3 = non-manifold  */
  occt_pnt at;         /* midpoint of the offending edge         */
} occt_topo_defect;

/* Which slice of a mesh belongs to one face.
 *
 * Cannot be reconstructed afterwards: meshing a face alone discretises its
 * boundary without its neighbours' constraints, so the counts drift from the
 * assembly mesh. face_index matches occt_face_info.index -- both calls walk the
 * same indexed map -- so a picked triangle resolves to a measured face. */
typedef struct occt_face_range
{
  int32_t face_index;     /* 1-based, joins to occt_face_info.index */
  int32_t vertex_start;   /* first vertex, indexing occt_mesh_vertices */
  int32_t vertex_count;
  int32_t triangle_start; /* first TRIANGLE (not int32) in occt_mesh_indices */
  int32_t triangle_count;
} occt_face_range;

/* Which slice of a face-edge map belongs to one face.
 *
 * Shaped like occt_face_range on purpose -- same start/count idiom over a flat
 * array -- because occt_face_info cannot carry a variable-length edge list and a
 * per-face perimeter needs one.
 *
 * Exists to collapse a loop of crossings: getting per-face perimeters by calling
 * occt_shape_sub_shapes(FACE) and then occt_edge_map on each face costs one
 * crossing per face plus one per face again, which was 167 for a 83-face chassis.
 * This is one call. */
typedef struct occt_face_edge_range
{
  int32_t face_index; /* 1-based, joins occt_face_info.index */
  int32_t edge_start; /* first entry in the edge array       */
  int32_t edge_count;
  double  perimeter;  /* sum of this range's edge lengths    */
} occt_face_edge_range;

/* One part in a scene, as the scene sees it. */
typedef struct occt_scene_part
{
  int32_t   index;           /* 0-based, assignment order                        */
  int32_t   face_count;
  int32_t   triangle_count;  /* triangles in the part's own BVH                  */
  int32_t   shares_geometry; /* 1 = BVH reused from a live part, not built anew  */
  occt_bbox bounds;          /* PADDED world bounds -- see below                 */
} occt_scene_part;

/* Two parts whose tessellations overlap.
 *
 * Approximate by nature: the test is triangle-against-triangle, so the answer is
 * only as good as the tessellation. A 0.4 mm deflection cannot resolve a 0.05 mm
 * interference, and reporting one would be a lie. Mesh finer or use a tolerance
 * larger than the deflection. */
typedef struct occt_interference
{
  int32_t first_part;
  int32_t second_part;

  /* One representative overlapping face from each part, 1-based, joining to
   * occt_face_info.index on that part's own shape. */
  int32_t first_face;
  int32_t second_face;

  /* How many faces of each part have at least one overlapping triangle. The
   * useful severity signal: one face touching is a shared mounting surface,
   * fourteen is a part driven through another. */
  int32_t first_faces_hit;
  int32_t second_faces_hit;

  /* A point IN the overlap, from the same triangle pair that named first_face and
   * second_face: the crossing point for a true intersection, the middle of the gap
   * for a tolerance-only hit. World coordinates at the current pose. */
  occt_pnt at;
} occt_interference;

/* The gap between two parts, and the pair of points that realises it. */
typedef struct occt_clearance
{
  int32_t  first_part;
  int32_t  second_part;
  double   distance; /* 0.0 means the tessellations touch or overlap */
  occt_pnt on_first;
  occt_pnt on_second;
} occt_clearance;

/* Approximate shared volume of two parts, from their triangle meshes.
 *
 * WHY THIS IS NOT A BOOLEAN. Measured on a 33-part machine, the exact
 * intersection volume cost 59,706 ms over 32 calls -- and 59,700 ms of that was
 * ONE pathological pair. Everything else in the pipeline together was 2.7 s.
 *
 * The question being asked of this number is "is this a bearing seated in its
 * housing, or a link swallowed by its own actuator", i.e. separating ~0.1% of a
 * part's volume from ~8%. That is an 80x discrimination, and a mesh at any sane
 * deflection resolves it with room to spare. Exactness buys nothing here.
 *
 * METHOD: ray stabbing. The overlap box is gridded resolution x resolution on two
 * axes and integrated EXACTLY along the third, so the only discretisation is the
 * cross-section. Relative error is roughly 1/resolution. */
typedef struct occt_overlap_volume
{
  double    volume; /* 0.0 when the parts do not overlap */
  occt_bbox bounds; /* box of the overlapping region; zeroed when volume is 0 */

  int32_t axis;       /* which axis was integrated exactly (0=x, 1=y, 2=z) */
  int32_t resolution; /* grid used on the other two                        */
  double  cell_area;  /* the quantisation: one cell of the sampling grid   */

  int32_t rays;         /* scanlines integrated                              */
  int32_t rays_skipped; /* skipped on a parity failure -- see below          */
} occt_overlap_volume;

/* What the query actually did. Reported because the whole point of the broad
 * phase is that most pairs never reach the narrow phase, and "it was fast" is
 * not verifiable without the counts. */
typedef struct occt_scene_stats
{
  int32_t parts;
  int32_t triangles;       /* across the whole scene                    */
  int32_t pairs_total;     /* n*(n-1)/2                                 */
  int32_t pairs_rejected;  /* thrown out by the broad phase             */
  int32_t pairs_tested;    /* reached the narrow phase                  */
  int32_t results_found;   /* total, even if capacity truncated the list */
  double  broad_ms;
  double  narrow_ms;
} occt_scene_stats;

/* A continuous clearance check: one rigid motion of a set of parts, from `start` to
 * `end`, against a stationary set. See occt_scene_sweep. Doubles first so the layout
 * has no padding to disagree about across compilers. */
typedef struct occt_sweep_params
{
  occt_pnt origin;    /* a point on the axis; ignored for a translation              */
  occt_pnt axis;      /* direction; need not be unit                                 */
  double   start;     /* radians for a rotation, model units for a translation --    */
  double   end;       /* both RELATIVE TO THE CURRENT POSE; end < start sweeps back  */
  double   threshold; /* required clearance: a distance <= this is a hit             */
  double   tolerance; /* > 0: how far below the floor a dip may go unseen            */
  double   max_step;  /* cap on one step, in the motion's units; 0 = no cap          */
  double   min_step;  /* floor on one step; 0 = none. Trades the no-miss guarantee
                         for at most range / min_step poses -- see occt_scene_sweep */
  double   contact_volume; /* > 0: a pose within threshold is a collision only when
                              some pair shares more than this volume (32 x 32 ray
                              grid); otherwise it is contact, and walked through    */
  int32_t  motion;    /* 0 = rotate about the axis, 1 = translate along it           */
  int32_t  max_steps; /* evaluation budget; 0 = 100000                               */
  int32_t  stop_at_first_hit; /* 0/1                                                 */
  int32_t  refine_minimum;    /* 0/1 -- bracket the minimum to `tolerance`; see below */
} occt_sweep_params;

typedef struct occt_sweep_result
{
  /* Smallest distance EVALUATED, and where. An upper bound on the true minimum. */
  double   min_distance;
  /* CERTIFIED: the true minimum over the range walked is at least this. Together
   * with min_distance it brackets the answer. With refine_minimum the bracket is at
   * most `tolerance` wide; without it the walk only certified the threshold, so the
   * bracket can be wide and says only what that needed. */
  double   min_lower_bound;
  double   min_at;
  occt_pnt on_first;  /* witness on the moving part at min_at, world  */
  occt_pnt on_second; /* witness on the stationary part                 */
  double   first_hit_at; /* first COLLISION (see contact_volume); NaN when none       */
  double   elapsed_ms;
  double   first_touch_at; /* first pose within threshold, collision or not; NaN   */
  int32_t  min_first_part;  /* moving part at the minimum; -1 if none      */
  int32_t  min_second_part; /* stationary part at the minimum              */
  int32_t  hit;             /* 1 when some pose was a collision            */
  int32_t  steps;           /* poses evaluated                             */
  int32_t  truncated;       /* 1 when max_steps ran out before `end`       */
  int32_t  pairs_tested;    /* pair traversals across all steps            */
  int32_t  floored_steps;   /* strides lengthened to min_step: unguaranteed */
  int32_t  contact_poses;   /* within threshold, but under contact_volume   */
} occt_sweep_result;

/* The first closing contact of a translation. See occt_scene_cast. */
typedef struct occt_cast_result
{
  double   travel;     /* distance moved before first contact; max_travel when none */
  occt_pnt at;         /* the contact point, world, on the stationary part          */
  occt_pnt normal;     /* unit normal of the contact, pointing against the travel   */
  double   elapsed_ms;
  int32_t  hit;             /* 1 when a contact was found within max_travel         */
  int32_t  moving_part;     /* -1 when none                                         */
  int32_t  stationary_part;
  int32_t  feature;  /* 0 moving vertex on a face, 1 face onto a stationary vertex,
                        2 edge on edge; -1 when none                               */
  int32_t  pairs_tested;
  int32_t  reserved;
} occt_cast_result;

/* One ray against the exact B-rep. Blittable. */
typedef struct occt_ray_hit
{
  double   distance;   /* along the unit direction from the origin; 0 on a miss   */
  occt_pnt point;      /* the hit, on the surface                                 */
  occt_pnt normal;     /* OUTWARD unit surface normal there, orientation applied  */
  int32_t  face_index; /* 1-based, joins occt_face_info.index; 0 on a miss        */
  int32_t  hit;        /* 0/1                                                     */
} occt_ray_hit;

/* How much of one face can be seen from a direction. Blittable. Fractions of the
 * face's AREA, from area-weighted samples over its trimmed parameter domain. */
typedef struct occt_face_visibility
{
  int32_t face_index; /* 1-based, joins occt_face_info.index                      */
  int32_t samples;    /* in-face samples used; 0 = degenerate, fractions are 0    */
  double  visible;    /* clear line of sight toward +direction, facing or edge-on */
  double  facing;     /* outward normal with a positive component along direction */
} occt_face_visibility;

/* What a shape's cached triangulation currently is. Blittable. Cheap: one walk over
 * the faces reading counts, no copy and no normals -- unlike occt_mesh_create, which
 * snapshots every vertex and evaluates a surface normal at each. */
typedef struct occt_mesh_summary
{
  double  max_deflection; /* largest per-face deflection OCCT recorded; 0 unmeshed */
  int32_t triangles;
  int32_t nodes;
  int32_t faces_meshed;
  int32_t faces_total;
  int32_t remeshed; /* occt_shape_mesh only: 1 if any face's triangulation changed */
  int32_t reserved;
} occt_mesh_summary;

/* ------------------------------------------------------------------ core */

/* One-time process warm-up. Meshes a 1 mm box single-threaded to force the lazy
 * load of the meshing libraries, which otherwise stalls ~20 s when several
 * threads race into it at once. Costs ~80 ms. Call once, from one thread,
 * BEFORE any parallel work. Idempotent. */
OCCT_API occt_status occt_init(void);
OCCT_API int32_t     occt_is_warmed_up(void);

/* How much OCCT prints to the HOST PROCESS'S stdout.
 *
 *   0  failures only
 *   1  warnings and failures     <-- what occt_init sets
 *   2  informational as well
 *   3  everything, including trace
 *
 * OCCT's default is level 2, which for a library is the wrong default: a glTF write
 * with Draco compression emits one "Draco compression time" line per call, and the
 * STEP writer is chattier still. occt_init drops to 1, which keeps the messages that
 * report a degraded result -- "mesh is not encoded as a Draco buffer and has been
 * loaded into a regular buffer" is a warning and means the file is larger than
 * requested -- and discards the commentary.
 *
 * Process-wide, and only effective after occt_init has run at least once, since the
 * default messenger creates its printer lazily. */
OCCT_API occt_status occt_set_message_level(int32_t level);

OCCT_API void        occt_version(int32_t* major, int32_t* minor, int32_t* patch);
OCCT_API const char* occt_version_string(void);

/* UTF-8 description of the most recent failure on THIS thread, or an empty
 * string. Valid until the next shim call on this thread. Never null. */
OCCT_API const char* occt_last_error(void);
OCCT_API void        occt_thread_cleanup(void);

/* ---------------------------------------------------------------- shapes */

OCCT_API void        occt_shape_destroy(occt_shape_t* shape);
OCCT_API occt_status occt_shape_clone(const occt_shape_t* shape, occt_shape_t** out_shape);
OCCT_API occt_status occt_shape_type_of(const occt_shape_t* shape, int32_t* out_type);
OCCT_API occt_status occt_shape_is_null(const occt_shape_t* shape, int32_t* out_is_null);

/* Topological identity, ignoring orientation. Required to de-duplicate seam
 * edges when summing a perimeter. */
OCCT_API occt_status occt_shape_is_same(const occt_shape_t* a,
                                        const occt_shape_t* b,
                                        int32_t*            out_same);

/* Loose bounds via BRepBndLib::Add.
 *
 * NOTE: NOT reliably conservative. On a shape that already carries
 * triangulation this reads the INSCRIBED mesh hull -- a sphere of radius 7
 * measures 13.993560 against a true 14. Anything using this as a rejection test
 * must pad by the mesh deflection, or it can reject a pair that touches. */
OCCT_API occt_status occt_shape_bbox(const occt_shape_t* shape, occt_bbox* out_bbox);

/* How the optimal-bounds search should decide what to skip.
 *
 * AUTO times a sample of faces and chooses, because whether culling pays depends
 * on the per-face solver cost, which varies by three orders of magnitude with
 * surface kind -- measured 2.8 us per face on an analytic part against 4 ms on a
 * NURBS-heavy import. CULL and FLAT exist so the decision can be forced: to test
 * the culling path on geometry where AUTO would decline it, and to override AUTO
 * if it misjudges a real file. */
typedef enum occt_bbox_strategy
{
  OCCT_BBOX_AUTO = 0, /* sample, then choose            */
  OCCT_BBOX_CULL = 1, /* always prove-and-skip          */
  OCCT_BBOX_FLAT = 2  /* always solve every face        */
} occt_bbox_strategy;

/* What the fast optimal-bounds search actually did. The cull rate is the number
 * that matters: it says how much of the per-face solver work was proved
 * unnecessary rather than skipped on a guess. */
typedef struct occt_bbox_stats
{
  int32_t faces_total;
  int32_t faces_evaluated; /* needed the exact per-face solver          */
  int32_t faces_analytic;  /* census: plane/cyl/cone/sphere/torus       */
  int32_t threads_used;
  int32_t strategy_used;   /* occt_bbox_strategy AUTO resolved to       */
  double  prefilter_ms;    /* vertex seed + conservative per-face boxes */
  double  exact_ms;        /* the surviving solver calls               */
} occt_bbox_stats;

/* The EXACT optimal bounding box, computed by proving most faces cannot affect it.
 *
 * BRepBndLib::AddOptimal runs a generic extrema search per face -- 5,266 times on
 * one thread for a real vendor module, which measured 21 s of a 24.8 s
 * occt_measure. But the caller wants the exact box of the SHAPE, not of every
 * face, and that is a far weaker requirement: the global box is set by a handful
 * of outermost faces.
 *
 * So: seed a lower bound from the shape's VERTICES, which lie exactly on it, then
 * bound every face from above with the cheap poles-based box. Any face whose
 * upper bound cannot beat the current best is proved unable to move the answer and
 * is skipped. The survivors get the exact solver, in parallel.
 *
 * The result is BIT-IDENTICAL to AddOptimal -- nothing is approximated, only
 * proved irrelevant. That is also why this needs no closed-form special-casing for
 * analytic surfaces: after the cull there are too few faces left for it to matter.
 *
 * max_threads: 0 = all cores, 1 = serial. Explicit because only the caller knows
 * whether it is already running parts in parallel; an inspect of ONE part is the
 * one place inner threading cannot collide with an outer level.
 *
 * out_stats may be NULL. */
OCCT_API occt_status occt_shape_bbox_optimal_fast(const occt_shape_t* shape,
                                                  int32_t             strategy,
                                                  int32_t             max_threads,
                                                  occt_bbox*          out_bbox,
                                                  occt_bbox_stats*    out_stats);

/* Volume, centre of mass and inertia integrated about a reference point derived
 * from the GEOMETRY, not from the shape's location.
 *
 * BRepGProp::VolumeProperties places its reference at the origin transformed by the
 * shape's location, so its answer depends on whether a part's position is baked
 * into the coordinates or carried as a location -- and it overwrites any
 * GProp_GProps handed to it, so the point cannot be pre-seeded. Two files holding
 * the same 5,266 faces measured 131.7 ppm apart through it.
 *
 * This integrates face by face about the bounding-box centre and accumulates,
 * shifting to the centre of mass once at the end. Same part, same number, however
 * it arrived. out_inertia6 receives [ixx, iyy, izz, ixy, ixz, iyz] about the centre
 * of mass and may be NULL. out_props->area is NOT filled -- use
 * occt_shape_mass_props for that.
 *
 * max_threads: 0 = all cores, 1 = serial. */
OCCT_API occt_status occt_shape_volume_exact(const occt_shape_t* shape,
                                             int32_t             max_threads,
                                             occt_mass_props*    out_props,
                                             double*             out_inertia6);

/* Volume by ADAPTIVE Gauss integration, for comparison against the fixed-order
 * result occt_measure and occt_shape_mass_props return.
 *
 * Exists because a 0.013% volume disagreement was reported against another
 * caller of BRepGProp on the same file, and the two candidate causes -- the
 * quadrature variant, or a different shape out of the reader -- are
 * distinguishable only by measuring them separately. `eps` must be <= 0.001 or
 * OCCT silently reverts to non-adaptive; out_achieved receives the relative
 * error it reports reaching, and may be NULL. */
OCCT_API occt_status occt_shape_volume_adaptive(const occt_shape_t* shape,
                                                double              eps,
                                                double*             out_volume,
                                                double*             out_achieved);

/* Volume, surface area and centre of mass in one pass. */
OCCT_API occt_status occt_shape_mass_props(const occt_shape_t* shape,
                                          occt_mass_props*    out_props);

OCCT_API occt_status occt_shape_count(const occt_shape_t* shape,
                                      int32_t             type,
                                      int32_t*            out_count);

/* Each returned handle is independently owned and must be destroyed. Writes
 * min(count, capacity) handles, reports the true total in out_written. */
OCCT_API occt_status occt_shape_sub_shapes(const occt_shape_t* shape,
                                           int32_t             type,
                                           occt_shape_t**      out_shapes,
                                           int32_t             capacity,
                                           int32_t*            out_written);

/* Rewrites every surface and curve as a B-spline, preserving the geometry exactly.
 *
 * NurbsConvert produces the exact rational B-spline equivalent of an analytic
 * surface -- a cylinder becomes a rational B-spline that IS the same surface -- so
 * measurements are unchanged while every analytic shortcut in the kernel is gone.
 * That combination is what makes it possible to test an integrator on NURBS against
 * an answer that is still known in closed form. */
OCCT_API occt_status occt_make_nurbs(const occt_shape_t* shape, occt_shape_t** out_shape);

/* Sweeps a profile about an axis. `radians` of 0 or 2*pi gives a full revolution.
 *
 * Revolving a FACE yields a solid; a wire yields a shell. The profile must not
 * cross the axis.
 *
 * NOTE for anyone measuring the result: BRepPrimAPI_MakeRevol builds a
 * Geom_SurfaceOfRevolution and does not recognise analytic special cases, so a
 * revolved circular disc is a torus whose faces do NOT report as torus type. That
 * is deliberate here -- it is the only way to get free-form faces on a shape whose
 * volume is still known in closed form, by Pappus: V = 2*pi*d*A. */
OCCT_API occt_status occt_make_revolution(const occt_shape_t* profile,
                                          occt_pnt            axis_origin,
                                          occt_pnt            axis_direction,
                                          double              radians,
                                          occt_shape_t**      out_shape);

/* Groups shapes into a compound with NO boolean. The result aliases the inputs'
 * geometry, so the caller may destroy their handles afterwards.
 *
 * A fuse of overlapping solids merges them into one, so this is the only way to
 * build a compound whose solids overlap -- which is what a multi-body STEP import
 * can be, and the case where a per-solid section clip double-counts material. */
OCCT_API occt_status occt_make_compound(const occt_shape_t* const* shapes,
                                        int32_t                    count,
                                        occt_shape_t**             out_shape);

OCCT_API occt_status occt_shape_translate(const occt_shape_t* shape,
                                          occt_pnt            offset,
                                          occt_shape_t**      out_shape);

/* Rotate `angle` radians about the axis through `origin` along `direction`. */
OCCT_API occt_status occt_shape_rotate(const occt_shape_t* shape,
                                       occt_pnt            origin,
                                       occt_pnt            direction,
                                       double              angle,
                                       occt_shape_t**      out_shape);

/* ------------------------------------------------------------ primitives */

OCCT_API occt_status occt_make_box(occt_pnt corner, double dx, double dy, double dz,
                                   occt_shape_t** out_shape);
OCCT_API occt_status occt_make_cylinder(double radius, double height,
                                        occt_shape_t** out_shape);
OCCT_API occt_status occt_make_sphere(double radius, occt_shape_t** out_shape);
OCCT_API occt_status occt_make_cone(double radius1, double radius2, double height,
                                    occt_shape_t** out_shape);
OCCT_API occt_status occt_make_torus(double major_radius, double minor_radius,
                                     occt_shape_t** out_shape);

OCCT_API occt_status occt_boolean(int32_t             op,
                                  const occt_shape_t* a,
                                  const occt_shape_t* b,
                                  occt_shape_t**      out_shape);

/* Uniform-radius fillet on every edge. */
OCCT_API occt_status occt_fillet_all(const occt_shape_t* shape, double radius,
                                     occt_shape_t** out_shape);

/* Oriented cutting slab: a `thickness`-thick box of side `span`, normal to
 * `axis`, centred on `point`. */
OCCT_API occt_status occt_make_slab(occt_pnt       point,
                                    occt_pnt       axis,
                                    double         span,
                                    double         thickness,
                                    occt_shape_t** out_shape);

/* --------------------------------------------------------------- meshing */

/* Tessellate and snapshot into a standalone triangle soup. Faces are welded
 * per-face only; indices are 0-based, wound counter-clockwise outward. */
OCCT_API occt_status occt_mesh_create(const occt_shape_t*     shape,
                                      const occt_mesh_params* params,
                                      occt_mesh_t**           out_mesh);

OCCT_API void occt_mesh_destroy(occt_mesh_t* mesh);

OCCT_API occt_status occt_mesh_counts(const occt_mesh_t* mesh,
                                      int32_t*           out_vertex_count,
                                      int32_t*           out_triangle_count);

/* Zero-copy views into mesh-owned memory, valid until occt_mesh_destroy.
 * vertices/normals are 3*vertex_count doubles; indices are 3*triangle_count
 * int32s. out_ptr is NULL when absent (normals only). */
OCCT_API occt_status occt_mesh_vertices(const occt_mesh_t* mesh, const double** out_ptr);
OCCT_API occt_status occt_mesh_normals(const occt_mesh_t* mesh, const double** out_ptr);
OCCT_API occt_status occt_mesh_indices(const occt_mesh_t* mesh, const int32_t** out_ptr);

/* Per-face slices of this mesh. */
OCCT_API occt_status occt_mesh_face_ranges(const occt_mesh_t* mesh,
                                           occt_face_range*   out_ranges,
                                           int32_t            capacity,
                                           int32_t*           out_written);

/* Tessellates IN PLACE -- the triangulation is cached on the shape, as always -- and
 * reports what the shape now carries, without building a snapshot.
 *
 * `force` = 0 keeps an existing triangulation that is at least as fine as asked for,
 * which is OCCT's default and why a COARSER request used to silently do nothing.
 * `force` = 1 sets IMeshTools_Parameters::AllowQualityDecrease, so a triangulation
 * that does not match the request is replaced in either direction.
 *
 * out may be NULL. Like any meshing, this changes the triangulation seen through
 * every handle that shares the TShape, and invalidates any scene geometry built from
 * the old one -- a later occt_scene_add builds afresh rather than reusing it. */
OCCT_API occt_status occt_shape_mesh(const occt_shape_t*     shape,
                                     const occt_mesh_params* params,
                                     int32_t                 force,
                                     occt_mesh_summary*      out);

/* The summary alone, meshing nothing. */
OCCT_API occt_status occt_shape_mesh_summary(const occt_shape_t* shape,
                                             occt_mesh_summary*  out);

/* ---------------------------------------------------------- exact rays */

/* A batch of rays against the EXACT B-rep, nearest hit per ray.
 *
 * IntCurvesFace_ShapeIntersector, loaded once for the batch: each ray is intersected
 * with the faces' surfaces and classified against their real boundaries, so a reach,
 * a wall thickness or an escape read off a hit is exact rather than chord-limited.
 *
 * Hits are taken in (min_distance, max_distance] along each unit direction.
 * min_distance exists for rays that START on the shape -- origins sampled from a face
 * would otherwise hit that face at 0 -- so pass a small positive value for those.
 * Directions need not be unit; a zero one fails the call and names the ray.
 * out_hits has `count` entries. Single-threaded. */
OCCT_API occt_status occt_shape_intersect_rays(const occt_shape_t* shape,
                                               const occt_pnt*     origins,
                                               const occt_pnt*     directions,
                                               int32_t             count,
                                               double              min_distance,
                                               double              max_distance,
                                               occt_ray_hit*       out_hits);

/* Per-face visibility from `direction`: the viewer at infinity along +direction,
 * looking back along it.
 *
 * NOT HLR. HLRBRep_Algo reports visible and hidden EDGES; this reports how much of
 * each FACE's area can be seen, which HLR does not integrate. Each face is sampled on
 * a samples x samples grid over its parameter domain, kept inside its trimmed
 * boundary and weighted by the area element; every sample casts an exact ray from
 * just off the surface toward the viewer.
 *
 *   visible  area fraction with a clear line of sight, where the face faces the viewer
 *            OR is edge-on to it. Edge-on counts because a wall parallel to the pull
 *            releases from both sides: hidden-from-both then means an undercut, not
 *            a zero-draft wall.
 *   facing   area fraction whose normal truly points toward the viewer. visible > 0
 *            with facing == 0 is an edge-on (zero-draft) face.
 *
 * Quantised by the sample count -- 1/samples^2 per face -- and exact per sample.
 * Faces are split across up to max_threads threads (0 = all cores), each with its own
 * intersector. Writes one entry per face in ShapeIndexedMap order when capacity
 * allows; out_written always receives the face count, so call with capacity 0 to
 * size the buffer. */
OCCT_API occt_status occt_shape_visible_faces(const occt_shape_t*   shape,
                                              occt_pnt              direction,
                                              int32_t               samples,
                                              int32_t               max_threads,
                                              occt_face_visibility* out_faces,
                                              int32_t               capacity,
                                              int32_t*              out_written);

/* -------------------------------------------------------------- metrology */

/* Volume, area, centroid, bounds, inertia and all counts in one call.
 * `optimal_bounds` selects AddOptimal (correct for NURBS) over Add. */
OCCT_API occt_status occt_measure(const occt_shape_t* shape,
                                  int32_t             optimal_bounds,
                                  occt_measure_t*     out);

/* Tighter than occt_shape_bbox: re-evaluates curved geometry instead of
 * accepting the tessellation hull.
 *
 * use_triangulation = 0 is EXACT. Passing 1 reads the mesh and is INFLATED --
 * measured 14.030402 for a sphere of radius 7 against a true 14 -- so it is for
 * prefiltering only, never for a reported dimension. */
OCCT_API occt_status occt_shape_bbox_optimal(const occt_shape_t* shape,
                                             int32_t             use_triangulation,
                                             occt_bbox*          out_bbox);

/* Wireframe properties. NOTE: `area` carries total EDGE LENGTH and `volume` is
 * always zero -- OCCT reuses one accumulator for length, area and volume, so
 * the field names cannot all be right at once. */
OCCT_API occt_status occt_shape_linear_props(const occt_shape_t* shape,
                                             occt_mass_props*    out_props);

OCCT_API occt_status occt_shape_surface_area(const occt_shape_t* shape, double* out_area);

/* Minimum distance. Zero means touching OR interpenetrating; DistShapeShape
 * cannot tell those apart. out_point_on_a/b may be NULL. */
OCCT_API occt_status occt_distance(const occt_shape_t* a,
                                   const occt_shape_t* b,
                                   double*             out_distance,
                                   occt_pnt*           out_point_on_a,
                                   occt_pnt*           out_point_on_b);

OCCT_API occt_status occt_shape_is_valid(const occt_shape_t* shape, int32_t* out_is_valid);

/* Edges whose face count is not 2, with coordinates. out_open and
 * out_nonmanifold receive full tallies regardless of capacity, and may be
 * NULL. */
OCCT_API occt_status occt_topology_defects(const occt_shape_t* shape,
                                           occt_topo_defect*   out_defects,
                                           int32_t             capacity,
                                           int32_t*            out_written,
                                           int32_t*            out_open,
                                           int32_t*            out_nonmanifold);

/* Planar cross-section; result is a compound of section edges. */
OCCT_API occt_status occt_section_plane(const occt_shape_t* shape,
                                        occt_pnt            origin,
                                        occt_pnt            normal,
                                        occt_shape_t**      out_shape);

/* Area, both second moments, polar term and both section moduli at one plane. */
OCCT_API occt_status occt_section_props(const occt_shape_t*   shape,
                                        occt_pnt              point,
                                        occt_pnt              axis,
                                        occt_section_props_t* out);

/* Samples `samples` planes along `axis`, skipping the grazing ends, and returns
 * the one with the smallest section modulus. out_position may be NULL. */
OCCT_API occt_status occt_weakest_section(const occt_shape_t*   shape,
                                          occt_pnt              axis,
                                          int32_t               samples,
                                          occt_section_props_t* out,
                                          double*               out_position);

/* Section properties by CLIPPING THE TRIANGULATION with the plane, rather than
 * cutting a slab and integrating its volume.
 *
 * O(T) per plane and no kernel call. The boolean path costs one
 * BRepAlgoAPI_Common per plane, which made occt_weakest_section at 5 samples
 * across 33 parts into 165 booleans and 7.1 s.
 *
 * Two failure modes disappear rather than being fixed:
 *   - No finite slab, so a part far from the origin cannot fall outside the
 *     cutting box. That is what made 12 of 33 parts return nothing.
 *   - No slab thickness, so there is no A*t^2/12 correction to get wrong.
 *
 * LIMITATION: exact to the TESSELLATION, not to the B-rep. On a curved outline
 * the deflection shows up as chord-vs-arc error in the area. Prefer
 * occt_section_props for a reported dimension on a curved profile; prefer this
 * for a sweep. Requires an existing triangulation and fails without one. */
OCCT_API occt_status occt_section_props_mesh(const occt_shape_t*   shape,
                                             occt_pnt              point,
                                             occt_pnt              axis,
                                             occt_section_props_t* out);

OCCT_API occt_status occt_weakest_section_mesh(const occt_shape_t*   shape,
                                               occt_pnt              axis,
                                               int32_t               samples,
                                               occt_section_props_t* out,
                                               double*               out_position);

/* -------------------------------------------------------- bores and edges */

/* Cylindrical faces within the diameter range. Filters on surface kind and
 * radius before any integration, which is what keeps a large assembly
 * affordable. `face_budget` caps faces examined; 0 means all. */
OCCT_API occt_status occt_bores(const occt_shape_t* shape,
                                double              min_diameter,
                                double              max_diameter,
                                int32_t             face_budget,
                                occt_bore*          out_bores,
                                int32_t             capacity,
                                int32_t*            out_written,
                                int32_t*            out_faces_scanned);

OCCT_API occt_status occt_edge_map(const occt_shape_t* shape,
                                   occt_edge_info*     out_edges,
                                   int32_t             capacity,
                                   int32_t*            out_written);

/* -------------------------------------------------------------- face map */

OCCT_API occt_status occt_face_count(const occt_shape_t* shape, int32_t* out_count);

/* Bulk per-face classification in one crossing. */
OCCT_API occt_status occt_face_map(const occt_shape_t* shape,
                                   occt_face_info*     out_faces,
                                   int32_t             capacity,
                                   int32_t*            out_written);

/* Every face's edges, flat, with a range per face.
 *
 * Two parallel outputs, each with its own capacity and its own true total, so a
 * caller can size in one pass and fill in a second. Either buffer may be NULL with
 * capacity 0 to count only.
 *
 * An edge shared by two faces APPEARS IN BOTH RANGES -- that is what a per-face
 * perimeter requires -- but carries the same `index` in each, which is the global
 * 1-based index from occt_edge_map. So summing every range's perimeter
 * double-counts shared edges, deliberately, while joining on `index` still
 * identifies one edge.
 *
 * Within a single face each distinct edge appears ONCE. A closed surface's seam
 * bounds its face twice in parameter space, and counting it twice would inflate a
 * cylinder's face perimeter by the seam length -- the same defect that once read a
 * cube's 12 edges as 240 mm instead of 120. */
OCCT_API occt_status occt_face_edge_map(const occt_shape_t*   shape,
                                        occt_edge_info*       out_edges,
                                        int32_t               edge_capacity,
                                        int32_t*              out_edges_total,
                                        occt_face_edge_range* out_ranges,
                                        int32_t               range_capacity,
                                        int32_t*              out_ranges_total);

/* -------------------------------------------------------------- exchange */

/* `path` is UTF-8 on every platform, including Windows. */
OCCT_API occt_status occt_step_read(const char* path, occt_shape_t** out_shape);
OCCT_API occt_status occt_step_write(const occt_shape_t* shape, const char* path);
OCCT_API occt_status occt_iges_read(const char* path, occt_shape_t** out_shape);
OCCT_API occt_status occt_stl_write(const occt_shape_t* shape, const char* path,
                                    int32_t ascii);
OCCT_API occt_status occt_brep_read(const char* path, occt_shape_t** out_shape);
OCCT_API occt_status occt_brep_write(const occt_shape_t* shape, const char* path);

/* BINARY BREP, via BinTools rather than BRepTools.
 *
 * Same geometry, same lossless round-trip, but the ASCII reader parses every
 * coordinate as text: 10.9 s of CPU went into that on a 33-part read. There is no
 * accuracy question -- both write full double precision -- so for a cache or an
 * internal handoff this is a straight win.
 *
 * MEASURED, on a filleted plate with 12 bores: read 29.16 ms ASCII vs 0.84 ms
 * binary (35x), and 1,663,964 bytes vs 57,709 (29x smaller). The size win comes
 * from B-spline poles, which ASCII writes as ~20 characters each. A TRIVIAL
 * analytic shape with round coordinates can go the other way (3,574 vs 5,802
 * bytes) -- but real parts carry fillets and imported surfaces, so binary wins on
 * both counts in practice.
 *
 * With triangles included the file also carries the tessellation, which removes
 * meshing from the reader entirely: 5.02 ms against 74.28 ms to read and re-mesh.
 *
 * NOT interchangeable with the ASCII form: occt_brep_read cannot read a binary
 * file and vice versa. The reader here checks the format and says which it found
 * rather than failing with a parse error twelve megabytes in. */
OCCT_API occt_status occt_binbrep_read(const char* path, occt_shape_t** out_shape);
OCCT_API occt_status occt_binbrep_write(const occt_shape_t* shape, const char* path,
                                        int32_t with_triangles);

/* glTF / GLB export of a named, optionally coloured shape set.
 *
 * `rgba` is NULL, or 4*count doubles of sRGB + alpha in [0,1]. A negative red
 * channel leaves that part uncoloured. Values are sRGB -- the same numbers
 * build123d's Color holds. Do NOT pre-convert to linear: the shim passes them
 * as Quantity_TOC_sRGB and OCCT does the transform.
 *
 * `draco` is NULL, or Draco compression settings. NULL and {enabled = 0} both mean
 * uncompressed, which is what every build before 8.0.1-alpha.17 produced.
 *
 * Requesting compression from an OCCT built without USE_DRACO=ON is a clean
 * failure, not a silent fallback: RWGltf_CafWriter::Perform reports "cannot use
 * Draco compression, Draco library missing" and returns false, which surfaces here
 * as OCCT_ERR_IO. Use occt_has_draco to ask before offering the option. */
OCCT_API occt_status occt_glb_write(const occt_shape_t* const* shapes,
                                    const char* const*         names,
                                    const double*              rgba,
                                    int32_t                    count,
                                    const char*                path,
                                    int32_t                    binary,
                                    const occt_mesh_params*    params,
                                    const occt_draco_params*   draco);

/* ------------------------------------------------------ glTF / GLB import */

/* One imported part: a single glTF NODE, flattened to a triangle soup in WORLD
 * space. Blittable.
 *
 * Counts only -- the arrays themselves come from the occt_gltf_part_* views
 * below, which are zero-copy and stay valid until occt_gltf_scene_destroy. */
typedef struct occt_gltf_part_info
{
  int32_t vertex_count;
  int32_t triangle_count;
  int32_t has_normals; /* 0/1 -- absent when the file authored none          */
  int32_t has_color;   /* 0/1 -- absent when the node carries no XCAF colour */
  double  color[4];    /* sRGB + alpha in [0,1]; undefined when has_color==0 */
} occt_gltf_part_info;

/* Reads a .glb or .gltf into a flat list of parts, one per leaf node.
 *
 * FOUR THINGS THIS DELIBERATELY DOES, each of which is silent breakage if it
 * does not happen. All four are verified by the self-test round-trip rather
 * than assumed.
 *
 * 1. DRACO. Decoding lives in RWGltf_TriangulationReader.cxx behind the same
 *    #ifdef HAVE_DRACO that gates the writer, in the same toolkit (TKDEGLTF),
 *    linked against the same draco.lib. So occt_has_draco answers for the
 *    reader too -- there is no separate reader capability to query. Without it
 *    the read fails with "refers to Draco data that cannot be decoded" rather
 *    than returning empty geometry.
 *
 * 2. WORLD SPACE. Positions have the node's accumulated transform applied.
 *    XCAFPrs_DocumentNode::Location carries the full chain from the root, and
 *    the shape is Moved() by it before its triangulation is read, so nothing
 *    is left in local coordinates. Handing back local coordinates renders as
 *    every part stacked at the origin, which looks like a real machine and is
 *    therefore worse than an obvious failure.
 *
 * 3. NAMES VERBATIM. The node name is copied byte for byte from TDataStd_Name,
 *    instance label first and product label as fallback -- the same
 *    InstanceOrProduct rule occt_glb_write uses for its mesh names, which is
 *    what makes a write/read round-trip name-stable.
 *
 * 4. UNITS UNCHANGED. SetSystemLengthUnit is NOT called, and that is a
 *    decision rather than an omission. RWMesh_CoordinateSystemConverter scales
 *    only when BOTH units are positive (verified in Init: myHasScale is set
 *    inside `if (theInputLengthUnit > 0.0 && theOutputLengthUnit > 0.0)`), and
 *    the system unit defaults to -1.0 = UNDEFINED. RWGltf_CafReader sets the
 *    FILE unit to 1.0 because glTF nominally means metres, so setting a system
 *    unit of 0.001 here is exactly the 1000x error: it would scale a file the
 *    writer never scaled on the way out. occt_glb_write leaves the writer's
 *    input unit undefined for the same reason, so the pair is symmetric and a
 *    round-trip returns millimetres in and millimetres out.
 *
 *    The Y-up/Z-up conversion IS applied, by both sides, and likewise cancels.
 */
OCCT_API occt_status occt_gltf_read(const char* path, occt_gltf_scene_t** out_scene);

OCCT_API void        occt_gltf_scene_destroy(occt_gltf_scene_t* scene);

OCCT_API occt_status occt_gltf_scene_count(const occt_gltf_scene_t* scene, int32_t* out_count);

OCCT_API occt_status occt_gltf_part(const occt_gltf_scene_t* scene,
                                    int32_t                  index,
                                    occt_gltf_part_info*     out_info);

/* Zero-copy views into scene-owned memory, valid until occt_gltf_scene_destroy.
 *
 * positions/normals are 3*vertex_count floats; indices are 3*triangle_count
 * uint32s, 0-based within THIS part. Floats rather than doubles: this feeds a
 * viewport, and glTF itself stores float32, so widening would invent precision
 * the file never had.
 *
 * occt_gltf_part_normals yields NULL when has_normals is 0.
 * occt_gltf_part_name is NUL-terminated UTF-8, never NULL -- an unnamed node
 * gives an empty string, which is distinguishable from a missing part. */
OCCT_API occt_status occt_gltf_part_positions(const occt_gltf_scene_t* scene,
                                              int32_t                  index,
                                              const float**            out_ptr);

OCCT_API occt_status occt_gltf_part_normals(const occt_gltf_scene_t* scene,
                                            int32_t                  index,
                                            const float**            out_ptr);

OCCT_API occt_status occt_gltf_part_indices(const occt_gltf_scene_t* scene,
                                            int32_t                  index,
                                            const uint32_t**         out_ptr);

OCCT_API occt_status occt_gltf_part_name(const occt_gltf_scene_t* scene,
                                         int32_t                  index,
                                         const char**             out_ptr);

/* 1 if the linked OCCT was built with Draco, 0 otherwise.
 *
 * Compiled from the same #ifdef HAVE_DRACO that gates the writer, so it reports
 * what the binary can actually do rather than what the build script intended. */
OCCT_API int32_t occt_has_draco(void);

/* ----------------------------------------------------------------- scenes */

/* An interference scene: N parts, each tessellated once and given its own BVH,
 * queried pairwise.
 *
 * This exists because the obvious implementation is quadratic in the WRONG
 * variable. Calling BRepExtrema_ShapeProximity or a boolean per pair rebuilds
 * both parts' triangle sets and both BVHs every time, so a part appearing in 20
 * candidate pairs is tessellated and BVH'd 20 times. Measured on a 33-part
 * machine: 15 s for the boolean sweep and 32 s for the gap sweep.
 *
 * Building each part's BVH ONCE and reusing it across every pair it appears in
 * makes construction linear in the part count, and an AABB broad phase then
 * keeps the pair count down to the ones that could plausibly touch. */
OCCT_API occt_status occt_scene_create(occt_scene_t** out_scene);
OCCT_API void        occt_scene_destroy(occt_scene_t* scene);

/* Adds a part, building its BVH unless a live one can be shared.
 *
 * The shape is tessellated if it is not already; pass NULL params to reuse an
 * existing triangulation and fail if there is none. The scene holds a COPY of
 * the TopoDS_Shape, so the caller may destroy its handle afterwards.
 *
 * SHARING. Built geometry is cached process-wide, keyed on the TShape and on the
 * exact triangulation objects its faces carry. Adding a part whose TShape and
 * triangulations match a part live in ANY scene reuses that part's vertices,
 * triangles and BVH instead of building them: a second scene of the same parts, or
 * a second instance of a part in one scene, costs a face walk. A rigid root location
 * is carried by the part rather than baked into its vertices, so differently
 * located instances of one TShape share too. Re-meshing replaces the triangulation
 * objects, so it can never be served stale geometry. occt_scene_part reports which.
 *
 * `padding` inflates this part's broad-phase box on every side. It must be at
 * least the mesh deflection, because a triangulated bounding box reads the
 * INSCRIBED hull and can come out under the true envelope -- an unpadded box can
 * therefore reject a pair that genuinely touches. Pass a negative value to take
 * the linear deflection as the padding, which is the right default. */
OCCT_API occt_status occt_scene_add(occt_scene_t*           scene,
                                    const occt_shape_t*     shape,
                                    const occt_mesh_params* params,
                                    double                  padding,
                                    int32_t*                out_index);

OCCT_API occt_status occt_scene_count(const occt_scene_t* scene, int32_t* out_count);

OCCT_API occt_status occt_scene_part_info(const occt_scene_t* scene,
                                          int32_t             index,
                                          occt_scene_part*    out_part);

/* Pairs whose tessellations overlap within `tolerance`.
 *
 * tolerance 0 tests for exact triangle intersection. A POSITIVE tolerance
 * reports near-touching as overlap, which is usually what a clash report wants,
 * because a nominally-flush joint tessellates to triangles a few microns apart
 * and reporting it as clashing is noise.
 *
 * Writes min(found, capacity) results and reports the true total in out_stats.
 * out_stats may be NULL. */
OCCT_API occt_status occt_scene_overlaps(occt_scene_t*      scene,
                                         double             tolerance,
                                         occt_interference* out_results,
                                         int32_t            capacity,
                                         int32_t*           out_written,
                                         occt_scene_stats*  out_stats);

/* Minimum distance between every pair closer than `max_distance`.
 *
 * The cutoff is not a post-filter: it seeds the BVH traversal's incumbent
 * distance, so a pair further apart than this is abandoned high in the tree
 * instead of being resolved exactly and then discarded. Passing a small cutoff
 * is therefore much faster than passing a large one, which is the opposite of
 * how a filter behaves and is the reason this is a parameter rather than
 * something the caller does afterwards. */
OCCT_API occt_status occt_scene_clearances(occt_scene_t*     scene,
                                           double            max_distance,
                                           occt_clearance*   out_results,
                                           int32_t           capacity,
                                           int32_t*          out_written,
                                           occt_scene_stats* out_stats);

/* --- posing a scene, for a swept-range clearance check ----------------------
 *
 * Sets one part's placement RELATIVE TO THE GEOMETRY AS ADDED, replacing any
 * previous placement rather than composing with it. A sweep steps a joint through
 * its range and back to rest; composing would drift instead of returning.
 *
 * Rotation of `radians` about the axis through `origin` along `axis`, then
 * `translation`. Pass radians 0 for a pure translation.
 *
 * COST: O(1). The BVH is built once at the rest pose and never rebuilt; a part
 * stores a rigid transform, and every query maps one part into the other's frame as
 * it traverses -- node boxes re-boxed through the relative rotation, leaf triangles
 * transformed three vertices at a time. This used to rebuild the moved part's BVH,
 * 2.5 ms a pose on the assembly gate.
 *
 * The part's broad-phase box is refreshed lazily, on the next query or an explicit
 * occt_scene_refit, from at most 32 BVH nodes. A rotated box is conservative -- it
 * can only grow -- so posing never costs a missed pair. */
OCCT_API occt_status occt_scene_set_placement(occt_scene_t* scene,
                                              int32_t       part_index,
                                              occt_pnt      origin,
                                              occt_pnt      axis,
                                              double        radians,
                                              occt_pnt      translation);

OCCT_API occt_status occt_scene_reset_placement(occt_scene_t* scene, int32_t part_index);

/* Refreshes every posed part's transform and box now, and reports how many needed
 * it. Optional -- queries refit themselves. Nothing is rebuilt; the name is kept for
 * compatibility. out_rebuilt may be NULL. */
OCCT_API occt_status occt_scene_refit(occt_scene_t* scene, int32_t* out_rebuilt);

/* Approximate shared volume of two parts, and the box of the overlap region.
 *
 * `resolution` is the grid on the two non-integrated axes; 4..1024. Cost is
 * O(resolution^2 * log T) and relative error is roughly 1/resolution, so 64 is a
 * good default and 128 is plenty for a reported figure.
 *
 * out->rays_skipped counts scanlines abandoned because the crossing count was ODD
 * for one of the meshes, which means the ray grazed an edge and its interval
 * pairing would have been meaningless. A few are normal. A large fraction means
 * the input is not watertight, and the volume is then an underestimate rather than
 * an answer -- check it before trusting a small result. */
OCCT_API occt_status occt_scene_overlap_volume(occt_scene_t*        scene,
                                               int32_t              first,
                                               int32_t              second,
                                               int32_t              resolution,
                                               occt_overlap_volume* out);

/* Minimum distance between two specific parts, ignoring the broad phase.
 * out_on_first and out_on_second may be NULL. Reports max_distance when the
 * parts are further apart than the cutoff. */
OCCT_API occt_status occt_scene_distance(occt_scene_t* scene,
                                         int32_t       first,
                                         int32_t       second,
                                         double        max_distance,
                                         double*       out_distance,
                                         occt_pnt*     out_on_first,
                                         occt_pnt*     out_on_second);

/* Clearance between a MOVING set and a STATIONARY set, in one call.
 *
 * Every (moving, stationary) pair within `max_distance`, with the same broad phase
 * and cutoff-seeded traversal as occt_scene_clearances -- which is what replaces
 * |M| x |S| occt_scene_distance calls per pose. first_part is always the moving part.
 *
 * `stationary` may be NULL with count 0 to mean every part not in `moving`. A part
 * listed in both is treated as moving: one part cannot be on both sides of a motion.
 * Writes min(found, capacity); out_stats (may be NULL) carries the true total, and
 * its pairs_total is |M| x |S| rather than n(n-1)/2. */
OCCT_API occt_status occt_scene_clearances_between(occt_scene_t*     scene,
                                                   const int32_t*    moving,
                                                   int32_t           moving_count,
                                                   const int32_t*    stationary,
                                                   int32_t           stationary_count,
                                                   double            max_distance,
                                                   occt_clearance*   out_results,
                                                   int32_t           capacity,
                                                   int32_t*          out_written,
                                                   occt_scene_stats* out_stats);

/* Continuous clearance over a motion: the moving set rotates about (or translates
 * along) one axis from params->start to params->end, on top of its current pose,
 * against the stationary set. Sets as for occt_scene_clearances_between.
 *
 * METHOD: conservative advancement. At each pose the set-to-set distance d is
 * found exactly (to the mesh); nothing in the moving set travels faster than L per
 * unit parameter -- its greatest radius from the axis for a rotation, 1 for a
 * translation -- so the distance cannot cross threshold -/+ tolerance within
 * (|d - threshold| + tolerance) / L, and the walk takes that step. Long strides in
 * free space and through a violation, short ones only near the threshold, and no
 * sample spacing to guess.
 *
 * refine_minimum = 1 then brackets the minimum distance itself to `tolerance`, by
 * splitting only the intervals whose certified floor is still below the best
 * distance (Piyavskii-Shubert). Stepping cannot do that affordably: on a steady
 * approach every step would be tolerance / L.
 *
 * With threshold 0, a stretch where the parts overlap reads distance 0 throughout,
 * which carries no information, so the walk crosses it at tolerance / L a step. Stop
 * at the first hit, or use a positive threshold, when overlap is expected.
 *
 * SLIDING FITS. A shaft turning in its bore sits at distance zero for the whole
 * range, which the pure walk can only crawl through. Two parameters change that:
 *   min_step       floors every stride. The walk then takes at most range/min_step
 *                  poses, and a collision narrower than min_step can be stepped
 *                  over; floored_steps counts the strides that lost the guarantee.
 *   contact_volume makes a pose within threshold a collision only when some pair
 *                  shares more than this volume, so the fit's mesh sliver reads as
 *                  contact (contact_poses) while a part driven into another does
 *                  not. first_hit_at then lags first contact by however far the
 *                  motion must go to accumulate that volume; first_touch_at is the
 *                  first pose within threshold of any kind.
 * For a TRANSLATION prefer occt_scene_cast, which is exact and one call.
 *
 * Each step's search is seeded twice: by the last distance plus the furthest
 * anything could have moved, which bounds it from above, and by re-measuring the
 * last closest triangle pair at the new pose (closest-feature tracking), which is
 * usually within a hair of the answer.
 *
 * GUARANTEES, over the range actually walked (the whole range unless stopped or
 * truncated): no dip more than `tolerance` below the threshold is missed;
 * first_hit_at is where the first sample came within threshold, so first contact is
 * within tolerance / L before it; and the true minimum lies in
 * [min_lower_bound, min_distance].
 *
 * The moving parts' placements are not modified. Mesh accuracy applies as for every
 * scene query: this is exact to the tessellation, not to the B-rep. */
OCCT_API occt_status occt_scene_sweep(occt_scene_t*            scene,
                                      const int32_t*           moving,
                                      int32_t                  moving_count,
                                      const int32_t*           stationary,
                                      int32_t                  stationary_count,
                                      const occt_sweep_params* params,
                                      occt_sweep_result*       out);

/* EXACT directional distance: how far the moving set can translate along
 * `direction` before it first touches the stationary set, and where. Sets as for
 * occt_scene_clearances_between; placements are not modified.
 *
 * Exact to the tessellation, with no stepping and no tolerance: two polyhedra under
 * translation first meet vertex-to-face or edge-to-edge, so the answer is the least
 * of vertex rays cast both ways and edge-edge crossings, found over the BVHs with
 * node boxes swept along the motion and pairs opened earliest-first.
 *
 * ONLY CLOSING CONTACTS COUNT. A face can stop the motion only if it faces into it,
 * and a vertex only on a face's interior; edge-on-edge needs both faces facing. So
 * surfaces that run parallel to the motion -- a pin's side in its bore, a slide on
 * its rail -- never stop it, touching or not, and a sliding fit is one call rather
 * than a crawl. The flip side: a moving set that already interpenetrates the
 * stationary one is not stopped by that overlap, only by the next closing contact.
 * Closed, consistently oriented meshes are assumed.
 *
 * travel is max_travel and hit 0 when nothing is struck within it; travel 0 with
 * hit 1 means blocked at the start. */
OCCT_API occt_status occt_scene_cast(occt_scene_t*     scene,
                                     const int32_t*    moving,
                                     int32_t           moving_count,
                                     const int32_t*    stationary,
                                     int32_t           stationary_count,
                                     occt_pnt          direction,
                                     double            max_travel,
                                     occt_cast_result* out);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* OCCT_SHIM_H */
