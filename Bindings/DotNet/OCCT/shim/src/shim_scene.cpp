// shim_scene.cpp -- interference, clearance and swept clearance over a whole assembly.
//
// WHY THIS FILE EXISTS
//
// The obvious implementation is quadratic in the wrong variable. Both
// BRepExtrema_ShapeProximity and a per-pair boolean rebuild their operands'
// triangle sets and BVHs on every call, so a part appearing in 20 candidate pairs
// is tessellated and BVH-built 20 times. Measured on a 33-part machine: 15 s for
// the boolean sweep and 32 s for the gap sweep, and both scale with pairs rather
// than parts.
//
// Here each part's triangles are gathered once into a BVH (the BLAS) and reused
// across every pair the part takes part in, so BVH construction is linear in the
// part count. An AABB broad phase over the padded part boxes (the TLAS role)
// removes the pairs that cannot touch before any triangle work happens at all.
//
// THE BVH IS BUILT ONCE, AT THE REST POSE, AND NEVER AGAIN.
//
// A pose used to rebuild the moved part's BRepExtrema_TriangleSet: 2.5 ms per
// SetPlacement on the assembly gate, and 2.5x slower again when several scenes were
// posed in parallel. That rebuild was allocation-heavy -- the triangle set keeps an
// NCollection_DataMap entry per triangle, one heap node each -- which is the likely
// reason it did not scale across threads; it was never isolated, because the rebuild
// is gone rather than fixed. Now each part carries a rigid transform, and every query
// maps one part INTO THE OTHER'S FRAME as it traverses: node boxes are re-boxed
// through the relative rotation, and leaf triangles are transformed three vertices
// at a time. A pose is a matrix store.
//
// The geometry itself -- vertices, triangles, BVH -- is immutable after it is built,
// and SHARED: a process-wide cache keyed on the TShape and its triangulations hands
// the same built geometry to a second scene of the same parts, or to a second
// instance of a part within one scene. A shape's own root location is folded into
// the part's transform rather than baked into its vertices, so two located
// instances of one TShape share one BVH as well.
//
// OCCT's BRepExtrema_OverlapTool is no longer used here. It reads its operands'
// vertices directly, so there is nowhere to apply a transform, and it cannot be
// told where an overlap is. Its role is taken by the triangle predicates below,
// which the distance query already needed.

#include "shim_common.hpp"

#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Tool.hxx>
#include <BVH_LinearBuilder.hxx>
#include <BVH_PrimitiveSet.hxx>
#include <BVH_Tools.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_TShape.hxx>
#include <gp.hxx>
#include <gp_Ax1.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace
{

using Vec3 = BVH_Vec3d;
using Tree = BVH_Tree<double, 3>;

constexpr double kInfinity = std::numeric_limits<double>::infinity();

// What tolerance zero means: within Precision::Confusion(), OCCT's own distance for "the
// same point". Contact decided by EXACT signs -- which is what OverlapTool did, and what
// this file did too at first -- is a coin toss for faces made flush through placements:
// rounding of 1e-15 puts one face on either side of the other's plane. Measured on 40
// flush contacts reached through rotated placements, each version missed 2, and not the
// same 2. The flip is where 48 touching pairs became 26 on a real assembly. Within 1e-7
// is a superset of both, and deterministic.
constexpr double kContact   = 1.0e-7;
constexpr double kContactSq = kContact * kContact;

// ------------------------------------------------------------------ transforms

// A rigid motion, x -> R x + t. Kept apart from gp_Trsf because every traversal step
// applies one, and gp_Trsf carries a scale factor and a form tag that would both have
// to be honoured on each call.
//
// RIGID ONLY. Distances are invariant under it, which is what lets a query run in
// either part's frame and report the same number; a scaled or mirrored location is
// baked into the vertices instead (see add_geometry).
struct rigid
{
  double r[9]     = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0}; // row-major
  double t[3]     = {0.0, 0.0, 0.0};
  bool   identity = true;

  Vec3 apply(const Vec3& p) const
  {
    if (identity)
    {
      return p;
    }

    return Vec3((r[0] * p.x()) + (r[1] * p.y()) + (r[2] * p.z()) + t[0],
                (r[3] * p.x()) + (r[4] * p.y()) + (r[5] * p.z()) + t[1],
                (r[6] * p.x()) + (r[7] * p.y()) + (r[8] * p.z()) + t[2]);
  }

  Vec3 rotate(const Vec3& v) const
  {
    if (identity)
    {
      return v;
    }

    return Vec3((r[0] * v.x()) + (r[1] * v.y()) + (r[2] * v.z()),
                (r[3] * v.x()) + (r[4] * v.y()) + (r[5] * v.z()),
                (r[6] * v.x()) + (r[7] * v.y()) + (r[8] * v.z()));
  }

  rigid inverse() const
  {
    if (identity)
    {
      return *this;
    }

    rigid out;
    out.identity = false;

    // R^-1 = R^T for a rotation, which is also why this stays exact rather than
    // accumulating the error a general 3x3 inverse would.
    out.r[0] = r[0];
    out.r[1] = r[3];
    out.r[2] = r[6];
    out.r[3] = r[1];
    out.r[4] = r[4];
    out.r[5] = r[7];
    out.r[6] = r[2];
    out.r[7] = r[5];
    out.r[8] = r[8];

    for (int i = 0; i < 3; ++i)
    {
      out.t[i] = -((out.r[3 * i] * t[0]) + (out.r[(3 * i) + 1] * t[1]) + (out.r[(3 * i) + 2] * t[2]));
    }

    return out;
  }
};

// a * b: apply b, then a.
rigid compose(const rigid& a, const rigid& b)
{
  if (b.identity)
  {
    return a;
  }

  if (a.identity)
  {
    return b;
  }

  rigid out;
  out.identity = false;

  for (int i = 0; i < 3; ++i)
  {
    for (int j = 0; j < 3; ++j)
    {
      out.r[(3 * i) + j] = (a.r[3 * i] * b.r[j]) + (a.r[(3 * i) + 1] * b.r[3 + j])
                           + (a.r[(3 * i) + 2] * b.r[6 + j]);
    }

    out.t[i] = (a.r[3 * i] * b.t[0]) + (a.r[(3 * i) + 1] * b.t[1]) + (a.r[(3 * i) + 2] * b.t[2])
               + a.t[i];
  }

  return out;
}

// False when `trsf` is not a proper rigid motion -- a scale, or a mirror.
bool from_trsf(const gp_Trsf& trsf, rigid& out)
{
  out = rigid();

  if (trsf.Form() == gp_Identity)
  {
    return true;
  }

  if (trsf.IsNegative() || std::abs(trsf.ScaleFactor() - 1.0) > 1.0e-12)
  {
    return false;
  }

  bool identity = true;

  for (int i = 0; i < 3; ++i)
  {
    for (int j = 0; j < 3; ++j)
    {
      out.r[(3 * i) + j] = trsf.Value(i + 1, j + 1);
      identity = identity && out.r[(3 * i) + j] == (i == j ? 1.0 : 0.0);
    }

    out.t[i] = trsf.Value(i + 1, 4);
    identity = identity && out.t[i] == 0.0;
  }

  // A pose that composes back to exactly the identity is treated as one, so the rest
  // pose keeps its exact boxes rather than a re-boxed copy of them.
  out.identity = identity;
  return true;
}

// Axis-aligned box of a transformed box.
//
// Conservative by construction: the centre moves exactly and the half-extents grow
// by |R|, so the result always CONTAINS the moved box, and is exact for any rotation
// that permutes axes. It is looser than the moved box for any other angle -- up to
// sqrt(3) at 45 degrees on every axis -- which costs traversal work but never a
// missed pair.
//
// Widened by a few ulps. Round-tripping a corner through centre and extent can land
// it one ulp INSIDE the true box, and a box one ulp too small rejects a flush
// contact at tolerance zero.
void transform_box(const rigid& transform,
                   const Vec3&  lo,
                   const Vec3&  hi,
                   Vec3&        out_lo,
                   Vec3&        out_hi)
{
  if (transform.identity)
  {
    out_lo = lo;
    out_hi = hi;
    return;
  }

  const Vec3 centre = transform.apply((lo + hi) * 0.5);
  const Vec3 half   = (hi - lo) * 0.5;
  const double* r   = transform.r;

  const Vec3 extent(
    (std::abs(r[0]) * half.x()) + (std::abs(r[1]) * half.y()) + (std::abs(r[2]) * half.z()),
    (std::abs(r[3]) * half.x()) + (std::abs(r[4]) * half.y()) + (std::abs(r[5]) * half.z()),
    (std::abs(r[6]) * half.x()) + (std::abs(r[7]) * half.y()) + (std::abs(r[8]) * half.z()));

  const double scale = std::max({std::abs(centre.x()), std::abs(centre.y()), std::abs(centre.z()),
                                 extent.x(), extent.y(), extent.z()});
  const double slack = 1.0e-12 * scale;

  out_lo = Vec3(centre.x() - extent.x() - slack,
                centre.y() - extent.y() - slack,
                centre.z() - extent.z() - slack);
  out_hi = Vec3(centre.x() + extent.x() + slack,
                centre.y() + extent.y() + slack,
                centre.z() + extent.z() + slack);
}

double box_sq_distance(const Vec3& alo, const Vec3& ahi, const Vec3& blo, const Vec3& bhi)
{
  double sum = 0.0;

  for (int k = 0; k < 3; ++k)
  {
    const double gap = std::max({0.0, blo[k] - ahi[k], alo[k] - bhi[k]});
    sum += gap * gap;
  }

  return sum;
}

// ------------------------------------------------------------------- geometry

// One part's triangles and their BVH, in the part's REST frame.
//
// Deliberately not BRepExtrema_TriangleSet. That class keeps a DataMap entry per
// triangle to remember its pre-build index -- an allocation per triangle on every
// build, and a hash lookup in every Swap the builder makes -- plus per-vertex shape
// ids nothing here reads. This keeps the two flat arrays a traversal needs.
class mesh_set final : public BVH_PrimitiveSet<double, 3>
{
public:
  // The linear (Morton) builder, as BRepExtrema_TriangleSet uses, at its default leaf
  // size. Binned SAH was measured against it on 33 curved parts of 17k triangles: a tree
  // that answered clearance queries ~25% faster, for a first-scene build of 562 ms
  // against 80 ms. Building is the cost a user waits on; the sweep is already three
  // orders of magnitude inside its budget. Linear.
  mesh_set()
      : BVH_PrimitiveSet<double, 3>(opencascade::handle<BVH_Builder<double, 3>>(
          new BVH_LinearBuilder<double, 3>(BVH_Constants_LeafNodeSizeDefault,
                                           BVH_Constants_MaxTreeDepth)))
  {
  }

  int Size() const override { return static_cast<int>(tris.size()); }

  BVH_Box<double, 3> Box(const int index) const override
  {
    const BVH_Vec4i& tri = tris[static_cast<size_t>(index)];
    const Vec3&      a   = nodes[static_cast<size_t>(tri.x())];
    const Vec3&      b   = nodes[static_cast<size_t>(tri.y())];
    const Vec3&      c   = nodes[static_cast<size_t>(tri.z())];

    return BVH_Box<double, 3>(a.cwiseMin(b.cwiseMin(c)), a.cwiseMax(b.cwiseMax(c)));
  }

  using BVH_PrimitiveSet<double, 3>::Box;

  double Center(const int index, const int axis) const override
  {
    const BVH_Vec4i& tri = tris[static_cast<size_t>(index)];
    return (nodes[static_cast<size_t>(tri.x())][axis] + nodes[static_cast<size_t>(tri.y())][axis]
            + nodes[static_cast<size_t>(tri.z())][axis])
           * (1.0 / 3.0);
  }

  void Swap(const int first, const int second) override
  {
    std::swap(tris[static_cast<size_t>(first)], tris[static_cast<size_t>(second)]);
  }

  const Tree* build()
  {
    MarkDirty();
    return BVH().get();
  }

  std::vector<Vec3>      nodes;
  std::vector<BVH_Vec4i> tris; // x, y, z = node indices; w = 0-based face index
};

// Everything about a part that does not depend on where it is. Immutable once built,
// and therefore safe to share across scenes and across threads.
struct part_geometry
{
  // The shape this was built from: location-cleared when `folded`, as added otherwise.
  // Held so the TShape -- and with it the address the cache is keyed on -- stays alive.
  TopoDS_Shape key;
  bool         folded = false;

  // Per face, in ShapeIndexedMap order. Held rather than compared by address alone: a
  // held handle cannot be freed, so its address cannot be reused by a later re-mesh.
  std::vector<occ::handle<Poly_Triangulation>> meshes;

  std::unique_ptr<mesh_set> set;
  const Tree*               tree = nullptr;

  int32_t face_count     = 0;
  int32_t triangle_count = 0;

  // Rest-frame bounds of the triangles, exactly: the BVH root box.
  Vec3 lo;
  Vec3 hi;

  // Up to ~32 BVH nodes whose union is the whole part. Transforming these, rather than
  // the root box alone, is what keeps a rotated part's broad-phase box close to the
  // part instead of growing by up to sqrt(3) on every axis.
  std::vector<int> frontier;

  int face_of(int primitive) const { return set->tris[static_cast<size_t>(primitive)].w(); }

  void vertices(int primitive, Vec3* out) const
  {
    const BVH_Vec4i& tri = set->tris[static_cast<size_t>(primitive)];
    out[0]               = set->nodes[static_cast<size_t>(tri.x())];
    out[1]               = set->nodes[static_cast<size_t>(tri.y())];
    out[2]               = set->nodes[static_cast<size_t>(tri.z())];
  }
};

using geometry_ptr = std::shared_ptr<const part_geometry>;

// The faces of a shape and the triangulation each currently carries.
struct face_meshes
{
  ShapeIndexedMap                              faces;
  std::vector<occ::handle<Poly_Triangulation>> meshes;
  std::vector<TopLoc_Location>                 locations;
  std::vector<char>                            flip; // winding must be reversed to face outward
  int32_t                                      triangles = 0;
  int32_t                                      nodes     = 0;
};

// Faces are collected in ShapeIndexedMap order, so a face id in the geometry joins to
// occt_face_info.index on the same shape. A TopExp_Explorer walk would visit a shared
// face once per owner and break that join silently.
//
// The order does not depend on the ROOT location, which is what makes folding it out
// safe: MapShapes walks the same structure either way, and composing one location
// onto every sub-shape preserves which of them are the same.
void collect_meshes(const TopoDS_Shape& shape, face_meshes& out)
{
  TopExp::MapShapes(shape, TopAbs_FACE, out.faces);

  const int count = out.faces.Extent();
  out.meshes.resize(static_cast<size_t>(count));
  out.locations.resize(static_cast<size_t>(count));
  out.flip.resize(static_cast<size_t>(count), 0);

  for (int fi = 1; fi <= count; ++fi)
  {
    const TopoDS_Face                     face = TopoDS::Face(out.faces(fi));
    TopLoc_Location                       loc;
    const occ::handle<Poly_Triangulation> tri = BRep_Tool::Triangulation(face, loc);

    out.meshes[static_cast<size_t>(fi - 1)]    = tri;
    out.locations[static_cast<size_t>(fi - 1)] = loc;

    // A triangulation is wound for its SURFACE's normal. A reversed face turns that
    // inside out, and so does a mirroring location; the two cancel. Distances never
    // cared, but the directional query decides what it may strike by which way a face
    // points, so every triangle is stored wound outward.
    const bool reversed = face.Orientation() == TopAbs_REVERSED;
    const bool mirrored = loc.Transformation().IsNegative();
    out.flip[static_cast<size_t>(fi - 1)] = reversed != mirrored ? 1 : 0;

    if (!tri.IsNull())
    {
      out.triangles += tri->NbTriangles();
      out.nodes += tri->NbNodes();
    }
  }
}

std::vector<int> build_frontier(const Tree& tree)
{
  constexpr size_t kMaxFrontier = 32;

  std::vector<int> current{0};

  for (;;)
  {
    std::vector<int> next;
    bool             split = false;

    for (const int node : current)
    {
      const BVH_Vec4i& info = tree.NodeInfoBuffer()[node];
      if (info.x() == 0)
      {
        next.push_back(info.y());
        next.push_back(info.z());
        split = true;
      }
      else
      {
        next.push_back(node);
      }
    }

    if (!split || next.size() > kMaxFrontier)
    {
      return current;
    }

    current.swap(next);
  }
}

occt_status build_geometry(const TopoDS_Shape&    shape,
                           bool                   folded,
                           const face_meshes&     source,
                           std::shared_ptr<part_geometry>& out)
{
  if (source.faces.Extent() == 0)
  {
    return ::occt_shim::fail(OCCT_ERR_NULL_SHAPE, "part has no faces");
  }

  if (source.triangles == 0)
  {
    return ::occt_shim::fail(
      OCCT_ERR_NOT_DONE, "part has no triangulation; pass mesh parameters to tessellate it");
  }

  auto geometry        = std::make_shared<part_geometry>();
  geometry->key        = shape;
  geometry->folded     = folded;
  geometry->meshes     = source.meshes;
  geometry->face_count = static_cast<int32_t>(source.faces.Extent());
  geometry->set.reset(new mesh_set());

  mesh_set& set = *geometry->set;
  set.nodes.reserve(static_cast<size_t>(source.nodes));
  set.tris.reserve(static_cast<size_t>(source.triangles));

  for (size_t fi = 0; fi < source.meshes.size(); ++fi)
  {
    const occ::handle<Poly_Triangulation>& tri = source.meshes[fi];
    if (tri.IsNull())
    {
      continue; // a face that failed to mesh contributes nothing, as before
    }

    const gp_Trsf trsf     = source.locations[fi].Transformation();
    const bool    identity = source.locations[fi].IsIdentity();
    const int     base     = static_cast<int>(set.nodes.size()) - 1; // OCCT nodes are 1-based

    for (int i = 1; i <= tri->NbNodes(); ++i)
    {
      gp_Pnt p = tri->Node(i);
      if (!identity)
      {
        p.Transform(trsf);
      }
      set.nodes.emplace_back(p.X(), p.Y(), p.Z());
    }

    for (int i = 1; i <= tri->NbTriangles(); ++i)
    {
      int n1 = 0;
      int n2 = 0;
      int n3 = 0;
      tri->Triangle(i).Get(n1, n2, n3);
      if (source.flip[fi] != 0)
      {
        std::swap(n2, n3);
      }
      set.tris.emplace_back(base + n1, base + n2, base + n3, static_cast<int>(fi));
    }
  }

  geometry->triangle_count = static_cast<int32_t>(set.tris.size());
  geometry->tree           = set.build();

  if (geometry->tree == nullptr || geometry->tree->Length() == 0)
  {
    return ::occt_shim::fail(OCCT_ERR_NOT_DONE,
                             "could not build the part's BVH from its triangulation");
  }

  geometry->lo       = geometry->tree->MinPoint(0);
  geometry->hi       = geometry->tree->MaxPoint(0);
  geometry->frontier = build_frontier(*geometry->tree);

  out = std::move(geometry);
  return OCCT_OK;
}

// Process-wide, so a second scene of the same parts reuses the first scene's BVHs.
//
// Weak on purpose: the cache must not keep geometry alive after the last scene using
// it is destroyed, or a long-running host would accumulate every part it ever saw.
struct geometry_cache
{
  std::mutex lock;
  std::unordered_map<const TopoDS_TShape*, std::vector<std::weak_ptr<const part_geometry>>> entries;
};

geometry_cache& cache()
{
  static geometry_cache instance;
  return instance;
}

// A cached geometry matches only if it was built from the same TShape, with the same
// baked location, from the SAME triangulation objects face for face. The last test is
// what makes a re-mesh invalidate the entry: meshing replaces a face's triangulation,
// and the old one is still held by the entry, so its address cannot recur.
bool matches(const part_geometry& geometry,
             const TopoDS_Shape&  shape,
             bool                 folded,
             const face_meshes&   current)
{
  // Orientation too: a reversed instance of a TShape has the same triangles wound the
  // other way, and the directional query reads that winding.
  if (geometry.folded != folded || geometry.key.TShape() != shape.TShape()
      || geometry.key.Orientation() != shape.Orientation())
  {
    return false;
  }

  if (!folded && !geometry.key.Location().IsEqual(shape.Location()))
  {
    return false;
  }

  if (geometry.meshes.size() != current.meshes.size())
  {
    return false;
  }

  for (size_t i = 0; i < current.meshes.size(); ++i)
  {
    if (geometry.meshes[i] != current.meshes[i])
    {
      return false;
    }
  }

  return true;
}

// Returns shared geometry for `shape`, building it only when no live match exists.
// The build runs OUTSIDE the lock, so parts added from several threads build in
// parallel; two threads racing on the same part both build, and the loser's copy is
// simply dropped.
occt_status acquire_geometry(const TopoDS_Shape& shape,
                             bool                folded,
                             geometry_ptr&       out,
                             bool&               out_shared)
{
  face_meshes current;
  collect_meshes(shape, current);

  const TopoDS_TShape* key = shape.TShape().get();

  {
    std::lock_guard<std::mutex> guard(cache().lock);

    auto found = cache().entries.find(key);
    if (found != cache().entries.end())
    {
      for (const std::weak_ptr<const part_geometry>& weak : found->second)
      {
        geometry_ptr live = weak.lock();
        if (live && matches(*live, shape, folded, current))
        {
          out        = std::move(live);
          out_shared = true;
          return OCCT_OK;
        }
      }
    }
  }

  std::shared_ptr<part_geometry> built;
  const occt_status              status = build_geometry(shape, folded, current, built);
  if (status != OCCT_OK)
  {
    return status;
  }

  std::lock_guard<std::mutex> guard(cache().lock);

  std::vector<std::weak_ptr<const part_geometry>>& bucket = cache().entries[key];
  bucket.erase(std::remove_if(bucket.begin(),
                              bucket.end(),
                              [](const std::weak_ptr<const part_geometry>& w) { return w.expired(); }),
               bucket.end());
  bucket.push_back(built);

  out        = std::move(built);
  out_shared = false;
  return OCCT_OK;
}

// World-frame box of a part at transform `world`.
void world_box(const part_geometry& geometry, const rigid& world, Vec3& lo, Vec3& hi)
{
  if (world.identity)
  {
    lo = geometry.lo;
    hi = geometry.hi;
    return;
  }

  lo = Vec3(kInfinity, kInfinity, kInfinity);
  hi = Vec3(-kInfinity, -kInfinity, -kInfinity);

  for (const int node : geometry.frontier)
  {
    Vec3 node_lo;
    Vec3 node_hi;
    transform_box(world, geometry.tree->MinPoint(node), geometry.tree->MaxPoint(node), node_lo,
                  node_hi);

    lo = lo.cwiseMin(node_lo);
    hi = hi.cwiseMax(node_hi);
  }
}

// ------------------------------------------------------- triangle predicates

// Square distance between two segments. OCCT ships PointTriangleSquareDistance
// but no segment-segment, and triangle-triangle needs both.
double segment_segment_sq(const Vec3& p1,
                          const Vec3& q1,
                          const Vec3& p2,
                          const Vec3& q2,
                          Vec3&       out_on_1,
                          Vec3&       out_on_2)
{
  const Vec3 d1 = q1 - p1;
  const Vec3 d2 = q2 - p2;
  const Vec3 r  = p1 - p2;

  const double a = d1.Dot(d1);
  const double e = d2.Dot(d2);
  const double f = d2.Dot(r);

  double s = 0.0;
  double t = 0.0;

  constexpr double kTiny = 1.0e-30;

  if (a <= kTiny && e <= kTiny)
  {
    // Both segments degenerate to points.
    out_on_1 = p1;
    out_on_2 = p2;
    return r.Dot(r);
  }

  if (a <= kTiny)
  {
    t = std::min(std::max(f / e, 0.0), 1.0);
  }
  else
  {
    const double c = d1.Dot(r);

    if (e <= kTiny)
    {
      s = std::min(std::max(-c / a, 0.0), 1.0);
    }
    else
    {
      const double b     = d1.Dot(d2);
      const double denom = (a * e) - (b * b);

      // denom == 0 means parallel: any s does, so take the start and clamp t.
      s = denom > kTiny ? std::min(std::max(((b * f) - (c * e)) / denom, 0.0), 1.0) : 0.0;

      t = ((b * s) + f) / e;

      // t out of range means the closest pair is at a segment end; re-solve s
      // against the clamped t.
      if (t < 0.0)
      {
        t = 0.0;
        s = std::min(std::max(-c / a, 0.0), 1.0);
      }
      else if (t > 1.0)
      {
        t = 1.0;
        s = std::min(std::max((b - c) / a, 0.0), 1.0);
      }
    }
  }

  out_on_1 = p1 + (d1 * s);
  out_on_2 = p2 + (d2 * t);

  const Vec3 gap = out_on_1 - out_on_2;
  return gap.Dot(gap);
}

// Square of a lower bound on the distance from triangle `p` to triangle `t`, from t's
// plane: when all three of p's vertices lie strictly on one side of it, no point of p is
// nearer than its nearest vertex. Zero when p straddles the plane.
//
// Cheap -- one cross product and one division, no square root -- and it rejects nearly
// every pair a traversal hands over once the incumbent is tight, which is the common
// case in a sweep.
double plane_gap_sq(const Vec3* p, const Vec3* t)
{
  const Vec3   n       = Vec3::Cross(t[1] - t[0], t[2] - t[0]);
  const double norm_sq = n.Dot(n);
  if (norm_sq <= 1.0e-300)
  {
    return 0.0;
  }

  const double d0 = n.Dot(p[0] - t[0]);
  const double d1 = n.Dot(p[1] - t[0]);
  const double d2 = n.Dot(p[2] - t[0]);

  double nearest = 0.0;

  if (d0 > 0.0 && d1 > 0.0 && d2 > 0.0)
  {
    nearest = std::min({d0, d1, d2});
  }
  else if (d0 < 0.0 && d1 < 0.0 && d2 < 0.0)
  {
    nearest = std::min({-d0, -d1, -d2});
  }

  return (nearest * nearest) / norm_sq;
}

// Does an edge of `p` pass through triangle `t`? If so, where.
//
// This is the case the edge-edge and vertex-face terms below CANNOT see. Two
// triangles that pierce each other -- a pin's side through a plate's top -- have
// their intersection segment ending where an edge of one crosses the INTERIOR of the
// other, and neither an edge-edge pair nor a vertex-face pair need be anywhere near
// it. Without this, interpenetrating parts could report a positive clearance.
bool edge_pierces(const Vec3* p, const Vec3* t, Vec3& out_at)
{
  const Vec3 e01 = t[1] - t[0];
  const Vec3 e12 = t[2] - t[1];
  const Vec3 e20 = t[0] - t[2];
  const Vec3 n   = Vec3::Cross(e01, t[2] - t[0]);

  if (n.Dot(n) <= 1.0e-300)
  {
    return false; // degenerate target: the edge-edge terms cover it
  }

  for (int i = 0; i < 3; ++i)
  {
    const Vec3&  a  = p[i];
    const Vec3&  b  = p[(i + 1) % 3];
    const double da = n.Dot(a - t[0]);
    const double db = n.Dot(b - t[0]);

    // Both on one side, or both IN the plane. The coplanar case is not an edge
    // crossing the interior, and the edge-edge and vertex-face terms answer it.
    if ((da > 0.0 && db > 0.0) || (da < 0.0 && db < 0.0) || (da == 0.0 && db == 0.0))
    {
      continue;
    }

    const Vec3 x = a + ((b - a) * (da / (da - db)));

    if (Vec3::Cross(e01, x - t[0]).Dot(n) >= 0.0 && Vec3::Cross(e12, x - t[1]).Dot(n) >= 0.0
        && Vec3::Cross(e20, x - t[2]).Dot(n) >= 0.0)
    {
      out_at = x;
      return true;
    }
  }

  return false;
}

// Square distance between two triangles, and the pair of points realising it.
//
// Returns early with a LOWER BOUND, not the distance, when that bound already exceeds
// `bound_sq` -- callers only ever ask "is it below this", and the witness points are
// left untouched in that case.
//
// Otherwise exact: intersection first (zero, with the crossing point as the witness on
// both sides), then the minimum over 9 edge pairs and 6 vertex-face terms, which is
// where two DISJOINT triangles attain their distance.
double triangle_triangle_sq(const Vec3* a, const Vec3* b, Vec3& out_on_a, Vec3& out_on_b,
                            double bound_sq)
{
  const double gap_sq = std::max(plane_gap_sq(a, b), plane_gap_sq(b, a));
  if (gap_sq > bound_sq)
  {
    return gap_sq;
  }

  // A plane with one triangle wholly on one side of it separates the two, so they cannot
  // intersect and the crossing test has nothing to find.
  Vec3 crossing;
  if (gap_sq == 0.0 && (edge_pierces(a, b, crossing) || edge_pierces(b, a, crossing)))
  {
    out_on_a = crossing;
    out_on_b = crossing;
    return 0.0;
  }

  double best = std::numeric_limits<double>::max();

  for (int i = 0; i < 3; ++i)
  {
    for (int j = 0; j < 3; ++j)
    {
      Vec3         on_1;
      Vec3         on_2;
      const double squared =
        segment_segment_sq(a[i], a[(i + 1) % 3], b[j], b[(j + 1) % 3], on_1, on_2);

      if (squared < best)
      {
        best     = squared;
        out_on_a = on_1;
        out_on_b = on_2;
      }
    }
  }

  // Vertex-against-face, which is the minimum whenever one triangle sits over
  // the other's interior rather than past its edges.
  //
  // The PROJECTION is the witness on the far triangle, not the vertex itself.
  // Reporting the vertex for both sides yields the right distance and two
  // coincident points, which then reads as "the parts touch here" -- exactly the
  // wrong conclusion, and invisible unless the witness coordinates are checked.
  for (int i = 0; i < 3; ++i)
  {
    const double da = BVH_Tools<double, 3>::PointTriangleSquareDistance(a[i], b[0], b[1], b[2]);
    if (da < best)
    {
      best     = da;
      out_on_a = a[i];
      out_on_b = BVH_Tools<double, 3>::PointTriangleProjection(a[i], b[0], b[1], b[2]);
    }

    const double db = BVH_Tools<double, 3>::PointTriangleSquareDistance(b[i], a[0], a[1], a[2]);
    if (db < best)
    {
      best     = db;
      out_on_a = BVH_Tools<double, 3>::PointTriangleProjection(b[i], a[0], a[1], a[2]);
      out_on_b = b[i];
    }
  }

  return best;
}

// Do two triangles come within kContact of each other? The tolerance-zero overlap test.
//
// Separate from triangle_triangle_sq because contact needs far less than a distance, and
// it runs on every straddling pair of an overlap -- asking for the full distance of each
// made FindOverlaps 70% slower than OverlapTool's intersection test on overlapping plates.
//
//   1. Either triangle further than kContact to one side of the other's plane: apart.
//   2. An edge of one crossing the other: intersecting.
//   3. Otherwise within kContact only as a near miss. If some vertex lies inside the
//      kContact band of the other's plane, the nearest pair may be vertex-face and all
//      fifteen terms are needed. If none does, the nearest pair can only be two edges
//      passing close, and the nine edge pairs answer it.
bool triangles_touch(const Vec3* a, const Vec3* b, Vec3& out_at)
{
  const Vec3   na = Vec3::Cross(a[1] - a[0], a[2] - a[0]);
  const Vec3   nb = Vec3::Cross(b[1] - b[0], b[2] - b[0]);
  const double la = na.Modulus();
  const double lb = nb.Modulus();

  if (la <= 1.0e-300 || lb <= 1.0e-300)
  {
    // A degenerate sliver has no plane to test against; ask the distance.
    Vec3 on_a;
    Vec3 on_b;
    if (triangle_triangle_sq(a, b, on_a, on_b, kContactSq) <= kContactSq)
    {
      out_at = (on_a + on_b) * 0.5;
      return true;
    }
    return false;
  }

  // Signed distances in model units, to the other triangle's plane.
  const double da[3] = {nb.Dot(a[0] - b[0]) / lb, nb.Dot(a[1] - b[0]) / lb,
                        nb.Dot(a[2] - b[0]) / lb};
  const double db[3] = {na.Dot(b[0] - a[0]) / la, na.Dot(b[1] - a[0]) / la,
                        na.Dot(b[2] - a[0]) / la};

  const auto beyond = [](const double* d) {
    return (d[0] > kContact && d[1] > kContact && d[2] > kContact)
           || (d[0] < -kContact && d[1] < -kContact && d[2] < -kContact);
  };

  if (beyond(da) || beyond(db))
  {
    return false;
  }

  if (edge_pierces(a, b, out_at) || edge_pierces(b, a, out_at))
  {
    return true;
  }

  const auto in_band = [](const double* d) {
    return std::abs(d[0]) <= kContact || std::abs(d[1]) <= kContact || std::abs(d[2]) <= kContact;
  };

  Vec3 on_a;
  Vec3 on_b;

  if (in_band(da) || in_band(db))
  {
    if (triangle_triangle_sq(a, b, on_a, on_b, kContactSq) <= kContactSq)
    {
      out_at = (on_a + on_b) * 0.5;
      return true;
    }
    return false;
  }

  for (int i = 0; i < 3; ++i)
  {
    for (int j = 0; j < 3; ++j)
    {
      if (segment_segment_sq(a[i], a[(i + 1) % 3], b[j], b[(j + 1) % 3], on_a, on_b) <= kContactSq)
      {
        out_at = (on_a + on_b) * 0.5;
        return true;
      }
    }
  }

  return false;
}

// Box-box separation of a node pair, squared, measured from BOTH sides. Re-boxing B into
// A's frame is exact for A's box and loose for B's; re-boxing A into B's frame is the
// reverse. Each is a lower bound on the true separation, so the larger one is too, and it
// is far tighter at angles where either alone has grown by up to sqrt(3). The second side
// is only paid for when the first did not already settle the pair.
template <typename Keep>
double separation(const Tree&  tree_a,
                  int          na,
                  const Tree&  tree_b,
                  int          nb,
                  const rigid& rel,
                  const rigid& inverse_rel,
                  Keep&&       keep)
{
  Vec3 lo;
  Vec3 hi;
  transform_box(rel, tree_b.MinPoint(nb), tree_b.MaxPoint(nb), lo, hi);
  double result = box_sq_distance(tree_a.MinPoint(na), tree_a.MaxPoint(na), lo, hi);

  if (!rel.identity && keep(result))
  {
    transform_box(inverse_rel, tree_a.MinPoint(na), tree_a.MaxPoint(na), lo, hi);
    result = std::max(result, box_sq_distance(lo, hi, tree_b.MinPoint(nb), tree_b.MaxPoint(nb)));
  }

  return result;
}

// ------------------------------------------------------------- pair traversal

// Visits the triangle pairs of two parts whose node boxes the policy keeps.
//
// Everything happens in A's REST frame. `rel` maps B's rest frame into it, so A's boxes
// and triangles are used as stored and only B's are moved: node boxes are re-boxed
// through the relative rotation (transform_box), leaf triangles have their three
// vertices transformed. Neither BVH is touched, which is the whole point.
//
// Best-first: the two children of a split are pushed worse-first, so the better one
// is taken next, and anything the policy stops keeping (a distance incumbent that has
// since tightened) is dropped when it is popped rather than expanded.
template <typename Policy>
void traverse(const part_geometry& a, const part_geometry& b, const rigid& rel, Policy& policy)
{
  struct entry
  {
    int    node_a;
    int    node_b;
    double metric;
  };

  const Tree& tree_a = *a.tree;
  const Tree& tree_b = *b.tree;

  // What a node pair is worth is the policy's to say: a squared separation for distance
  // and overlap, an entry time for the directional cast. Smaller is always better.
  const rigid inverse_rel = rel.inverse();

  const auto metric = [&](int na, int nb) {
    return policy.node_metric(tree_a, na, tree_b, nb, rel, inverse_rel);
  };

  std::vector<entry> stack;
  stack.reserve(128);

  const double root = metric(0, 0);
  if (!policy.keep(root))
  {
    return;
  }

  stack.push_back(entry{0, 0, root});

  while (!stack.empty())
  {
    const entry current = stack.back();
    stack.pop_back();

    if (!policy.keep(current.metric))
    {
      continue;
    }

    const BVH_Vec4i& info_a = tree_a.NodeInfoBuffer()[current.node_a];
    const BVH_Vec4i& info_b = tree_b.NodeInfoBuffer()[current.node_b];

    const bool leaf_a = info_a.x() != 0;
    const bool leaf_b = info_b.x() != 0;

    if (leaf_a && leaf_b)
    {
      for (int pb = info_b.y(); pb <= info_b.z(); ++pb)
      {
        Vec3 vb[3];
        b.vertices(pb, vb);

        if (!rel.identity)
        {
          vb[0] = rel.apply(vb[0]);
          vb[1] = rel.apply(vb[1]);
          vb[2] = rel.apply(vb[2]);
        }

        for (int pa = info_a.y(); pa <= info_a.z(); ++pa)
        {
          Vec3 va[3];
          a.vertices(pa, va);

          if (policy.accept(pa, pb, va, vb))
          {
            return; // the policy has its answer
          }
        }
      }

      continue;
    }

    // Both inner: split both, as BVH_PairTraverse does, and push the four child pairs
    // worst-first. Splitting only the larger node was tried and measured 10-25% slower
    // across overlap, clearance and sweep: it pays two box tests per level where this
    // pays four per two levels.
    if (!leaf_a && !leaf_b)
    {
      entry children[4] = {
        entry{info_a.y(), info_b.y(), metric(info_a.y(), info_b.y())},
        entry{info_a.y(), info_b.z(), metric(info_a.y(), info_b.z())},
        entry{info_a.z(), info_b.y(), metric(info_a.z(), info_b.y())},
        entry{info_a.z(), info_b.z(), metric(info_a.z(), info_b.z())},
      };

      std::sort(std::begin(children), std::end(children),
                [](const entry& x, const entry& y) { return x.metric > y.metric; });

      for (const entry& child : children)
      {
        if (policy.keep(child.metric))
        {
          stack.push_back(child);
        }
      }

      continue;
    }

    // Exactly one side is inner: split it.
    const bool split_a = !leaf_a;

    entry first;
    entry second;

    if (split_a)
    {
      first  = entry{info_a.y(), current.node_b, metric(info_a.y(), current.node_b)};
      second = entry{info_a.z(), current.node_b, metric(info_a.z(), current.node_b)};
    }
    else
    {
      first  = entry{current.node_a, info_b.y(), metric(current.node_a, info_b.y())};
      second = entry{current.node_a, info_b.z(), metric(current.node_a, info_b.z())};
    }

    if (second.metric < first.metric)
    {
      std::swap(first, second);
    }

    if (policy.keep(second.metric))
    {
      stack.push_back(second);
    }

    if (policy.keep(first.metric))
    {
      stack.push_back(first);
    }
  }
}

// Minimum distance below an incumbent.
//
// Seeding the incumbent with a cutoff is what makes a cutoff cheap rather than a
// post-filter: a pair of nodes further apart than it is dropped at the top of the
// tree instead of being resolved exactly and then thrown away.
struct distance_policy
{
  double best_sq;
  Vec3   on_a;
  Vec3   on_b;
  int    tri_a = -1;
  int    tri_b = -1;
  bool   found = false;

  explicit distance_policy(double seed_sq)
      : best_sq(seed_sq)
  {
  }

  bool keep(double metric) const { return metric < best_sq; }

  double node_metric(const Tree&  tree_a,
                     int          na,
                     const Tree&  tree_b,
                     int          nb,
                     const rigid& rel,
                     const rigid& inverse_rel) const
  {
    return separation(tree_a, na, tree_b, nb, rel, inverse_rel,
                      [this](double m) { return keep(m); });
  }

  bool accept(int pa, int pb, const Vec3* va, const Vec3* vb)
  {
    Vec3         x;
    Vec3         y;
    const double squared = triangle_triangle_sq(va, vb, x, y, best_sq);

    if (squared < best_sq)
    {
      best_sq = squared;
      on_a    = x;
      on_b    = y;
      tri_a   = pa;
      tri_b   = pb;
      found   = true;
    }

    return best_sq <= 0.0; // nothing beats touching
  }
};

// Every face pair whose triangles come within a tolerance.
struct overlap_policy
{
  double               tolerance_sq;
  const part_geometry& a;
  const part_geometry& b;

  std::unordered_set<uint64_t> pairs;
  std::vector<char>            hit_a;
  std::vector<char>            hit_b;
  int32_t                      faces_a = 0;
  int32_t                      faces_b = 0;

  bool any    = false;
  int  face_a = -1;
  int  face_b = -1;
  Vec3 at;

  overlap_policy(double tolerance, const part_geometry& first, const part_geometry& second)
      : tolerance_sq(tolerance * tolerance),
        a(first),
        b(second),
        hit_a(static_cast<size_t>(first.face_count), 0),
        hit_b(static_cast<size_t>(second.face_count), 0)
  {
  }

  bool keep(double metric) const { return metric <= tolerance_sq; }

  double node_metric(const Tree&  tree_a,
                     int          na,
                     const Tree&  tree_b,
                     int          nb,
                     const rigid& rel,
                     const rigid& inverse_rel) const
  {
    return separation(tree_a, na, tree_b, nb, rel, inverse_rel,
                      [this](double m) { return keep(m); });
  }

  bool accept(int pa, int pb, const Vec3* va, const Vec3* vb)
  {
    const int fa = a.face_of(pa);
    const int fb = b.face_of(pb);

    // Once a face pair is known to overlap, its remaining triangle pairs cannot change
    // the answer. OverlapTool skips them for the same reason.
    const uint64_t key = (static_cast<uint64_t>(static_cast<uint32_t>(fa)) << 32)
                         | static_cast<uint32_t>(fb);
    if (pairs.count(key) != 0)
    {
      return false;
    }

    Vec3 x;
    Vec3 y;

    if (tolerance_sq <= kContactSq)
    {
      if (!triangles_touch(va, vb, x))
      {
        return false;
      }
      y = x;
    }
    else if (triangle_triangle_sq(va, vb, x, y, tolerance_sq) > tolerance_sq)
    {
      return false;
    }

    pairs.insert(key);

    if (hit_a[static_cast<size_t>(fa)] == 0)
    {
      hit_a[static_cast<size_t>(fa)] = 1;
      ++faces_a;
    }

    if (hit_b[static_cast<size_t>(fb)] == 0)
    {
      hit_b[static_cast<size_t>(fb)] = 1;
      ++faces_b;
    }

    // The first pair found is the representative, and its witness is taken NOW, from
    // the triangles that actually overlap: the crossing point itself for a true
    // intersection, the middle of the gap for a tolerance-only hit. The face pair and
    // the point therefore describe the same contact by construction.
    if (!any)
    {
      any    = true;
      face_a = fa;
      face_b = fb;
      at     = (x + y) * 0.5;
    }

    return false; // every overlapping face counts, so never stop early
  }
};

// ----------------------------------------------------------- directional cast

// Earliest travel t in [0, limit] at which box A, moved by t * direction, meets box B;
// infinity when it does not. Boxes that already touch enter at 0.
double sweep_entry(const Vec3& alo,
                   const Vec3& ahi,
                   const Vec3& blo,
                   const Vec3& bhi,
                   const Vec3& direction,
                   double      limit)
{
  double enter = 0.0;
  double leave = limit;

  for (int k = 0; k < 3; ++k)
  {
    const double d = direction[k];

    // Parallel to this slab: overlapping it now means overlapping it throughout. The
    // 1e-15 swallows the 6e-17 a 90-degree rotation leaves where a zero belongs.
    if (std::abs(d) < 1.0e-15)
    {
      if (alo[k] > bhi[k] || ahi[k] < blo[k])
      {
        return kInfinity;
      }
      continue;
    }

    double t1 = (blo[k] - ahi[k]) / d;
    double t2 = (bhi[k] - alo[k]) / d;
    if (t1 > t2)
    {
      std::swap(t1, t2);
    }

    enter = std::max(enter, t1);
    leave = std::min(leave, t2);

    if (enter > leave)
    {
      return kInfinity;
    }
  }

  return enter;
}

// How a directional contact was made. Matches occt_cast_result.feature.
constexpr int32_t kMovingVertex     = 0; // a vertex of the moving part strikes a face
constexpr int32_t kStationaryVertex = 1; // a face of the moving part strikes a vertex
constexpr int32_t kEdgeOnEdge       = 2;

// Travel along `direction` before moving triangle `a` first touches fixed triangle `b`,
// when that is below `limit`; infinity otherwise. Both triangles wound outward.
//
// Only CLOSING contacts count, and that is what makes a sliding fit free. A face can be
// struck only if it faces into the motion -- outward normal against the travel -- so a
// face running parallel to the motion, the whole of a pin's side in its bore, cannot stop
// it however close it is, touching included. A vertex must strike a face's INTERIOR;
// grazing a face's boundary is left to the edge-edge terms, which require BOTH faces to
// face the motion and so cannot fire between two surfaces sliding along each other
// either -- not even where their tessellations coincide vertex for vertex.
//
// Complete for a translation: two polyhedra first meet vertex-to-face or edge-to-edge.
double triangle_cast(const Vec3* a,
                     const Vec3* b,
                     const Vec3& direction,
                     double      limit,
                     Vec3&       out_at,
                     Vec3&       out_normal,
                     int32_t&    out_feature)
{
  constexpr double kFacing = 1.0e-9;  // |cos| under which a face runs with the motion
  constexpr double kSlack  = 1.0e-9;  // a contact this far behind the start is AT the start
  constexpr double kInside = 1.0e-12; // barycentric margin that hands boundaries to edges

  const Vec3   na = Vec3::Cross(a[1] - a[0], a[2] - a[0]);
  const Vec3   nb = Vec3::Cross(b[1] - b[0], b[2] - b[0]);
  const double la = na.Modulus();
  const double lb = nb.Modulus();

  const bool a_leads = la > 1.0e-300 && na.Dot(direction) > kFacing * la;
  const bool b_faces = lb > 1.0e-300 && nb.Dot(direction) < -kFacing * lb;

  if (!a_leads && !b_faces)
  {
    return kInfinity;
  }

  double best = limit;

  // Moller-Trumbore with a strict interior. A facing triangle is never parallel to the
  // ray, so the determinant is bounded away from zero by kFacing.
  const auto strike = [](const Vec3& origin, const Vec3& ray, const Vec3* t, double& out_t) {
    const Vec3   e1  = t[1] - t[0];
    const Vec3   e2  = t[2] - t[0];
    const Vec3   p   = Vec3::Cross(ray, e2);
    const double det = e1.Dot(p);
    if (std::abs(det) <= 1.0e-300)
    {
      return false;
    }

    const double inverse = 1.0 / det;
    const Vec3   s       = origin - t[0];
    const double u       = s.Dot(p) * inverse;
    if (u <= kInside || u >= 1.0 - kInside)
    {
      return false;
    }

    const Vec3   q = Vec3::Cross(s, e1);
    const double v = ray.Dot(q) * inverse;
    if (v <= kInside || u + v >= 1.0 - kInside)
    {
      return false;
    }

    out_t = e2.Dot(q) * inverse;
    return true;
  };

  if (b_faces)
  {
    for (int i = 0; i < 3; ++i)
    {
      double t = 0.0;
      if (strike(a[i], direction, b, t) && t >= -kSlack && t < best)
      {
        best        = t > 0.0 ? t : 0.0; // not std::max: it keeps a -0.0
        out_at      = a[i] + (direction * best);
        out_normal  = nb * (1.0 / lb);
        out_feature = kMovingVertex;
      }
    }
  }

  if (a_leads)
  {
    const Vec3 back = direction * -1.0;

    for (int i = 0; i < 3; ++i)
    {
      double t = 0.0;
      if (strike(b[i], back, a, t) && t >= -kSlack && t < best)
      {
        best        = t > 0.0 ? t : 0.0; // not std::max: it keeps a -0.0
        out_at      = b[i];
        out_normal  = na * (-1.0 / la);
        out_feature = kStationaryVertex;
      }
    }
  }

  if (a_leads && b_faces)
  {
    for (int i = 0; i < 3; ++i)
    {
      const Vec3& p0 = a[i];
      const Vec3  e1 = a[(i + 1) % 3] - p0;

      for (int j = 0; j < 3; ++j)
      {
        const Vec3& q0 = b[j];
        const Vec3  e2 = b[(j + 1) % 3] - q0;

        // p0 + u e1 + t d = q0 + v e2. Cramer's rule on the columns [e1, -e2, d]; a
        // vanishing determinant is two parallel edges or an edge along the motion,
        // neither of which can make first contact on its own.
        const Vec3   w     = q0 - p0;
        const Vec3   e2xd  = Vec3::Cross(e2, direction);
        const double det   = -e1.Dot(e2xd);
        const double scale = e1.Modulus() * e2.Modulus();

        if (std::abs(det) <= 1.0e-12 * scale)
        {
          continue;
        }

        const double u = -w.Dot(e2xd) / det;
        const double v = e1.Dot(Vec3::Cross(w, direction)) / det;
        const double t = -e1.Dot(Vec3::Cross(e2, w)) / det;

        if (u < 0.0 || u > 1.0 || v < 0.0 || v > 1.0 || t < -kSlack || t >= best)
        {
          continue;
        }

        Vec3         n      = Vec3::Cross(e1, e2);
        const double length = n.Modulus();
        n                   = n * (1.0 / length);
        if (n.Dot(direction) > 0.0)
        {
          n = n * -1.0;
        }

        best        = t > 0.0 ? t : 0.0; // not std::max: it keeps a -0.0
        out_at      = q0 + (e2 * v);
        out_normal  = n;
        out_feature = kEdgeOnEdge;
      }
    }
  }

  return best < limit ? best : kInfinity;
}

// The first closing contact of A, translating, with B -- A's frame throughout, B mapped in.
struct cast_policy
{
  Vec3    direction;      // A's travel relative to B, in A's frame, unit
  Vec3    direction_in_b; // the same travel in B's frame, for the second box test
  double  best;           // travel of the earliest contact found so far
  Vec3    at;
  Vec3    normal;
  int32_t feature = -1;
  bool    found   = false;

  bool keep(double enter) const { return enter < best; }

  // When the swept node boxes first meet, from both frames; the later is still a lower
  // bound on when the triangles inside can.
  double node_metric(const Tree&  tree_a,
                     int          na,
                     const Tree&  tree_b,
                     int          nb,
                     const rigid& rel,
                     const rigid& inverse_rel) const
  {
    Vec3 lo;
    Vec3 hi;
    transform_box(rel, tree_b.MinPoint(nb), tree_b.MaxPoint(nb), lo, hi);
    double enter = sweep_entry(tree_a.MinPoint(na), tree_a.MaxPoint(na), lo, hi, direction, best);

    if (!rel.identity && keep(enter))
    {
      transform_box(inverse_rel, tree_a.MinPoint(na), tree_a.MaxPoint(na), lo, hi);
      enter = std::max(enter, sweep_entry(lo, hi, tree_b.MinPoint(nb), tree_b.MaxPoint(nb),
                                          direction_in_b, best));
    }

    return enter;
  }

  bool accept(int, int, const Vec3* va, const Vec3* vb)
  {
    Vec3         hit_at;
    Vec3         hit_normal;
    int32_t      kind = -1;
    const double t    = triangle_cast(va, vb, direction, best, hit_at, hit_normal, kind);

    if (t < best)
    {
      best    = t;
      at      = hit_at;
      normal  = hit_normal;
      feature = kind;
      found   = true;
    }

    return best <= 0.0; // blocked at the start: nothing is earlier
  }
};

// ------------------------------------------------------------ overlap volume

// Where a ray crossed a mesh, and which mesh it was.
struct crossing
{
  double t;
  int    which; // 0 = first part, 1 = second

  bool operator<(const crossing& other) const { return t < other.t; }
};

// Does a ray starting at `origin` meet this box, at or after its start?
//
// The world ray is axis-aligned, but in a posed part's frame it is not, so this is a
// slab test. Near-zero direction components -- a 90-degree rotation leaves 6e-17
// rather than 0 -- are treated as parallel, which moves the ray by less than
// 1e-12 mm over any real part.
inline bool ray_hits_box(const Vec3& origin,
                         const Vec3& direction,
                         const Vec3& lo,
                         const Vec3& hi,
                         double      slack)
{
  double t_min = -slack;
  double t_max = kInfinity;

  for (int k = 0; k < 3; ++k)
  {
    const double o  = origin[k];
    const double d  = direction[k];
    const double l  = lo[k] - slack;
    const double h  = hi[k] + slack;

    if (std::abs(d) < 1.0e-15)
    {
      if (o < l || o > h)
      {
        return false;
      }
      continue;
    }

    double t1 = (l - o) / d;
    double t2 = (h - o) / d;
    if (t1 > t2)
    {
      std::swap(t1, t2);
    }

    t_min = std::max(t_min, t1);
    t_max = std::min(t_max, t2);

    if (t_min > t_max)
    {
      return false;
    }
  }

  return true;
}

// Moller-Trumbore. `direction` is a unit vector, so `out_t` is a distance -- and stays
// one under a rigid transform, which is what lets crossings from two differently-posed
// parts be sorted against each other.
inline bool ray_hits_triangle(const Vec3& origin,
                              const Vec3& direction,
                              const Vec3& a,
                              const Vec3& b,
                              const Vec3& c,
                              double&     out_t)
{
  const Vec3 edge1 = b - a;
  const Vec3 edge2 = c - a;
  const Vec3 pvec  = Vec3::Cross(direction, edge2);

  const double det = edge1.Dot(pvec);

  // Parallel to the triangle's plane. Skipped rather than clamped: a grazing hit
  // cannot be assigned a meaningful crossing, and the parity check is what notices
  // if skipping one mattered.
  if (std::abs(det) < 1.0e-14)
  {
    return false;
  }

  const double inverse = 1.0 / det;
  const Vec3   tvec    = origin - a;

  const double u = tvec.Dot(pvec) * inverse;
  if (u < 0.0 || u > 1.0)
  {
    return false;
  }

  const Vec3   qvec = Vec3::Cross(tvec, edge1);
  const double v    = direction.Dot(qvec) * inverse;
  if (v < 0.0 || u + v > 1.0)
  {
    return false;
  }

  out_t = edge2.Dot(qvec) * inverse;
  return true;
}

// Appends every crossing of a world-frame ray with a posed part. The ray is taken into
// the part's rest frame once, rather than the part being moved to the ray.
void collect_crossings(const part_geometry&   geometry,
                       const rigid&           to_local,
                       const double           origin[3],
                       int                    axis,
                       int                    which,
                       std::vector<crossing>& out,
                       std::vector<int>&      stack)
{
  const Tree& tree = *geometry.tree;

  Vec3 world_direction(0.0, 0.0, 0.0);
  world_direction.ChangeData()[axis] = 1.0;

  const Vec3 local_origin    = to_local.apply(Vec3(origin[0], origin[1], origin[2]));
  const Vec3 local_direction = to_local.rotate(world_direction);

  stack.clear();
  stack.push_back(0);

  while (!stack.empty())
  {
    const int node = stack.back();
    stack.pop_back();

    if (!ray_hits_box(local_origin, local_direction, tree.MinPoint(node), tree.MaxPoint(node),
                      1.0e-9))
    {
      continue;
    }

    const BVH_Vec4i& info = tree.NodeInfoBuffer()[node];

    if (info.x() != 0)
    {
      for (int p = info.y(); p <= info.z(); ++p)
      {
        Vec3 v[3];
        geometry.vertices(p, v);

        double t = 0.0;
        if (ray_hits_triangle(local_origin, local_direction, v[0], v[1], v[2], t))
        {
          out.push_back(crossing{t, which});
        }
      }
    }
    else
    {
      stack.push_back(info.y());
      stack.push_back(info.z());
    }
  }
}

// ------------------------------------------------------------------- clock

double ms_since(const std::chrono::steady_clock::time_point& start)
{
  const auto now = std::chrono::steady_clock::now();
  return std::chrono::duration<double, std::milli>(now - start).count();
}

// ------------------------------------------------------------------- parts

struct scene_part
{
  geometry_ptr geometry;
  bool         shared = false; // geometry came from the cache rather than being built

  // The shape's own root location, when it is rigid and could be folded out of the
  // geometry. Identity otherwise.
  rigid base;

  // The pose, RELATIVE TO THE GEOMETRY AS ADDED. Replaced, never composed, so stepping
  // a joint through a range and back to zero lands exactly where it started.
  gp_Trsf placement;

  rigid world; // placement * base: rest frame -> world
  bool  dirty = true;
  double pad  = 0.0; // broad-phase inflation, per side

  // The UNPADDED world box: exact at rest, conservative once posed. Padding is added
  // where the broad phase reads it, because a volume integration wants the real box.
  Vec3 lo;
  Vec3 hi;

  // The broad phase reads PADDED boxes. The padding is not decoration: a triangulated
  // box is the INSCRIBED mesh hull, so an unpadded box can sit INSIDE the true
  // envelope (measured 13.993560 against a true 14 on a sphere of radius 7). A broad
  // phase built on that would reject pairs that genuinely touch -- the one failure
  // mode a prefilter must never have, because the rejected pair is never looked at
  // again.
  bool boxes_overlap(const scene_part& other, double slack) const
  {
    const double reach = pad + other.pad + slack;

    for (int k = 0; k < 3; ++k)
    {
      if (lo[k] - reach > other.hi[k] || other.lo[k] - reach > hi[k])
      {
        return false;
      }
    }

    return true;
  }
};

void refresh(scene_part& part)
{
  rigid pose;
  from_trsf(part.placement, pose); // always rigid: built from a rotation and a translation

  part.world = compose(pose, part.base);
  world_box(*part.geometry, part.world, part.lo, part.hi);
  part.dirty = false;
}

// B's rest frame expressed in A's.
rigid relative(const rigid& world_a, const rigid& world_b)
{
  return compose(world_a.inverse(), world_b);
}

} // namespace

// The scene handle. Defined outside the anonymous namespace because
// occt_scene_t names it across translation units.
struct occt_scene_s
{
  std::vector<scene_part> parts;
  int32_t                 total_triangles = 0;
};

namespace
{

// Brings every posed part's transform and box up to date. Lazy, so a chain posed link by
// link pays once per link; and cheap, because a pose no longer rebuilds anything -- this
// is a matrix product and at most 32 box transforms per moved part.
int32_t refit(occt_scene_s* scene)
{
  int32_t refreshed = 0;

  for (scene_part& part : scene->parts)
  {
    if (part.dirty)
    {
      refresh(part);
      ++refreshed;
    }
  }

  return refreshed;
}

// Shared skeleton for every pairwise query: broad phase over a candidate list, then a
// narrow-phase callback per surviving pair. Keeping this in one place is what
// guarantees overlaps and clearances agree about which pairs are candidates -- two
// hand-rolled loops drifted apart once already, and the symptom was a clash that had
// no clearance.
template <typename Narrow>
void run_pairs(occt_scene_s*                                   scene,
               const std::vector<std::pair<int32_t, int32_t>>& pairs,
               double                                          slack,
               occt_scene_stats*                               stats,
               Narrow&&                                        narrow)
{
  const auto broad_start = std::chrono::steady_clock::now();

  std::vector<std::pair<int32_t, int32_t>> candidates;
  int32_t                                  rejected = 0;

  for (const auto& pair : pairs)
  {
    if (scene->parts[static_cast<size_t>(pair.first)].boxes_overlap(
          scene->parts[static_cast<size_t>(pair.second)], slack))
    {
      candidates.push_back(pair);
    }
    else
    {
      ++rejected;
    }
  }

  const double broad_ms = ms_since(broad_start);

  const auto narrow_start = std::chrono::steady_clock::now();
  for (const auto& pair : candidates)
  {
    narrow(pair.first, pair.second);
  }
  const double narrow_ms = ms_since(narrow_start);

  if (stats != nullptr)
  {
    stats->parts          = static_cast<int32_t>(scene->parts.size());
    stats->triangles      = scene->total_triangles;
    stats->pairs_total    = static_cast<int32_t>(pairs.size());
    stats->pairs_rejected = rejected;
    stats->pairs_tested   = static_cast<int32_t>(candidates.size());
    stats->broad_ms       = broad_ms;
    stats->narrow_ms      = narrow_ms;
  }
}

std::vector<std::pair<int32_t, int32_t>> all_pairs(const occt_scene_s* scene)
{
  const int32_t                            count = static_cast<int32_t>(scene->parts.size());
  std::vector<std::pair<int32_t, int32_t>> pairs;
  pairs.reserve(count > 1 ? static_cast<size_t>(count) * static_cast<size_t>(count - 1) / 2 : 0);

  for (int32_t i = 0; i < count; ++i)
  {
    for (int32_t j = i + 1; j < count; ++j)
    {
      pairs.emplace_back(i, j);
    }
  }

  return pairs;
}

// The minimum distance between two posed parts, below `seed_sq`.
distance_policy pair_distance(const scene_part& a,
                              const rigid&      world_a,
                              const scene_part& b,
                              const rigid&      world_b,
                              double            seed_sq)
{
  distance_policy policy(seed_sq);
  traverse(*a.geometry, *b.geometry, relative(world_a, world_b), policy);
  return policy;
}

// Resolves a moving/stationary index pair into two clean lists: moving de-duplicated,
// and stationary = the given list (or every other part when none is given) minus any
// part that is also moving. A part cannot be on both sides of one motion.
occt_status split_sets(const occt_scene_s*   scene,
                       const int32_t*        moving,
                       int32_t               moving_count,
                       const int32_t*        stationary,
                       int32_t               stationary_count,
                       std::vector<int32_t>& out_moving,
                       std::vector<int32_t>& out_stationary)
{
  const int32_t count = static_cast<int32_t>(scene->parts.size());

  if (moving_count <= 0 || moving == nullptr)
  {
    return ::occt_shim::fail(OCCT_ERR_INVALID_ARG, "the moving set is empty");
  }

  if (stationary_count < 0 || (stationary_count > 0 && stationary == nullptr))
  {
    return ::occt_shim::fail(OCCT_ERR_INVALID_ARG, "stationary set pointer is null");
  }

  std::vector<char> is_moving(static_cast<size_t>(count), 0);

  for (int32_t i = 0; i < moving_count; ++i)
  {
    const int32_t index = moving[i];
    if (index < 0 || index >= count)
    {
      return ::occt_shim::fail(OCCT_ERR_INVALID_ARG, "moving part index is out of range");
    }

    if (is_moving[static_cast<size_t>(index)] == 0)
    {
      is_moving[static_cast<size_t>(index)] = 1;
      out_moving.push_back(index);
    }
  }

  std::vector<char> seen(static_cast<size_t>(count), 0);

  const auto admit = [&](int32_t index) {
    if (is_moving[static_cast<size_t>(index)] == 0 && seen[static_cast<size_t>(index)] == 0)
    {
      seen[static_cast<size_t>(index)] = 1;
      out_stationary.push_back(index);
    }
  };

  if (stationary_count == 0)
  {
    for (int32_t i = 0; i < count; ++i)
    {
      admit(i);
    }
  }
  else
  {
    for (int32_t i = 0; i < stationary_count; ++i)
    {
      const int32_t index = stationary[i];
      if (index < 0 || index >= count)
      {
        return ::occt_shim::fail(OCCT_ERR_INVALID_ARG, "stationary part index is out of range");
      }
      admit(index);
    }
  }

  if (out_stationary.empty())
  {
    return ::occt_shim::fail(OCCT_ERR_INVALID_ARG,
                             "nothing is stationary: every listed part is also moving");
  }

  return OCCT_OK;
}

void fill_clearance(occt_clearance&       out,
                    int32_t               first,
                    int32_t               second,
                    const distance_policy& query,
                    const rigid&          world_first)
{
  out.first_part  = first;
  out.second_part = second;
  out.distance    = std::sqrt(query.best_sq);

  // Both witnesses are in the FIRST part's rest frame -- the traversal moved the second
  // part into it -- so both go back to world through the first part's transform.
  const Vec3 on_first  = world_first.apply(query.on_a);
  const Vec3 on_second = world_first.apply(query.on_b);

  out.on_first.x  = on_first.x();
  out.on_first.y  = on_first.y();
  out.on_first.z  = on_first.z();
  out.on_second.x = on_second.x();
  out.on_second.y = on_second.y();
  out.on_second.z = on_second.z();
}

occt_pnt to_occt(const Vec3& v)
{
  occt_pnt p;
  p.x = v.x();
  p.y = v.y();
  p.z = v.z();
  return p;
}

// ------------------------------------------------------------------- sweep

// The closest pair of triangles last time, tracked across steps. Re-measured first at
// the next pose, it hands the traversal an incumbent that is usually within a hair of
// the answer, so almost every node is rejected on its first box test.
struct closest_feature
{
  int32_t moving     = -1;
  int32_t stationary = -1;
  int     tri_moving = -1;
  int     tri_fixed  = -1;
};

struct set_distance_result
{
  double  sq     = kInfinity;
  int32_t moving = -1;
  int32_t fixed  = -1;
  Vec3    on_moving;
  Vec3    on_fixed;
};

// Minimum distance between every moving part, moved by `motion`, and every stationary
// part -- below `bound_sq`. Pairs are visited nearest-box-first so the incumbent
// tightens as early as it can.
void set_distance(const occt_scene_s*         scene,
                  const std::vector<int32_t>& moving,
                  const std::vector<int32_t>& stationary,
                  const rigid&                motion,
                  double                      bound_sq,
                  closest_feature&            feature,
                  set_distance_result&        out,
                  int32_t&                    traversals)
{
  struct candidate
  {
    double  metric;
    size_t  m;
    int32_t s;
  };

  std::vector<rigid> world(moving.size());
  std::vector<Vec3>  lo(moving.size());
  std::vector<Vec3>  hi(moving.size());

  for (size_t i = 0; i < moving.size(); ++i)
  {
    const scene_part& part = scene->parts[static_cast<size_t>(moving[i])];
    world[i]               = compose(motion, part.world);
    world_box(*part.geometry, world[i], lo[i], hi[i]);
  }

  out = set_distance_result();
  double best_sq = bound_sq;

  const auto consider = [&](size_t m, int32_t s, const distance_policy& query) {
    if (query.found && query.best_sq < best_sq)
    {
      best_sq        = query.best_sq;
      out.sq         = query.best_sq;
      out.moving     = moving[m];
      out.fixed      = s;
      out.on_moving  = world[m].apply(query.on_a);
      out.on_fixed   = world[m].apply(query.on_b);
      feature.moving     = moving[m];
      feature.stationary = s;
      feature.tri_moving = query.tri_a;
      feature.tri_fixed  = query.tri_b;
    }
  };

  // The tracked feature first.
  if (feature.moving >= 0)
  {
    const auto at = std::find(moving.begin(), moving.end(), feature.moving);
    if (at != moving.end())
    {
      const size_t      m     = static_cast<size_t>(at - moving.begin());
      const scene_part& a     = scene->parts[static_cast<size_t>(feature.moving)];
      const scene_part& b     = scene->parts[static_cast<size_t>(feature.stationary)];
      const rigid       rel   = relative(world[m], b.world);

      Vec3 va[3];
      Vec3 vb[3];
      a.geometry->vertices(feature.tri_moving, va);
      b.geometry->vertices(feature.tri_fixed, vb);
      vb[0] = rel.apply(vb[0]);
      vb[1] = rel.apply(vb[1]);
      vb[2] = rel.apply(vb[2]);

      distance_policy seed(best_sq);
      seed.accept(feature.tri_moving, feature.tri_fixed, va, vb);
      consider(m, feature.stationary, seed);
    }
  }

  std::vector<candidate> candidates;
  candidates.reserve(moving.size() * stationary.size());

  for (size_t m = 0; m < moving.size(); ++m)
  {
    for (const int32_t s : stationary)
    {
      const scene_part& part   = scene->parts[static_cast<size_t>(s)];
      const double      metric = box_sq_distance(lo[m], hi[m], part.lo, part.hi);
      if (metric < best_sq)
      {
        candidates.push_back(candidate{metric, m, s});
      }
    }
  }

  std::sort(candidates.begin(), candidates.end(),
            [](const candidate& x, const candidate& y) { return x.metric < y.metric; });

  for (const candidate& c : candidates)
  {
    if (c.metric >= best_sq)
    {
      break; // sorted, so nothing further can beat the incumbent either
    }

    const scene_part& a = scene->parts[static_cast<size_t>(moving[c.m])];
    const scene_part& b = scene->parts[static_cast<size_t>(c.s)];

    ++traversals;
    consider(c.m, c.s, pair_distance(a, world[c.m], b, b.world, best_sq));

    if (best_sq <= 0.0)
    {
      break;
    }
  }
}

// Fastest any point of a moving part can travel per unit of the sweep parameter: the
// Lipschitz constant of the distance function. Radius from the axis for a rotation --
// taken at box corners, which bound the part because distance to a line is convex --
// and 1 for a translation along a unit axis.
double motion_speed(const occt_scene_s*         scene,
                    const std::vector<int32_t>& moving,
                    bool                        rotation,
                    const gp_Pnt&               origin,
                    const gp_Dir&               axis)
{
  if (!rotation)
  {
    return 1.0;
  }

  double speed = 0.0;

  for (const int32_t index : moving)
  {
    const scene_part& part = scene->parts[static_cast<size_t>(index)];

    for (const int node : part.geometry->frontier)
    {
      Vec3 lo;
      Vec3 hi;
      transform_box(part.world, part.geometry->tree->MinPoint(node),
                    part.geometry->tree->MaxPoint(node), lo, hi);

      for (int corner = 0; corner < 8; ++corner)
      {
        const gp_Vec from(origin,
                          gp_Pnt((corner & 1) != 0 ? hi.x() : lo.x(),
                                 (corner & 2) != 0 ? hi.y() : lo.y(),
                                 (corner & 4) != 0 ? hi.z() : lo.z()));

        const gp_Vec along  = gp_Vec(axis) * from.Dot(gp_Vec(axis));
        speed               = std::max(speed, (from - along).Magnitude());
      }
    }
  }

  return speed;
}

// Approximate shared volume of two posed parts. Defined after the exports it serves.
void measure_overlap_volume(const part_geometry& first_geometry,
                            const rigid&         first_world,
                            const Vec3&          first_lo,
                            const Vec3&          first_hi,
                            const part_geometry& second_geometry,
                            const rigid&         second_world,
                            const Vec3&          second_lo,
                            const Vec3&          second_hi,
                            int32_t              resolution,
                            occt_overlap_volume& result);

} // namespace

extern "C"
{

  occt_status occt_scene_create(occt_scene_t** out_scene)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_scene);

    occt_scene_t* scene = new (std::nothrow) occt_scene_s();
    OCCT_REQUIRE(scene != nullptr, OCCT_ERR_OUT_OF_MEMORY, "could not allocate scene");

    *out_scene = scene;
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  void occt_scene_destroy(occt_scene_t* scene)
  {
    delete scene;
  }

  occt_status occt_scene_add(occt_scene_t*           scene,
                             const occt_shape_t*     shape,
                             const occt_mesh_params* params,
                             double                  padding,
                             int32_t*                out_index)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(scene != nullptr, OCCT_ERR_INVALID_ARG, "scene handle is null");
    OCCT_REQUIRE_SHAPE(shape);

    double deflection = 0.0;

    if (params != nullptr)
    {
      OCCT_REQUIRE(params->linear_deflection > 0.0, OCCT_ERR_INVALID_ARG,
                   "linear deflection must be positive");
      OCCT_REQUIRE(params->angular_deflection > 0.0, OCCT_ERR_INVALID_ARG,
                   "angular deflection must be positive");

      // A no-op on a shape already meshed at least this finely, so passing params for a
      // pre-meshed part costs a consistency check and keeps its triangulation -- and
      // therefore still finds that triangulation's geometry in the cache.
      //
      // The constructor MESHES; it calls Perform itself. A second Perform() used to follow
      // here and ran the whole pipeline again as a consistency pass over every face.
      const BRepMesh_IncrementalMesh mesher(shape->shape,
                                            params->linear_deflection,
                                            params->relative != 0,
                                            params->angular_deflection,
                                            params->parallel != 0);
      (void)mesher;
      deflection = params->linear_deflection;
    }

    // Fold the root location out when it is rigid, so located instances of one TShape
    // share one BVH. A scaled or mirrored location is baked into the vertices instead,
    // because every distance below assumes the part's transform preserves distance.
    const TopoDS_Shape& source = shape->shape;
    scene_part          part;
    const bool          folded = from_trsf(source.Location().Transformation(), part.base);
    const TopoDS_Shape  local  = folded ? source.Located(TopLoc_Location()) : source;

    if (!folded)
    {
      part.base = rigid();
    }

    {
      const occt_status status = acquire_geometry(local, folded, part.geometry, part.shared);
      if (status != OCCT_OK)
      {
        return status;
      }
    }

    refresh(part);

    // A negative padding means "use the deflection", which is the correct default and
    // the reason the parameter is signed. With no params supplied the deflection is
    // unknown, so fall back to a fraction of the part size rather than to zero -- zero
    // is the value that makes the broad phase unsound.
    if (padding >= 0.0)
    {
      part.pad = padding;
    }
    else if (deflection > 0.0)
    {
      part.pad = deflection;
    }
    else
    {
      const Vec3 size = part.hi - part.lo;
      part.pad        = 0.001 * std::max({size.x(), size.y(), size.z()});
    }

    const int32_t triangles = part.geometry->triangle_count;

    scene->parts.push_back(std::move(part));
    scene->total_triangles += triangles;

    if (out_index != nullptr)
    {
      *out_index = static_cast<int32_t>(scene->parts.size()) - 1;
    }

    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_scene_count(const occt_scene_t* scene, int32_t* out_count)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(scene != nullptr, OCCT_ERR_INVALID_ARG, "scene handle is null");
    OCCT_REQUIRE_OUT(out_count);

    *out_count = static_cast<int32_t>(scene->parts.size());
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_scene_part_info(const occt_scene_t* scene,
                                   int32_t             index,
                                   occt_scene_part*    out_part)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(scene != nullptr, OCCT_ERR_INVALID_ARG, "scene handle is null");
    OCCT_REQUIRE_OUT(out_part);
    OCCT_REQUIRE(index >= 0 && index < static_cast<int32_t>(scene->parts.size()),
                 OCCT_ERR_INVALID_ARG, "part index is out of range");

    // Boxes are refreshed lazily, so bring this one up to date rather than report the
    // pose before last. The scene is not const in any sense that matters here -- this is
    // the same refresh any query would do.
    scene_part& part = const_cast<occt_scene_s*>(scene)->parts[static_cast<size_t>(index)];
    if (part.dirty)
    {
      refresh(part);
    }

    out_part->index           = index;
    out_part->face_count      = part.geometry->face_count;
    out_part->triangle_count  = part.geometry->triangle_count;
    out_part->shares_geometry = part.shared ? 1 : 0;
    out_part->bounds.xmin     = part.lo.x() - part.pad;
    out_part->bounds.ymin     = part.lo.y() - part.pad;
    out_part->bounds.zmin     = part.lo.z() - part.pad;
    out_part->bounds.xmax     = part.hi.x() + part.pad;
    out_part->bounds.ymax     = part.hi.y() + part.pad;
    out_part->bounds.zmax     = part.hi.z() + part.pad;

    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_scene_overlaps(occt_scene_t*      scene,
                                  double             tolerance,
                                  occt_interference* out_results,
                                  int32_t            capacity,
                                  int32_t*           out_written,
                                  occt_scene_stats*  out_stats)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(scene != nullptr, OCCT_ERR_INVALID_ARG, "scene handle is null");
    OCCT_REQUIRE_OUT(out_written);
    OCCT_REQUIRE(tolerance >= 0.0, OCCT_ERR_INVALID_ARG, "tolerance must not be negative");
    OCCT_REQUIRE(capacity >= 0, OCCT_ERR_INVALID_ARG, "capacity must not be negative");
    OCCT_REQUIRE(capacity == 0 || out_results != nullptr, OCCT_ERR_INVALID_ARG,
                 "result buffer is null");

    refit(scene);

    int32_t found   = 0;
    int32_t written = 0;

    const double effective = std::max(tolerance, kContact);

    run_pairs(scene, all_pairs(scene), tolerance, out_stats, [&](int32_t i, int32_t j) {
      const scene_part& first  = scene->parts[static_cast<size_t>(i)];
      const scene_part& second = scene->parts[static_cast<size_t>(j)];

      overlap_policy policy(effective, *first.geometry, *second.geometry);
      traverse(*first.geometry, *second.geometry, relative(first.world, second.world), policy);

      if (!policy.any)
      {
        return;
      }

      ++found;

      if (written >= capacity)
      {
        return;
      }

      occt_interference& out = out_results[written];
      out.first_part         = i;
      out.second_part        = j;
      out.first_faces_hit    = policy.faces_a;
      out.second_faces_hit   = policy.faces_b;

      // 0-based face ids from the geometry, +1 to join to occt_face_info.index. Both come
      // from ONE triangle pair, so they are a matched pair -- they used to be read off two
      // transposed maps, which cost a production crash; see the self-test.
      out.first_face  = policy.face_a + 1;
      out.second_face = policy.face_b + 1;
      out.at          = to_occt(first.world.apply(policy.at));

      ++written;
    });

    *out_written = written;

    if (out_stats != nullptr)
    {
      out_stats->results_found = found;
    }

    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_scene_clearances(occt_scene_t*     scene,
                                    double            max_distance,
                                    occt_clearance*   out_results,
                                    int32_t           capacity,
                                    int32_t*          out_written,
                                    occt_scene_stats* out_stats)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(scene != nullptr, OCCT_ERR_INVALID_ARG, "scene handle is null");
    OCCT_REQUIRE_OUT(out_written);
    OCCT_REQUIRE(max_distance > 0.0, OCCT_ERR_INVALID_ARG, "max distance must be positive");
    OCCT_REQUIRE(capacity >= 0, OCCT_ERR_INVALID_ARG, "capacity must not be negative");
    OCCT_REQUIRE(capacity == 0 || out_results != nullptr, OCCT_ERR_INVALID_ARG,
                 "result buffer is null");

    refit(scene);

    int32_t found   = 0;
    int32_t written = 0;

    // The broad phase uses the SAME cutoff as the traversal, so a pair whose
    // boxes are further apart than max_distance never reaches the narrow phase.
    run_pairs(scene, all_pairs(scene), max_distance, out_stats, [&](int32_t i, int32_t j) {
      const scene_part& first  = scene->parts[static_cast<size_t>(i)];
      const scene_part& second = scene->parts[static_cast<size_t>(j)];

      const distance_policy query =
        pair_distance(first, first.world, second, second.world, max_distance * max_distance);

      if (!query.found)
      {
        return; // nothing within the cutoff
      }

      ++found;

      if (written < capacity)
      {
        fill_clearance(out_results[written], i, j, query, first.world);
        ++written;
      }
    });

    *out_written = written;

    if (out_stats != nullptr)
    {
      out_stats->results_found = found;
    }

    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_scene_clearances_between(occt_scene_t*     scene,
                                            const int32_t*    moving,
                                            int32_t           moving_count,
                                            const int32_t*    stationary,
                                            int32_t           stationary_count,
                                            double            max_distance,
                                            occt_clearance*   out_results,
                                            int32_t           capacity,
                                            int32_t*          out_written,
                                            occt_scene_stats* out_stats)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(scene != nullptr, OCCT_ERR_INVALID_ARG, "scene handle is null");
    OCCT_REQUIRE_OUT(out_written);
    OCCT_REQUIRE(max_distance > 0.0, OCCT_ERR_INVALID_ARG, "max distance must be positive");
    OCCT_REQUIRE(capacity >= 0, OCCT_ERR_INVALID_ARG, "capacity must not be negative");
    OCCT_REQUIRE(capacity == 0 || out_results != nullptr, OCCT_ERR_INVALID_ARG,
                 "result buffer is null");

    std::vector<int32_t> moving_set;
    std::vector<int32_t> stationary_set;
    {
      const occt_status status = split_sets(scene, moving, moving_count, stationary,
                                            stationary_count, moving_set, stationary_set);
      if (status != OCCT_OK)
      {
        return status;
      }
    }

    refit(scene);

    std::vector<std::pair<int32_t, int32_t>> pairs;
    pairs.reserve(moving_set.size() * stationary_set.size());

    for (const int32_t m : moving_set)
    {
      for (const int32_t s : stationary_set)
      {
        pairs.emplace_back(m, s);
      }
    }

    int32_t found   = 0;
    int32_t written = 0;

    run_pairs(scene, pairs, max_distance, out_stats, [&](int32_t m, int32_t s) {
      const scene_part& first  = scene->parts[static_cast<size_t>(m)];
      const scene_part& second = scene->parts[static_cast<size_t>(s)];

      const distance_policy query =
        pair_distance(first, first.world, second, second.world, max_distance * max_distance);

      if (!query.found)
      {
        return;
      }

      ++found;

      if (written < capacity)
      {
        fill_clearance(out_results[written], m, s, query, first.world);
        ++written;
      }
    });

    *out_written = written;

    if (out_stats != nullptr)
    {
      out_stats->results_found = found;
    }

    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_scene_set_placement(occt_scene_t* scene,
                                      int32_t       part_index,
                                      occt_pnt      origin,
                                      occt_pnt      axis,
                                      double        radians,
                                      occt_pnt      translation)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(scene != nullptr, OCCT_ERR_INVALID_ARG, "scene handle is null");
    OCCT_REQUIRE(part_index >= 0 && part_index < static_cast<int32_t>(scene->parts.size()),
                 OCCT_ERR_INVALID_ARG, "part index is out of range");

    scene_part& part = scene->parts[static_cast<size_t>(part_index)];

    gp_Trsf placement;

    const gp_Vec direction(axis.x, axis.y, axis.z);
    if (direction.Magnitude() > gp::Resolution() && radians != 0.0)
    {
      placement.SetRotation(gp_Ax1(::occt_shim::to_pnt(origin), gp_Dir(direction)), radians);
    }
    else if (radians != 0.0)
    {
      return ::occt_shim::fail(OCCT_ERR_INVALID_ARG,
                               "rotation axis is a zero vector");
    }

    if (translation.x != 0.0 || translation.y != 0.0 || translation.z != 0.0)
    {
      gp_Trsf shift;
      shift.SetTranslation(gp_Vec(translation.x, translation.y, translation.z));
      placement = shift * placement; // rotate about the axis, then translate
    }

    // REPLACES the placement; it does not compose with the previous one. A sweep steps a
    // joint through a range and back, and composing would drift instead of returning to
    // the rest pose.
    part.placement = placement;
    part.dirty     = true;

    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_scene_reset_placement(occt_scene_t* scene, int32_t part_index)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(scene != nullptr, OCCT_ERR_INVALID_ARG, "scene handle is null");
    OCCT_REQUIRE(part_index >= 0 && part_index < static_cast<int32_t>(scene->parts.size()),
                 OCCT_ERR_INVALID_ARG, "part index is out of range");

    scene_part& part = scene->parts[static_cast<size_t>(part_index)];

    part.placement = gp_Trsf();
    part.dirty     = true;

    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_scene_refit(occt_scene_t* scene, int32_t* out_rebuilt)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(scene != nullptr, OCCT_ERR_INVALID_ARG, "scene handle is null");

    const int32_t refreshed = refit(scene);

    if (out_rebuilt != nullptr)
    {
      *out_rebuilt = refreshed;
    }

    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_scene_overlap_volume(occt_scene_t*         scene,
                                        int32_t               first,
                                        int32_t               second,
                                        int32_t               resolution,
                                        occt_overlap_volume*  out)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(scene != nullptr, OCCT_ERR_INVALID_ARG, "scene handle is null");
    OCCT_REQUIRE_OUT(out);

    const int32_t count = static_cast<int32_t>(scene->parts.size());
    OCCT_REQUIRE(first >= 0 && first < count, OCCT_ERR_INVALID_ARG,
                 "first part index is out of range");
    OCCT_REQUIRE(second >= 0 && second < count, OCCT_ERR_INVALID_ARG,
                 "second part index is out of range");
    OCCT_REQUIRE(first != second, OCCT_ERR_INVALID_ARG,
                 "a part's overlap with itself is not an interference");
    OCCT_REQUIRE(resolution >= 4 && resolution <= 1024, OCCT_ERR_INVALID_ARG,
                 "resolution must be between 4 and 1024");

    refit(scene);

    const scene_part& a = scene->parts[static_cast<size_t>(first)];
    const scene_part& b = scene->parts[static_cast<size_t>(second)];

    measure_overlap_volume(*a.geometry, a.world, a.lo, a.hi, *b.geometry, b.world, b.lo, b.hi,
                           resolution, *out);
    return OCCT_OK;
    OCCT_GUARD_END()
  }

} // extern "C"

namespace
{

// Ray stabbing, for the export above and for the sweep's volume confirmation -- which
// asks at poses no part has actually been placed in, hence explicit transforms and boxes.
void measure_overlap_volume(const part_geometry& first_geometry,
                            const rigid&         first_world,
                            const Vec3&          first_lo,
                            const Vec3&          first_hi,
                            const part_geometry& second_geometry,
                            const rigid&         second_world,
                            const Vec3&          second_lo,
                            const Vec3&          second_hi,
                            int32_t              resolution,
                            occt_overlap_volume& result)
{
    // The integration reads each posed part as `a` / `b`.
    struct posed
    {
      const part_geometry* geometry;
      rigid                world;
      Vec3                 lo;
      Vec3                 hi;
    };

    const posed          a{&first_geometry, first_world, first_lo, first_hi};
    const posed          b{&second_geometry, second_world, second_lo, second_hi};
    occt_overlap_volume* out = &result;

    *out = occt_overlap_volume{};
    out->resolution = resolution;

    // Sampling region: the intersection of the two UNPADDED boxes. Nothing outside it
    // can be in both parts, so there is no reason to sample there.
    double lo[3] = {std::max(a.lo.x(), b.lo.x()),
                    std::max(a.lo.y(), b.lo.y()),
                    std::max(a.lo.z(), b.lo.z())};
    double hi[3] = {std::min(a.hi.x(), b.hi.x()),
                    std::min(a.hi.y(), b.hi.y()),
                    std::min(a.hi.z(), b.hi.z())};

    if (lo[0] >= hi[0] || lo[1] >= hi[1] || lo[2] >= hi[2])
    {
      return; // boxes miss: volume 0, and nothing to integrate
    }

    // Integrate along the LONGEST axis and grid the other two.
    //
    // The integration axis is handled exactly -- every crossing is solved for -- so the
    // only discretisation is in the two gridded axes. Choosing the longest axis to
    // integrate leaves the SMALLEST cross-section to be gridded, which is where the n x n
    // cells buy the most resolution.
    int axis = 0;
    for (int k = 1; k < 3; ++k)
    {
      if (hi[k] - lo[k] > hi[axis] - lo[axis])
      {
        axis = k;
      }
    }

    const int u = (axis + 1) % 3;
    const int v = (axis + 2) % 3;

    const double du = (hi[u] - lo[u]) / resolution;
    const double dv = (hi[v] - lo[v]) / resolution;
    const double cell = du * dv;

    out->cell_area = cell;
    out->axis = axis;

    // The ray must start outside BOTH PARTS, not merely before the overlap box.
    //
    // Starting at the overlap box was wrong in a way that read as "no overlap": the parts
    // extend past their shared box, so a ray beginning there often begins INSIDE one of
    // them, is crossed an odd number of times, fails the parity check and is discarded.
    // Every scanline was thrown away and the volume came back 0.0 -- which is a plausible
    // answer, not an error, and it was reported for a corner-to-corner overlap, a sphere
    // inside a box, and every partially-inserted pin.
    //
    // Parity only holds for a ray that starts in free space, so the launch plane has to
    // clear both parts entirely.
    const double span   = std::max(a.hi[axis], b.hi[axis]) - std::min(a.lo[axis], b.lo[axis]);
    const double launch = std::min(a.lo[axis], b.lo[axis]) - (0.01 * span) - 1.0;

    const rigid to_a = a.world.inverse();
    const rigid to_b = b.world.inverse();

    double total = 0.0;
    int32_t rays = 0;
    int32_t skipped = 0;

    bool   any = false;
    double bmin[3] = {0.0, 0.0, 0.0};
    double bmax[3] = {0.0, 0.0, 0.0};

    std::vector<crossing> hits;
    std::vector<int>      stack;
    hits.reserve(64);
    stack.reserve(64);

    for (int i = 0; i < resolution; ++i)
    {
      for (int j = 0; j < resolution; ++j)
      {
        double origin[3];
        origin[axis] = launch;

        // CELL CENTRES, not grid lines. A ray on a grid line lands exactly on the
        // shared edge of axis-aligned box geometry, where a crossing is ambiguous and
        // parity breaks -- and box geometry is most of a real assembly.
        origin[u] = lo[u] + ((i + 0.5) * du);
        origin[v] = lo[v] + ((j + 0.5) * dv);

        hits.clear();
        collect_crossings(*a.geometry, to_a, origin, axis, 0, hits, stack);
        collect_crossings(*b.geometry, to_b, origin, axis, 1, hits, stack);

        if (hits.empty())
        {
          ++rays;
          continue;
        }

        // Parity check per mesh. A closed surface is crossed an even number of times;
        // an odd count means the ray grazed an edge and the interval pairing below
        // would be garbage. Skip the ray and COUNT it, so a caller can see that the
        // integration was degraded rather than trusting a quietly wrong volume.
        int parity[2] = {0, 0};
        for (const crossing& c : hits)
        {
          ++parity[c.which];
        }

        if ((parity[0] % 2) != 0 || (parity[1] % 2) != 0)
        {
          ++skipped;
          continue;
        }

        ++rays;

        std::sort(hits.begin(), hits.end());

        // One walk, two depth counters. Inside both parts exactly where both are
        // positive, which needs no interval lists and no set intersection.
        int    depth[2] = {0, 0};
        double from     = 0.0;
        bool   inside   = false;

        for (const crossing& c : hits)
        {
          const bool was = inside;

          depth[c.which] = depth[c.which] == 0 ? 1 : 0;
          inside         = depth[0] != 0 && depth[1] != 0;

          if (!was && inside)
          {
            from = c.t;
          }
          else if (was && !inside)
          {
            const double a0 = std::max(from, lo[axis] - origin[axis]);
            const double a1 = std::min(c.t, hi[axis] - origin[axis]);

            if (a1 > a0)
            {
              total += a1 - a0;

              const double p0 = origin[axis] + a0;
              const double p1 = origin[axis] + a1;

              if (!any)
              {
                any = true;
                bmin[axis] = p0;
                bmax[axis] = p1;
                bmin[u] = bmax[u] = origin[u];
                bmin[v] = bmax[v] = origin[v];
              }
              else
              {
                bmin[axis] = std::min(bmin[axis], p0);
                bmax[axis] = std::max(bmax[axis], p1);
                bmin[u]    = std::min(bmin[u], origin[u]);
                bmax[u]    = std::max(bmax[u], origin[u]);
                bmin[v]    = std::min(bmin[v], origin[v]);
                bmax[v]    = std::max(bmax[v], origin[v]);
              }
            }
          }
        }
      }
    }

    out->volume       = total * cell;
    out->rays         = rays;
    out->rays_skipped = skipped;

    if (any)
    {
      // Grown by half a cell in the two GRIDDED axes. The samples are cell centres, so
      // the true region extends up to half a cell beyond the outermost one -- reporting
      // the sample extent would understate the box, and a clash box that is smaller than
      // the clash is the wrong way to be wrong.
      bmin[u] -= 0.5 * du;
      bmax[u] += 0.5 * du;
      bmin[v] -= 0.5 * dv;
      bmax[v] += 0.5 * dv;

      out->bounds.xmin = bmin[0];
      out->bounds.ymin = bmin[1];
      out->bounds.zmin = bmin[2];
      out->bounds.xmax = bmax[0];
      out->bounds.ymax = bmax[1];
      out->bounds.zmax = bmax[2];
    }
}

} // namespace

extern "C"
{

  occt_status occt_scene_distance(occt_scene_t* scene,
                                  int32_t       first,
                                  int32_t       second,
                                  double        max_distance,
                                  double*       out_distance,
                                  occt_pnt*     out_on_first,
                                  occt_pnt*     out_on_second)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(scene != nullptr, OCCT_ERR_INVALID_ARG, "scene handle is null");
    OCCT_REQUIRE_OUT(out_distance);
    OCCT_REQUIRE(max_distance > 0.0, OCCT_ERR_INVALID_ARG, "max distance must be positive");

    const int32_t count = static_cast<int32_t>(scene->parts.size());
    OCCT_REQUIRE(first >= 0 && first < count, OCCT_ERR_INVALID_ARG,
                 "first part index is out of range");
    OCCT_REQUIRE(second >= 0 && second < count, OCCT_ERR_INVALID_ARG,
                 "second part index is out of range");
    OCCT_REQUIRE(first != second, OCCT_ERR_INVALID_ARG,
                 "a part's distance to itself is not a clearance");

    refit(scene);

    const scene_part& a = scene->parts[static_cast<size_t>(first)];
    const scene_part& b = scene->parts[static_cast<size_t>(second)];

    const distance_policy query =
      pair_distance(a, a.world, b, b.world, max_distance * max_distance);

    *out_distance = query.found ? std::sqrt(query.best_sq) : max_distance;

    const occt_pnt origin = ::occt_shim::from_pnt(gp_Pnt(0.0, 0.0, 0.0));

    if (out_on_first != nullptr)
    {
      *out_on_first = query.found ? to_occt(a.world.apply(query.on_a)) : origin;
    }

    if (out_on_second != nullptr)
    {
      *out_on_second = query.found ? to_occt(a.world.apply(query.on_b)) : origin;
    }

    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_scene_sweep(occt_scene_t*            scene,
                               const int32_t*           moving,
                               int32_t                  moving_count,
                               const int32_t*           stationary,
                               int32_t                  stationary_count,
                               const occt_sweep_params* params,
                               occt_sweep_result*       out)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(scene != nullptr, OCCT_ERR_INVALID_ARG, "scene handle is null");
    OCCT_REQUIRE(params != nullptr, OCCT_ERR_INVALID_ARG, "sweep parameters are null");
    OCCT_REQUIRE_OUT(out);
    OCCT_REQUIRE(params->motion == 0 || params->motion == 1, OCCT_ERR_INVALID_ARG,
                 "motion must be 0 (rotate) or 1 (translate)");
    OCCT_REQUIRE(std::isfinite(params->start) && std::isfinite(params->end),
                 OCCT_ERR_INVALID_ARG, "sweep range must be finite");
    OCCT_REQUIRE(params->tolerance > 0.0, OCCT_ERR_INVALID_ARG, "tolerance must be positive");
    OCCT_REQUIRE(params->threshold >= 0.0, OCCT_ERR_INVALID_ARG,
                 "threshold must not be negative");
    OCCT_REQUIRE(params->max_step >= 0.0, OCCT_ERR_INVALID_ARG,
                 "max step must not be negative");
    OCCT_REQUIRE(params->max_steps >= 0, OCCT_ERR_INVALID_ARG,
                 "max steps must not be negative");
    OCCT_REQUIRE(params->min_step >= 0.0, OCCT_ERR_INVALID_ARG,
                 "min step must not be negative");
    OCCT_REQUIRE(params->max_step == 0.0 || params->max_step >= params->min_step,
                 OCCT_ERR_INVALID_ARG, "max step must not be below min step");
    OCCT_REQUIRE(params->contact_volume >= 0.0, OCCT_ERR_INVALID_ARG,
                 "contact volume must not be negative");

    const gp_Vec axis_vector(params->axis.x, params->axis.y, params->axis.z);
    OCCT_REQUIRE(axis_vector.Magnitude() > gp::Resolution(), OCCT_ERR_INVALID_ARG,
                 "sweep axis is a zero vector");

    std::vector<int32_t> moving_set;
    std::vector<int32_t> stationary_set;
    {
      const occt_status status = split_sets(scene, moving, moving_count, stationary,
                                            stationary_count, moving_set, stationary_set);
      if (status != OCCT_OK)
      {
        return status;
      }
    }

    refit(scene);

    const auto started = std::chrono::steady_clock::now();

    const bool   rotation = params->motion == 0;
    const gp_Dir axis(axis_vector);
    const gp_Pnt origin = ::occt_shim::to_pnt(params->origin);
    const gp_Ax1 line(origin, axis);

    const auto motion_at = [&](double s) {
      gp_Trsf trsf;
      if (s != 0.0)
      {
        if (rotation)
        {
          trsf.SetRotation(line, s);
        }
        else
        {
          trsf.SetTranslation(gp_Vec(axis) * s);
        }
      }

      rigid r;
      from_trsf(trsf, r);
      return r;
    };

    // Lipschitz constant of the distance in the sweep parameter. Floored so a moving set
    // sitting on the axis -- which does not move at all -- steps straight to the end
    // rather than dividing by zero.
    const double speed =
      std::max(motion_speed(scene, moving_set, rotation, origin, axis), 1.0e-12);

    const double  direction = params->end >= params->start ? 1.0 : -1.0;
    const int32_t max_steps = params->max_steps > 0 ? params->max_steps : 100000;
    const double  tolerance = params->tolerance;
    const double  threshold = params->threshold;
    const double  min_step  = params->min_step;
    const double  contact   = params->contact_volume;

    *out                 = occt_sweep_result{};
    out->min_distance    = kInfinity;
    out->min_lower_bound = kInfinity;
    out->first_hit_at    = std::numeric_limits<double>::quiet_NaN();
    out->first_touch_at  = std::numeric_limits<double>::quiet_NaN();
    out->min_first_part  = -1;
    out->min_second_part = -1;

    closest_feature     feature;
    set_distance_result eval;
    int32_t             traversals = 0;
    double              best       = kInfinity;

    // An upper bound computed in floating point, nudged so it stays above the answer.
    const auto widen = [](double bound) { return (bound * (1.0 + 1.0e-9)) + 1.0e-9; };

    // One pose: the set-to-set distance at parameter s, searched below `bound`. Any
    // neighbouring sample bounds it -- the distance cannot have grown faster than
    // `speed` -- so pairs further apart than that are never opened.
    const auto measure = [&](double s, double bound) {
      const double bound_sq = std::isfinite(bound) ? bound * bound : kInfinity;

      set_distance(scene, moving_set, stationary_set, motion_at(s), bound_sq, feature, eval,
                   traversals);

      if (eval.moving < 0 && std::isfinite(bound_sq))
      {
        // Nothing under the bound, which can only be rounding. Search unbounded rather
        // than report a hole.
        set_distance(scene, moving_set, stationary_set, motion_at(s), kInfinity, feature, eval,
                     traversals);
      }

      ++out->steps;

      const double d = eval.moving >= 0 ? std::sqrt(eval.sq) : kInfinity;
      if (d < best)
      {
        best                 = d;
        out->min_distance    = d;
        out->min_at          = s;
        out->min_first_part  = eval.moving;
        out->min_second_part = eval.fixed;
        out->on_first        = to_occt(eval.on_moving);
        out->on_second       = to_occt(eval.on_fixed);
      }

      return d;
    };

    // The largest shared volume between any moving and any stationary part at parameter
    // s. Only pairs whose boxes meet are integrated; a coarse 32 x 32 grid is plenty to
    // tell a sliding fit's mesh sliver from a part driven into another.
    const auto pose_volume = [&](double at) {
      const rigid motion = motion_at(at);
      double      worst  = 0.0;

      for (const int32_t m : moving_set)
      {
        const scene_part& a     = scene->parts[static_cast<size_t>(m)];
        const rigid       world = compose(motion, a.world);

        Vec3 lo;
        Vec3 hi;
        world_box(*a.geometry, world, lo, hi);

        for (const int32_t st : stationary_set)
        {
          const scene_part& b = scene->parts[static_cast<size_t>(st)];
          if (box_sq_distance(lo, hi, b.lo, b.hi) > 0.0)
          {
            continue;
          }

          occt_overlap_volume shared;
          measure_overlap_volume(*a.geometry, world, lo, hi, *b.geometry, b.world, b.lo, b.hi, 32,
                                 shared);
          worst = std::max(worst, shared.volume);
        }
      }

      return worst;
    };

    struct sample
    {
      double s;
      double d;
    };

    std::vector<sample> samples;
    double              s = params->start;

    for (;;)
    {
      double bound = kInfinity;
      if (!samples.empty())
      {
        bound = widen(samples.back().d + (speed * std::abs(s - samples.back().s)));
      }

      const double d = measure(s, bound);
      samples.push_back(sample{s, d});

      if (d <= threshold)
      {
        if (std::isnan(out->first_touch_at))
        {
          out->first_touch_at = s;
        }

        // VOLUME CONFIRMATION. A sliding fit reads distance zero for its whole range, so
        // by distance alone it is a collision at every pose. With a contact volume set,
        // a pose within the threshold is a collision only when some pair shares more
        // than that volume; otherwise it is contact, counted and walked through.
        bool collision = true;
        if (contact > 0.0 && pose_volume(s) <= contact)
        {
          collision = false;
          ++out->contact_poses;
        }

        if (collision && out->hit == 0)
        {
          out->hit          = 1;
          out->first_hit_at = s;

          if (params->stop_at_first_hit != 0)
          {
            break;
          }
        }
      }

      if (s == params->end)
      {
        break;
      }

      if (out->steps >= max_steps)
      {
        out->truncated = 1;
        break;
      }

      // CONSERVATIVE ADVANCEMENT. Nothing closes or opens the gap faster than `speed`.
      // Above the threshold, the distance cannot reach threshold - tolerance within
      // (d - threshold + tolerance) / speed; inside a violation it cannot climb back out
      // within (threshold - d + tolerance) / speed. Either way that is a stride nothing
      // of interest fits inside -- long in free space, short only near the threshold.
      double h = (std::abs(d - threshold) + tolerance) / speed;

      // THE FLOOR. Near the threshold the stride shrinks toward tolerance / speed, which
      // is right for an approach and ruinous for a sliding fit that sits there for the
      // whole range. A floor bounds the step count at range / min_step -- and gives up
      // the guarantee inside the floored strides, which is why they are counted.
      if (min_step > 0.0 && h < min_step)
      {
        h = min_step;
        ++out->floored_steps;
      }

      if (params->max_step > 0.0)
      {
        h = std::min(h, params->max_step);
      }

      const double remaining = std::abs(params->end - s);
      if (h >= remaining)
      {
        s = params->end;
      }
      else
      {
        s += direction * h;
      }
    }

    // Between two samples the distance falls no faster than `speed` from either end, so
    // its minimum over the interval is at least where those two slopes meet.
    const auto interval_floor = [&](const sample& a, const sample& b) {
      const double meet = (a.d + b.d - (speed * std::abs(b.s - a.s))) * 0.5;
      return std::max(0.0, std::min({meet, a.d, b.d}));
    };

    struct interval
    {
      double floor;
      sample a;
      sample b;

      // priority_queue is a max-heap; invert so the LOWEST floor is on top.
      bool operator<(const interval& other) const { return floor > other.floor; }
    };

    std::priority_queue<interval> open;
    for (size_t i = 1; i < samples.size(); ++i)
    {
      open.push(interval{interval_floor(samples[i - 1], samples[i]), samples[i - 1], samples[i]});
    }

    // REFINING THE MINIMUM. The walk only needed the threshold, so its floors say
    // "not below threshold - tolerance" and little more. Bracketing the minimum itself
    // by stepping is hopeless on a steady approach -- every step would be
    // tolerance / speed -- so instead split only the intervals whose floor is still
    // below the best distance, each at the lowest point of its envelope (Piyavskii-
    // Shubert). Intervals that cannot hold the minimum are never touched again.
    if (params->refine_minimum != 0)
    {
      while (!open.empty() && best > 0.0 && open.top().floor < best - tolerance)
      {
        if (out->steps >= max_steps)
        {
          out->truncated = 1;
          break;
        }

        const interval top = open.top();
        open.pop();

        const double width = std::abs(top.b.s - top.a.s);
        const double sign  = top.b.s >= top.a.s ? 1.0 : -1.0;

        // Where the two slopes meet, kept off the ends so each split makes progress.
        double offset = (top.a.d - top.b.d + (speed * width)) / (2.0 * speed);
        offset        = std::min(std::max(offset, 0.01 * width), 0.99 * width);

        const double at    = top.a.s + (sign * offset);
        const double bound = widen(
          std::min(top.a.d + (speed * offset), top.b.d + (speed * (width - offset))));

        const sample middle{at, measure(at, bound)};

        open.push(interval{interval_floor(top.a, middle), top.a, middle});
        open.push(interval{interval_floor(middle, top.b), middle, top.b});
      }
    }

    // Certified: every sample is at least `best`, and every interval at least its floor.
    out->min_lower_bound = open.empty() ? best : std::min(best, open.top().floor);
    out->pairs_tested    = traversals;
    out->elapsed_ms   = ms_since(started);

    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_scene_cast(occt_scene_t*     scene,
                              const int32_t*    moving,
                              int32_t           moving_count,
                              const int32_t*    stationary,
                              int32_t           stationary_count,
                              occt_pnt          direction,
                              double            max_travel,
                              occt_cast_result* out)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(scene != nullptr, OCCT_ERR_INVALID_ARG, "scene handle is null");
    OCCT_REQUIRE_OUT(out);
    OCCT_REQUIRE(std::isfinite(max_travel) && max_travel > 0.0, OCCT_ERR_INVALID_ARG,
                 "max travel must be positive and finite");

    const Vec3   raw(direction.x, direction.y, direction.z);
    const double length = raw.Modulus();
    OCCT_REQUIRE(length > gp::Resolution(), OCCT_ERR_INVALID_ARG,
                 "cast direction is a zero vector");
    const Vec3 travel = raw * (1.0 / length);

    std::vector<int32_t> moving_set;
    std::vector<int32_t> stationary_set;
    {
      const occt_status status = split_sets(scene, moving, moving_count, stationary,
                                            stationary_count, moving_set, stationary_set);
      if (status != OCCT_OK)
      {
        return status;
      }
    }

    refit(scene);

    const auto started = std::chrono::steady_clock::now();

    *out                 = occt_cast_result{};
    out->travel          = max_travel;
    out->moving_part     = -1;
    out->stationary_part = -1;
    out->feature         = -1;

    // Broad phase: when each pair's world boxes first meet along the travel. Pairs are
    // then opened earliest-first, so the first contact found bounds every later pair.
    struct candidate
    {
      double  enter;
      int32_t m;
      int32_t s;
    };

    std::vector<candidate> candidates;

    for (const int32_t m : moving_set)
    {
      const scene_part& a = scene->parts[static_cast<size_t>(m)];

      for (const int32_t s : stationary_set)
      {
        const scene_part& b     = scene->parts[static_cast<size_t>(s)];
        const double      enter = sweep_entry(a.lo, a.hi, b.lo, b.hi, travel, max_travel);
        if (enter < max_travel)
        {
          candidates.push_back(candidate{enter, m, s});
        }
      }
    }

    std::sort(candidates.begin(), candidates.end(),
              [](const candidate& x, const candidate& y) { return x.enter < y.enter; });

    double  best       = max_travel;
    int32_t traversals = 0;

    for (const candidate& c : candidates)
    {
      if (c.enter >= best)
      {
        break;
      }

      const scene_part& a = scene->parts[static_cast<size_t>(c.m)];
      const scene_part& b = scene->parts[static_cast<size_t>(c.s)];

      cast_policy policy;
      policy.direction      = a.world.inverse().rotate(travel);
      policy.direction_in_b = b.world.inverse().rotate(travel);
      policy.best           = best;

      ++traversals;
      traverse(*a.geometry, *b.geometry, relative(a.world, b.world), policy);

      if (policy.found && policy.best < best)
      {
        best                 = policy.best;
        out->hit             = 1;
        out->travel          = best;
        out->moving_part     = c.m;
        out->stationary_part = c.s;
        out->feature         = policy.feature;

        // In A's start frame B never moves, so the contact point -- which lies on B --
        // maps to world through A's start transform, as does the normal.
        out->at     = to_occt(a.world.apply(policy.at));
        out->normal = to_occt(a.world.rotate(policy.normal));

        if (best <= 0.0)
        {
          break;
        }
      }
    }

    out->pairs_tested = traversals;
    out->elapsed_ms   = ms_since(started);

    return OCCT_OK;
    OCCT_GUARD_END()
  }

} // extern "C"
