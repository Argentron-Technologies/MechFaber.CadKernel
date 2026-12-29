// shim_mesh.cpp -- tessellation plus a flat, GPU-ready triangle snapshot.
//
// The managed side gets zero-copy ReadOnlySpan<T> views straight into the vectors
// owned by occt_mesh_s, so this file decides the memory layout C# sees. Keep the
// vectors contiguous and never reallocate after publishing.

#include "shim_common.hpp"

#include <BRepGProp_Face.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <IMeshTools_Parameters.hxx>
#include <Poly_Triangle.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <cmath>
#include <vector>

struct occt_mesh_s
{
  std::vector<double>  vertices; // 3 doubles per vertex
  std::vector<double>  normals;  // 3 doubles per vertex, or empty
  std::vector<int32_t> indices;  // 3 int32 per triangle, 0-based

  // Which slice of the mesh belongs to each face. Cannot be reconstructed after
  // the fact: meshing a face alone discretises its boundary without its
  // neighbours' constraints, so the counts drift from the assembly mesh and the
  // ranges come out confidently wrong.
  std::vector<occt_face_range> face_ranges;
};

namespace
{

// Counts what a shape's faces currently carry, and optionally which triangulation
// objects they are. The handles are HELD, not just their addresses: a held
// triangulation cannot be freed, so a re-mesh can never reuse its address and pass for
// "unchanged".
void summarize(const TopoDS_Shape&                           shape,
               occt_mesh_summary&                            out,
               std::vector<occ::handle<Poly_Triangulation>>* meshes)
{
  out = occt_mesh_summary{};

  ShapeIndexedMap faces;
  TopExp::MapShapes(shape, TopAbs_FACE, faces);

  out.faces_total = static_cast<int32_t>(faces.Extent());

  for (int fi = 1; fi <= faces.Extent(); ++fi)
  {
    TopLoc_Location                       loc;
    const occ::handle<Poly_Triangulation> tri =
      BRep_Tool::Triangulation(TopoDS::Face(faces(fi)), loc);

    if (meshes != nullptr)
    {
      meshes->push_back(tri);
    }

    if (tri.IsNull())
    {
      continue;
    }

    ++out.faces_meshed;
    out.triangles += tri->NbTriangles();
    out.nodes += tri->NbNodes();
    out.max_deflection = std::max(out.max_deflection, tri->Deflection());
  }
}

} // namespace

extern "C"
{

  occt_status occt_mesh_create(const occt_shape_t*     shape,
                               const occt_mesh_params* params,
                               occt_mesh_t**           out_mesh)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_mesh);
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE(params != nullptr, OCCT_ERR_INVALID_ARG, "mesh parameters are null");
    OCCT_REQUIRE(params->linear_deflection > 0.0, OCCT_ERR_INVALID_ARG,
                 "linear deflection must be positive");
    OCCT_REQUIRE(params->angular_deflection > 0.0, OCCT_ERR_INVALID_ARG,
                 "angular deflection must be positive");

    // NOTE: this caches triangulation onto the shared TShape, so it mutates
    // geometry visible through every handle that aliases this shape. That is
    // OCCT's normal behaviour and is what makes repeat tessellation cheap.
    //
    // The constructor meshes -- it calls Perform itself. A second Perform() used to
    // follow and re-ran the pipeline as a consistency pass over every face.
    const BRepMesh_IncrementalMesh mesher(shape->shape,
                                          params->linear_deflection,
                                          params->relative != 0,
                                          params->angular_deflection,
                                          params->parallel != 0);
    (void)mesher;

    std::vector<double>          vertices;
    std::vector<double>          normals;
    std::vector<int32_t>         indices;
    std::vector<occt_face_range> face_ranges;
    bool                         normals_complete = true;

    // The SAME ShapeIndexedMap ordering that occt_face_map uses, deliberately.
    //
    // A TopExp_Explorer walk visits shared faces once per owner and in traversal
    // order, so a range keyed off its position would usually line up with
    // occt_face_info.index and occasionally not. Sharing the map makes
    // face_range.face_index equal to occt_face_info.index by construction, which
    // is the only way the two calls can be joined safely.
    ShapeIndexedMap faces;
    TopExp::MapShapes(shape->shape, TopAbs_FACE, faces);

    for (int fi = 1; fi <= faces.Extent(); ++fi)
    {
      const TopoDS_Face face = TopoDS::Face(faces(fi));

      TopLoc_Location                  loc;
      const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
      if (tri.IsNull())
      {
        // A face can legitimately fail to tessellate; skip it rather than failing
        // the whole mesh. It gets no range, so a caller joining on face_index
        // finds nothing rather than finding someone else's triangles.
        continue;
      }

      occt_face_range range;
      range.face_index     = fi;
      range.vertex_start   = static_cast<int32_t>(vertices.size() / 3);
      range.triangle_start = static_cast<int32_t>(indices.size() / 3);

      const gp_Trsf trsf     = loc.Transformation();
      const bool    identity = loc.IsIdentity();
      const bool    reversed = face.Orientation() == TopAbs_REVERSED;

      // Indices are per-face local and 1-based; rebase onto the running total.
      const int32_t base = static_cast<int32_t>(vertices.size() / 3);

      const int node_count = tri->NbNodes();
      vertices.reserve(vertices.size() + static_cast<size_t>(node_count) * 3);

      for (int i = 1; i <= node_count; ++i)
      {
        gp_Pnt p = tri->Node(i);
        if (!identity)
        {
          p.Transform(trsf);
        }
        vertices.push_back(p.X());
        vertices.push_back(p.Y());
        vertices.push_back(p.Z());
      }

      const int tri_count = tri->NbTriangles();
      indices.reserve(indices.size() + static_cast<size_t>(tri_count) * 3);

      for (int i = 1; i <= tri_count; ++i)
      {
        int n1 = 0;
        int n2 = 0;
        int n3 = 0;
        tri->Triangle(i).Get(n1, n2, n3);

        if (reversed)
        {
          std::swap(n2, n3); // keep counter-clockwise winding outward
        }
        indices.push_back(base + static_cast<int32_t>(n1) - 1);
        indices.push_back(base + static_cast<int32_t>(n2) - 1);
        indices.push_back(base + static_cast<int32_t>(n3) - 1);
      }

      // Per-node normals, evaluated on the SURFACE.
      //
      // Poly_Triangulation::HasNormals() is false for everything
      // BRepMesh_IncrementalMesh produces -- it computes positions and UV nodes and
      // never normals. Gating on that flag therefore dropped the entire normal
      // channel for every shape ever meshed, silently, because the
      // "partial normals are worse than none" rule fired on the very first face.
      //
      // Evaluating the surface is also strictly better than averaging facet
      // normals: it gives the true normal AT the node instead of the average of the
      // chord planes that happen to meet there.
      const size_t normals_at = normals.size();
      normals.resize(normals_at + static_cast<size_t>(node_count) * 3, 0.0);

      // BRepGProp_Face::Normal already accounts for face orientation, so a REVERSED
      // face reports its outward normal and no sign correction belongs here. It also
      // works through BRepAdaptor_Surface, which applies the location -- so these
      // come out in world space, like the vertices above.
      BRepGProp_Face gprop_face(face);
      const bool     have_uv = tri->HasUVNodes();

      // Used to pull a degenerate parameter back inside the face. Both surface
      // derivatives vanish at a pole, so the cross product there is zero -- but the
      // normal has a perfectly good limit, and stepping a whisker toward the middle
      // of parameter space recovers it to within the size of the step. Averaging the
      // adjacent facets instead is accurate only to the tessellation: measured
      // 7.7e-05 off radial at a sphere's poles, against 1e-08 for the nudge.
      double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
      BRepTools::UVBounds(face, umin, umax, vmin, vmax);
      const double umid = 0.5 * (umin + umax);
      const double vmid = 0.5 * (vmin + vmax);
      constexpr double kNudge = 1.0e-5;

      const auto evaluate = [&gprop_face](double u, double v, double* slot) {
        gp_Pnt at;
        gp_Vec dir;
        gprop_face.Normal(u, v, at, dir);

        const double magnitude = dir.Magnitude();
        if (magnitude <= 1.0e-12)
        {
          return false;
        }

        slot[0] = dir.X() / magnitude;
        slot[1] = dir.Y() / magnitude;
        slot[2] = dir.Z() / magnitude;
        return true;
      };

      bool needs_fallback = false;

      for (int i = 1; i <= node_count; ++i)
      {
        double* slot = normals.data() + normals_at + (static_cast<size_t>(i - 1) * 3);

        if (have_uv)
        {
          const gp_Pnt2d uv = tri->UVNode(i);

          if (evaluate(uv.X(), uv.Y(), slot))
          {
            continue;
          }

          if (evaluate(uv.X() + ((umid - uv.X()) * kNudge),
                       uv.Y() + ((vmid - uv.Y()) * kNudge),
                       slot))
          {
            continue;
          }
        }

        // Neither the node nor its nudged neighbour could answer. Leave it to the
        // facet pass below, which is well defined wherever the surface is not.
        needs_fallback = true;
      }

      if (needs_fallback)
      {
        // Area-weighted sum of the adjacent facet normals: well defined exactly
        // where the surface is not. The cross product's magnitude is twice the
        // triangle's area, so the weighting is free.
        //
        // The winding in `indices` was already flipped for a REVERSED face, so
        // these agree in sign with the surface normals above rather than fighting
        // them.
        std::vector<double> facet(static_cast<size_t>(node_count) * 3, 0.0);

        for (int t = 0; t < tri_count; ++t)
        {
          const size_t  at    = (static_cast<size_t>(range.triangle_start) + t) * 3;
          const int32_t local[3] = {indices[at] - base,
                                    indices[at + 1] - base,
                                    indices[at + 2] - base};

          const double* pa = vertices.data() + (static_cast<size_t>(base + local[0]) * 3);
          const double* pb = vertices.data() + (static_cast<size_t>(base + local[1]) * 3);
          const double* pc = vertices.data() + (static_cast<size_t>(base + local[2]) * 3);

          const gp_Vec ab(pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]);
          const gp_Vec ac(pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]);
          const gp_Vec n = ab.Crossed(ac);

          for (int k = 0; k < 3; ++k)
          {
            double* acc = facet.data() + (static_cast<size_t>(local[k]) * 3);
            acc[0] += n.X();
            acc[1] += n.Y();
            acc[2] += n.Z();
          }
        }

        for (int i = 0; i < node_count; ++i)
        {
          double* slot = normals.data() + normals_at + (static_cast<size_t>(i) * 3);
          if (slot[0] != 0.0 || slot[1] != 0.0 || slot[2] != 0.0)
          {
            continue; // the surface answered for this one
          }

          const double* acc = facet.data() + (static_cast<size_t>(i) * 3);
          const double  length =
            std::sqrt((acc[0] * acc[0]) + (acc[1] * acc[1]) + (acc[2] * acc[2]));

          if (length > 1.0e-12)
          {
            slot[0] = acc[0] / length;
            slot[1] = acc[1] / length;
            slot[2] = acc[2] / length;
          }
          else
          {
            // Nothing could answer for this node. A consumer indexing normals in
            // lockstep with vertices would read a zero vector and shade it black,
            // so drop the whole channel rather than shipping one bad entry.
            normals_complete = false;
          }
        }
      }

      // Close the range now that both buffers have grown.
      range.vertex_count   = static_cast<int32_t>(vertices.size() / 3) - range.vertex_start;
      range.triangle_count = static_cast<int32_t>(indices.size() / 3) - range.triangle_start;
      face_ranges.push_back(range);
    }

    if (!normals_complete)
    {
      normals.clear();
      normals.shrink_to_fit();
    }

    occt_mesh_t* mesh = new (std::nothrow) occt_mesh_s();
    OCCT_REQUIRE(mesh != nullptr, OCCT_ERR_OUT_OF_MEMORY, "could not allocate mesh handle");

    mesh->vertices    = std::move(vertices);
    mesh->normals     = std::move(normals);
    mesh->indices     = std::move(indices);
    mesh->face_ranges = std::move(face_ranges);

    *out_mesh = mesh;
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  void occt_mesh_destroy(occt_mesh_t* mesh)
  {
    delete mesh;
  }

  occt_status occt_mesh_counts(const occt_mesh_t* mesh,
                               int32_t*           out_vertex_count,
                               int32_t*           out_triangle_count)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(mesh != nullptr, OCCT_ERR_INVALID_ARG, "mesh handle is null");
    OCCT_REQUIRE_OUT(out_vertex_count);
    OCCT_REQUIRE_OUT(out_triangle_count);
    *out_vertex_count   = static_cast<int32_t>(mesh->vertices.size() / 3);
    *out_triangle_count = static_cast<int32_t>(mesh->indices.size() / 3);
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_mesh_vertices(const occt_mesh_t* mesh, const double** out_ptr)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(mesh != nullptr, OCCT_ERR_INVALID_ARG, "mesh handle is null");
    OCCT_REQUIRE_OUT(out_ptr);
    *out_ptr = mesh->vertices.empty() ? nullptr : mesh->vertices.data();
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_mesh_normals(const occt_mesh_t* mesh, const double** out_ptr)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(mesh != nullptr, OCCT_ERR_INVALID_ARG, "mesh handle is null");
    OCCT_REQUIRE_OUT(out_ptr);
    *out_ptr = mesh->normals.empty() ? nullptr : mesh->normals.data();
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_mesh_indices(const occt_mesh_t* mesh, const int32_t** out_ptr)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(mesh != nullptr, OCCT_ERR_INVALID_ARG, "mesh handle is null");
    OCCT_REQUIRE_OUT(out_ptr);
    *out_ptr = mesh->indices.empty() ? nullptr : mesh->indices.data();
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_mesh_face_ranges(const occt_mesh_t* mesh,
                                    occt_face_range*   out_ranges,
                                    int32_t            capacity,
                                    int32_t*           out_written)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(mesh != nullptr, OCCT_ERR_INVALID_ARG, "mesh handle is null");
    OCCT_REQUIRE_OUT(out_written);
    OCCT_REQUIRE(capacity >= 0, OCCT_ERR_INVALID_ARG, "capacity is negative");
    OCCT_REQUIRE(capacity == 0 || out_ranges != nullptr, OCCT_ERR_INVALID_ARG,
                 "output array is null");

    const int32_t total = static_cast<int32_t>(mesh->face_ranges.size());
    const int32_t emit  = total < capacity ? total : capacity;

    for (int32_t i = 0; i < emit; ++i)
    {
      out_ranges[i] = mesh->face_ranges[static_cast<size_t>(i)];
    }

    *out_written = total;
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_shape_mesh(const occt_shape_t*     shape,
                              const occt_mesh_params* params,
                              int32_t                 force,
                              occt_mesh_summary*      out)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE(params != nullptr, OCCT_ERR_INVALID_ARG, "mesh parameters are null");
    OCCT_REQUIRE(params->linear_deflection > 0.0, OCCT_ERR_INVALID_ARG,
                 "linear deflection must be positive");
    OCCT_REQUIRE(params->angular_deflection > 0.0, OCCT_ERR_INVALID_ARG,
                 "angular deflection must be positive");

    occt_mesh_summary                            before;
    std::vector<occ::handle<Poly_Triangulation>> previous;
    summarize(shape->shape, before, &previous);

    // AllowQualityDecrease is the whole of `force`. OCCT keeps a face's triangulation
    // when its deflection is under 1.1x the request (BRepMesh_Deflection::IsConsistent),
    // so a finer mesh always satisfies a coarser request and nothing happens. With the
    // flag it must also be over 0.9x, so a mismatch either way is re-meshed.
    IMeshTools_Parameters parameters;
    parameters.Deflection           = params->linear_deflection;
    parameters.Angle                = params->angular_deflection;
    parameters.Relative             = params->relative != 0;
    parameters.InParallel           = params->parallel != 0;
    parameters.AllowQualityDecrease = force != 0;

    const BRepMesh_IncrementalMesh mesher(shape->shape, parameters);
    (void)mesher;

    occt_mesh_summary                            after;
    std::vector<occ::handle<Poly_Triangulation>> current;
    summarize(shape->shape, after, &current);

    after.remeshed = 0;
    for (size_t i = 0; i < current.size() && i < previous.size(); ++i)
    {
      if (current[i] != previous[i])
      {
        after.remeshed = 1;
        break;
      }
    }

    if (out != nullptr)
    {
      *out = after;
    }

    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_shape_mesh_summary(const occt_shape_t* shape, occt_mesh_summary* out)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out);
    OCCT_REQUIRE_SHAPE(shape);

    summarize(shape->shape, *out, nullptr);
    return OCCT_OK;
    OCCT_GUARD_END()
  }

} // extern "C"
