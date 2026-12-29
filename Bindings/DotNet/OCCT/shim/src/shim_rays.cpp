// shim_rays.cpp -- exact ray casts against the B-rep, and per-face visibility along a
// direction.
//
// Both answer on the EXACT geometry, not the tessellation. IntCurvesFace_ShapeIntersector
// intersects a line with every face's surface and classifies the hits against the face's
// real boundary, so a reach, a wall thickness or an escape path read off a hit is a B-rep
// fact rather than a chord-error estimate.
//
// WHY VISIBILITY IS NOT HLR. HLRBRep_Algo answers "which EDGES are visible", which is
// what a drawing needs. The question here is "how much of each FACE can be seen from this
// direction", which is an area, and HLR does not integrate one. So each face is sampled
// over its own parameter domain, weighted by its area element, and every sample casts an
// exact ray toward the viewer. The fraction is exact per sample and quantised only by the
// sample count.

#include "shim_common.hpp"

#include <BRepBndLib.hxx>
#include <BRepGProp_Face.hxx>
#include <BRepTools.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <Precision.hxx>
#include <TopExp.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Dir.hxx>
#include <gp_Lin.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace
{

// The shape's size, for offsets that must be small against it and rays that must clear it.
double diagonal_of(const TopoDS_Shape& shape)
{
  Bnd_Box box;
  BRepBndLib::Add(shape, box);
  if (box.IsVoid())
  {
    return 1.0;
  }

  double x1 = 0.0, y1 = 0.0, z1 = 0.0, x2 = 0.0, y2 = 0.0, z2 = 0.0;
  box.Get(x1, y1, z1, x2, y2, z2);
  return std::max(std::sqrt(((x2 - x1) * (x2 - x1)) + ((y2 - y1) * (y2 - y1))
                            + ((z2 - z1) * (z2 - z1))),
                  1.0e-6);
}

// Outward unit normal of `face` at (u, v). BRepGProp_Face::Normal already accounts for
// the face's orientation -- a REVERSED face reports its outward normal -- and the vector
// it returns has the AREA ELEMENT as its length, which the visibility integral uses as
// its weight. Returns that length; zero at a singular point such as a sphere's pole.
double outward_normal(const BRepGProp_Face& face, double u, double v, gp_Pnt& p, gp_Vec& unit)
{
  gp_Vec n;
  face.Normal(u, v, p, n);

  const double length = n.Magnitude();
  if (length <= 1.0e-300)
  {
    unit = gp_Vec(0.0, 0.0, 0.0);
    return 0.0;
  }

  unit = n / length;
  return length;
}

} // namespace

extern "C"
{

  occt_status occt_shape_intersect_rays(const occt_shape_t* shape,
                                        const occt_pnt*     origins,
                                        const occt_pnt*     directions,
                                        int32_t             count,
                                        double              min_distance,
                                        double              max_distance,
                                        occt_ray_hit*       out_hits)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE(count >= 0, OCCT_ERR_INVALID_ARG, "ray count is negative");
    OCCT_REQUIRE(count == 0 || (origins != nullptr && directions != nullptr && out_hits != nullptr),
                 OCCT_ERR_INVALID_ARG, "ray arrays are null");
    OCCT_REQUIRE(std::isfinite(min_distance) && std::isfinite(max_distance),
                 OCCT_ERR_INVALID_ARG, "ray range must be finite");
    OCCT_REQUIRE(min_distance >= 0.0 && max_distance > min_distance, OCCT_ERR_INVALID_ARG,
                 "need 0 <= min distance < max distance");

    for (int32_t i = 0; i < count; ++i)
    {
      const gp_Vec d(directions[i].x, directions[i].y, directions[i].z);
      if (d.Magnitude() <= gp::Resolution())
      {
        const std::string message = "ray " + std::to_string(i) + " has a zero direction";
        return ::occt_shim::fail(OCCT_ERR_INVALID_ARG, message.c_str());
      }
    }

    ShapeIndexedMap faces;
    TopExp::MapShapes(shape->shape, TopAbs_FACE, faces);

    // Loaded once for the whole batch: Load builds a classifier per face, which is the
    // setup cost a per-ray call would pay every time.
    IntCurvesFace_ShapeIntersector intersector;
    intersector.Load(shape->shape, Precision::Confusion());

    for (int32_t i = 0; i < count; ++i)
    {
      occt_ray_hit& hit = out_hits[i];
      hit               = occt_ray_hit{};

      const gp_Lin line(::occt_shim::to_pnt(origins[i]),
                        gp_Dir(directions[i].x, directions[i].y, directions[i].z));

      intersector.PerformNearest(line, min_distance, max_distance);

      if (!intersector.IsDone() || intersector.NbPnt() < 1)
      {
        continue; // a miss: hit = 0, face_index = 0
      }

      const TopoDS_Face& face = intersector.Face(1);

      hit.hit        = 1;
      hit.distance   = intersector.WParameter(1);
      hit.point      = ::occt_shim::from_pnt(intersector.Pnt(1));
      hit.face_index = static_cast<int32_t>(faces.FindIndex(face));

      const BRepGProp_Face evaluator(face);
      gp_Pnt               at;
      gp_Vec               normal;
      outward_normal(evaluator, intersector.UParameter(1), intersector.VParameter(1), at, normal);

      hit.normal.x = normal.X();
      hit.normal.y = normal.Y();
      hit.normal.z = normal.Z();
    }

    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_shape_visible_faces(const occt_shape_t*   shape,
                                       occt_pnt              direction,
                                       int32_t               samples,
                                       int32_t               max_threads,
                                       occt_face_visibility* out_faces,
                                       int32_t               capacity,
                                       int32_t*              out_written)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE_OUT(out_written);
    OCCT_REQUIRE(samples >= 2 && samples <= 256, OCCT_ERR_INVALID_ARG,
                 "samples per side must be between 2 and 256");
    OCCT_REQUIRE(max_threads >= 0, OCCT_ERR_INVALID_ARG, "max threads must not be negative");
    OCCT_REQUIRE(capacity >= 0, OCCT_ERR_INVALID_ARG, "capacity must not be negative");
    OCCT_REQUIRE(capacity == 0 || out_faces != nullptr, OCCT_ERR_INVALID_ARG,
                 "result buffer is null");

    const gp_Vec view(direction.x, direction.y, direction.z);
    OCCT_REQUIRE(view.Magnitude() > gp::Resolution(), OCCT_ERR_INVALID_ARG,
                 "view direction is a zero vector");
    const gp_Dir toward(view);

    ShapeIndexedMap faces;
    TopExp::MapShapes(shape->shape, TopAbs_FACE, faces);

    const int32_t face_count = static_cast<int32_t>(faces.Extent());
    *out_written             = face_count;

    if (capacity < face_count || face_count == 0)
    {
      return OCCT_OK; // sizing call, or nothing to do: the true count is reported
    }

    // Rays start just OFF the surface, outward, so a face cannot occlude itself -- and so
    // a wall running parallel to the view, whose rays travel along it, does not graze
    // its own surface. Small against the part, large against rounding.
    const double size   = diagonal_of(shape->shape);
    const double offset = std::max(1.0e-7 * size, 10.0 * Precision::Confusion());
    const double reach  = 4.0 * size;

    // cos below which a normal counts as edge-on rather than facing either way.
    constexpr double kEdgeOn = 1.0e-9;

    const unsigned hardware = std::max(1u, std::thread::hardware_concurrency());
    const unsigned threads  = std::max(
      1u, std::min<unsigned>(max_threads == 0 ? hardware : static_cast<unsigned>(max_threads),
                              static_cast<unsigned>(face_count)));

    std::atomic<int32_t> next{1};
    std::mutex           failure_lock;
    std::string          failure;

    // Each worker owns an intersector: PerformNearest keeps state, so one cannot be
    // shared, and Load reads the shared shape without modifying it.
    const auto work = [&]() {
      try
      {
        IntCurvesFace_ShapeIntersector occluder;
        occluder.Load(shape->shape, Precision::Confusion());

        for (int32_t fi = next.fetch_add(1); fi <= face_count; fi = next.fetch_add(1))
        {
          const TopoDS_Face face = TopoDS::Face(faces(fi));

          occt_face_visibility& result = out_faces[fi - 1];
          result                       = occt_face_visibility{};
          result.face_index            = fi;

          double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
          BRepTools::UVBounds(face, umin, umax, vmin, vmax);

          const BRepTopAdaptor_FClass2d inside(face, BRep_Tool::Tolerance(face));
          const BRepGProp_Face          evaluator(face);

          double total   = 0.0;
          double facing  = 0.0;
          double visible = 0.0;

          for (int i = 0; i < samples; ++i)
          {
            for (int j = 0; j < samples; ++j)
            {
              // Cell centres, kept only when they lie inside the face's TRIMMED boundary;
              // the parameter rectangle of a face with a hole includes the hole.
              const double u = umin + ((i + 0.5) * (umax - umin) / samples);
              const double v = vmin + ((j + 0.5) * (vmax - vmin) / samples);

              if (inside.Perform(gp_Pnt2d(u, v)) != TopAbs_IN)
              {
                continue;
              }

              gp_Pnt       p;
              gp_Vec       n;
              const double weight = outward_normal(evaluator, u, v, p, n);
              if (weight <= 0.0)
              {
                continue;
              }

              ++result.samples;
              total += weight;

              const double c = n.Dot(gp_Vec(toward));
              if (c > kEdgeOn)
              {
                facing += weight;
              }

              if (c < -kEdgeOn)
              {
                continue; // faces away: cannot be seen from this side at all
              }

              const gp_Pnt start = p.Translated(n * offset);
              occluder.PerformNearest(gp_Lin(start, toward), 0.0, reach);

              if (!occluder.IsDone() || occluder.NbPnt() < 1)
              {
                visible += weight;
              }
            }
          }

          if (total > 0.0)
          {
            result.facing  = facing / total;
            result.visible = visible / total;
          }
        }
      }
      catch (const Standard_Failure& e)
      {
        std::lock_guard<std::mutex> guard(failure_lock);
        if (failure.empty())
        {
          failure = e.what();
        }
      }
      catch (const std::exception& e)
      {
        std::lock_guard<std::mutex> guard(failure_lock);
        if (failure.empty())
        {
          failure = e.what();
        }
      }
    };

    if (threads == 1)
    {
      work();
    }
    else
    {
      std::vector<std::thread> pool;
      pool.reserve(threads);
      for (unsigned t = 0; t < threads; ++t)
      {
        pool.emplace_back(work);
      }
      for (std::thread& t : pool)
      {
        t.join();
      }
    }

    if (!failure.empty())
    {
      return ::occt_shim::fail(OCCT_ERR_FAILURE, failure.c_str());
    }

    return OCCT_OK;
    OCCT_GUARD_END()
  }

} // extern "C"
