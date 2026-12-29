// shim_bounds.cpp -- the exact optimal bounding box, without paying for every face.
//
// THE MEASUREMENT THAT MOTIVATES THIS
//
// On a real vendor module -- 12 MB STEP, 52 solids, 5,266 faces --
// Measure(optimalBounds: true) took 24.8 s, of which the volume and inertia
// integration was ~1.5 s. The remaining ~21 s was BRepBndLib::AddOptimal running a
// generic extrema search once per face, on one thread, 5,266 times. That single
// call was 78% of an inspect.
//
// THE IDEA
//
// AddOptimal computes the exact box of every FACE. The caller wants the exact box
// of the SHAPE. That is a far weaker requirement, and the gap between them is
// where the time is: a machined part's bounding box is set by a handful of
// outermost faces, and the thousands of interior ones cannot move it.
//
// So prove which ones cannot:
//
//   1. Seed a lower bound from the shape's VERTICES. Every vertex lies exactly on
//      the shape, so the true extreme is at least the vertex extreme.
//   2. Bound every face from ABOVE with the cheap poles-based box.
//   3. Any face whose upper bound cannot beat the current lower bound is proved
//      irrelevant. Skip it.
//   4. Run the exact solver on the survivors, in parallel.
//
// The result is bit-identical to AddOptimal. Nothing is approximated; faces are
// only ever skipped when skipping them is provably free. That is also why this
// needs no closed-form extrema for analytic surfaces: trimmed analytic extrema are
// fiddly and a UV-rectangle shortcut silently over-estimates when the trim is not
// rectangular, and after the cull there are too few faces left for it to be worth
// the risk.

#include "shim_common.hpp"

#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>

#include <algorithm>
#include <chrono>
#include <thread>
#include <vector>

namespace
{

struct axis_box
{
  double lo[3] = {0.0, 0.0, 0.0};
  double hi[3] = {0.0, 0.0, 0.0};
  bool   set   = false;

  void add(const double p[3])
  {
    if (!set)
    {
      for (int k = 0; k < 3; ++k)
      {
        lo[k] = hi[k] = p[k];
      }
      set = true;
      return;
    }

    for (int k = 0; k < 3; ++k)
    {
      lo[k] = std::min(lo[k], p[k]);
      hi[k] = std::max(hi[k], p[k]);
    }
  }

  void merge(const axis_box& other)
  {
    if (!other.set)
    {
      return;
    }

    if (!set)
    {
      *this = other;
      return;
    }

    for (int k = 0; k < 3; ++k)
    {
      lo[k] = std::min(lo[k], other.lo[k]);
      hi[k] = std::max(hi[k], other.hi[k]);
    }
  }

  void from(const Bnd_Box& box)
  {
    if (box.IsVoid())
    {
      return;
    }

    Bnd_Box copy = box;
    copy.SetGap(0.0);
    copy.Get(lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
    set = true;
  }
};

double ms_since(const std::chrono::steady_clock::time_point& start)
{
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start)
    .count();
}

// Minimum items a worker must be given before spawning it is worth the syscall.
//
// Measured: spawning 32 threads for a 0.5 ms job added ~1 ms, which on an analytic part is
// more than the entire search costs. A thread is ~30 us to create and the work here can be
// microseconds per face, so an unguarded fan-out turns a win into a loss on exactly the
// shapes that were already fast.
constexpr size_t kMinPerWorker = 64;

int worker_count(int32_t requested, size_t items)
{
  if (requested == 1 || items < 2 * kMinPerWorker)
  {
    return 1;
  }

  unsigned hardware = std::thread::hardware_concurrency();
  if (hardware == 0)
  {
    hardware = 1;
  }

  int count = requested > 0 ? requested : static_cast<int>(hardware);

  // Never more workers than there is work to justify one.
  count = std::min<int>(count, static_cast<int>(items / kMinPerWorker));
  return std::max(1, count);
}

// Runs `body(i)` for i in [0, count) across `threads` workers.
template <typename Body>
void parallel_for(size_t count, int threads, Body&& body)
{
  if (threads <= 1)
  {
    for (size_t i = 0; i < count; ++i)
    {
      body(i);
    }
    return;
  }

  std::vector<std::thread> pool;
  pool.reserve(static_cast<size_t>(threads));

  const size_t chunk = (count + static_cast<size_t>(threads) - 1) / static_cast<size_t>(threads);

  for (int t = 0; t < threads; ++t)
  {
    const size_t begin = static_cast<size_t>(t) * chunk;
    if (begin >= count)
    {
      break;
    }

    const size_t end = std::min(count, begin + chunk);

    pool.emplace_back([begin, end, &body]() {
      for (size_t i = begin; i < end; ++i)
      {
        body(i);
      }
    });
  }

  for (std::thread& worker : pool)
  {
    worker.join();
  }
}

bool is_analytic(GeomAbs_SurfaceType kind)
{
  return kind == GeomAbs_Plane || kind == GeomAbs_Cylinder || kind == GeomAbs_Cone
         || kind == GeomAbs_Sphere || kind == GeomAbs_Torus;
}

} // namespace

extern "C"
{

  occt_status occt_shape_bbox_optimal_fast(const occt_shape_t* shape,
                                           int32_t             strategy,
                                           int32_t             max_threads,
                                           occt_bbox*          out_bbox,
                                           occt_bbox_stats*    out_stats)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_bbox);
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE(max_threads >= 0, OCCT_ERR_INVALID_ARG, "max_threads must not be negative");
    OCCT_REQUIRE(strategy >= OCCT_BBOX_AUTO && strategy <= OCCT_BBOX_FLAT,
                 OCCT_ERR_INVALID_ARG, "unknown bounding-box strategy");

    if (out_stats != nullptr)
    {
      *out_stats = occt_bbox_stats{};
    }

    const auto prefilter_start = std::chrono::steady_clock::now();

    ShapeIndexedMap faces;
    TopExp::MapShapes(shape->shape, TopAbs_FACE, faces);

    const size_t face_count = static_cast<size_t>(faces.Extent());

    // Below this the prefilter cannot pay for itself.
    //
    // The cull replaces one solver call per face with one cheap poles box per face plus a
    // solver call for the survivors. That is a win exactly when the solver is much dearer
    // than the poles box -- true for NURBS, where the extrema search actually iterates
    // (measured 4 ms per face on a real vendor module), and false for analytic surfaces,
    // where BndLib has a closed form and AddOptimal costs microseconds (measured 2.8 us per
    // face). On a small analytic shape the prefilter is pure overhead, so do not run it.
    //
    // 64 faces is where the two cross on this machine. Deliberately conservative: the shapes
    // below it are the ones already fast enough that nobody profiled them.
    constexpr size_t kMinFacesToCull = 64;

    // No faces: nothing to be clever about. A wire or a lone vertex lands here.
    // A forced strategy skips the size guard -- that is the point of forcing one.
    if (face_count == 0 || (strategy == OCCT_BBOX_AUTO && face_count < kMinFacesToCull))
    {
      Bnd_Box box;
      BRepBndLib::AddOptimal(shape->shape, box, false, false);
      box.SetGap(0.0);
      OCCT_REQUIRE(!box.IsVoid(), OCCT_ERR_NOT_DONE, "shape has no computable bounding box");

      box.Get(out_bbox->xmin, out_bbox->ymin, out_bbox->zmin,
              out_bbox->xmax, out_bbox->ymax, out_bbox->zmax);

      if (out_stats != nullptr)
      {
        // faces_evaluated == faces_total is the honest signal that no culling happened.
        out_stats->faces_total     = static_cast<int32_t>(face_count);
        out_stats->faces_evaluated = static_cast<int32_t>(face_count);
        out_stats->threads_used    = 1;
        out_stats->strategy_used   = OCCT_BBOX_FLAT;
        out_stats->exact_ms        = ms_since(prefilter_start);
      }

      return OCCT_OK;
    }

    // --- 0. calibrate, rather than assume ---------------------------------
    //
    // Whether culling pays depends entirely on how dear the per-face solver is, and that
    // varies by three orders of magnitude with surface kind: measured 2.8 us per face on an
    // analytic part against 4 ms per face on a NURBS-heavy vendor module. Guessing from the
    // face count alone got it wrong in both directions -- the prefilter was pure overhead on
    // the cheap shapes and the only thing that mattered on the dear ones.
    //
    // So time a sample and decide. The sampled results are kept, not thrown away, so the
    // measurement costs nothing beyond what the answer needs anyway.
    std::vector<char>     evaluated(face_count, 0);
    std::vector<axis_box> exact(face_count);

    const auto evaluate_face = [&](size_t i) {
      Bnd_Box tight;
      BRepBndLib::AddOptimal(TopoDS::Face(faces(static_cast<int>(i) + 1)), tight, false, false);
      exact[i].from(tight);
      evaluated[i] = 1;
    };

    bool cull = strategy == OCCT_BBOX_CULL;

    if (strategy == OCCT_BBOX_AUTO)
    {
      const size_t sample_count = std::min<size_t>(8, face_count);
      const auto   sample_start = std::chrono::steady_clock::now();

      for (size_t s = 0; s < sample_count; ++s)
      {
        // Spread across the index range: faces of one kind are often contiguous, so the
        // first eight would be a biased sample of a shape that is planar at one end and
        // free-form at the other.
        evaluate_face(s * face_count / sample_count);
      }

      const double per_face  = ms_since(sample_start) / static_cast<double>(sample_count);
      const double projected = per_face * static_cast<double>(face_count);

      // If solving every face outright is already cheap, do exactly that -- nothing is
      // faster than not running the extra pass.
      constexpr double kCullWorthwhileMs = 4.0;
      cull = projected >= kCullWorthwhileMs;
    }

    if (!cull)
    {
      axis_box all;

      const int flat_threads = worker_count(max_threads, face_count);

      parallel_for(face_count, flat_threads, [&](size_t i) {
        if (evaluated[i] == 0)
        {
          evaluate_face(i);
        }
      });

      for (size_t i = 0; i < face_count; ++i)
      {
        all.merge(exact[i]);
      }

      OCCT_REQUIRE(all.set, OCCT_ERR_NOT_DONE, "shape has no computable bounding box");

      out_bbox->xmin = all.lo[0];
      out_bbox->ymin = all.lo[1];
      out_bbox->zmin = all.lo[2];
      out_bbox->xmax = all.hi[0];
      out_bbox->ymax = all.hi[1];
      out_bbox->zmax = all.hi[2];

      if (out_stats != nullptr)
      {
        out_stats->faces_total     = static_cast<int32_t>(face_count);
        out_stats->faces_evaluated = static_cast<int32_t>(face_count);
        out_stats->threads_used    = flat_threads;
        out_stats->strategy_used   = OCCT_BBOX_FLAT;
        out_stats->exact_ms        = ms_since(prefilter_start);
      }

      return OCCT_OK;
    }

    // --- 1. lower bound from vertices -------------------------------------
    //
    // A vertex lies exactly ON the shape, so the true extreme is at least this. This
    // is what makes the cull sound: it is a guaranteed-achievable value, not an
    // estimate.
    axis_box seed;

    for (TopExp_Explorer it(shape->shape, TopAbs_VERTEX); it.More(); it.Next())
    {
      const gp_Pnt p = BRep_Tool::Pnt(TopoDS::Vertex(it.Current()));
      const double c[3] = {p.X(), p.Y(), p.Z()};
      seed.add(c);
    }

    // --- 2. conservative per-face upper bounds ----------------------------
    //
    // useTriangulation = FALSE, and this is load-bearing. With triangulation the
    // plain Add reads the INSCRIBED mesh hull -- measured 13.993560 against a true
    // 14 on a sphere of radius 7 -- which would make the "upper" bound smaller than
    // the truth and cull a face that does matter. The whole proof rests on this box
    // being a superset, so the flag is not a performance choice.
    std::vector<axis_box> outer(face_count);
    std::vector<char>     analytic(face_count, 0);

    // Force any lazy surface construction serially before fanning out. BRep_Tool
    // populates caches on the shared TShape, and that is the one plausible race in
    // an otherwise read-only parallel walk.
    for (size_t i = 0; i < face_count; ++i)
    {
      TopLoc_Location loc;
      BRep_Tool::Surface(TopoDS::Face(faces(static_cast<int>(i) + 1)), loc);
    }

    const int threads = worker_count(max_threads, face_count);

    parallel_for(face_count, threads, [&](size_t i) {
      const TopoDS_Face face = TopoDS::Face(faces(static_cast<int>(i) + 1));

      Bnd_Box rough;
      BRepBndLib::Add(face, rough, /*useTriangulation*/ false);
      outer[i].from(rough);

      // The census costs a BRepAdaptor_Surface per face, which is not free on a large
      // shape. Only pay for it when the caller asked for the stats.
      if (out_stats != nullptr)
      {
        const BRepAdaptor_Surface surface(face, false);
        analytic[i] = is_analytic(surface.GetType()) ? 1 : 0;
      }
    });

    const double prefilter_ms = ms_since(prefilter_start);

    // --- 3. raise the bound with the most promising face per extreme -------
    //
    // Six exact evaluations, before any culling. Cheap, and it lifts the lower bound
    // from "wherever the vertices happen to be" to "the best single face", which is
    // what makes the cull bite on a shape whose extremes are face interiors rather
    // than corners -- a barrel, a dome.
    const auto exact_start = std::chrono::steady_clock::now();

    axis_box best = seed;

    // The calibration sample already solved a few faces exactly; fold them in rather than
    // discarding measurement work.
    for (size_t i = 0; i < face_count; ++i)
    {
      if (evaluated[i] != 0)
      {
        best.merge(exact[i]);
      }
    }

    const auto evaluate = [&](size_t i) {
      if (evaluated[i] == 0)
      {
        evaluate_face(i);
      }
    };

    for (int axis = 0; axis < 3; ++axis)
    {
      for (int side = 0; side < 2; ++side)
      {
        size_t pick  = face_count;
        double bestv = 0.0;

        for (size_t i = 0; i < face_count; ++i)
        {
          if (!outer[i].set)
          {
            continue;
          }

          const double v = side == 0 ? -outer[i].lo[axis] : outer[i].hi[axis];
          if (pick == face_count || v > bestv)
          {
            pick  = i;
            bestv = v;
          }
        }

        if (pick < face_count)
        {
          evaluate(pick);
          best.merge(exact[pick]);
        }
      }
    }

    // --- 4. cull, then solve the survivors in parallel ---------------------
    //
    // A face survives only if its conservative box pokes outside the current best on
    // some axis. Everything else is proved unable to change the answer.
    std::vector<size_t> survivors;
    survivors.reserve(face_count / 8 + 8);

    for (size_t i = 0; i < face_count; ++i)
    {
      if (!outer[i].set || evaluated[i] != 0)
      {
        continue;
      }

      bool matters = false;

      for (int k = 0; k < 3 && !matters; ++k)
      {
        // Strictly outside. A face flush with the current bound cannot extend it,
        // and on a machined part a great many faces are exactly flush.
        if (outer[i].hi[k] > best.hi[k] || outer[i].lo[k] < best.lo[k])
        {
          matters = true;
        }
      }

      if (matters)
      {
        survivors.push_back(i);
      }
    }

    const int survivor_threads = worker_count(max_threads, survivors.size());

    parallel_for(survivors.size(), survivor_threads, [&](size_t n) {
      evaluate_face(survivors[n]);
    });

    for (size_t n = 0; n < survivors.size(); ++n)
    {
      best.merge(exact[survivors[n]]);
    }

    const double exact_ms = ms_since(exact_start);

    OCCT_REQUIRE(best.set, OCCT_ERR_NOT_DONE, "shape has no computable bounding box");

    out_bbox->xmin = best.lo[0];
    out_bbox->ymin = best.lo[1];
    out_bbox->zmin = best.lo[2];
    out_bbox->xmax = best.hi[0];
    out_bbox->ymax = best.hi[1];
    out_bbox->zmax = best.hi[2];

    if (out_stats != nullptr)
    {
      int32_t did = 0;
      int32_t an  = 0;

      for (size_t i = 0; i < face_count; ++i)
      {
        did += evaluated[i] != 0 ? 1 : 0;
        an += analytic[i] != 0 ? 1 : 0;
      }

      out_stats->faces_total     = static_cast<int32_t>(face_count);
      out_stats->faces_evaluated = did;
      out_stats->faces_analytic  = an;
      out_stats->threads_used    = std::max(threads, survivor_threads);
      out_stats->strategy_used   = OCCT_BBOX_CULL;
      out_stats->prefilter_ms    = prefilter_ms;
      out_stats->exact_ms        = exact_ms;
    }

    return OCCT_OK;
    OCCT_GUARD_END()
  }

} // extern "C"
