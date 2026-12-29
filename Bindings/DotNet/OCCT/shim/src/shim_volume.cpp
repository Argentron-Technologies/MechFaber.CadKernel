// shim_volume.cpp -- volume, centroid and inertia with a reference point WE choose.
//
// WHY NOT JUST CALL BRepGProp::VolumeProperties
//
// Because its answer is not reproducible from the geometry alone. Reported from the
// field: two binary BREPs holding the same 5,266 faces and 52 solids -- verified
// identical, and both returning 188,456.6960 through BRepGProp called directly --
// measured 188,431.887 and 188,456.696 through the wrapper in one run. 131.7 ppm
// apart for input that is the same by every check available.
//
// The mechanism is visible in BRepGProp.cxx:
//
//     gp_Pnt P(0, 0, 0);
//     P.Transform(S.Location());
//     Props = GProp_GProps(P);
//
// The integration reference point is the origin transformed by the shape's
// LOCATION. So it follows a shape that carries its position as a location, and
// stays at the world origin for a shape with baked coordinates -- which is what an
// import generally is. The divergence integral then accumulates terms proportional
// to the distance from that point and cancels them again, and on thousands of
// free-form faces the cancellation costs real digits. VolumeProperties also
// OVERWRITES whatever GProp_GProps it is handed, so a caller cannot pre-seed a
// better point.
//
// Three separate attempts to reproduce it here failed -- quadrature variant, stored
// triangulation, and position out to a 10^6 offset all measured 0.000 ppm on
// analytic fixtures of a few dozen faces. That is not evidence the effect is not
// real; it is evidence these fixtures are too small and too analytic to show it.
//
// So rather than keep hunting for the conditions that trigger it, do not depend on
// it. Integrate face by face with BRepGProp_Vinert about a reference point placed at
// the shape's own bounding-box centre, and accumulate. That is:
//
//   - independent of where the shape sits and of whether its position is baked or
//     carried as a location, because the reference is derived from the geometry;
//   - well conditioned, because the lever arms are the part's own size rather than
//     its distance from an arbitrary origin;
//   - parallelisable, which the same map-reduce needs anyway.
//
// This is the second time OCCT's own accumulation across many faces has had to be
// replaced with an explicit one -- see centroidal_inertia in shim_section.cpp, where
// the multi-solid tensor was position-dependent and erratic in the same way.

#include "shim_common.hpp"

#include <BRepBndLib.hxx>
#include <BRepGProp_Domain.hxx>
#include <BRepGProp_Face.hxx>
#include <BRepGProp_Vinert.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Mat.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <thread>
#include <vector>

namespace
{

// One face's contribution, about a shared reference point.
struct contribution
{
  double mass = 0.0;
  double mx = 0.0, my = 0.0, mz = 0.0;   // first moments, mass * offset
  double m[3][3] = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
};

int worker_count(int32_t requested, size_t items)
{
  // Same reasoning as shim_bounds.cpp: a thread costs ~30 us to create, and a face's
  // contribution can be microseconds, so an unguarded fan-out loses on small shapes.
  constexpr size_t kMinPerWorker = 32;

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
  count     = std::min<int>(count, static_cast<int>(items / kMinPerWorker));
  return std::max(1, count);
}

} // namespace

extern "C"
{

  occt_status occt_shape_volume_exact(const occt_shape_t* shape,
                                      int32_t             max_threads,
                                      occt_mass_props*    out_props,
                                      double*             out_inertia6)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_props);
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE(max_threads >= 0, OCCT_ERR_INVALID_ARG, "max_threads must not be negative");

    // The reference point: the centre of the shape's own bounding box.
    //
    // Derived from the geometry, so it is the same point for the same part however that
    // part arrived -- baked coordinates or a location, near the origin or far from it.
    // That is the whole property being bought here. The plain Add box is enough; this
    // only needs to be near the material, not tight around it.
    Bnd_Box rough;
    BRepBndLib::Add(shape->shape, rough, /*useTriangulation*/ false);
    OCCT_REQUIRE(!rough.IsVoid(), OCCT_ERR_NOT_DONE, "shape has no bounding box");

    double bx1 = 0.0, by1 = 0.0, bz1 = 0.0, bx2 = 0.0, by2 = 0.0, bz2 = 0.0;
    rough.SetGap(0.0);
    rough.Get(bx1, by1, bz1, bx2, by2, bz2);

    const gp_Pnt reference(0.5 * (bx1 + bx2), 0.5 * (by1 + by2), 0.5 * (bz1 + bz2));

    // A TopExp_Explorer walk, NOT an indexed map. This was the other way round and it was
    // wrong.
    //
    // ShapeIndexedMap hashes with TopTools_ShapeMapHasher, which compares using IsSame --
    // and IsSame IGNORES ORIENTATION. Two solids glued along a face see that face as FORWARD
    // from one side and REVERSED from the other, so the map stores it once with whichever
    // orientation it met first, and the other solid's boundary is left open. Its divergence
    // integral is then missing a patch and its volume is wrong.
    //
    // The explorer visits each occurrence separately, carrying its own orientation, which is
    // exactly what OCCT's own volumeProperties does with SkipShared at its default of false.
    // Deduplicating is right for COUNTING faces -- which is why the indexed map is correct
    // everywhere else in this shim -- and wrong for integrating over them.
    std::vector<TopoDS_Face> faces;

    for (TopExp_Explorer it(shape->shape, TopAbs_FACE); it.More(); it.Next())
    {
      faces.push_back(TopoDS::Face(it.Current()));
    }

    const size_t face_count = faces.size();
    OCCT_REQUIRE(face_count > 0, OCCT_ERR_NULL_SHAPE, "shape has no faces");

    // Force any lazy surface construction serially before fanning out; BRep_Tool
    // populates caches on the shared TShape.
    for (size_t i = 0; i < face_count; ++i)
    {
      TopLoc_Location loc;
      BRep_Tool::Surface(faces[i], loc);
    }

    std::vector<contribution> parts(face_count);

    const int threads = worker_count(max_threads, face_count);

    const auto body = [&](size_t i) {
      TopoDS_Face face = faces[i];

      const TopAbs_Orientation orientation = face.Orientation();
      if (orientation != TopAbs_FORWARD && orientation != TopAbs_REVERSED)
      {
        return; // internal or external face: carries no volume
      }

      BRepGProp_Face  bf(face);
      BRepGProp_Domain domain(face);

      // The domain is what restricts the integral to the face's trimmed region. Passing
      // a face without it integrates the whole underlying surface, which for a trimmed
      // patch is simply a different shape.
      BRepGProp_Vinert vinert(bf, domain, reference);

      contribution& c = parts[i];

      c.mass = vinert.Mass();

      const gp_Pnt centre = vinert.CentreOfMass();
      c.mx = c.mass * (centre.X() - reference.X());
      c.my = c.mass * (centre.Y() - reference.Y());
      c.mz = c.mass * (centre.Z() - reference.Z());

      // Vinert's tensor is about the centre of mass of ITS OWN contribution. Shift it
      // back out to the shared reference so the pieces can be summed, then shift the
      // total in once at the end. Summing centroidal tensors directly is the mistake
      // that made the section code position-dependent.
      const gp_Mat local = vinert.MatrixOfInertia();
      const double d[3]  = {centre.X() - reference.X(),
                            centre.Y() - reference.Y(),
                            centre.Z() - reference.Z()};
      const double sq = (d[0] * d[0]) + (d[1] * d[1]) + (d[2] * d[2]);

      for (int r = 0; r < 3; ++r)
      {
        for (int k = 0; k < 3; ++k)
        {
          c.m[r][k] =
            local.Value(r + 1, k + 1) + (c.mass * (((r == k) ? sq : 0.0) - (d[r] * d[k])));
        }
      }
    };

    if (threads <= 1)
    {
      for (size_t i = 0; i < face_count; ++i)
      {
        body(i);
      }
    }
    else
    {
      std::vector<std::thread> pool;
      pool.reserve(static_cast<size_t>(threads));

      const size_t chunk =
        (face_count + static_cast<size_t>(threads) - 1) / static_cast<size_t>(threads);

      for (int t = 0; t < threads; ++t)
      {
        const size_t begin = static_cast<size_t>(t) * chunk;
        if (begin >= face_count)
        {
          break;
        }

        const size_t end = std::min(face_count, begin + chunk);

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

    double mass = 0.0;
    double mx = 0.0, my = 0.0, mz = 0.0;
    double total[3][3] = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};

    for (const contribution& c : parts)
    {
      mass += c.mass;
      mx += c.mx;
      my += c.my;
      mz += c.mz;

      for (int r = 0; r < 3; ++r)
      {
        for (int k = 0; k < 3; ++k)
        {
          total[r][k] += c.m[r][k];
        }
      }
    }

    OCCT_REQUIRE(mass > 0.0, OCCT_ERR_NOT_DONE,
                 "shape encloses no volume; is it an open shell?");

    // Centre of mass, back in world coordinates.
    const double cx = reference.X() + (mx / mass);
    const double cy = reference.Y() + (my / mass);
    const double cz = reference.Z() + (mz / mass);

    out_props->volume   = mass;
    out_props->area     = 0.0; // not this call's job; see occt_shape_mass_props
    out_props->centroid = occt_pnt{cx, cy, cz};

    if (out_inertia6 != nullptr)
    {
      // Shift the accumulated tensor from the reference to the centre of mass, once.
      const double d[3] = {cx - reference.X(), cy - reference.Y(), cz - reference.Z()};
      const double sq   = (d[0] * d[0]) + (d[1] * d[1]) + (d[2] * d[2]);

      double centroidal[3][3];
      for (int r = 0; r < 3; ++r)
      {
        for (int k = 0; k < 3; ++k)
        {
          centroidal[r][k] =
            total[r][k] - (mass * (((r == k) ? sq : 0.0) - (d[r] * d[k])));
        }
      }

      out_inertia6[0] = centroidal[0][0];
      out_inertia6[1] = centroidal[1][1];
      out_inertia6[2] = centroidal[2][2];
      out_inertia6[3] = centroidal[0][1];
      out_inertia6[4] = centroidal[0][2];
      out_inertia6[5] = centroidal[1][2];
    }

    return OCCT_OK;
    OCCT_GUARD_END()
  }

} // extern "C"
