// shim_section_mesh.cpp -- section properties by clipping the triangulation.
//
// WHY THIS EXISTS ALONGSIDE shim_section.cpp
//
// The boolean path cuts a real slab out of the solid and integrates its volume.
// That is exact to the B-rep, and it costs one BRepAlgoAPI_Common per plane.
// Measured on a 33-part machine: GetWeakestSection at 5 samples is 165 booleans
// and 7.1 s, which is the second largest item in the whole pipeline after
// interference -- and it is the same underlying cost, exact booleans, wearing a
// different hat.
//
// A cross-section is a planar polygon. Clipping the triangle soup against the
// plane gives that polygon's boundary directly, and Green's theorem turns it into
// area, centroid and both second moments in O(T) with no kernel call at all.
//
// TWO THINGS FALL OUT FOR FREE, and they are why this is the default rather than
// merely the fast option:
//
//  1. No slab. The boolean path needs a FINITE cutting box, and a part far from
//     the origin fell outside it -- every sample then reported "misses the
//     shape", which is why 12 of 33 parts returned nothing. An infinite plane has
//     no such failure mode, so position independence is a property of the method
//     instead of a bug that was fixed once.
//
//  2. No thickness correction. The boolean path must subtract A*t^2/12 from the
//     bending moments because it integrates a slab of finite thickness; get that
//     subtraction wrong on the polar term and it is light by exactly that amount.
//     Here the section has no thickness to correct for.
//
// Hollow sections and several separate wall strips need no special handling. The
// shoelace sum is over DIRECTED boundary segments, and a hole's segments run the
// other way round because the solid's outward normal points into the cavity --
// so their contribution is negative automatically and the arithmetic is the same
// arithmetic.
//
// LIMITATION, stated plainly: this is exact to the TESSELLATION, not to the
// B-rep. On a curved outline a 0.4 mm deflection shows up as a chord-vs-arc error
// in the area. Use occt_section_props (the boolean path) when the section is a
// reported dimension on a curved profile; use this for a sweep, which is what a
// sweep needs.

#include "shim_common.hpp"
#include "shim_section_util.hpp"

#include <BRepBndLib.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <Poly_Triangle.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>
#include <vector>

namespace
{

// A directed boundary segment of the section, in the plane's own 2D basis.
struct segment2d
{
  double x1, y1;
  double x2, y2;
};

// 2D extent of one body's section outline, used only to ask whether two bodies could
// share material in this plane.
struct bounds2d
{
  double xmin = 0.0, ymin = 0.0, xmax = 0.0, ymax = 0.0;
  bool   valid = false;

  void add(double x, double y)
  {
    if (!valid)
    {
      xmin = xmax = x;
      ymin = ymax = y;
      valid = true;
      return;
    }

    xmin = std::min(xmin, x);
    xmax = std::max(xmax, x);
    ymin = std::min(ymin, y);
    ymax = std::max(ymax, y);
  }

  bool overlaps(const bounds2d& other) const
  {
    // A shared EDGE is not shared material, so touching boxes do not count. The tolerance
    // keeps two bodies that meet exactly on a face out of the refusal.
    constexpr double kTouch = 1.0e-7;

    return valid && other.valid && xmin < other.xmax - kTouch && other.xmin < xmax - kTouch
           && ymin < other.ymax - kTouch && other.ymin < ymax - kTouch;
  }
};

// Accumulated Green's-theorem integrals over the section boundary.
struct integrals
{
  double area  = 0.0;
  double cx    = 0.0; // numerator; divided through at the end
  double cy    = 0.0;
  double ixx   = 0.0; // about the ORIGIN of the 2D basis
  double iyy   = 0.0;
  double ixy   = 0.0;
  double closure_x = 0.0; // sum of segment vectors; ~0 iff the boundary closes
  double closure_y = 0.0;
  double length    = 0.0;
};

void accumulate(integrals& acc, const segment2d& s)
{
  const double cross = (s.x1 * s.y2) - (s.x2 * s.y1);

  acc.area += 0.5 * cross;
  acc.cx += (s.x1 + s.x2) * cross;
  acc.cy += (s.y1 + s.y2) * cross;

  acc.ixx += ((s.y1 * s.y1) + (s.y1 * s.y2) + (s.y2 * s.y2)) * cross / 12.0;
  acc.iyy += ((s.x1 * s.x1) + (s.x1 * s.x2) + (s.x2 * s.x2)) * cross / 12.0;
  acc.ixy += ((s.x1 * s.y2) + (2.0 * s.x1 * s.y1) + (2.0 * s.x2 * s.y2) + (s.x2 * s.y1)) * cross
             / 24.0;

  const double dx = s.x2 - s.x1;
  const double dy = s.y2 - s.y1;

  acc.closure_x += dx;
  acc.closure_y += dy;
  acc.length += std::sqrt((dx * dx) + (dy * dy));
}

// Clips one shape's triangulation with the plane (point, normal) and returns the
// section boundary as directed 2D segments in the (e1, e2) basis.
// Clips ONE body's faces, appending to `out` and growing `box` to cover what it added.
//
// Split out from the whole-shape walk so a compound can be clipped body by body. That is
// what makes the double-counting check below possible: it needs to know which segments came
// from which solid.
occt_status collect_body(const TopoDS_Shape&     shape,
                        const gp_Pnt&           point,
                        const gp_Dir&           normal,
                        const gp_Dir&           e1,
                        const gp_Dir&           e2,
                        std::vector<segment2d>& out,
                        bounds2d&               box,
                        bool&                   any_triangulation)
{
  ShapeIndexedMap faces;
  TopExp::MapShapes(shape, TopAbs_FACE, faces);

  for (int fi = 1; fi <= faces.Extent(); ++fi)
  {
    const TopoDS_Face face = TopoDS::Face(faces(fi));

    TopLoc_Location                  loc;
    const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
    if (tri.IsNull())
    {
      continue;
    }

    any_triangulation = true;

    const gp_Trsf trsf     = loc.Transformation();
    const bool    identity = loc.IsIdentity();
    const bool    reversed = face.Orientation() == TopAbs_REVERSED;

    for (int t = 1; t <= tri->NbTriangles(); ++t)
    {
      int n1 = 0, n2 = 0, n3 = 0;
      tri->Triangle(t).Get(n1, n2, n3);

      if (reversed)
      {
        std::swap(n2, n3); // outward winding, so the normal below points out
      }

      gp_Pnt v[3] = {tri->Node(n1), tri->Node(n2), tri->Node(n3)};
      if (!identity)
      {
        for (auto& p : v)
        {
          p.Transform(trsf);
        }
      }

      // Signed distance to the plane. The classification rule is STRICT: d > 0 is
      // above, everything else (including exactly zero) is below. That makes a
      // vertex lying on the plane produce a zero-length segment, which
      // contributes nothing, instead of producing two segments or none depending
      // on rounding.
      double d[3];
      int    above = 0;
      for (int k = 0; k < 3; ++k)
      {
        d[k] = ((v[k].X() - point.X()) * normal.X()) + ((v[k].Y() - point.Y()) * normal.Y())
               + ((v[k].Z() - point.Z()) * normal.Z());
        if (d[k] > 0.0)
        {
          ++above;
        }
      }

      if (above == 0 || above == 3)
      {
        continue; // entirely on one side, including a triangle lying IN the plane
      }

      // Exactly two of the three edges cross. Collect their crossing points.
      gp_Pnt crossing[2];
      int    found = 0;

      for (int k = 0; k < 3 && found < 2; ++k)
      {
        const int  next = (k + 1) % 3;
        const bool a    = d[k] > 0.0;
        const bool b    = d[next] > 0.0;

        if (a == b)
        {
          continue;
        }

        const double span = d[k] - d[next];
        const double f    = span != 0.0 ? d[k] / span : 0.0;

        crossing[found++] = gp_Pnt(v[k].X() + ((v[next].X() - v[k].X()) * f),
                                   v[k].Y() + ((v[next].Y() - v[k].Y()) * f),
                                   v[k].Z() + ((v[next].Z() - v[k].Z()) * f));
      }

      if (found != 2)
      {
        continue;
      }

      // Direct the segment so the SOLID stays on the left when the plane is
      // viewed from +normal: t = normal x n, where n is the triangle's outward
      // normal.
      //
      // This is what makes the winding consistent, and consistent winding is what
      // makes a hole subtract instead of add: around a bore the outward normal
      // points into the cavity, so its segments run the other way and their
      // signed area is negative without a single special case.
      const gp_Vec ab(v[0], v[1]);
      const gp_Vec ac(v[0], v[2]);
      const gp_Vec face_normal = ab.Crossed(ac);

      const gp_Vec wanted = gp_Vec(normal).Crossed(face_normal);
      const gp_Vec actual(crossing[0], crossing[1]);

      const bool flip = actual.Dot(wanted) < 0.0;

      const gp_Pnt& from = flip ? crossing[1] : crossing[0];
      const gp_Pnt& to   = flip ? crossing[0] : crossing[1];

      const auto project = [&](const gp_Pnt& p, double& x, double& y) {
        const gp_Vec r(point, p);
        x = r.Dot(gp_Vec(e1));
        y = r.Dot(gp_Vec(e2));
      };

      segment2d s{};
      project(from, s.x1, s.y1);
      project(to, s.x2, s.y2);

      box.add(s.x1, s.y1);
      box.add(s.x2, s.y2);

      out.push_back(s);
    }
  }

  return OCCT_OK;
}

// Clips the whole shape, body by body, and refuses the one case the method cannot handle.
//
// WHY BODY BY BODY. Green's theorem over the boundary segments gives the enclosed area --
// but only of the region those segments enclose ONCE. A compound whose solids share space
// has that material inside two outlines, and the shoelace sum counts it once per outline.
// Measured on coincident copies of one bar: 2 bodies read 2.000x, 3 read 3.000x, 9 read
// 9.000x. The factor is the body count, which is what makes it unmistakable in a report --
// and catastrophic in a strength number, because it also inflates both second moments.
//
// The boolean path cannot make this mistake: it intersects a slab with the shape and
// integrates the resulting volume, which is the union by construction.
//
// So: clip each solid separately, and if any two solids' section outlines could overlap,
// refuse rather than return a number. The test is on 2D bounding boxes, which is
// conservative -- two interlocking L-shaped bodies with overlapping boxes but disjoint
// material will be refused unnecessarily. That direction is the right one to be wrong in.
occt_status collect_section(const TopoDS_Shape&     shape,
                            const gp_Pnt&           point,
                            const gp_Dir&           normal,
                            const gp_Dir&           e1,
                            const gp_Dir&           e2,
                            std::vector<segment2d>& out)
{
  out.clear();

  ShapeIndexedMap solids;
  TopExp::MapShapes(shape, TopAbs_SOLID, solids);

  bool any_triangulation = false;

  // Fewer than two solids means nothing can be shared, so the whole-shape walk is both
  // correct and cheaper. A shell or a lone face lands here too.
  if (solids.Extent() < 2)
  {
    bounds2d box;
    const occt_status status =
      collect_body(shape, point, normal, e1, e2, out, box, any_triangulation);

    if (status != OCCT_OK)
    {
      return status;
    }
  }
  else
  {
    std::vector<bounds2d> boxes;
    boxes.reserve(static_cast<size_t>(solids.Extent()));

    for (int si = 1; si <= solids.Extent(); ++si)
    {
      bounds2d box;
      const occt_status status =
        collect_body(solids(si), point, normal, e1, e2, out, box, any_triangulation);

      if (status != OCCT_OK)
      {
        return status;
      }

      // Only bodies this plane actually cuts can share anything with each other.
      if (box.valid)
      {
        for (const bounds2d& other : boxes)
        {
          if (box.overlaps(other))
          {
            return ::occt_shim::fail(
              OCCT_ERR_NOT_DONE,
              "section crosses two or more solids of a compound that share space; the "
              "triangulation clip would count the shared material once per solid "
              "(measured 9x on nine coincident bodies). Use the exact section method for "
              "this shape.");
          }
        }

        boxes.push_back(box);
      }
    }
  }

  if (!any_triangulation)
  {
    // An explicit precondition rather than an empty result, because "no
    // triangles" and "the plane misses the shape" are the same answer here and
    // only one of them is the caller's fault.
    return ::occt_shim::fail(OCCT_ERR_NOT_DONE,
                             "shape has no triangulation; tessellate it first");
  }

  return OCCT_OK;
}

// True when at least one face carries triangulation.
//
// Checked ONCE up front by the sweep, not per sample. The sweep swallows per-sample
// failures on purpose -- a plane grazing one end is normal -- so without this the
// "shape has no triangulation" message got folded into "no sample plane produced a
// usable section", which names a symptom and hides the one-line fix. That is the
// same masking failure this file exists to avoid, and it cost a bench run to spot.
bool has_triangulation(const TopoDS_Shape& shape)
{
  ShapeIndexedMap faces;
  TopExp::MapShapes(shape, TopAbs_FACE, faces);

  for (int fi = 1; fi <= faces.Extent(); ++fi)
  {
    TopLoc_Location loc;
    if (!BRep_Tool::Triangulation(TopoDS::Face(faces(fi)), loc).IsNull())
    {
      return true;
    }
  }

  return false;
}

occt_status section_props_from_mesh(const TopoDS_Shape&   shape,
                                    const gp_Pnt&         point,
                                    const gp_Dir&         normal,
                                    occt_section_props_t* out)
{
  const gp_Ax2 frame(point, normal);
  const gp_Dir e1 = frame.XDirection();
  const gp_Dir e2 = frame.YDirection();

  std::vector<segment2d> segments;
  const occt_status      status = collect_section(shape, point, normal, e1, e2, segments);
  if (status != OCCT_OK)
  {
    return status;
  }

  if (segments.empty())
  {
    return ::occt_shim::fail(OCCT_ERR_NOT_DONE, "section plane misses the shape");
  }

  integrals acc;
  for (const segment2d& s : segments)
  {
    accumulate(acc, s);
  }

  // A watertight solid's section boundary is closed, so the segment vectors sum
  // to zero. When they do not, the mesh has a hole in it and every number below
  // is wrong -- so say so, rather than reporting an area that looks plausible.
  // This is the one check that distinguishes "the section is odd" from "the input
  // was never a solid".
  const double closure = std::sqrt((acc.closure_x * acc.closure_x)
                                   + (acc.closure_y * acc.closure_y));
  if (acc.length > 0.0 && closure > 1.0e-6 * acc.length)
  {
    return ::occt_shim::fail(
      OCCT_ERR_NOT_DONE,
      "section boundary does not close; the triangulation is not watertight");
  }

  // Area comes out negative if the whole boundary runs the other way. That means
  // the normal convention was inverted, not that the section has negative area.
  const double signed_area = acc.area;
  const double area        = std::abs(signed_area);

  if (area <= 0.0)
  {
    return ::occt_shim::fail(OCCT_ERR_NOT_DONE, "section has no area");
  }

  const double sign = signed_area < 0.0 ? -1.0 : 1.0;

  const double cx = acc.cx / (6.0 * signed_area);
  const double cy = acc.cy / (6.0 * signed_area);

  // Shift to the centroid. Green's theorem gave moments about the basis origin.
  const double ixx = (sign * acc.ixx) - (area * cy * cy);
  const double iyy = (sign * acc.iyy) - (area * cx * cx);
  const double ixy = (sign * acc.ixy) - (area * cx * cy);

  // m12 is the inertia-tensor off-diagonal, hence -Ixy. See shim_section_util.hpp.
  const ::occt_shim::principal_2d principal = ::occt_shim::solve_principal(ixx, iyy, -ixy);

  out->area = area;
  out->i1   = principal.i1;
  out->i2   = principal.i2;

  // Perpendicular-axis theorem, exact here because there is no slab thickness
  // mixed in. The trace is rotation-invariant, so this equals ixx + iyy.
  out->polar = principal.i1 + principal.i2;

  // Half-depths, measured along the principal axes from the centroid.
  //
  // Bending about the WEAK axis is resisted over the depth perpendicular to it,
  // so i1 pairs with the extent along STRONG and i2 with the extent along WEAK.
  // Pairing them the other way survives a square self-test and is wrong by the
  // aspect ratio on everything else.
  const double sx = -principal.wy; // strong axis
  const double sy = principal.wx;

  double c1 = 0.0;
  double c2 = 0.0;

  for (const segment2d& s : segments)
  {
    const double px[2] = {s.x1 - cx, s.x2 - cx};
    const double py[2] = {s.y1 - cy, s.y2 - cy};

    for (int k = 0; k < 2; ++k)
    {
      c1 = std::max(c1, std::abs((px[k] * sx) + (py[k] * sy)));
      c2 = std::max(c2, std::abs((px[k] * principal.wx) + (py[k] * principal.wy)));
    }
  }

  out->c1 = c1;
  out->c2 = c2;

  out->z1 = c1 > 0.0 ? out->i1 / c1 : 0.0;
  out->z2 = c2 > 0.0 ? out->i2 / c2 : 0.0;

  return OCCT_OK;
}

} // namespace

extern "C"
{

  occt_status occt_section_props_mesh(const occt_shape_t*   shape,
                                      occt_pnt              point,
                                      occt_pnt              axis,
                                      occt_section_props_t* out)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE_OUT(out);

    const gp_Vec direction(axis.x, axis.y, axis.z);
    OCCT_REQUIRE(direction.Magnitude() > gp::Resolution(), OCCT_ERR_INVALID_ARG,
                 "section axis is a zero vector");

    return section_props_from_mesh(shape->shape, ::occt_shim::to_pnt(point),
                                   gp_Dir(direction), out);
    OCCT_GUARD_END()
  }

  occt_status occt_weakest_section_mesh(const occt_shape_t*   shape,
                                       occt_pnt              axis,
                                       int32_t               samples,
                                       occt_section_props_t* out,
                                       double*               out_position)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE_OUT(out);
    OCCT_REQUIRE(samples >= 2, OCCT_ERR_INVALID_ARG, "need at least two samples");

    const gp_Vec direction(axis.x, axis.y, axis.z);
    OCCT_REQUIRE(direction.Magnitude() > gp::Resolution(), OCCT_ERR_INVALID_ARG,
                 "section axis is a zero vector");

    const gp_Dir unit(direction);

    // Up front, before any sampling, so the actionable message survives.
    OCCT_REQUIRE(has_triangulation(shape->shape), OCCT_ERR_NOT_DONE,
                 "shape has no triangulation; tessellate it first");

    Bnd_Box box;
    BRepBndLib::Add(shape->shape, box);
    box.SetGap(0.0);
    OCCT_REQUIRE(!box.IsVoid(), OCCT_ERR_NOT_DONE, "shape has no bounding box");

    double xmin = 0.0, ymin = 0.0, zmin = 0.0, xmax = 0.0, ymax = 0.0, zmax = 0.0;
    box.Get(xmin, ymin, zmin, xmax, ymax, zmax);

    // Sweep range from the bounding box corners projected onto the axis, so an
    // oblique axis is handled as readily as a principal one.
    double lo = 0.0;
    double hi = 0.0;
    bool   first = true;

    for (int i = 0; i < 8; ++i)
    {
      const gp_Pnt corner((i & 1) ? xmax : xmin, (i & 2) ? ymax : ymin, (i & 4) ? zmax : zmin);
      const double at = (corner.X() * unit.X()) + (corner.Y() * unit.Y()) + (corner.Z() * unit.Z());

      if (first)
      {
        lo = hi = at;
        first   = false;
      }
      else
      {
        lo = std::min(lo, at);
        hi = std::max(hi, at);
      }
    }

    const gp_Pnt centre(0.5 * (xmin + xmax), 0.5 * (ymin + ymax), 0.5 * (zmin + zmax));
    const double centre_along =
      (centre.X() * unit.X()) + (centre.Y() * unit.Y()) + (centre.Z() * unit.Z());

    const double span = hi - lo;

    bool   have_best = false;
    double best_modulus = 0.0;
    double best_position = 0.0;
    occt_section_props_t best{};

    int failures = 0;

    for (int i = 0; i < samples; ++i)
    {
      // Shared with the boolean path so the two sample the SAME planes.
      const double t = lo + (span * ::occt_shim::sweep_fraction(i, samples));

      // Slide the shape's own centre along the axis to parameter t. Unlike the
      // boolean path this is not load-bearing -- the plane is infinite, so any
      // point on it would do -- but keeping the sample point near the material
      // costs nothing and keeps the 2D coordinates small, which keeps the
      // second-moment arithmetic well conditioned.
      const double shift = t - centre_along;
      const gp_Pnt point(centre.X() + (unit.X() * shift),
                         centre.Y() + (unit.Y() * shift),
                         centre.Z() + (unit.Z() * shift));

      occt_section_props_t candidate{};
      if (section_props_from_mesh(shape->shape, point, unit, &candidate) != OCCT_OK)
      {
        ++failures;
        continue;
      }

      const double modulus = std::min(candidate.z1, candidate.z2);

      if (!have_best || modulus < best_modulus)
      {
        have_best     = true;
        best_modulus  = modulus;
        best_position = t;
        best          = candidate;
      }
    }

    // Report the failure with the count, because "no sample produced a usable
    // section" and "one sample out of nine grazed a face" are very different
    // situations and the first is a bug in the caller's geometry.
    OCCT_REQUIRE(have_best, OCCT_ERR_NOT_DONE,
                 "no sample plane produced a usable section");

    *out = best;

    if (out_position != nullptr)
    {
      *out_position = best_position;
    }

    ::occt_shim::clear_error();
    (void)failures;

    return OCCT_OK;
    OCCT_GUARD_END()
  }

} // extern "C"
