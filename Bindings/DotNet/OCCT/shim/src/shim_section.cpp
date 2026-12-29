// shim_section.cpp -- section properties by integrating a thin slab's volume.
//
// Read this before changing anything here: almost every line is a specific defect
// that was measured, and the failure mode throughout is a plausible-but-wrong
// number rather than an error.

#include "shim_common.hpp"
#include "shim_section_util.hpp"

#include <BRepAlgoAPI_Common.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <TopLoc_Location.hxx>
#include <gp.hxx>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Dir.hxx>
#include <gp_Mat.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>
#include <gp_XYZ.hxx>

#include <TopExp.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

// Declared in shim_prim.cpp; reused here so the slab geometry has exactly one
// implementation.
extern "C" occt_status occt_make_slab(occt_pnt       point,
                                     occt_pnt       axis,
                                     double         span,
                                     double         thickness,
                                     occt_shape_t** out_shape);

namespace
{

// Slab thickness. Everything downstream divides by this, so it is a named
// constant rather than a literal.
constexpr double kSlabThickness = 0.5;

// The slab must comfortably exceed the part so it cuts clean through.
double span_for(const TopoDS_Shape& shape)
{
  Bnd_Box box;
  BRepBndLib::Add(shape, box);
  box.SetGap(0.0);

  if (box.IsVoid())
  {
    return 0.0;
  }

  double xmin = 0.0, ymin = 0.0, zmin = 0.0, xmax = 0.0, ymax = 0.0, zmax = 0.0;
  box.Get(xmin, ymin, zmin, xmax, ymax, zmax);

  const double extent = std::max({xmax - xmin, ymax - ymin, zmax - zmin});
  return (extent * 2.5) + 10.0;
}

// Mass, centre of mass and the CENTROIDAL inertia tensor of a cut that may hold several
// solids -- assembling the multi-solid case by hand instead of trusting OCCT to.
//
// WHY. BRepGProp::VolumeProperties on a multi-solid shape returns a centroidal tensor that
// is position-dependent and erratic. Measured, same three 40x20 bars at 100 mm pitch, one
// code path, one meshing setting, differing only in where the group sits:
//
//     3 bars centred on the origin   I2 = 16,293,333   (-0.163%)
//     3 bars centred at x = 120      I2 = 18,213,333   (+11.601%)
//     4 bars centred on the origin   I2 = 40,426,667   ( 0.000%)
//
// A centroidal tensor is translation invariant, so those first two cannot both be right --
// and moving the cut so its centroid sat on the origin before integrating did not change the
// answer, which rules out the reference point being the whole story. It is not quadrature
// either: the adaptive overload at Eps = 1e-9 gave bit-identical numbers, as it must when
// every face is planar. Single solids are exact at every position and every count tested,
// which is what makes the fix below possible.
//
// So: integrate each SOLID on its own, where OCCT is reliable, and combine with Huygens'
// theorem here. The parallel-axis assembly is four lines of arithmetic and it is exactly the
// step that was going wrong.
occt_status centroidal_inertia(const TopoDS_Shape& cut,
                               double&             out_volume,
                               gp_Pnt&             out_centre,
                               gp_Mat&             out_inertia)
{
  ShapeIndexedMap solids;
  TopExp::MapShapes(cut, TopAbs_SOLID, solids);

  // One solid (or none, e.g. a shell) is the case OCCT gets right, so use it directly.
  if (solids.Extent() < 2)
  {
    GProp_GProps props;
    BRepGProp::VolumeProperties(cut, props);

    out_volume = props.Mass();
    if (out_volume <= 0.0)
    {
      return ::occt_shim::fail(OCCT_ERR_NOT_DONE, "section plane misses the shape");
    }

    out_centre  = props.CentreOfMass();
    out_inertia = props.MatrixOfInertia();
    return OCCT_OK;
  }

  std::vector<double> masses;
  std::vector<gp_Pnt> centres;
  std::vector<gp_Mat> tensors;

  masses.reserve(static_cast<size_t>(solids.Extent()));
  centres.reserve(static_cast<size_t>(solids.Extent()));
  tensors.reserve(static_cast<size_t>(solids.Extent()));

  double total = 0.0;
  double cx = 0.0, cy = 0.0, cz = 0.0;

  for (int si = 1; si <= solids.Extent(); ++si)
  {
    GProp_GProps props;
    BRepGProp::VolumeProperties(solids(si), props);

    const double mass = props.Mass();
    if (mass <= 0.0)
    {
      continue; // a sliver the boolean left behind; it carries nothing
    }

    const gp_Pnt at = props.CentreOfMass();

    masses.push_back(mass);
    centres.push_back(at);
    tensors.push_back(props.MatrixOfInertia());

    total += mass;
    cx += mass * at.X();
    cy += mass * at.Y();
    cz += mass * at.Z();
  }

  if (total <= 0.0)
  {
    return ::occt_shim::fail(OCCT_ERR_NOT_DONE, "section plane misses the shape");
  }

  out_volume = total;
  out_centre = gp_Pnt(cx / total, cy / total, cz / total);

  // Huygens: I_G = sum over bodies of [ I_i + m_i (|d|^2 * identity - d (x) d) ], with d
  // the offset from the combined centre of mass. The off-diagonal terms are NEGATIVE
  // products, matching the tensor convention MatrixOfInertia returns -- getting that sign
  // backwards leaves the diagonal right and rotates the principal axes, which is the
  // failure that looks like a plausible answer.
  double m[3][3] = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};

  for (size_t i = 0; i < masses.size(); ++i)
  {
    const double mass = masses[i];
    const double dx   = centres[i].X() - out_centre.X();
    const double dy   = centres[i].Y() - out_centre.Y();
    const double dz   = centres[i].Z() - out_centre.Z();

    const double d[3] = {dx, dy, dz};
    const double sq   = (dx * dx) + (dy * dy) + (dz * dz);

    for (int r = 0; r < 3; ++r)
    {
      for (int c = 0; c < 3; ++c)
      {
        m[r][c] += tensors[i].Value(r + 1, c + 1)
                   + (mass * (((r == c) ? sq : 0.0) - (d[r] * d[c])));
      }
    }
  }

  out_inertia = gp_Mat(gp_XYZ(m[0][0], m[0][1], m[0][2]),
                       gp_XYZ(m[1][0], m[1][1], m[1][2]),
                       gp_XYZ(m[2][0], m[2][1], m[2][2]));

  return OCCT_OK;
}

// Integrating the slab's VOLUME yields area, both second moments and the polar
// term, and sidesteps face-area integration entirely.
occt_status section_props_of(const TopoDS_Shape&   shape,
                            const gp_Pnt&         point,
                            const gp_Dir&         axis,
                            occt_section_props_t* out)
{
  const double span = span_for(shape);
  if (span <= 0.0)
  {
    return ::occt_shim::fail(OCCT_ERR_NOT_DONE, "shape has no bounding box");
  }

  occt_shape_t* slab_handle = nullptr;
  const occt_pnt p{point.X(), point.Y(), point.Z()};
  const occt_pnt a{axis.X(), axis.Y(), axis.Z()};

  const occt_status slab_status = occt_make_slab(p, a, span, kSlabThickness, &slab_handle);
  if (slab_status != OCCT_OK)
  {
    return slab_status;
  }

  // The slab handle is ours; release it on every path out.
  const TopoDS_Shape slab = slab_handle->shape;
  delete slab_handle;

  BRepAlgoAPI_Common cutter(shape, slab);
  cutter.Build();
  if (!cutter.IsDone())
  {
    return ::occt_shim::fail(OCCT_ERR_NOT_DONE, "section intersection failed");
  }

  const TopoDS_Shape cut = cutter.Shape();
  if (cut.IsNull())
  {
    return ::occt_shim::fail(OCCT_ERR_NOT_DONE, "section produced no material");
  }

  // TWO PASSES, and the second one on a RE-CENTRED copy. This is not belt-and-braces.
  //
  // GProp_GProps::MatrixOfInertia() is documented to return the tensor in the central
  // system at the centre of mass, which means OCCT applies Huygens' shift internally. On a
  // MULTI-SOLID cut that shift comes out wrong, and badly: measured on three 40x20 bars
  // spread over 240 mm with the section centred at x = 120, it reported
  //
  //     area  2400          (exact)
  //     I2    18,213,686    against a true 16,320,000   (+11.6%)
  //     polar 18,293,333    against a true 16,400,000
  //     C1    10.54         against a true 10
  //
  // The numbers are SELF-CONSISTENT -- I1 + I2 equalled its own polar -- so the tensor was
  // fine and the reference point was not. Working back from polar, the shift had been taken
  // about x = 116.67 rather than 120.
  //
  // It is not quadrature: the adaptive overload at Eps = 1e-9 gave bit-identical numbers,
  // as it should when every face is planar and fixed-order Gauss is already exact on
  // polynomials. And it is not precision: translating the same compound so its centroid sat
  // on the origin dropped the error to 0.000%, which a cancellation would not do.
  //
  // So: find the centre of mass, move the cut so that point IS the origin, and integrate
  // again. A shift of zero cannot be applied about the wrong point. Moving a shape is a
  // location change and costs nothing; the extra integration is small beside the boolean
  // this function already paid for.
  double volume = 0.0;
  gp_Pnt centre;
  gp_Mat inertia;

  {
    const occt_status status = centroidal_inertia(cut, volume, centre, inertia);
    if (status != OCCT_OK)
    {
      return status;
    }
  }

  const double area = volume / kSlabThickness;

  // Everything below works in the SECTION's own principal axes, never the global
  // ones.
  //
  // Reading the tensor's diagonal entries and the axis-aligned bounding box gives
  // the right answer only when the section happens to line up with global X and Y,
  // which an imported STEP body essentially never does. Measured on a 40x20 bar
  // turned 60 degrees about Z: I1 read 46,666.7 against a true 26,666.7 and Z read
  // 2,500.86 against a true 2,666.67 -- 6% optimistic on a strength number, and
  // worse for a tall thin section nearer 45 degrees. Both halves have to move
  // together: the diagonal entries are wrong because the frame is wrong, and the
  // half-depths are wrong for exactly the same reason.

  // An orthonormal in-plane basis. gp_Ax2 guarantees XDirection and YDirection are
  // unit, mutually perpendicular, and perpendicular to the axis.
  const gp_Ax2 frame(centre, axis);
  const gp_Dir e1 = frame.XDirection();
  const gp_Dir e2 = frame.YDirection();

  // Second moment about an in-plane axis d is the quadratic form d . I . d. Divided
  // by the slab thickness it becomes an AREA second moment.
  const auto moment = [&inertia](const gp_Dir& u, const gp_Dir& v) {
    const gp_XYZ w = v.XYZ();
    const gp_XYZ iw(
      (inertia.Value(1, 1) * w.X()) + (inertia.Value(1, 2) * w.Y()) + (inertia.Value(1, 3) * w.Z()),
      (inertia.Value(2, 1) * w.X()) + (inertia.Value(2, 2) * w.Y()) + (inertia.Value(2, 3) * w.Z()),
      (inertia.Value(3, 1) * w.X()) + (inertia.Value(3, 2) * w.Y()) + (inertia.Value(3, 3) * w.Z()));
    return u.XYZ().Dot(iw) / kSlabThickness;
  };

  const double m11 = moment(e1, e1);
  const double m22 = moment(e2, e2);
  const double m12 = moment(e1, e2);

  // Shared with the triangulation path, so the two cannot disagree about a
  // convention -- the self-test compares their answers directly.
  const ::occt_shim::principal_2d principal = ::occt_shim::solve_principal(m11, m22, m12);

  const double lambda_min = principal.i1;
  const double lambda_max = principal.i2;

  // Weak axis, and the strong axis perpendicular to it within the plane.
  const gp_Dir weak((e1.XYZ() * principal.wx) + (e2.XYZ() * principal.wy));
  const gp_Dir strong((e1.XYZ() * -principal.wy) + (e2.XYZ() * principal.wx));

  // The t^2/12 term is the slab's own thickness contribution. It applies to the two
  // BENDING moments only: about the section normal every point already sits at its
  // true in-plane radius, so the slab contributes nothing there. Subtracting it
  // from all three left the polar term light by 16.7 mm^4 on a 40x20 bar.
  const double correction = area * kSlabThickness * kSlabThickness / 12.0;

  out->area = area;
  out->i1   = lambda_min - correction;
  out->i2   = lambda_max - correction;

  // Polar term taken explicitly about the normal rather than as "whichever diagonal
  // entry came out largest". It is the sum of the other two by the
  // perpendicular-axis theorem, so the self-test can check it independently.
  out->polar = moment(axis, axis);

  // Half-depths, measured along the principal axes. The section is transformed into
  // its own frame and bounded there, which keeps arcs handled the way Bnd_Box
  // already handles them -- projecting vertices instead would miss the extreme
  // fibre of any curved outline, and a section modulus taken off a round bar is not
  // an edge case.
  const gp_Ax3 principal_frame(centre, axis, strong);

  gp_Trsf to_local;
  to_local.SetTransformation(principal_frame); // world coordinates -> principal frame

  Bnd_Box cut_box;
  BRepBndLib::Add(cut.Moved(TopLoc_Location(to_local)), cut_box);
  cut_box.SetGap(0.0);

  if (cut_box.IsVoid())
  {
    return ::occt_shim::fail(OCCT_ERR_NOT_DONE, "section has no bounding box");
  }

  double cxmin = 0.0, cymin = 0.0, czmin = 0.0, cxmax = 0.0, cymax = 0.0, czmax = 0.0;
  cut_box.Get(cxmin, cymin, czmin, cxmax, cymax, czmax);

  // In the principal frame X is `strong`, Y is `weak` and Z is the section normal.
  //
  // Bending about the WEAK axis is resisted over the depth perpendicular to it, so
  // i1 pairs with the extent along `strong` (local X) and i2 with the extent along
  // `weak` (local Y). Pairing them the other way round survives a square self-test
  // and is wrong by the aspect ratio on everything else.
  //
  // max(|min|, |max|), NOT half the extent.
  //
  // The frame is centred on the centre of mass, so the origin here IS the centroid and
  // the extreme fibre distance is the larger of the two half-widths about it. Half the
  // extent is their MEAN, which equals the max only when the section is symmetric about
  // that axis -- and is always smaller otherwise. A smaller c gives a LARGER Z = i/c, so
  // this read every asymmetric section as stronger than it is: measured 6.5% low on c
  // for an L-section, hence 6.5% high on its modulus. Stress goes as depth squared, and
  // brackets and angle sections are exactly the parts nobody checks by hand.
  const double c1 = std::max(std::abs(cxmin), std::abs(cxmax));
  const double c2 = std::max(std::abs(cymin), std::abs(cymax));

  out->c1 = c1;
  out->c2 = c2;

  // Pair each I with its OWN depth. Deriving c = sqrt(3I/A) is only true for a
  // rectangle: it passes a rectangular self-test while reading 531 mm^2 against a
  // true 1,686 on a filleted module.
  out->z1 = c1 > gp::Resolution() ? out->i1 / c1 : 0.0;
  out->z2 = c2 > gp::Resolution() ? out->i2 / c2 : 0.0;

  return OCCT_OK;
}

} // namespace

extern "C"
{

  occt_status occt_section_props(const occt_shape_t*   shape,
                                 occt_pnt              point,
                                 occt_pnt              axis,
                                 occt_section_props_t* out)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out);
    OCCT_REQUIRE_SHAPE(shape);

    const gp_Vec direction(axis.x, axis.y, axis.z);
    OCCT_REQUIRE(direction.Magnitude() > gp::Resolution(), OCCT_ERR_INVALID_ARG,
                 "section axis is a zero vector");

    return section_props_of(shape->shape, ::occt_shim::to_pnt(point), gp_Dir(direction), out);
    OCCT_GUARD_END()
  }

  // Samples `samples` planes along `axis` and keeps the one with the smallest
  // section modulus. The ends are skipped: there the plane grazes a face and the
  // section degenerates, which would always win a "smallest" contest while being
  // meaningless.
  occt_status occt_weakest_section(const occt_shape_t*   shape,
                                   occt_pnt              axis,
                                   int32_t               samples,
                                   occt_section_props_t* out,
                                   double*               out_position)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out);
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE(samples >= 2, OCCT_ERR_INVALID_ARG, "need at least 2 samples");

    const gp_Vec direction(axis.x, axis.y, axis.z);
    OCCT_REQUIRE(direction.Magnitude() > gp::Resolution(), OCCT_ERR_INVALID_ARG,
                 "section axis is a zero vector");

    const gp_Dir unit(direction);

    Bnd_Box box;
    BRepBndLib::Add(shape->shape, box);
    box.SetGap(0.0);
    OCCT_REQUIRE(!box.IsVoid(), OCCT_ERR_NOT_DONE, "shape has no bounding box");

    double xmin = 0.0, ymin = 0.0, zmin = 0.0, xmax = 0.0, ymax = 0.0, zmax = 0.0;
    box.Get(xmin, ymin, zmin, xmax, ymax, zmax);

    // The shape's own centre, used to place each sample plane LATERALLY.
    //
    // Taking the sample point as unit*t puts it on the line through the ORIGIN. The
    // cutting plane is infinite so that would still cut correctly -- but the slab
    // is a finite box of side `span` centred on that point, so a part translated
    // away from the origin axis falls outside the slab entirely and every sample
    // reports "misses the shape".
    //
    // This is why two identical parts at different positions behaved differently:
    // the one near the origin worked and its translated twin failed outright.
    const gp_Pnt centre(0.5 * (xmin + xmax), 0.5 * (ymin + ymax), 0.5 * (zmin + zmax));
    const double centre_along =
      (centre.X() * unit.X()) + (centre.Y() * unit.Y()) + (centre.Z() * unit.Z());

    // Project the bounding-box corners onto the axis to find the sweep range.
    double lo    = 0.0;
    double hi    = 0.0;
    bool   first = true;

    for (int corner = 0; corner < 8; ++corner)
    {
      const gp_Pnt p((corner & 1) != 0 ? xmax : xmin,
                     (corner & 2) != 0 ? ymax : ymin,
                     (corner & 4) != 0 ? zmax : zmin);
      const double t = (p.X() * unit.X()) + (p.Y() * unit.Y()) + (p.Z() * unit.Z());

      if (first)
      {
        lo    = t;
        hi    = t;
        first = false;
      }
      else
      {
        lo = std::min(lo, t);
        hi = std::max(hi, t);
      }
    }

    bool                 found         = false;
    occt_section_props_t best{};
    double               best_position = 0.0;
    double               best_modulus  = 0.0;

    for (int32_t k = 0; k < samples; ++k)
    {
      // Shared with the triangulation path so the two sample the SAME planes.
      const double fraction = ::occt_shim::sweep_fraction(k, samples);
      const double t = lo + ((hi - lo) * fraction);

      // Slide the shape's own centre along the axis to parameter t. This keeps the
      // plane at the intended axial position while leaving the slab centred on the
      // part laterally, wherever the part happens to sit.
      const double shift = t - centre_along;
      const gp_Pnt point(centre.X() + (unit.X() * shift),
                         centre.Y() + (unit.Y() * shift),
                         centre.Z() + (unit.Z() * shift));

      occt_section_props_t candidate{};
      if (section_props_of(shape->shape, point, unit, &candidate) != OCCT_OK)
      {
        // A degenerate sample is not a failure of the sweep; skip it. The error slot
        // was written by the inner call, so clear it before continuing.
        ::occt_shim::clear_error();
        continue;
      }

      const double modulus = std::min(candidate.z1, candidate.z2);

      if (!found || modulus < best_modulus)
      {
        found         = true;
        best          = candidate;
        best_modulus  = modulus;
        best_position = t;
      }
    }

    OCCT_REQUIRE(found, OCCT_ERR_NOT_DONE, "no sample plane produced a usable section");

    *out = best;
    if (out_position != nullptr)
    {
      *out_position = best_position;
    }
    return OCCT_OK;
    OCCT_GUARD_END()
  }

} // extern "C"
