// shim_section_util.hpp -- the principal-axis solve, shared by both section paths.
//
// Both the boolean path (shim_section.cpp) and the triangulation path
// (shim_section_mesh.cpp) reduce to the same 2x2 problem, and they MUST agree
// about it: the two are compared against each other in the self-test, and a
// difference in convention would read as a difference in geometry.

#ifndef OCCT_SHIM_SECTION_UTIL_HPP
#define OCCT_SHIM_SECTION_UTIL_HPP

#include <algorithm>
#include <cmath>

namespace occt_shim
{

// The result of decomposing a section's in-plane second-moment matrix.
struct principal_2d
{
  double i1 = 0.0; // smaller principal second moment, about the WEAK axis
  double i2 = 0.0; // larger principal second moment, about the STRONG axis

  // The weak axis, in the caller's own (e1, e2) basis coordinates. The strong
  // axis is (-wy, wx); it is not returned separately because deriving it any
  // other way is how the two stop being perpendicular.
  double wx = 1.0;
  double wy = 0.0;
};

// Decomposes the symmetric matrix [[m11, m12], [m12, m22]].
//
// CONVENTION, and the one thing to get right here: m11 and m22 are second
// moments ABOUT the e1 and e2 axes, and m12 is the INERTIA-TENSOR off-diagonal,
// which is the NEGATIVE of the area product of inertia:
//
//     m11 = Ixx = integral of y^2 dA
//     m22 = Iyy = integral of x^2 dA
//     m12 =      -integral of x*y dA
//
// That is what makes d . M . d the second moment about an arbitrary in-plane
// axis d, which is the property the whole decomposition rests on. Passing +Ixy
// mirrors the principal axes -- harmless for C1/C2, which are symmetric about
// the centroid, and wrong for anything that uses the returned direction.
inline principal_2d solve_principal(double m11, double m22, double m12)
{
  principal_2d out;

  const double mean   = 0.5 * (m11 + m22);
  const double half   = 0.5 * (m11 - m22);
  const double spread = std::sqrt((half * half) + (m12 * m12));

  out.i1 = mean - spread;
  out.i2 = mean + spread;

  // Closed form, so there is no iteration to converge and no eigen-solver
  // dependency for a 2x2.
  if (std::abs(m12) > 1.0e-12 * std::max(1.0, std::abs(mean)))
  {
    double vx = m12;
    double vy = out.i1 - m11;

    const double length = std::sqrt((vx * vx) + (vy * vy));
    if (length > 0.0)
    {
      vx /= length;
      vy /= length;

      out.wx = vx;
      out.wy = vy;
      return out;
    }
  }

  // Already diagonal: the smaller entry names the weak axis directly.
  if (m22 < m11)
  {
    out.wx = 0.0;
    out.wy = 1.0;
  }

  return out;
}

// Where sample k of `samples` sits along the sweep, as a fraction of the axial span.
//
// 0.08 .. 0.92, so no sample grazes an end. At the extremes the plane skims a face and the
// section degenerates, which would always win a "smallest modulus" contest while meaning
// nothing.
//
// SHARED between the two weakest-section implementations on purpose. They had 8% and 5%
// insets independently, which made them sample different planes -- so comparing their
// answers measured the inset difference rather than the methods, and on a filleted bar that
// showed up as a 25% disagreement that was not a defect in either.
inline double sweep_fraction(int k, int samples)
{
  return samples > 1 ? 0.08 + (0.84 * static_cast<double>(k) / static_cast<double>(samples - 1))
                     : 0.5;
}

} // namespace occt_shim

#endif // OCCT_SHIM_SECTION_UTIL_HPP
