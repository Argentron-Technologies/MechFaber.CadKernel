// shim_prim.cpp -- primitive solids, boolean operations, filleting, slabs.

#include "shim_common.hpp"

#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRep_Builder.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <gp.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

extern "C"
{

  occt_status occt_make_box(occt_pnt corner, double dx, double dy, double dz,
                            occt_shape_t** out_shape)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_shape);
    OCCT_REQUIRE(dx > 0.0 && dy > 0.0 && dz > 0.0, OCCT_ERR_INVALID_ARG,
                 "box dimensions must all be positive");

    BRepPrimAPI_MakeBox maker(::occt_shim::to_pnt(corner), dx, dy, dz);
    maker.Build();
    OCCT_REQUIRE(maker.IsDone(), OCCT_ERR_NOT_DONE, "box construction failed");
    return ::occt_shim::emit_shape(maker.Shape(), out_shape);
    OCCT_GUARD_END()
  }

  occt_status occt_make_cylinder(double radius, double height, occt_shape_t** out_shape)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_shape);
    OCCT_REQUIRE(radius > 0.0 && height > 0.0, OCCT_ERR_INVALID_ARG,
                 "cylinder radius and height must be positive");

    BRepPrimAPI_MakeCylinder maker(radius, height);
    maker.Build();
    OCCT_REQUIRE(maker.IsDone(), OCCT_ERR_NOT_DONE, "cylinder construction failed");
    return ::occt_shim::emit_shape(maker.Shape(), out_shape);
    OCCT_GUARD_END()
  }

  occt_status occt_make_sphere(double radius, occt_shape_t** out_shape)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_shape);
    OCCT_REQUIRE(radius > 0.0, OCCT_ERR_INVALID_ARG, "sphere radius must be positive");

    BRepPrimAPI_MakeSphere maker(radius);
    maker.Build();
    OCCT_REQUIRE(maker.IsDone(), OCCT_ERR_NOT_DONE, "sphere construction failed");
    return ::occt_shim::emit_shape(maker.Shape(), out_shape);
    OCCT_GUARD_END()
  }

  occt_status occt_make_cone(double radius1, double radius2, double height,
                             occt_shape_t** out_shape)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_shape);
    // A cone may legitimately have one radius of zero (a point apex), but not
    // both, and not a negative one.
    OCCT_REQUIRE(radius1 >= 0.0 && radius2 >= 0.0, OCCT_ERR_INVALID_ARG,
                 "cone radii must be non-negative");
    OCCT_REQUIRE(radius1 > 0.0 || radius2 > 0.0, OCCT_ERR_INVALID_ARG,
                 "at least one cone radius must be positive");
    OCCT_REQUIRE(height > 0.0, OCCT_ERR_INVALID_ARG, "cone height must be positive");

    BRepPrimAPI_MakeCone maker(radius1, radius2, height);
    maker.Build();
    OCCT_REQUIRE(maker.IsDone(), OCCT_ERR_NOT_DONE, "cone construction failed");
    return ::occt_shim::emit_shape(maker.Shape(), out_shape);
    OCCT_GUARD_END()
  }

  occt_status occt_make_torus(double major_radius, double minor_radius,
                              occt_shape_t** out_shape)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_shape);
    OCCT_REQUIRE(major_radius > 0.0 && minor_radius > 0.0, OCCT_ERR_INVALID_ARG,
                 "torus radii must be positive");

    BRepPrimAPI_MakeTorus maker(major_radius, minor_radius);
    maker.Build();
    OCCT_REQUIRE(maker.IsDone(), OCCT_ERR_NOT_DONE, "torus construction failed");
    return ::occt_shim::emit_shape(maker.Shape(), out_shape);
    OCCT_GUARD_END()
  }

  occt_status occt_boolean(int32_t             op,
                           const occt_shape_t* a,
                           const occt_shape_t* b,
                           occt_shape_t**      out_shape)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_shape);
    OCCT_REQUIRE_SHAPE(a);
    OCCT_REQUIRE_SHAPE(b);

    // Each branch owns its algorithm object; BRepAlgoAPI_BooleanOperation is not
    // copyable, so the work finishes inside the branch rather than hoisting a
    // base-class pointer out of it.
    switch (static_cast<occt_bool_op>(op))
    {
      case OCCT_BOOL_FUSE:
      {
        BRepAlgoAPI_Fuse algo(a->shape, b->shape);
        algo.Build();
        OCCT_REQUIRE(algo.IsDone(), OCCT_ERR_NOT_DONE, "fuse failed");
        return ::occt_shim::emit_shape(algo.Shape(), out_shape);
      }
      case OCCT_BOOL_CUT:
      {
        BRepAlgoAPI_Cut algo(a->shape, b->shape);
        algo.Build();
        OCCT_REQUIRE(algo.IsDone(), OCCT_ERR_NOT_DONE, "cut failed");
        return ::occt_shim::emit_shape(algo.Shape(), out_shape);
      }
      case OCCT_BOOL_COMMON:
      {
        BRepAlgoAPI_Common algo(a->shape, b->shape);
        algo.Build();
        OCCT_REQUIRE(algo.IsDone(), OCCT_ERR_NOT_DONE, "common failed");
        return ::occt_shim::emit_shape(algo.Shape(), out_shape);
      }
      case OCCT_BOOL_SECTION:
      {
        BRepAlgoAPI_Section algo(a->shape, b->shape, false);
        algo.ComputePCurveOn1(true);
        algo.Approximation(true);
        algo.Build();
        OCCT_REQUIRE(algo.IsDone(), OCCT_ERR_NOT_DONE, "section failed");
        return ::occt_shim::emit_shape(algo.Shape(), out_shape);
      }
      default:
        return ::occt_shim::fail(OCCT_ERR_INVALID_ARG, "unknown boolean operation");
    }
    OCCT_GUARD_END()
  }

  occt_status occt_fillet_all(const occt_shape_t* shape, double radius, occt_shape_t** out_shape)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_shape);
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE(radius > 0.0, OCCT_ERR_INVALID_ARG, "fillet radius must be positive");

    BRepFilletAPI_MakeFillet maker(shape->shape);

    int edge_count = 0;
    for (TopExp_Explorer it(shape->shape, TopAbs_EDGE); it.More(); it.Next())
    {
      maker.Add(radius, TopoDS::Edge(it.Current()));
      ++edge_count;
    }
    OCCT_REQUIRE(edge_count > 0, OCCT_ERR_NOT_DONE, "shape has no edges to fillet");

    maker.Build();
    OCCT_REQUIRE(maker.IsDone(), OCCT_ERR_NOT_DONE,
                 "fillet failed -- radius is probably too large for this geometry");
    return ::occt_shim::emit_shape(maker.Shape(), out_shape);
    OCCT_GUARD_END()
  }

  // Rewrites every surface and curve as a B-spline, preserving the geometry.
  //
  // The last step in being able to test a volume integrator honestly. A revolution gives
  // free-form faces but they are still swept circles; a STEP import gives genuine knotted
  // NURBS with whatever parameterisation the exporting CAD chose. NurbsConvert produces the
  // EXACT rational B-spline equivalent of an analytic surface -- a cylinder becomes a
  // rational B-spline that is the same surface, not an approximation of it -- so the volume
  // is unchanged and still known in closed form, while the integrator loses every analytic
  // shortcut it had.
  //
  // Genuinely useful too: some downstream consumers reject analytic surfaces and want
  // everything as NURBS.
  occt_status occt_make_nurbs(const occt_shape_t* shape, occt_shape_t** out_shape)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_shape);
    OCCT_REQUIRE_SHAPE(shape);

    BRepBuilderAPI_NurbsConvert converter(shape->shape, /*Copy*/ false);
    converter.Build();

    OCCT_REQUIRE(converter.IsDone(), OCCT_ERR_NOT_DONE, "NURBS conversion failed");

    TopoDS_Shape result = converter.Shape();
    OCCT_REQUIRE(!result.IsNull(), OCCT_ERR_NOT_DONE, "NURBS conversion produced nothing");

    return ::occt_shim::emit_shape(result, out_shape);
    OCCT_GUARD_END()
  }

  // Sweeps a profile about an axis.
  //
  // Added for a specific test that could not otherwise be written. Validating a volume
  // integration needs a shape with FREE-FORM faces whose volume is nonetheless known in
  // closed form, and every primitive here produces analytic surfaces -- planes, cylinders,
  // cones, spheres, tori -- which are exactly the surfaces that integrate exactly and so
  // prove nothing about the rest.
  //
  // A revolution supplies both halves. BRepPrimAPI_MakeRevol builds a
  // Geom_SurfaceOfRevolution and does not recognise analytic special cases, so revolving a
  // circular disc gives a torus whose faces are NOT of torus type -- while Pappus gives its
  // volume exactly as 2*pi*d*A, d being the distance from the axis to the profile's centroid.
  // Same number, different representation, which is a controlled comparison.
  //
  // Generally useful besides: a revolve is how a turned part is actually modelled.
  occt_status occt_make_revolution(const occt_shape_t* profile,
                                   occt_pnt            axis_origin,
                                   occt_pnt            axis_direction,
                                   double              radians,
                                   occt_shape_t**      out_shape)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_shape);
    OCCT_REQUIRE_SHAPE(profile);

    const gp_Vec direction(axis_direction.x, axis_direction.y, axis_direction.z);
    OCCT_REQUIRE(direction.Magnitude() > gp::Resolution(), OCCT_ERR_INVALID_ARG,
                 "revolution axis is a zero vector");

    const gp_Ax1 axis(::occt_shim::to_pnt(axis_origin), gp_Dir(direction));

    // A profile that CROSSES the axis sweeps through itself and the result is not a solid.
    // OCCT reports that as a failure rather than producing nonsense, but the message is
    // about the sweep algorithm, so say what the caller actually did wrong.
    BRepPrimAPI_MakeRevol revol(profile->shape, axis, radians, /*Copy*/ false);
    revol.Build();

    OCCT_REQUIRE(revol.IsDone(), OCCT_ERR_NOT_DONE,
                 "revolution failed; does the profile cross the axis?");

    return ::occt_shim::emit_shape(revol.Shape(), out_shape);
    OCCT_GUARD_END()
  }

  // Groups shapes into a compound WITHOUT any boolean.
  //
  // Not a convenience. A fuse of overlapping solids merges them into one, so there is no
  // way to construct a compound whose solids overlap -- and that is exactly the shape an
  // imported multi-body STEP part can have. Without this, the class of geometry where a
  // per-solid section clip double-counts shared material cannot be tested at all.
  occt_status occt_make_compound(const occt_shape_t* const* shapes,
                                 int32_t                    count,
                                 occt_shape_t**             out_shape)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_shape);
    OCCT_REQUIRE(count > 0, OCCT_ERR_INVALID_ARG, "need at least one shape");
    OCCT_REQUIRE(shapes != nullptr, OCCT_ERR_INVALID_ARG, "shape array is null");

    TopoDS_Compound compound;
    BRep_Builder    builder;
    builder.MakeCompound(compound);

    for (int32_t i = 0; i < count; ++i)
    {
      OCCT_REQUIRE(::occt_shim::valid(shapes[i]), OCCT_ERR_INVALID_ARG,
                   "a shape handle in the array is null");
      OCCT_REQUIRE(!shapes[i]->shape.IsNull(), OCCT_ERR_NULL_SHAPE,
                   "a shape in the array is null");

      builder.Add(compound, shapes[i]->shape);
    }

    return ::occt_shim::emit_shape(compound, out_shape);
    OCCT_GUARD_END()
  }

  // Oriented slab, used by the section stage and the known-answer self-tests.
  //
  // The frame is built explicitly and the corner pre-offset, rather than
  // transforming a centred box. Inverting the sense of a transformation is the
  // easy mistake here and it fails silently by cutting the wrong plane.
  occt_status occt_make_slab(occt_pnt       point,
                             occt_pnt       axis,
                             double         span,
                             double         thickness,
                             occt_shape_t** out_shape)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_shape);
    OCCT_REQUIRE(span > 0.0 && thickness > 0.0, OCCT_ERR_INVALID_ARG,
                 "slab span and thickness must be positive");

    const gp_Vec direction(axis.x, axis.y, axis.z);
    OCCT_REQUIRE(direction.Magnitude() > gp::Resolution(), OCCT_ERR_INVALID_ARG,
                 "slab axis is a zero vector");

    const gp_Dir z(direction);
    const gp_Pnt centre = ::occt_shim::to_pnt(point);

    const gp_Ax2 frame(centre, z);
    const gp_Dir xd = frame.XDirection();
    const gp_Dir yd = frame.YDirection();

    const double half_span      = 0.5 * span;
    const double half_thickness = 0.5 * thickness;

    const gp_Pnt corner(
      centre.X() - (half_span * xd.X()) - (half_span * yd.X()) - (half_thickness * z.X()),
      centre.Y() - (half_span * xd.Y()) - (half_span * yd.Y()) - (half_thickness * z.Y()),
      centre.Z() - (half_span * xd.Z()) - (half_span * yd.Z()) - (half_thickness * z.Z()));

    BRepPrimAPI_MakeBox maker(gp_Ax2(corner, z, xd), span, span, thickness);
    maker.Build();
    OCCT_REQUIRE(maker.IsDone(), OCCT_ERR_NOT_DONE, "slab construction failed");
    return ::occt_shim::emit_shape(maker.Shape(), out_shape);
    OCCT_GUARD_END()
  }

} // extern "C"
