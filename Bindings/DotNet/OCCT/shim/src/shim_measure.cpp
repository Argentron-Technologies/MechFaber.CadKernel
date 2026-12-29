// shim_measure.cpp -- metrology: optimal bounds, linear properties, minimum
// distance, validity, topology defects and planar sectioning.
//
// These are the kernel calls a measurement pipeline actually makes. Each is a
// thin export rather than a composite: they are single calls, so there is no
// P/Invoke chattiness to amortise, and keeping them thin leaves the pipeline logic
// that combines them in C# where it is cheap to change.

#include "shim_common.hpp"

#include <BRepAlgoAPI_Section.hxx>
#include <BRepBndLib.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <NCollection_List.hxx>
#include <TopExp.hxx>
#include <gp.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Vec.hxx>

extern "C"
{

  // Tighter than occt_shape_bbox: AddOptimal re-evaluates curved geometry rather
  // than accepting the tessellation hull.
  occt_status occt_shape_bbox_optimal(const occt_shape_t* shape,
                                      int32_t             use_triangulation,
                                      occt_bbox*          out_bbox)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_bbox);
    OCCT_REQUIRE_SHAPE(shape);

    Bnd_Box box;
    // useShapeTolerance = false: including it re-inflates the box by each face's
    // tolerance, defeating the point of asking for the optimal one. On a vendor
    // STEP that tolerance is whatever their exporter felt like and is not part of
    // the part.
    BRepBndLib::AddOptimal(shape->shape, box, use_triangulation != 0, false);

    // AddOptimal + SetGap(0) are BOTH required for a reported envelope. Plain Add
    // bounds a NURBS face by its control-point hull, which on real imported
    // geometry read a 422.0 mm chassis at 427.1 mm. Boxes and cylinders are
    // unaffected, so a synthetic test will not catch it.
    box.SetGap(0.0);
    OCCT_REQUIRE(!box.IsVoid(), OCCT_ERR_NOT_DONE, "shape has no computable bounding box");

    box.Get(out_bbox->xmin, out_bbox->ymin, out_bbox->zmin,
            out_bbox->xmax, out_bbox->ymax, out_bbox->zmax);
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  // Total edge length and the wireframe centroid. `Mass()` on a GProp_GProps
  // filled by LinearProperties is a LENGTH, not a mass -- OCCT reuses one
  // accumulator for all three property flavours, which is the single easiest
  // thing to mis-wire in this whole API.
  occt_status occt_shape_linear_props(const occt_shape_t* shape, occt_mass_props* out_props)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_props);
    OCCT_REQUIRE_SHAPE(shape);

    GProp_GProps props;

    // SkipShared = TRUE. The default is false, which walks edges per-face and so
    // counts every shared edge once for each face that owns it -- a cube's 12
    // edges read as 240 rather than 120, and a cylinder's seam is double-counted.
    // A wrong number rather than an error.
    BRepGProp::LinearProperties(shape->shape, props, /*SkipShared*/ true);

    out_props->volume   = 0.0;          // not meaningful for a wireframe
    out_props->area     = props.Mass(); // total edge length
    out_props->centroid = ::occt_shim::from_pnt(props.CentreOfMass());
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_shape_surface_area(const occt_shape_t* shape, double* out_area)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_area);
    OCCT_REQUIRE_SHAPE(shape);

    // BRepGProp::SurfaceProperties builds a BRepGProp_Domain internally, so the
    // integration is wire-bounded: a face with a hole reads correctly. (The
    // whole-UV-rectangle failure applies to constructing BRepGProp_Sinert by hand
    // without the Domain argument, not to this call.)
    GProp_GProps props;
    BRepGProp::SurfaceProperties(shape->shape, props);
    *out_area = props.Mass();
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_distance(const occt_shape_t* a,
                            const occt_shape_t* b,
                            double*             out_distance,
                            occt_pnt*           out_point_on_a,
                            occt_pnt*           out_point_on_b)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_distance);
    OCCT_REQUIRE_SHAPE(a);
    OCCT_REQUIRE_SHAPE(b);

    BRepExtrema_DistShapeShape solver;
    solver.LoadS1(a->shape);
    solver.LoadS2(b->shape);

    OCCT_REQUIRE(solver.Perform(), OCCT_ERR_NOT_DONE, "distance computation failed");
    OCCT_REQUIRE(solver.IsDone(), OCCT_ERR_NOT_DONE, "distance computation did not converge");
    OCCT_REQUIRE(solver.NbSolution() > 0, OCCT_ERR_NOT_DONE, "no distance solution found");

    *out_distance = solver.Value();

    // Solution 1 is as good as any: all reported solutions are at the minimum.
    if (out_point_on_a != nullptr)
    {
      *out_point_on_a = ::occt_shim::from_pnt(solver.PointOnShape1(1));
    }
    if (out_point_on_b != nullptr)
    {
      *out_point_on_b = ::occt_shim::from_pnt(solver.PointOnShape2(1));
    }

    return OCCT_OK;
    OCCT_GUARD_END()
  }

  // Cheap gate before any boolean: OCCT's boolean operations on an invalid shape
  // fail in ways much harder to diagnose than "your input was broken".
  occt_status occt_shape_is_valid(const occt_shape_t* shape, int32_t* out_is_valid)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_is_valid);
    OCCT_REQUIRE_SHAPE(shape);

    const BRepCheck_Analyzer analyzer(shape->shape);
    *out_is_valid = analyzer.IsValid() ? 1 : 0;
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  // Locates topology defects rather than just reporting that some exist.
  //
  // An edge owned by exactly two faces is a normal interior seam. One face is an
  // open boundary; three or more is non-manifold. Both render perfectly, mesh
  // wrongly and cannot be printed, and BRepCheck_Analyzer's single boolean gives
  // no clue which edge is at fault.
  //
  // Edge indices come from the same indexed map as occt_edge_map, so a defect can
  // be joined back to its curve type and length.
  occt_status occt_topology_defects(const occt_shape_t* shape,
                                    occt_topo_defect*   out_defects,
                                    int32_t             capacity,
                                    int32_t*            out_written,
                                    int32_t*            out_open,
                                    int32_t*            out_nonmanifold)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_written);
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE(capacity >= 0, OCCT_ERR_INVALID_ARG, "capacity is negative");
    OCCT_REQUIRE(capacity == 0 || out_defects != nullptr, OCCT_ERR_INVALID_ARG,
                 "output array is null");

    ShapeIndexedMap edges;
    TopExp::MapShapes(shape->shape, TopAbs_EDGE, edges);

    NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>,
                               TopTools_ShapeMapHasher>
      ancestors;
    TopExp::MapShapesAndAncestors(shape->shape, TopAbs_EDGE, TopAbs_FACE, ancestors);

    int32_t found             = 0;
    int32_t open_count        = 0;
    int32_t nonmanifold_count = 0;

    for (int i = 1; i <= ancestors.Extent(); ++i)
    {
      const int owners = ancestors.FindFromIndex(i).Extent();
      if (owners == 2)
      {
        continue; // an ordinary interior edge
      }

      if (owners == 1)
      {
        ++open_count;
      }
      else
      {
        ++nonmanifold_count;
      }

      if (found < capacity)
      {
        const TopoDS_Shape& edge_shape = ancestors.FindKey(i);

        occt_topo_defect& defect = out_defects[found];
        defect.edge_index        = static_cast<int32_t>(edges.FindIndex(edge_shape));
        defect.face_count        = static_cast<int32_t>(owners);

        // The centre of mass of a curve is its midpoint by arc length, which is
        // what a coordinate report wants.
        GProp_GProps props;
        BRepGProp::LinearProperties(edge_shape, props, /*SkipShared*/ true);
        defect.at = ::occt_shim::from_pnt(props.CentreOfMass());
      }

      ++found;
    }

    *out_written = found;
    if (out_open != nullptr)
    {
      *out_open = open_count;
    }
    if (out_nonmanifold != nullptr)
    {
      *out_nonmanifold = nonmanifold_count;
    }
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_section_plane(const occt_shape_t* shape,
                                 occt_pnt            origin,
                                 occt_pnt            normal,
                                 occt_shape_t**      out_shape)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_shape);
    OCCT_REQUIRE_SHAPE(shape);

    const gp_Vec axis(normal.x, normal.y, normal.z);
    OCCT_REQUIRE(axis.Magnitude() > gp::Resolution(), OCCT_ERR_INVALID_ARG,
                 "section plane normal is a zero vector");

    const gp_Pln plane(::occt_shim::to_pnt(origin), gp_Dir(axis));

    BRepAlgoAPI_Section section(shape->shape, plane, false);
    section.ComputePCurveOn1(true);
    section.Approximation(true);
    section.Build();

    OCCT_REQUIRE(section.IsDone(), OCCT_ERR_NOT_DONE, "sectioning failed");
    return ::occt_shim::emit_shape(section.Shape(), out_shape);
    OCCT_GUARD_END()
  }

} // extern "C"
