// shim_bores.cpp -- the cylindrical-face walk behind feature extraction.
//
// DESIGN SPLIT, deliberate: this file finds and characterises bores. It does NOT
// fit patterns.
//
// The native part is the per-face walk, because the cost constraint is real: on an
// imported assembly the faces that are neither cylindrical nor screw-sized must
// cost one read each, or an inspect runs past 240 s. So the radius filter happens
// here, before anything expensive.
//
// Pattern fitting -- grouping, axial clustering, circle fit and the six rejection
// rules -- runs in C# instead. It operates on a few dozen deduplicated bores
// rather than thousands of faces, so it costs nothing there, and every one of
// those rules is a tunable heuristic with a named tolerance derived from a specific
// wrong answer on real geometry. Keeping them managed means they can be corrected
// and tested without a native rebuild.

#include "shim_common.hpp"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <BRepGProp_Face.hxx>
#include <BRepTools.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <GeomAbs_CurveType.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <TopExp.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <gp.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>

namespace
{

constexpr double kTwoPi = 6.283185307179586;

} // namespace

extern "C"
{

  occt_status occt_bores(const occt_shape_t* shape,
                         double              min_diameter,
                         double              max_diameter,
                         int32_t             face_budget,
                         occt_bore*          out_bores,
                         int32_t             capacity,
                         int32_t*            out_written,
                         int32_t*            out_faces_scanned)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_written);
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE(capacity >= 0, OCCT_ERR_INVALID_ARG, "capacity is negative");
    OCCT_REQUIRE(capacity == 0 || out_bores != nullptr, OCCT_ERR_INVALID_ARG,
                 "output array is null");
    OCCT_REQUIRE(min_diameter >= 0.0 && max_diameter > min_diameter, OCCT_ERR_INVALID_ARG,
                 "diameter range is inverted or negative");

    // The part's overall extent, needed for the through-bore test.
    Bnd_Box box;
    BRepBndLib::Add(shape->shape, box);
    box.SetGap(0.0);
    OCCT_REQUIRE(!box.IsVoid(), OCCT_ERR_NOT_DONE, "shape has no bounding box");

    double xmin = 0.0, ymin = 0.0, zmin = 0.0, xmax = 0.0, ymax = 0.0, zmax = 0.0;
    box.Get(xmin, ymin, zmin, xmax, ymax, zmax);

    ShapeIndexedMap faces;
    TopExp::MapShapes(shape->shape, TopAbs_FACE, faces);

    const int32_t total_faces = static_cast<int32_t>(faces.Extent());
    const int32_t budget =
      face_budget > 0 && face_budget < total_faces ? face_budget : total_faces;

    if (out_faces_scanned != nullptr)
    {
      *out_faces_scanned = budget;
    }

    int32_t found = 0;

    for (int32_t i = 1; i <= budget; ++i)
    {
      const TopoDS_Face face = TopoDS::Face(faces(i));

      // Cheapest possible rejection first: surface kind, then radius. Neither
      // touches integration, which is what keeps a big assembly affordable.
      const BRepAdaptor_Surface surface(face, true);
      if (surface.GetType() != GeomAbs_Cylinder)
      {
        continue;
      }

      const gp_Cylinder cylinder = surface.Cylinder();
      const double      radius   = cylinder.Radius();
      const double      diameter = 2.0 * radius;

      if (diameter < min_diameter || diameter > max_diameter)
      {
        continue;
      }

      // Past the filters, so the expensive reads are now worth paying for.
      double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
      BRepTools::UVBounds(face, umin, umax, vmin, vmax);

      const double du = std::abs(umax - umin);
      const double dv = std::abs(vmax - vmin);

      // height = du*dv/(2*pi), which equals area/(2*pi*r) exactly, with no area
      // integration at all. For a cylinder, area = r*du*dv.
      const double height = du * dv / kTwoPi;

      const gp_Dir axis   = cylinder.Axis().Direction();
      const gp_Pnt origin = cylinder.Axis().Location();

      // A point ON THE WALL at the UV midpoint, plus the outward normal there.
      //
      // This must be a surface point, NOT the face's centre of mass. For a full
      // 360-degree cylindrical face the area centroid lies exactly ON the axis by
      // symmetry, so the radial vector below would be zero-length and every bore
      // would fall through to "boss". Using the centroid here is a silent
      // misclassification, not an error.
      BRepGProp_Face gprop_face(face);
      gp_Pnt         wall_point;
      gp_Vec         wall_normal;
      gprop_face.Normal(0.5 * (umin + umax), 0.5 * (vmin + vmax), wall_point, wall_normal);

      // Split (wall_point - origin) into its axial and radial parts.
      const gp_Vec to_wall(origin, wall_point);
      const double axial      = to_wall.Dot(gp_Vec(axis));
      const gp_Vec radial_vec = to_wall - (gp_Vec(axis) * axial);

      int32_t is_hole = 0;
      if (radial_vec.Magnitude() > gp::Resolution() && wall_normal.Magnitude() > gp::Resolution())
      {
        const gp_Dir radial(radial_vec);
        const gp_Dir normal(wall_normal);
        // The outward normal points away from material. On a hole that is toward
        // the axis, i.e. against the radial direction; on a boss it is with it.
        is_hole = normal.Dot(radial) < 0.0 ? 1 : 0;
      }

      // Project onto the axis. The wall point sits one radius out, so without this
      // every bore reads displaced by its own radius and nothing pairs up.
      const gp_Pnt on_axis(origin.X() + (axis.X() * axial),
                           origin.Y() + (axis.Y() * axial),
                           origin.Z() + (axis.Z() * axial));

      // Through-bore test: does the bore span the part along its own axis?
      const double extent_along_axis = (std::abs(axis.X()) * (xmax - xmin))
                                       + (std::abs(axis.Y()) * (ymax - ymin))
                                       + (std::abs(axis.Z()) * (zmax - zmin));

      const int32_t through = height >= (extent_along_axis - 0.51) ? 1 : 0;

      if (found < capacity)
      {
        occt_bore& bore = out_bores[found];
        bore.face_index = i;
        bore.radius     = radius;
        bore.height     = height;
        bore.axis       = occt_pnt{axis.X(), axis.Y(), axis.Z()};
        bore.on_axis    = ::occt_shim::from_pnt(on_axis);
        bore.is_hole    = is_hole;
        bore.through    = through;
      }

      ++found;
    }

    *out_written = found;
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  // Edge labelling for the face-map sidecar. Lengths come from LinearProperties,
  // which is exact off the curve rather than off a tessellation.
  occt_status occt_edge_map(const occt_shape_t* shape,
                            occt_edge_info*     out_edges,
                            int32_t             capacity,
                            int32_t*            out_written)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_written);
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE(capacity >= 0, OCCT_ERR_INVALID_ARG, "capacity is negative");
    OCCT_REQUIRE(capacity == 0 || out_edges != nullptr, OCCT_ERR_INVALID_ARG,
                 "output array is null");

    // An indexed map, not an explorer walk: a closed surface's seam edge belongs to
    // two wires and would otherwise be reported -- and its length counted -- twice.
    ShapeIndexedMap edges;
    TopExp::MapShapes(shape->shape, TopAbs_EDGE, edges);

    const int32_t total = static_cast<int32_t>(edges.Extent());
    const int32_t emit  = total < capacity ? total : capacity;

    for (int32_t i = 0; i < emit; ++i)
    {
      const TopoDS_Edge edge = TopoDS::Edge(edges(i + 1));
      occt_edge_info&   info = out_edges[i];

      info.index = i + 1;

      const BRepAdaptor_Curve curve(edge);
      info.curve_type = static_cast<int32_t>(curve.GetType());

      GProp_GProps props;
      BRepGProp::LinearProperties(edge, props, /*SkipShared*/ true);
      info.length = props.Mass();
    }

    *out_written = total;
    return OCCT_OK;
    OCCT_GUARD_END()
  }

} // extern "C"
