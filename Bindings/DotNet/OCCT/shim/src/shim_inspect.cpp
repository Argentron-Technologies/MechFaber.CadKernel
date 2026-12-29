// shim_inspect.cpp -- bulk per-face classification (the "face map").
//
// This IS a composite, deliberately. Classifying N faces one P/Invoke at a time
// would mean eight crossings per face; a 2,000-face import would pay 16,000
// transitions to produce a couple of hundred kilobytes. So the loop runs native
// and returns one flat array. That is the only justification for logic down here
// -- where a call is cheap and singular it stays a thin export in shim_measure.cpp.
//
// Face indices are 1-based and come from the same ShapeIndexedMap ordering as
// occt_shape_sub_shapes and occt_mesh_face_ranges, so an index from any of them
// refers to the same face. Do not change the map type without changing all three.

#include "shim_common.hpp"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <BRepGProp_Face.hxx>
#include <BRepTools.hxx>
#include <GProp_GProps.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <TopExp.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp.hxx>
#include <gp_Ax1.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Sphere.hxx>
#include <gp_Torus.hxx>
#include <gp_Vec.hxx>

#include <vector>

namespace
{

// Fills the analytic-geometry fields for whichever surface kind this is. Leaves
// them zeroed for free-form surfaces, where "radius" and "axis" are meaningless
// rather than merely unknown.
void describe_surface(const BRepAdaptor_Surface& surface, occt_face_info& info)
{
  info.radius         = 0.0;
  info.radius_minor   = 0.0;
  info.axis_location  = occt_pnt{0.0, 0.0, 0.0};
  info.axis_direction = occt_pnt{0.0, 0.0, 0.0};

  switch (surface.GetType())
  {
    case GeomAbs_Plane:
    {
      const gp_Pln plane = surface.Plane();
      info.axis_location = ::occt_shim::from_pnt(plane.Location());
      const gp_Dir dir   = plane.Axis().Direction();
      info.axis_direction = occt_pnt{dir.X(), dir.Y(), dir.Z()};
      break;
    }
    case GeomAbs_Cylinder:
    {
      const gp_Cylinder cylinder = surface.Cylinder();
      info.radius         = cylinder.Radius();
      info.axis_location  = ::occt_shim::from_pnt(cylinder.Axis().Location());
      const gp_Dir dir    = cylinder.Axis().Direction();
      info.axis_direction = occt_pnt{dir.X(), dir.Y(), dir.Z()};
      break;
    }
    case GeomAbs_Cone:
    {
      const gp_Cone cone = surface.Cone();
      info.radius         = cone.RefRadius();
      info.radius_minor   = cone.SemiAngle();
      info.axis_location  = ::occt_shim::from_pnt(cone.Axis().Location());
      const gp_Dir dir    = cone.Axis().Direction();
      info.axis_direction = occt_pnt{dir.X(), dir.Y(), dir.Z()};
      break;
    }
    case GeomAbs_Sphere:
    {
      const gp_Sphere sphere = surface.Sphere();
      info.radius        = sphere.Radius();
      info.axis_location = ::occt_shim::from_pnt(sphere.Location());
      break;
    }
    case GeomAbs_Torus:
    {
      const gp_Torus torus = surface.Torus();
      info.radius         = torus.MajorRadius();
      info.radius_minor   = torus.MinorRadius();
      info.axis_location  = ::occt_shim::from_pnt(torus.Axis().Location());
      const gp_Dir dir    = torus.Axis().Direction();
      info.axis_direction = occt_pnt{dir.X(), dir.Y(), dir.Z()};
      break;
    }
    default:
      // Bezier, B-spline, revolution, extrusion, offset, other: no analytic axis
      // or radius exists.
      break;
  }
}

} // namespace

extern "C"
{

  occt_status occt_face_count(const occt_shape_t* shape, int32_t* out_count)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_count);
    OCCT_REQUIRE_SHAPE(shape);

    ShapeIndexedMap map;
    TopExp::MapShapes(shape->shape, TopAbs_FACE, map);
    *out_count = static_cast<int32_t>(map.Extent());
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_face_map(const occt_shape_t* shape,
                            occt_face_info*     out_faces,
                            int32_t             capacity,
                            int32_t*            out_written)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_written);
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE(capacity >= 0, OCCT_ERR_INVALID_ARG, "capacity is negative");
    OCCT_REQUIRE(capacity == 0 || out_faces != nullptr, OCCT_ERR_INVALID_ARG,
                 "output array is null");

    ShapeIndexedMap map;
    TopExp::MapShapes(shape->shape, TopAbs_FACE, map);

    const int32_t total = static_cast<int32_t>(map.Extent());
    const int32_t emit  = total < capacity ? total : capacity;

    for (int32_t i = 0; i < emit; ++i)
    {
      const TopoDS_Face face = TopoDS::Face(map(i + 1));
      occt_face_info&   info = out_faces[i];

      info.index = i + 1;

      const BRepAdaptor_Surface surface(face, true);
      info.surface_type = static_cast<int32_t>(surface.GetType());

      BRepTools::UVBounds(face, info.umin, info.umax, info.vmin, info.vmax);

      GProp_GProps props;
      BRepGProp::SurfaceProperties(face, props);
      info.area     = props.Mass();
      info.centroid = ::occt_shim::from_pnt(props.CentreOfMass());

      // BRepGProp_Face::Normal already accounts for face orientation, so a
      // REVERSED face reports its outward normal rather than the raw surface
      // normal. Evaluating at the UV midpoint is a representative sample, not a
      // claim about the whole face.
      BRepGProp_Face gprop_face(face);
      gp_Pnt         point;
      gp_Vec         normal;
      gprop_face.Normal(0.5 * (info.umin + info.umax), 0.5 * (info.vmin + info.vmax), point,
                        normal);

      if (normal.Magnitude() > gp::Resolution())
      {
        const gp_Dir unit(normal);
        info.normal = occt_pnt{unit.X(), unit.Y(), unit.Z()};
      }
      else
      {
        info.normal = occt_pnt{0.0, 0.0, 0.0};
      }

      describe_surface(surface, info);
    }

    *out_written = total;
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_face_edge_map(const occt_shape_t*   shape,
                                 occt_edge_info*       out_edges,
                                 int32_t               edge_capacity,
                                 int32_t*              out_edges_total,
                                 occt_face_edge_range* out_ranges,
                                 int32_t               range_capacity,
                                 int32_t*              out_ranges_total)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE_OUT(out_edges_total);
    OCCT_REQUIRE_OUT(out_ranges_total);
    OCCT_REQUIRE(edge_capacity >= 0 && range_capacity >= 0, OCCT_ERR_INVALID_ARG,
                 "capacity is negative");
    OCCT_REQUIRE(edge_capacity == 0 || out_edges != nullptr, OCCT_ERR_INVALID_ARG,
                 "edge array is null");
    OCCT_REQUIRE(range_capacity == 0 || out_ranges != nullptr, OCCT_ERR_INVALID_ARG,
                 "range array is null");

    // The SAME two indexed maps the singular calls use, so `index` on an emitted edge
    // is the global occt_edge_map index and `face_index` is the occt_face_info index.
    // Building either from a TopExp_Explorer walk instead would produce indices that
    // usually line up and occasionally do not.
    ShapeIndexedMap faces;
    TopExp::MapShapes(shape->shape, TopAbs_FACE, faces);

    ShapeIndexedMap edges;
    TopExp::MapShapes(shape->shape, TopAbs_EDGE, edges);

    // Per-edge results cached by GLOBAL index, computed once on first use.
    //
    // This is the whole reason the bulk call is worth having, and it is not the reason it
    // was written. The original justification was collapsing "two crossings per face" into
    // one -- but a source-generated LibraryImport crossing costs nanoseconds, and measured
    // against a per-face loop the bulk call was 0.55x, i.e. TWICE AS SLOW, flat across
    // 7 to 72 faces. It was doing the same per-edge work plus building a global map.
    //
    // The real saving is that a shared edge is walked once per owning face, so a cube's
    // 12 edges produce 24 face-edge entries. Computing BRepGProp::LinearProperties per
    // ENTRY does that arc-length integration twice for every edge in a closed solid;
    // computing it per EDGE halves it.
    const int32_t edge_total = static_cast<int32_t>(edges.Extent());

    std::vector<double>  cached_length(static_cast<size_t>(edge_total) + 1, 0.0);
    std::vector<int32_t> cached_type(static_cast<size_t>(edge_total) + 1, 0);
    std::vector<char>    have(static_cast<size_t>(edge_total) + 1, 0);

    int32_t emitted = 0; // running total, whether or not it fits
    int32_t ranges  = 0;

    for (int fi = 1; fi <= faces.Extent(); ++fi)
    {
      const TopoDS_Face face = TopoDS::Face(faces(fi));

      // Per-face dedup. A seam bounds its face twice in parameter space, so an
      // explorer walk yields it twice; counting it twice inflates the perimeter by the
      // seam length.
      ShapeIndexedMap face_edges;
      TopExp::MapShapes(face, TopAbs_EDGE, face_edges);

      const int32_t start     = emitted;
      double        perimeter = 0.0;

      for (int ei = 1; ei <= face_edges.Extent(); ++ei)
      {
        const TopoDS_Edge edge = TopoDS::Edge(face_edges(ei));

        // The GLOBAL index, not the position within this face. That is what lets a caller
        // join two faces' lists and discover they share an edge -- and it is the cache key.
        const int32_t global = static_cast<int32_t>(edges.FindIndex(edge));

        if (global >= 1 && global <= edge_total && have[static_cast<size_t>(global)] == 0)
        {
          const BRepAdaptor_Curve curve(edge);

          GProp_GProps props;
          BRepGProp::LinearProperties(edge, props, /*SkipShared*/ true);

          cached_length[static_cast<size_t>(global)] = props.Mass();
          cached_type[static_cast<size_t>(global)]   = static_cast<int32_t>(curve.GetType());
          have[static_cast<size_t>(global)]          = 1;
        }

        const double length = global >= 1 && global <= edge_total
                                ? cached_length[static_cast<size_t>(global)]
                                : 0.0;

        perimeter += length;

        if (emitted < edge_capacity)
        {
          occt_edge_info& info = out_edges[emitted];

          info.index      = global;
          info.curve_type = global >= 1 && global <= edge_total
                              ? cached_type[static_cast<size_t>(global)]
                              : 0;
          info.length     = length;
        }

        ++emitted;
      }

      if (ranges < range_capacity)
      {
        occt_face_edge_range& range = out_ranges[ranges];
        range.face_index            = fi;
        range.edge_start            = start;
        range.edge_count            = emitted - start;
        range.perimeter             = perimeter;
      }

      ++ranges;
    }

    *out_edges_total  = emitted;
    *out_ranges_total = ranges;

    return OCCT_OK;
    OCCT_GUARD_END()
  }

} // extern "C"
