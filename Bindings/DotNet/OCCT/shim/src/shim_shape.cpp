// shim_shape.cpp -- lifetime, queries and rigid transforms on TopoDS_Shape.

#include "shim_common.hpp"

#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepGProp.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <gp.hxx>
#include <gp_Ax1.hxx>
#include <gp_Dir.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

namespace
{

// Validates an inbound int32 against occt_shape_type and narrows it.
bool to_shape_enum(int32_t value, TopAbs_ShapeEnum& out)
{
  if (value < static_cast<int32_t>(TopAbs_COMPOUND) || value > static_cast<int32_t>(TopAbs_SHAPE))
  {
    return false;
  }
  out = static_cast<TopAbs_ShapeEnum>(value);
  return true;
}

} // namespace

extern "C"
{

  void occt_shape_destroy(occt_shape_t* shape)
  {
    // Null-tolerant and non-throwing, per the ABI contract: the managed
    // SafeHandle calls this from a finalizer where throwing would be fatal.
    delete shape;
  }

  occt_status occt_shape_clone(const occt_shape_t* shape, occt_shape_t** out_shape)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_shape);
    OCCT_REQUIRE(::occt_shim::valid(shape), OCCT_ERR_INVALID_ARG, "shape handle is null");
    return ::occt_shim::emit_shape(shape->shape, out_shape);
    OCCT_GUARD_END()
  }

  occt_status occt_shape_type_of(const occt_shape_t* shape, int32_t* out_type)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_type);
    OCCT_REQUIRE_SHAPE(shape);
    *out_type = static_cast<int32_t>(shape->shape.ShapeType());
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_shape_is_null(const occt_shape_t* shape, int32_t* out_is_null)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_is_null);
    OCCT_REQUIRE(::occt_shim::valid(shape), OCCT_ERR_INVALID_ARG, "shape handle is null");
    *out_is_null = shape->shape.IsNull() ? 1 : 0;
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_shape_is_same(const occt_shape_t* a, const occt_shape_t* b, int32_t* out_same)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_same);
    OCCT_REQUIRE(::occt_shim::valid(a) && ::occt_shim::valid(b), OCCT_ERR_INVALID_ARG,
                 "shape handle is null");
    *out_same = a->shape.IsSame(b->shape) ? 1 : 0;
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_shape_bbox(const occt_shape_t* shape, occt_bbox* out_bbox)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_bbox);
    OCCT_REQUIRE_SHAPE(shape);

    Bnd_Box box;
    BRepBndLib::Add(shape->shape, box);

    // Bnd_Box::Get() returns Xmin - GetGap(); a non-zero gap inflates every
    // dimension silently. Zero it before reading, on every bbox path.
    box.SetGap(0.0);
    OCCT_REQUIRE(!box.IsVoid(), OCCT_ERR_NOT_DONE, "shape has no computable bounding box");

    box.Get(out_bbox->xmin, out_bbox->ymin, out_bbox->zmin,
            out_bbox->xmax, out_bbox->ymax, out_bbox->zmax);
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_shape_mass_props(const occt_shape_t* shape, occt_mass_props* out_props)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_props);
    OCCT_REQUIRE_SHAPE(shape);

    GProp_GProps volume_props;
    BRepGProp::VolumeProperties(shape->shape, volume_props);

    GProp_GProps surface_props;
    BRepGProp::SurfaceProperties(shape->shape, surface_props);

    out_props->volume   = volume_props.Mass();
    out_props->area     = surface_props.Mass();
    out_props->centroid = ::occt_shim::from_pnt(volume_props.CentreOfMass());
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_shape_volume_adaptive(const occt_shape_t* shape,
                                         double              eps,
                                         double*             out_volume,
                                         double*             out_achieved)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_volume);
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE(eps > 0.0 && eps <= 0.001, OCCT_ERR_INVALID_ARG,
                 "eps must be in (0, 0.001]; above that OCCT reverts to non-adaptive");

    GProp_GProps props;

    // The three-argument overload. Returns the relative error it reports reaching, which
    // is worth surfacing: a caller comparing two volumes needs to know whether the
    // difference is larger than the integrator's own claimed accuracy before concluding
    // the shapes differ.
    const double achieved = BRepGProp::VolumeProperties(shape->shape, props, eps);

    *out_volume = props.Mass();

    if (out_achieved != nullptr)
    {
      *out_achieved = achieved;
    }

    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_shape_count(const occt_shape_t* shape, int32_t type, int32_t* out_count)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_count);
    OCCT_REQUIRE_SHAPE(shape);

    TopAbs_ShapeEnum kind = TopAbs_SHAPE;
    OCCT_REQUIRE(to_shape_enum(type, kind), OCCT_ERR_INVALID_ARG, "unknown shape type");

    // An indexed map rather than a raw TopExp_Explorer walk: shared sub-shapes
    // are counted once, which is what callers asking "how many faces" mean.
    ShapeIndexedMap map;
    TopExp::MapShapes(shape->shape, kind, map);
    *out_count = static_cast<int32_t>(map.Extent());
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_shape_sub_shapes(const occt_shape_t* shape,
                                    int32_t             type,
                                    occt_shape_t**      out_shapes,
                                    int32_t             capacity,
                                    int32_t*            out_written)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_written);
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE(capacity >= 0, OCCT_ERR_INVALID_ARG, "capacity is negative");
    OCCT_REQUIRE(capacity == 0 || out_shapes != nullptr, OCCT_ERR_INVALID_ARG,
                 "output array is null");

    TopAbs_ShapeEnum kind = TopAbs_SHAPE;
    OCCT_REQUIRE(to_shape_enum(type, kind), OCCT_ERR_INVALID_ARG, "unknown shape type");

    ShapeIndexedMap map;
    TopExp::MapShapes(shape->shape, kind, map);

    const int32_t total = static_cast<int32_t>(map.Extent());
    const int32_t emit  = total < capacity ? total : capacity;

    // On a mid-loop allocation failure, free everything already handed out so the
    // caller is never left owning a partially-populated array.
    for (int32_t i = 0; i < emit; ++i)
    {
      occt_shape_t*     child = nullptr;
      const occt_status st    = ::occt_shim::emit_shape(map(i + 1), &child);
      if (st != OCCT_OK)
      {
        for (int32_t j = 0; j < i; ++j)
        {
          occt_shape_destroy(out_shapes[j]);
          out_shapes[j] = nullptr;
        }
        return st;
      }
      out_shapes[i] = child;
    }

    *out_written = total;
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_shape_translate(const occt_shape_t* shape,
                                   occt_pnt            offset,
                                   occt_shape_t**      out_shape)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_shape);
    OCCT_REQUIRE_SHAPE(shape);

    gp_Trsf trsf;
    trsf.SetTranslation(gp_Vec(offset.x, offset.y, offset.z));

    BRepBuilderAPI_Transform transform(shape->shape, trsf, false);
    OCCT_REQUIRE(transform.IsDone(), OCCT_ERR_NOT_DONE, "translation failed");
    return ::occt_shim::emit_shape(transform.Shape(), out_shape);
    OCCT_GUARD_END()
  }

  occt_status occt_shape_rotate(const occt_shape_t* shape,
                                occt_pnt            origin,
                                occt_pnt            direction,
                                double              angle,
                                occt_shape_t**      out_shape)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_shape);
    OCCT_REQUIRE_SHAPE(shape);

    // gp_Dir throws Standard_ConstructionError on a zero vector. Checking here
    // turns a thrown failure into a precise, cheap argument error.
    const gp_Vec axis(direction.x, direction.y, direction.z);
    OCCT_REQUIRE(axis.Magnitude() > gp::Resolution(), OCCT_ERR_INVALID_ARG,
                 "rotation axis direction is a zero vector");

    gp_Trsf trsf;
    trsf.SetRotation(gp_Ax1(::occt_shim::to_pnt(origin), gp_Dir(axis)), angle);

    BRepBuilderAPI_Transform transform(shape->shape, trsf, false);
    OCCT_REQUIRE(transform.IsDone(), OCCT_ERR_NOT_DONE, "rotation failed");
    return ::occt_shim::emit_shape(transform.Shape(), out_shape);
    OCCT_GUARD_END()
  }

} // extern "C"
