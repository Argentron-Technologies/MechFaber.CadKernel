// shim_common.hpp -- internals shared by every occt_shim translation unit.
//
// The point of this file: no C++ exception, and no OCCT type, ever escapes an
// extern "C" export. Every export body is wrapped in OCCT_GUARD_BEGIN/END.

#ifndef OCCT_SHIM_COMMON_HPP
#define OCCT_SHIM_COMMON_HPP

#include "occt_shim.h"

#include <NCollection_IndexedMap.hxx>
#include <Standard_Failure.hxx>
#include <Standard_OutOfMemory.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Pnt.hxx>

#include <exception>
#include <new>
#include <string>
#include <utility>

// TopTools_IndexedMapOfShape is deprecated in OCCT 8.0 in favour of spelling the
// hasher out. Aliased once here rather than repeated at every call site.
//
// The hasher compares with IsSame, so shared sub-shapes -- including a closed
// surface's seam edge, which belongs to two wires -- are indexed once. Every
// count and enumeration in the shim depends on that; a plain TopExp_Explorer walk
// would double-count them.
using ShapeIndexedMap = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;

// The opaque handle. A shim shape owns a TopoDS_Shape by value; TopoDS_Shape is
// itself a cheap handle onto a refcounted TShape, so copying is O(1) and the
// underlying geometry is shared. That is why clone/translate/boolean can hand
// back new handles without deep-copying geometry.
struct occt_shape_s
{
  TopoDS_Shape shape;

  occt_shape_s() = default;

  explicit occt_shape_s(TopoDS_Shape s)
      : shape(std::move(s))
  {
  }
};

namespace occt_shim
{

// Thread-local so concurrent calls from a managed thread pool do not clobber each
// other's diagnostics.
std::string& error_slot();
void         clear_error();

// Records `message` for occt_last_error() and returns `code`, so call sites can
// `return fail(...)` in one line.
occt_status fail(occt_status code, const char* message);

inline bool valid(const occt_shape_s* s)
{
  return s != nullptr;
}

inline gp_Pnt to_pnt(const occt_pnt& p)
{
  return gp_Pnt(p.x, p.y, p.z);
}

inline occt_pnt from_pnt(const gp_Pnt& p)
{
  occt_pnt out;
  out.x = p.X();
  out.y = p.Y();
  out.z = p.Z();
  return out;
}

// Allocates a new handle around `s`. Never leaks on failure.
occt_status emit_shape(TopoDS_Shape s, occt_shape_t** out);

} // namespace occt_shim

// ---------------------------------------------------------------- the guard

#define OCCT_GUARD_BEGIN()                                                                         \
  ::occt_shim::clear_error();                                                                       \
  try                                                                                              \
  {

#define OCCT_GUARD_END()                                                                           \
  }                                                                                                \
  catch (const Standard_OutOfMemory& e)                                                            \
  {                                                                                                \
    return ::occt_shim::fail(OCCT_ERR_OUT_OF_MEMORY, e.what());                                    \
  }                                                                                                \
  catch (const Standard_Failure& e)                                                                \
  {                                                                                                \
    return ::occt_shim::fail(OCCT_ERR_FAILURE, e.what());                                          \
  }                                                                                                \
  catch (const std::bad_alloc&)                                                                    \
  {                                                                                                \
    return ::occt_shim::fail(OCCT_ERR_OUT_OF_MEMORY, "std::bad_alloc");                            \
  }                                                                                                \
  catch (const std::exception& e)                                                                  \
  {                                                                                                \
    return ::occt_shim::fail(OCCT_ERR_UNKNOWN, e.what());                                          \
  }                                                                                                \
  catch (...)                                                                                      \
  {                                                                                                \
    return ::occt_shim::fail(OCCT_ERR_UNKNOWN, "unrecognised C++ exception");                      \
  }

// Guard argument checks, so a bad pointer is a status and not a crash.
#define OCCT_REQUIRE(cond, code, msg)                                                              \
  do                                                                                               \
  {                                                                                                \
    if (!(cond))                                                                                   \
    {                                                                                              \
      return ::occt_shim::fail((code), (msg));                                                     \
    }                                                                                              \
  } while (0)

#define OCCT_REQUIRE_SHAPE(s)                                                                      \
  OCCT_REQUIRE(::occt_shim::valid(s), OCCT_ERR_INVALID_ARG, "shape handle is null");                \
  OCCT_REQUIRE(!(s)->shape.IsNull(), OCCT_ERR_NULL_SHAPE, "shape is null")

#define OCCT_REQUIRE_OUT(p)                                                                        \
  OCCT_REQUIRE((p) != nullptr, OCCT_ERR_INVALID_ARG, "output pointer is null")

#endif // OCCT_SHIM_COMMON_HPP
