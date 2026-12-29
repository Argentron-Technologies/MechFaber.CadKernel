// shim_core.cpp -- error plumbing, version reporting, handle allocation.

#include "shim_common.hpp"

#include <Standard_Version.hxx>

namespace occt_shim
{

std::string& error_slot()
{
  // thread_local guarantees each managed thread-pool thread sees its own
  // diagnostic, matching the contract documented in occt_shim.h.
  static thread_local std::string slot;
  return slot;
}

void clear_error()
{
  error_slot().clear();
}

occt_status fail(occt_status code, const char* message)
{
  try
  {
    error_slot().assign(message != nullptr ? message : "");
  }
  catch (...)
  {
    // Reporting an error must never itself throw.
  }
  return code;
}

occt_status emit_shape(TopoDS_Shape s, occt_shape_t** out)
{
  occt_shape_t* handle = new (std::nothrow) occt_shape_s(std::move(s));
  if (handle == nullptr)
  {
    return fail(OCCT_ERR_OUT_OF_MEMORY, "could not allocate shape handle");
  }
  *out = handle;
  return OCCT_OK;
}

} // namespace occt_shim

extern "C"
{

  void occt_version(int32_t* major, int32_t* minor, int32_t* patch)
  {
    if (major != nullptr)
    {
      *major = OCC_VERSION_MAJOR;
    }
    if (minor != nullptr)
    {
      *minor = OCC_VERSION_MINOR;
    }
    if (patch != nullptr)
    {
      *patch = OCC_VERSION_MAINTENANCE;
    }
  }

  const char* occt_version_string(void)
  {
    return OCC_VERSION_COMPLETE;
  }

  const char* occt_last_error(void)
  {
    return ::occt_shim::error_slot().c_str();
  }

  void occt_thread_cleanup(void)
  {
    std::string empty;
    ::occt_shim::error_slot().swap(empty);
  }

} // extern "C"
