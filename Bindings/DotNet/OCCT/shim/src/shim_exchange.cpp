// shim_exchange.cpp -- file import/export.
//
// STRING POLICY: every `path` here is UTF-8, on every platform. Modern OCCT
// funnels these char* paths through OSD_FileSystem, which interprets them as
// UTF-8 and widens to UTF-16 for the Win32 API. So passing UTF-8 bytes is correct
// on Windows -- and passing platform-ANSI would be the bug. Do not "helpfully"
// convert to a local codepage anywhere in this file.

#include "shim_common.hpp"

#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BinTools.hxx>
#include <BinTools_FormatVersion.hxx>
#include <OSD_OpenFile.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <IGESControl_Reader.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPControl_StepModelType.hxx>
#include <STEPControl_Writer.hxx>
#include <StlAPI_Writer.hxx>

#include <cstring>
#include <fstream>
#include <ios>

namespace
{

const char* describe(IFSelect_ReturnStatus status)
{
  switch (status)
  {
    case IFSelect_RetVoid:
      return "nothing was transferred (empty or unrecognised model)";
    case IFSelect_RetDone:
      return "ok";
    case IFSelect_RetError:
      return "incorrect input data";
    case IFSelect_RetFail:
      return "execution failed";
    case IFSelect_RetStop:
      return "execution was interrupted";
    default:
      return "unrecognised return status";
  }
}

} // namespace

extern "C"
{

  occt_status occt_step_read(const char* path, occt_shape_t** out_shape)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_shape);
    OCCT_REQUIRE(path != nullptr, OCCT_ERR_INVALID_ARG, "path is null");

    STEPControl_Reader reader;

    const IFSelect_ReturnStatus read_status = reader.ReadFile(path);
    OCCT_REQUIRE(read_status == IFSelect_RetDone, OCCT_ERR_IO, describe(read_status));

    const int transferred = reader.TransferRoots();
    OCCT_REQUIRE(transferred > 0, OCCT_ERR_IO, "STEP file contains no transferable roots");

    TopoDS_Shape shape = reader.OneShape();
    OCCT_REQUIRE(!shape.IsNull(), OCCT_ERR_IO, "STEP transfer produced a null shape");

    return ::occt_shim::emit_shape(shape, out_shape);
    OCCT_GUARD_END()
  }

  occt_status occt_step_write(const occt_shape_t* shape, const char* path)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE(path != nullptr, OCCT_ERR_INVALID_ARG, "path is null");

    STEPControl_Writer writer;

    const IFSelect_ReturnStatus transfer_status = writer.Transfer(shape->shape, STEPControl_AsIs);
    OCCT_REQUIRE(transfer_status == IFSelect_RetDone, OCCT_ERR_FAILURE,
                 describe(transfer_status));

    const IFSelect_ReturnStatus write_status = writer.Write(path);
    OCCT_REQUIRE(write_status == IFSelect_RetDone, OCCT_ERR_IO, describe(write_status));

    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_iges_read(const char* path, occt_shape_t** out_shape)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_shape);
    OCCT_REQUIRE(path != nullptr, OCCT_ERR_INVALID_ARG, "path is null");

    IGESControl_Reader reader;

    const IFSelect_ReturnStatus read_status = reader.ReadFile(path);
    OCCT_REQUIRE(read_status == IFSelect_RetDone, OCCT_ERR_IO, describe(read_status));

    reader.TransferRoots();

    TopoDS_Shape shape = reader.OneShape();
    OCCT_REQUIRE(!shape.IsNull(), OCCT_ERR_IO, "IGES transfer produced a null shape");

    return ::occt_shim::emit_shape(shape, out_shape);
    OCCT_GUARD_END()
  }

  occt_status occt_stl_write(const occt_shape_t* shape, const char* path, int32_t ascii)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE(path != nullptr, OCCT_ERR_INVALID_ARG, "path is null");

    StlAPI_Writer writer;
    writer.ASCIIMode() = (ascii != 0);

    // StlAPI_Writer only emits EXISTING triangulation -- it does not tessellate.
    // Say so rather than silently writing an empty solid.
    OCCT_REQUIRE(writer.Write(shape->shape, path), OCCT_ERR_IO,
                 "STL write failed -- tessellate the shape before exporting");

    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_brep_read(const char* path, occt_shape_t** out_shape)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_shape);
    OCCT_REQUIRE(path != nullptr, OCCT_ERR_INVALID_ARG, "path is null");

    TopoDS_Shape shape;
    BRep_Builder builder;
    OCCT_REQUIRE(BRepTools::Read(shape, path, builder), OCCT_ERR_IO, "BREP read failed");
    OCCT_REQUIRE(!shape.IsNull(), OCCT_ERR_IO, "BREP file produced a null shape");

    return ::occt_shim::emit_shape(shape, out_shape);
    OCCT_GUARD_END()
  }

  occt_status occt_brep_write(const occt_shape_t* shape, const char* path)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE(path != nullptr, OCCT_ERR_INVALID_ARG, "path is null");

    OCCT_REQUIRE(BRepTools::Write(shape->shape, path), OCCT_ERR_IO, "BREP write failed");
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_binbrep_read(const char* path, occt_shape_t** out_shape)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_shape);
    OCCT_REQUIRE(path != nullptr, OCCT_ERR_INVALID_ARG, "path is null");

    // Check the magic first. Handed an ASCII BREP, BinTools::Read fails somewhere
    // deep in the stream with a message about the byte it did not like, which
    // reads as file corruption rather than as the wrong reader. The two formats
    // are not interchangeable and the caller has to be told which they have.
    {
      // OSD_OpenStream, NOT std::ifstream(const char*).
      //
      // A narrow-path ifstream opens through the platform ANSI codepage on Windows, so a
      // UTF-8 path with any non-ASCII byte in it simply fails to open -- which is the exact
      // bug class this whole ABI exists to avoid, reintroduced in a two-line format probe.
      // OSD_OpenStream widens the name first, the same way BinTools::Read itself does.
      std::ifstream probe;
      OSD_OpenStream(probe, path, std::ios::in | std::ios::binary);

      OCCT_REQUIRE(probe.is_open(), OCCT_ERR_IO, "could not open file");

      char header[8] = {0};
      probe.read(header, sizeof(header) - 1);

      // BRepTools writes a text file beginning "DBRep_DrawableShape".
      if (std::strncmp(header, "DBRep", 5) == 0)
      {
        return ::occt_shim::fail(
          OCCT_ERR_IO, "this is an ASCII BREP file; read it with occt_brep_read");
      }
    }

    TopoDS_Shape shape;
    OCCT_REQUIRE(BinTools::Read(shape, path), OCCT_ERR_IO, "binary BREP read failed");
    OCCT_REQUIRE(!shape.IsNull(), OCCT_ERR_IO, "binary BREP file produced a null shape");

    return ::occt_shim::emit_shape(shape, out_shape);
    OCCT_GUARD_END()
  }

  occt_status occt_binbrep_write(const occt_shape_t* shape, const char* path,
                                 int32_t with_triangles)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_SHAPE(shape);
    OCCT_REQUIRE(path != nullptr, OCCT_ERR_INVALID_ARG, "path is null");

    // Open the stream HERE rather than handing BinTools a path.
    //
    // BinTools::Write(shape, const char*) does not survive a path it cannot open: given a
    // filename whose parent directory does not exist it faulted with an access violation
    // (0xC0000005) inside the write, rather than returning false. An access violation cannot
    // be caught by OCCT_GUARD_END -- it is not a C++ exception -- so it takes the whole
    // process down and the managed side sees a dead runtime instead of an OcctException.
    //
    // Opening the stream first turns that into an ordinary IO failure. OSD_OpenStream also
    // widens the name, so a UTF-8 path keeps working; a narrow ofstream would reintroduce the
    // ANSI-codepage bug this ABI exists to avoid.
    std::ofstream out;
    OSD_OpenStream(out, path, std::ios::out | std::ios::binary | std::ios::trunc);

    OCCT_REQUIRE(out.is_open(), OCCT_ERR_IO,
                 "could not open file for writing; does the directory exist?");

    // Normals are NOT written even when triangles are. They are derivable from
    // the surface on read -- see shim_mesh.cpp, which evaluates them rather than
    // trusting a stored flag -- so storing them only inflates the file.
    BinTools::Write(shape->shape,
                    out,
                    with_triangles != 0,
                    /*theWithNormals*/ false,
                    BinTools_FormatVersion_CURRENT);

    out.flush();
    const bool ok = out.good();
    out.close();

    OCCT_REQUIRE(ok, OCCT_ERR_IO, "binary BREP write failed");

    return OCCT_OK;
    OCCT_GUARD_END()
  }

} // extern "C"
