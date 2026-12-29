// shim_gltf.cpp -- glTF / GLB export of a named, optionally coloured shape set.
//
// TDocStd_Document is constructed DIRECTLY -- XCAFApp_Application is not used.
// There is no save/open cycle here needing an application driver, and going through
// the application makes it retain every document in its session, so a dropped
// handle leaks until process exit.
//
// The document is built, used and destroyed entirely inside one call. No OCAF type
// crosses the ABI, so the binding still has exactly one handle family. When
// document editing or reading assembly structure becomes a requirement, the
// refcounted occ::handle<T> family has to be designed properly -- it should not be
// smuggled in as an exporter side effect.

#include "shim_common.hpp"

#include <BRepMesh_IncrementalMesh.hxx>
#include <Message_ProgressRange.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <Quantity_Color.hxx>
#include <Quantity_ColorRGBA.hxx>
#include <Quantity_TypeOfColor.hxx>
#include <RWGltf_CafWriter.hxx>
#include <RWGltf_DracoParameters.hxx>
#include <RWMesh_NameFormat.hxx>
#include <TCollection_AsciiString.hxx>
#include <TCollection_ExtendedString.hxx>
#include <TDF_Label.hxx>
#include <TDataStd_Name.hxx>
#include <TDocStd_Document.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_ColorType.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>

extern "C"
{

  occt_status occt_glb_write(const occt_shape_t* const* shapes,
                             const char* const*         names,
                             const double*              rgba,
                             int32_t                    count,
                             const char*                path,
                             int32_t                    binary,
                             const occt_mesh_params*    params,
                             const occt_draco_params*   draco)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(path != nullptr, OCCT_ERR_INVALID_ARG, "path is null");
    OCCT_REQUIRE(shapes != nullptr, OCCT_ERR_INVALID_ARG, "shape array is null");
    OCCT_REQUIRE(count > 0, OCCT_ERR_INVALID_ARG, "shape count must be positive");
    OCCT_REQUIRE(params != nullptr, OCCT_ERR_INVALID_ARG, "mesh parameters are null");
    OCCT_REQUIRE(params->linear_deflection > 0.0, OCCT_ERR_INVALID_ARG,
                 "linear deflection must be positive");
    OCCT_REQUIRE(params->angular_deflection > 0.0, OCCT_ERR_INVALID_ARG,
                 "angular deflection must be positive");

    // Validate the compression settings BEFORE meshing 33 parts. Draco's encoder
    // silently clamps out-of-range values, so a caller who passed 30 bits would get a
    // file quantized at whatever Draco's ceiling is and no indication of it.
    if (draco != nullptr && draco->enabled != 0)
    {
      OCCT_REQUIRE(draco->compression_level >= 0 && draco->compression_level <= 10,
                   OCCT_ERR_INVALID_ARG, "Draco compression level must be in [0,10]");

      const int32_t bits[] = {draco->quantize_position_bits, draco->quantize_normal_bits,
                              draco->quantize_texcoord_bits, draco->quantize_color_bits,
                              draco->quantize_generic_bits};

      for (const int32_t b : bits)
      {
        // 30 is Draco's own limit: quantized values go into a signed 32-bit
        // intermediate, so 31 bits overflows during the transform rather than at the
        // API boundary.
        OCCT_REQUIRE(b >= 1 && b <= 30, OCCT_ERR_INVALID_ARG,
                     "Draco quantization bits must be in [1,30]");
      }
    }

    occ::handle<TDocStd_Document> document = new TDocStd_Document("BinXCAF");

    occ::handle<XCAFDoc_ShapeTool> shape_tool =
      XCAFDoc_DocumentTool::ShapeTool(document->Main());
    OCCT_REQUIRE(!shape_tool.IsNull(), OCCT_ERR_FAILURE, "could not obtain XCAF shape tool");

    occ::handle<XCAFDoc_ColorTool> color_tool =
      XCAFDoc_DocumentTool::ColorTool(document->Main());
    OCCT_REQUIRE(!color_tool.IsNull(), OCCT_ERR_FAILURE, "could not obtain XCAF colour tool");

    for (int32_t i = 0; i < count; ++i)
    {
      const occt_shape_t* entry = shapes[i];
      OCCT_REQUIRE(::occt_shim::valid(entry), OCCT_ERR_INVALID_ARG,
                   "shape array contains a null");
      OCCT_REQUIRE(!entry->shape.IsNull(), OCCT_ERR_NULL_SHAPE,
                   "shape array contains a null shape");

      // glTF carries triangles, not B-rep. RWGltf_CafWriter emits an empty mesh for
      // an untessellated shape rather than failing, so meshing here is what makes
      // the output non-empty rather than merely valid.
      BRepMesh_IncrementalMesh mesher(entry->shape,
                                      params->linear_deflection,
                                      params->relative != 0,
                                      params->angular_deflection,
                                      params->parallel != 0);
      mesher.Perform();

      // makeAssembly = false: ONE NODE PER BODY, which is what a viewer needs to rig
      // joints by name. A GLB holding a single node called "result" is why a machine
      // once "did not move" in simulation.
      const TDF_Label label = shape_tool->AddShape(entry->shape, false);
      OCCT_REQUIRE(!label.IsNull(), OCCT_ERR_FAILURE,
                   "could not add shape to XCAF document");

      if (names != nullptr && names[i] != nullptr)
      {
        // isMultiByte = true means "these bytes are UTF-8". Passing false would
        // reinterpret them as Latin-1 and mangle any non-ASCII part name -- the same
        // bug class as ANSI path marshalling.
        TDataStd_Name::Set(label, TCollection_ExtendedString(names[i], true));
      }

      if (rgba != nullptr)
      {
        const double* c = rgba + (static_cast<size_t>(i) * 4);

        // A negative red channel is the "leave this part uncoloured" sentinel. Which
        // colour a part is is a design decision; a neutral part is an honest "not
        // specified" rather than a palette the engine invented.
        if (c[0] >= 0.0)
        {
          // Quantity_TOC_sRGB, NOT Quantity_TOC_RGB. Verified in
          // Quantity_TypeOfColor.hxx: TOC_RGB is *linear* and performs no
          // conversion, while TOC_sRGB is the gamma-shifted space and OCCT converts
          // it for us.
          //
          // So callers pass plain sRGB -- the same numbers build123d's Color holds --
          // and we neither hand-convert nor double-convert. Doing the sRGB->linear
          // transform here as well would turn orange brown just as reliably as
          // skipping it.
          const Quantity_Color color(c[0], c[1], c[2], Quantity_TOC_sRGB);
          color_tool->SetColor(label, Quantity_ColorRGBA(color, static_cast<float>(c[3])),
                               XCAFDoc_ColorSurf);
        }
      }
    }

    RWGltf_CafWriter writer(TCollection_AsciiString(path), binary != 0);

    // MESH names must come from the INSTANCE label, not the product label.
    //
    // This is the identity a viewer actually resolves: a click hits a mesh, so the mesh name
    // is what a front end reports and what any converter or slicer downstream inherits.
    //
    // OCCT's defaults are node = InstanceOrProduct, mesh = Product -- and Product reads
    // TDataStd_Name from the REFERRED label. Two parts built from the same geometry (a
    // translated copy shares its TShape, which is most of an assembly: two motors, four
    // brackets, twenty bolts) make XCAFDoc_ShapeTool::addShape reuse the existing product
    // label and hand back an INSTANCE label. The name set on that instance therefore reached
    // the node and not the mesh, and the shared product kept the name XCAF auto-generates
    // from the shape type.
    //
    // Measured before this line, exporting motor_left / gearbox / motor_right where the two
    // motors are translated copies:
    //
    //     nodes  : [motor_left, gearbox, motor_right]     <- correct
    //     meshes : [SOLID,      gearbox, SOLID      ]     <- shape type, and SHARED
    //
    // Two parts answering to one identity is worse than a bad name: on a 33-part machine one
    // selection swallowed eight parts, and the remaining "not selected" material stayed
    // dimmed, which reads as a stray proxy body rather than a naming fault.
    //
    // InstanceOrProduct tries the instance first and falls back to the product, so a part
    // that was given no name still gets whatever the document has.
    writer.SetMeshNameFormat(RWMesh_NameFormat_InstanceOrProduct);

    if (draco != nullptr && draco->enabled != 0)
    {
      // Set through a fresh RWGltf_DracoParameters rather than mutating the writer's:
      // the accessor returns a const reference, and the struct's constructor is what
      // documents the defaults for the fields a caller left alone.
      RWGltf_DracoParameters compression;
      compression.DracoCompression = true;
      compression.CompressionLevel = draco->compression_level;
      compression.QuantizePositionBits = draco->quantize_position_bits;
      compression.QuantizeNormalBits = draco->quantize_normal_bits;
      compression.QuantizeTexcoordBits = draco->quantize_texcoord_bits;
      compression.QuantizeColorBits = draco->quantize_color_bits;
      compression.QuantizeGenericBits = draco->quantize_generic_bits;
      compression.UnifiedQuantization = draco->unified_quantization != 0;
      writer.SetCompressionParameters(compression);

      // Draco encodes each primitive independently and OCCT drives that through
      // OSD_Parallel::For, gated on the writer's own parallel flag rather than the
      // mesher's. Without this the compression of a 5,000-face module is serial while
      // the tessellation that produced it was not.
      writer.SetParallel(params->parallel != 0);
    }

    NCollection_IndexedDataMap<TCollection_AsciiString, TCollection_AsciiString> file_info;
    file_info.Add(TCollection_AsciiString("Generator"),
                  TCollection_AsciiString("MechFaber.CadKernel.OCCT"));

    const bool ok = writer.Perform(document, file_info, Message_ProgressRange());
    OCCT_REQUIRE(ok, OCCT_ERR_IO, "glTF export failed");

    return OCCT_OK;
    OCCT_GUARD_END()
  }

  int32_t occt_has_draco(void)
  {
    // The same macro OCCT itself compiled RWGltf_CafWriter against, so this cannot
    // disagree with what the writer will do. A build-script variable could.
#ifdef HAVE_DRACO
    return 1;
#else
    return 0;
#endif
  }

} // extern "C"
