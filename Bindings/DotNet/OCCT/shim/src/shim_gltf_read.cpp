// shim_gltf_read.cpp -- glTF / GLB import, flattened to one triangle soup per node.
//
// The mirror of shim_gltf.cpp. Same reasoning about TDocStd_Document: it is built,
// walked and destroyed inside one call, so no OCAF type crosses the ABI and the
// binding still has one handle family per concept.
//
// The scene handle owns everything it hands out. Callers get interior pointers, which
// is the convention occt_mesh_vertices established -- a viewport reads these once per
// load, and copying twice for nothing is what makes an import feel slow.

#include "shim_common.hpp"

#include <BRep_Tool.hxx>
#include <Message_ProgressRange.hxx>
#include <Poly_Triangulation.hxx>
#include <Quantity_Color.hxx>
#include <Quantity_ColorRGBA.hxx>
#include <Quantity_TypeOfColor.hxx>
#include <RWGltf_CafReader.hxx>
#include <TCollection_AsciiString.hxx>
#include <TDF_Label.hxx>
#include <TDataStd_Name.hxx>
#include <TDocStd_Document.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_VisMaterial.hxx>
#include <XCAFPrs.hxx>
#include <XCAFPrs_Style.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <XCAFPrs_DocumentExplorer.hxx>
#include <XCAFPrs_DocumentNode.hxx>
#include <gp_Trsf.hxx>

#include <memory>
#include <string>
#include <vector>

namespace
{

struct gltf_part
{
  std::string           name;
  std::vector<float>    positions;
  std::vector<float>    normals;
  std::vector<uint32_t> indices;
  bool                  has_normals = false;
  bool                  has_color   = false;
  double                color[4]    = {0.0, 0.0, 0.0, 1.0};
};

// The node's name, byte for byte.
//
// Instance label first, product label second -- the same InstanceOrProduct rule
// occt_glb_write applies to its mesh names. Mirroring it is what makes a write/read
// round-trip name-stable: the writer puts the name on the instance, so a reader that
// looked only at the product would bring every part built from shared geometry back
// under one name, which is the duplicate-collapse this project has already paid for
// once.
//
// ToUTF8CString, NOT ToCString: TCollection_ExtendedString holds UTF-16, and ToCString
// narrows to ASCII with '?' for anything outside it. The writer goes out of its way to
// preserve a name written in German or Japanese; losing it on the way back in would
// make the round-trip lossy for exactly the names a human chose deliberately.
std::string node_name(const TDF_Label& instance, const TDF_Label& product)
{
  const TDF_Label* labels[2] = {&instance, &product};

  for (const TDF_Label* label : labels)
  {
    if (label->IsNull())
    {
      continue;
    }

    occ::handle<TDataStd_Name> attribute;
    if (!label->FindAttribute(TDataStd_Name::GetID(), attribute) || attribute.IsNull())
    {
      continue;
    }

    const TCollection_ExtendedString& wide = attribute->Get();
    if (wide.Length() == 0)
    {
      continue;
    }

    // LengthOfCString gives the UTF-8 BYTE count, which is what has to be allocated --
    // Length() counts UTF-16 units and under-allocates for anything non-ASCII. The
    // header's own note says to size the buffer at LengthOfCString() + 1, so the extra
    // byte is for the terminator ToUTF8CString writes.
    std::string utf8(static_cast<size_t>(wide.LengthOfCString()) + 1, '\0');

    Standard_PCharacter buffer  = &utf8[0];
    const int           written = wide.ToUTF8CString(buffer);
    if (written <= 0)
    {
      continue;
    }

    utf8.resize(static_cast<size_t>(written));
    return utf8;
  }

  return std::string();
}

// A style's colour, whichever channel it landed in.
//
// occt_glb_write sets XCAFDoc_ColorSurf, but glTF has no surface-colour attribute -- the
// writer turns it into a PBR material and RWGltf_CafReader turns that back into an
// XCAFDoc_VisMaterial. So IsSetColorSurf() is FALSE on every imported node, and reading
// only that channel silently loses every colour that was written. Measured: the
// round-trip fixture came back with no colour at all.
bool style_colour(const XCAFPrs_Style& style, Quantity_ColorRGBA& out_colour)
{
  if (style.IsSetColorSurf())
  {
    out_colour = style.GetColorSurfRGBA();
    return true;
  }

  if (!style.Material().IsNull() && !style.Material()->IsEmpty())
  {
    // BaseColor() folds the PBR and common material cases together and carries alpha, so
    // it does not matter which of the two the file authored.
    out_colour = style.Material()->BaseColor();
    return true;
  }

  return false;
}

// Appends one face's triangulation, transformed to world space.
//
// The transform comes from BRep_Tool::Triangulation's out-parameter, which is the
// ACCUMULATED location -- the node's global placement composed with anything internal
// to the shape -- because the shape was Moved() by the node location before this walk.
// Dropping it is the "every part stacked at the origin" failure, which renders as a
// plausible machine and so is worse than an obvious one.
void append_face(const TopoDS_Face& face, gltf_part& part)
{
  TopLoc_Location                  location;
  const Handle(Poly_Triangulation) triangulation = BRep_Tool::Triangulation(face, location);
  if (triangulation.IsNull() || triangulation->NbTriangles() == 0)
  {
    return;
  }

  const gp_Trsf transform = location.Transformation();
  const bool    identity  = location.IsIdentity();

  // Where this face's vertices start, so its triangles can be rebased. Faces are
  // concatenated into one soup per node, and each face's indices are 1-based within
  // its own triangulation.
  const uint32_t base = static_cast<uint32_t>(part.positions.size() / 3);

  const int node_count = triangulation->NbNodes();
  for (int i = 1; i <= node_count; ++i)
  {
    gp_Pnt point = triangulation->Node(i);
    if (!identity)
    {
      point.Transform(transform);
    }

    part.positions.push_back(static_cast<float>(point.X()));
    part.positions.push_back(static_cast<float>(point.Y()));
    part.positions.push_back(static_cast<float>(point.Z()));
  }

  // Normals come from the FILE here, unlike the export path. BRepMesh never produces
  // them -- that cost this project a whole missing channel once -- but
  // RWGltf_TriangulationReader fills them in when the glTF authored a NORMAL attribute.
  // So HasNormals is meaningful on an imported triangulation and is not the
  // always-false it is on a freshly meshed shape.
  if (triangulation->HasNormals())
  {
    // A node whose earlier faces had no normals: back-fill so the two arrays stay the
    // same length. A normals array shorter than the position array is read past the end
    // by every renderer that assumes they match.
    part.normals.resize(static_cast<size_t>(base) * 3, 0.0f);
    part.has_normals = true;

    for (int i = 1; i <= node_count; ++i)
    {
      gp_Dir normal = triangulation->Normal(i);
      if (!identity)
      {
        // gp_Dir, not gp_Pnt: Transform on a direction applies the rotation, drops the
        // translation and re-normalises. Transforming it as a point would put every
        // normal at the node's world position.
        normal.Transform(transform);
      }

      part.normals.push_back(static_cast<float>(normal.X()));
      part.normals.push_back(static_cast<float>(normal.Y()));
      part.normals.push_back(static_cast<float>(normal.Z()));
    }
  }
  else if (part.has_normals)
  {
    // The other direction: an earlier face had normals and this one does not.
    part.normals.resize(part.positions.size(), 0.0f);
  }

  const bool reversed = face.Orientation() == TopAbs_REVERSED;

  for (int t = 1; t <= triangulation->NbTriangles(); ++t)
  {
    int a = 0, b = 0, c = 0;
    triangulation->Triangle(t).Get(a, b, c);

    // A REVERSED face stores its triangles in the underlying surface's winding, so
    // emitting them unchanged gives an inside-out part that back-face culling hides
    // until someone notices the shading is wrong. RWGltf_CafWriter applies the same
    // swap on the way out; this is its inverse and the two have to agree.
    if (reversed)
    {
      const int swap = b;
      b              = c;
      c              = swap;
    }

    part.indices.push_back(base + static_cast<uint32_t>(a - 1));
    part.indices.push_back(base + static_cast<uint32_t>(b - 1));
    part.indices.push_back(base + static_cast<uint32_t>(c - 1));
  }
}

} // namespace

// Defined outside the anonymous namespace because occt_gltf_scene_t names it across
// translation units.
struct occt_gltf_scene_s
{
  std::vector<gltf_part> parts;
};

namespace
{

const gltf_part* part_at(const occt_gltf_scene_t* scene, int32_t index)
{
  if (scene == nullptr || index < 0 || index >= static_cast<int32_t>(scene->parts.size()))
  {
    return nullptr;
  }

  return &scene->parts[static_cast<size_t>(index)];
}

} // namespace

extern "C"
{

  occt_status occt_gltf_read(const char* path, occt_gltf_scene_t** out_scene)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(path != nullptr, OCCT_ERR_INVALID_ARG, "path is null");
    OCCT_REQUIRE_OUT(out_scene);

    occ::handle<TDocStd_Document> document = new TDocStd_Document("BinXCAF");

    RWGltf_CafReader reader;
    reader.SetDocument(document);

    // A glTF mesh has no name of its own in every exporter; falling back to it is what
    // recovers a name when the node carries none.
    reader.SetMeshNameAsFallback(true);

    // NOTE the absence of SetSystemLengthUnit, which is a decision rather than an
    // omission. RWMesh_CoordinateSystemConverter::Init sets myHasScale only inside
    //
    //     if (theInputLengthUnit > 0.0 && theOutputLengthUnit > 0.0)
    //
    // and the system unit defaults to -1.0 = UNDEFINED. RWGltf_CafReader sets the FILE
    // unit to 1.0 because glTF nominally means metres, so setting a system unit here
    // would apply a metres-to-millimetres factor that occt_glb_write never applied on
    // the way out -- the classic 1000x. The fix is to not write the line that causes
    // it. The Y-up/Z-up conversion IS applied by both sides and cancels.
    const bool ok = reader.Perform(TCollection_AsciiString(path), Message_ProgressRange());
    OCCT_REQUIRE(ok, OCCT_ERR_IO,
                 "glTF import failed; the file may be missing, malformed, or Draco-"
                 "compressed in a build without Draco");

    std::unique_ptr<occt_gltf_scene_s> scene(new (std::nothrow) occt_gltf_scene_s());
    OCCT_REQUIRE(scene != nullptr, OCCT_ERR_OUT_OF_MEMORY, "could not allocate scene");

    occ::handle<XCAFDoc_ShapeTool> shape_tool =
      XCAFDoc_DocumentTool::ShapeTool(document->Main());
    OCCT_REQUIRE(!shape_tool.IsNull(), OCCT_ERR_FAILURE, "could not obtain XCAF shape tool");

    // OnlyLeafNodes: an assembly node carries a transform but no geometry of its own,
    // and emitting one would produce an empty part with a real name -- which reads
    // downstream as a part that failed to load rather than as a grouping.
    for (XCAFPrs_DocumentExplorer explorer(document,
                                           XCAFPrs_DocumentExplorerFlags_OnlyLeafNodes);
         explorer.More();
         explorer.Next())
    {
      const XCAFPrs_DocumentNode& node = explorer.Current();

      TopoDS_Shape shape = shape_tool->GetShape(node.RefLabel);
      if (shape.IsNull())
      {
        continue;
      }

      if (!node.Location.IsIdentity())
      {
        shape.Move(node.Location);
      }

      gltf_part part;
      part.name = node_name(node.Label, node.RefLabel);

      // COLOUR COMES BACK AS A MATERIAL, not as a plain XCAF colour.
      //
      // occt_glb_write sets XCAFDoc_ColorSurf, but glTF has no notion of a surface colour
      // attribute -- the writer turns it into a PBR material, and RWGltf_CafReader turns
      // that back into an XCAFDoc_VisMaterial. So IsSetColorSurf() is FALSE on every
      // imported node and reading only that channel silently loses every colour that was
      // written. Measured: the round-trip fixture came back with no colour at all.
      //
      // Both are checked, colour first, because a document assembled in memory rather
      // than read from glTF can legitimately carry one.
      Quantity_ColorRGBA rgba;
      bool               found = style_colour(node.Style, rgba);

      if (!found)
      {
        // The node itself carries no style, because RWGltf_CafReader attaches the
        // material to the FACE sub-labels rather than to the product -- a glTF mesh is a
        // set of primitives and each one has its own material, so there is no single
        // product-level colour for it to set. CollectStyleSettings is the API built for
        // this: it walks the label and its sub-shapes and returns the map.
        //
        // The first styled sub-shape wins. A part whose faces genuinely differ in colour
        // cannot be represented by one value here, and picking the first is at least
        // deterministic; the alternative is reporting no colour for a part that plainly
        // has one.
        NCollection_IndexedDataMap<TopoDS_Shape, XCAFPrs_Style, TopTools_ShapeMapHasher>
          styles;
        XCAFPrs::CollectStyleSettings(node.RefLabel, TopLoc_Location(), styles);

        for (int i = 1; i <= styles.Extent() && !found; ++i)
        {
          found = style_colour(styles.FindFromIndex(i), rgba);
        }
      }

      if (found)
      {
        // Quantity_TOC_sRGB, matching what occt_glb_write accepts on the way in. The
        // linear form would come back visibly darker than the colour that was written,
        // which is the same double-conversion trap documented on the export side.
        double r = 0.0, g = 0.0, b = 0.0;
        rgba.GetRGB().Values(r, g, b, Quantity_TOC_sRGB);

        part.has_color = true;
        part.color[0]  = r;
        part.color[1]  = g;
        part.color[2]  = b;
        part.color[3]  = static_cast<double>(rgba.Alpha());
      }

      for (TopExp_Explorer it(shape, TopAbs_FACE); it.More(); it.Next())
      {
        append_face(TopoDS::Face(it.Current()), part);
      }

      if (part.indices.empty())
      {
        continue;
      }

      scene->parts.push_back(std::move(part));
    }

    *out_scene = scene.release();
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  void occt_gltf_scene_destroy(occt_gltf_scene_t* scene)
  {
    delete scene;
  }

  occt_status occt_gltf_scene_count(const occt_gltf_scene_t* scene, int32_t* out_count)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE(scene != nullptr, OCCT_ERR_INVALID_ARG, "scene handle is null");
    OCCT_REQUIRE_OUT(out_count);

    *out_count = static_cast<int32_t>(scene->parts.size());
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_gltf_part(const occt_gltf_scene_t* scene,
                             int32_t                  index,
                             occt_gltf_part_info*     out_info)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_info);

    const gltf_part* part = part_at(scene, index);
    OCCT_REQUIRE(part != nullptr, OCCT_ERR_INVALID_ARG, "part index is out of range");

    out_info->vertex_count   = static_cast<int32_t>(part->positions.size() / 3);
    out_info->triangle_count = static_cast<int32_t>(part->indices.size() / 3);
    out_info->has_normals    = part->has_normals ? 1 : 0;
    out_info->has_color      = part->has_color ? 1 : 0;

    for (int i = 0; i < 4; ++i)
    {
      out_info->color[i] = part->color[i];
    }

    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_gltf_part_positions(const occt_gltf_scene_t* scene,
                                       int32_t                  index,
                                       const float**            out_ptr)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_ptr);

    const gltf_part* part = part_at(scene, index);
    OCCT_REQUIRE(part != nullptr, OCCT_ERR_INVALID_ARG, "part index is out of range");

    *out_ptr = part->positions.empty() ? nullptr : part->positions.data();
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_gltf_part_normals(const occt_gltf_scene_t* scene,
                                     int32_t                  index,
                                     const float**            out_ptr)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_ptr);

    const gltf_part* part = part_at(scene, index);
    OCCT_REQUIRE(part != nullptr, OCCT_ERR_INVALID_ARG, "part index is out of range");

    *out_ptr = part->normals.empty() ? nullptr : part->normals.data();
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_gltf_part_indices(const occt_gltf_scene_t* scene,
                                     int32_t                  index,
                                     const uint32_t**         out_ptr)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_ptr);

    const gltf_part* part = part_at(scene, index);
    OCCT_REQUIRE(part != nullptr, OCCT_ERR_INVALID_ARG, "part index is out of range");

    *out_ptr = part->indices.empty() ? nullptr : part->indices.data();
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  occt_status occt_gltf_part_name(const occt_gltf_scene_t* scene,
                                  int32_t                  index,
                                  const char**             out_ptr)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out_ptr);

    const gltf_part* part = part_at(scene, index);
    OCCT_REQUIRE(part != nullptr, OCCT_ERR_INVALID_ARG, "part index is out of range");

    // Never NULL: std::string::c_str always yields a NUL-terminated buffer, so an
    // unnamed node reads as an empty string rather than as a missing part.
    *out_ptr = part->name.c_str();
    return OCCT_OK;
    OCCT_GUARD_END()
  }

} // extern "C"
