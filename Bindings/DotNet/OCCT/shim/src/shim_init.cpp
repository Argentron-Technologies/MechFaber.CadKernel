// shim_init.cpp -- one-time process setup, and the composite measure call.
//
// Everything here exists because of measured runtime behaviour rather than API
// need.

#include "shim_common.hpp"

#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <Message.hxx>
#include <Message_Gravity.hxx>
#include <Message_Messenger.hxx>
#include <Message_Printer.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Mat.hxx>

namespace
{

bool g_warmed_up = false;

// Sets the trace level on every printer attached to OCCT's default messenger.
//
// OCCT writes to the HOST PROCESS'S stdout, which for a library is the wrong place: a
// glTF write with compression emits "Draco compression time: 0.0004 s" per call, and
// the STEP writer is chattier still. On a 33-part export that is 33 lines interleaved
// with whatever the host was printing.
//
// A trace level rather than removing the printer, because the messages worth keeping
// and the noise differ only in gravity: the Draco timer is Message::SendInfo, while
// "mesh is not encoded as a Draco buffer and has been loaded into a regular buffer"
// is SendWarning and means the file is bigger than asked for. Dropping Info keeps the
// second.
void apply_message_level(Message_Gravity gravity)
{
  const occ::handle<Message_Messenger>& messenger = Message::DefaultMessenger();
  if (messenger.IsNull())
  {
    return;
  }

  // Spelled out rather than via the Message_SequenceOfPrinters alias, which 8.0 no
  // longer defines -- ChangePrinters returns the NCollection_Sequence directly.
  NCollection_Sequence<occ::handle<Message_Printer>>& printers = messenger->ChangePrinters();
  for (int i = printers.Lower(); i <= printers.Upper(); ++i)
  {
    if (!printers.Value(i).IsNull())
    {
      printers.ChangeValue(i)->SetTraceLevel(gravity);
    }
  }
}

} // namespace

extern "C"
{

  // Meshing libraries load lazily. Several worker threads racing into that first
  // load produces a bimodal result: the job either completes normally or stalls for
  // ~20.3 s, the same duration every time. Meshing one tiny box on one thread first
  // costs ~80 ms and removes it. Observed on 7.9.0 and 7.9.3-alpha1; assume it is
  // still present until proven otherwise on 8.0.
  //
  // Call once, from one thread, before any parallel work.
  occt_status occt_init(void)
  {
    OCCT_GUARD_BEGIN()

    if (g_warmed_up)
    {
      return OCCT_OK;
    }

    // Warnings and above. Callers who want OCCT's running commentary back can ask for
    // it with occt_set_message_level; nobody gets it by accident.
    apply_message_level(Message_Warning);

    BRepPrimAPI_MakeBox maker(1.0, 1.0, 1.0);
    maker.Build();
    OCCT_REQUIRE(maker.IsDone(), OCCT_ERR_FAILURE, "warm-up box construction failed");

    // Single-threaded on purpose: the whole point is to serialise the lazy load.
    BRepMesh_IncrementalMesh mesher(maker.Shape(), 0.1, false, 0.5, false);
    mesher.Perform();

    g_warmed_up = true;
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  int32_t occt_is_warmed_up(void)
  {
    return g_warmed_up ? 1 : 0;
  }

  occt_status occt_set_message_level(int32_t level)
  {
    OCCT_GUARD_BEGIN()

    Message_Gravity gravity = Message_Warning;
    switch (level)
    {
      case 0:
        // Message_Fail is the highest gravity, so nothing below it prints. There is no
        // "off" in OCCT's model; this is as quiet as it goes.
        gravity = Message_Fail;
        break;
      case 1:
        gravity = Message_Warning;
        break;
      case 2:
        gravity = Message_Info;
        break;
      case 3:
        gravity = Message_Trace;
        break;
      default:
        OCCT_REQUIRE(false, OCCT_ERR_INVALID_ARG, "message level must be 0, 1, 2 or 3");
        break;
    }

    apply_message_level(gravity);
    return OCCT_OK;
    OCCT_GUARD_END()
  }

  // Volume, area, centroid, bounds, inertia and all counts in ONE crossing.
  //
  // A composite for a measured reason: in the managed port, three separate topology
  // traversals cost ~56 ms of a 250 ms per-part budget. Counting natively and
  // returning integers removes that entirely.
  occt_status occt_measure(const occt_shape_t* shape, int32_t optimal_bounds,
                           occt_measure_t* out)
  {
    OCCT_GUARD_BEGIN()
    OCCT_REQUIRE_OUT(out);
    OCCT_REQUIRE_SHAPE(shape);

    // --- volume, centre of mass, inertia ----------------------------------
    GProp_GProps volume_props;
    BRepGProp::VolumeProperties(shape->shape, volume_props);

    out->volume   = volume_props.Mass();
    out->centroid = ::occt_shim::from_pnt(volume_props.CentreOfMass());

    GProp_GProps surface_props;
    BRepGProp::SurfaceProperties(shape->shape, surface_props);
    out->area = surface_props.Mass();

    // Inertia about the centre of mass, packed as the six independent terms of the
    // symmetric tensor: Ixx, Iyy, Izz, Ixy, Ixz, Iyz.
    const gp_Mat inertia = volume_props.MatrixOfInertia();
    out->inertia[0]      = inertia.Value(1, 1);
    out->inertia[1]      = inertia.Value(2, 2);
    out->inertia[2]      = inertia.Value(3, 3);
    out->inertia[3]      = inertia.Value(1, 2);
    out->inertia[4]      = inertia.Value(1, 3);
    out->inertia[5]      = inertia.Value(2, 3);

    // --- bounds -----------------------------------------------------------
    Bnd_Box box;
    if (optimal_bounds != 0)
    {
      // useTriangulation = FALSE. Reading the triangulation instead inflates the
      // result -- measured 14.030402 for a sphere of radius 7 against a true 14 --
      // and these bounds are a reported dimension, not a prefilter.
      BRepBndLib::AddOptimal(shape->shape, box, false, false);
    }
    else
    {
      // NOTE: plain Add is NOT reliably conservative. On a shape that already
      // carries triangulation it reads the mesh hull, which for a curved convex
      // surface is INSCRIBED: the same sphere measures 13.993560, under the true 14.
      // Anything using this as a rejection test must pad by the mesh deflection.
      BRepBndLib::Add(shape->shape, box);
    }

    // Bnd_Box::Get() returns Xmin - GetGap(), so a non-zero gap silently inflates
    // every reported dimension. Zero it before reading.
    box.SetGap(0.0);
    OCCT_REQUIRE(!box.IsVoid(), OCCT_ERR_NOT_DONE, "shape has no computable bounding box");
    box.Get(out->bbox.xmin, out->bbox.ymin, out->bbox.zmin,
            out->bbox.xmax, out->bbox.ymax, out->bbox.zmax);

    // --- counts -----------------------------------------------------------
    // Indexed maps rather than raw explorer walks: shared sub-shapes are counted
    // once, which also handles the seam-edge double-count.
    ShapeIndexedMap solids;
    TopExp::MapShapes(shape->shape, TopAbs_SOLID, solids);
    out->solid_count = static_cast<int32_t>(solids.Extent());

    ShapeIndexedMap faces;
    TopExp::MapShapes(shape->shape, TopAbs_FACE, faces);
    out->face_count = static_cast<int32_t>(faces.Extent());

    ShapeIndexedMap edges;
    TopExp::MapShapes(shape->shape, TopAbs_EDGE, edges);
    out->edge_count = static_cast<int32_t>(edges.Extent());

    // --- triangles --------------------------------------------------------
    // Reports whatever triangulation is currently cached; zero means the shape has
    // not been meshed. Deliberately does not mesh as a side effect.
    int32_t triangles = 0;
    for (int i = 1; i <= faces.Extent(); ++i)
    {
      TopLoc_Location                  loc;
      const Handle(Poly_Triangulation) tri =
        BRep_Tool::Triangulation(TopoDS::Face(faces(i)), loc);
      if (!tri.IsNull())
      {
        triangles += static_cast<int32_t>(tri->NbTriangles());
      }
    }
    out->triangle_count = triangles;

    return OCCT_OK;
    OCCT_GUARD_END()
  }

} // extern "C"
