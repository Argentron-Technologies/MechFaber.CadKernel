namespace MechFaber.CadKernel.OCCT.Smoke;

/// <summary>
/// Exact rays against the B-rep, and per-face visibility along a direction. Every answer
/// here is closed-form.
/// </summary>
internal static class SelfTestRays
{
    private static readonly Vector3d Up = new(0.0, 0.0, 1.0);
    private static readonly Vector3d Down = new(0.0, 0.0, -1.0);

    internal static void Run()
    {
        Rays();
        Visibility();
    }

    private static void Rays()
    {
        Check.Section("exact rays");

        using (Shape box = Shape.Box(10.0, 20.0, 30.0))
        {
            FaceInfo[] faces = box.GetFaceMap();

            RayHit[] hits = box.Intersect(
                [new Point3d(5.0, 10.0, -10.0), new Point3d(5.0, 10.0, 15.0), new Point3d(50.0, 50.0, 50.0), new Point3d(5.0, 10.0, 30.0)],
                [Up, Up, new Vector3d(1.0, 0.0, 0.0), Down],
                maxDistance: 100.0);

            Check.That("a ray from below hits", hits[0].Hit);
            Check.Near("the bottom face, 10 away", hits[0].Distance, 10.0, 1e-9);
            Check.Near("at z = 0", hits[0].Point.Z, 0.0, 1e-9);
            Check.Near("with the outward normal", hits[0].Normal.Z, -1.0, 1e-9);
            Check.That(
                "and a face index that joins the face map",
                hits[0].FaceIndex >= 1 && hits[0].FaceIndex <= faces.Length
                    && Math.Abs(faces[hits[0].FaceIndex - 1].Centroid.Z) < 1e-9,
                hits[0].ToString());

            Check.Near("a ray from inside reaches the top", hits[1].Distance, 15.0, 1e-9);
            Check.Near("whose normal is outward", hits[1].Normal.Z, 1.0, 1e-9);

            Check.That("a ray past the shape misses", !hits[2].Hit);
            Check.Equal("with no face", hits[2].FaceIndex, 0);

            // Starting ON the top face and going in: the default minimum distance skips the
            // face it starts on, so the first hit is the far wall -- a wall thickness.
            Check.Near("a ray starting on a face reads the wall thickness", hits[3].Distance, 30.0, 1e-9);
        }

        // A sphere: the entry point is exact, not chord-limited, and the normal is radial.
        using (Shape ball = Shape.Sphere(7.0))
        {
            RayHit[] hit = ball.Intersect([new Point3d(-20.0, 1.0, 2.0)], [new Vector3d(1.0, 0.0, 0.0)], 100.0);
            double entry = 20.0 - Math.Sqrt(49.0 - 5.0);

            Check.Near("sphere entry is exact", hit[0].Distance, entry, 1e-7);
            Check.Near("and its normal is radial", hit[0].Normal.X, hit[0].Point.X / 7.0, 1e-7);
        }

        using (Shape box = Shape.Box(10.0, 10.0, 10.0))
        {
            Check.Throws<OcctException>(
                "a zero direction is rejected",
                () => box.Intersect([Point3d.Origin], [default], 10.0));
            Check.Throws<ArgumentException>(
                "origins and directions must pair up",
                () => box.Intersect([Point3d.Origin], [Up, Up], 10.0));
        }
    }

    private static void Visibility()
    {
        Check.Section("per-face visibility");

        using (Shape box = Shape.Box(10.0, 20.0, 30.0))
        {
            FaceInfo[] faces = box.GetFaceMap();
            FaceVisibility[] fromAbove = box.VisibleFaces(Up);

            Check.Equal("one entry per face", fromAbove.Length, faces.Length);

            foreach (FaceVisibility v in fromAbove)
            {
                FaceInfo face = faces[v.FaceIndex - 1];
                string label = $"face {v.FaceIndex} (normal z {face.Normal.Z:F0})";

                if (face.Normal.Z > 0.5)
                {
                    Check.Near($"{label}: the top is fully visible", v.Visible, 1.0, 1e-12);
                    Check.Near($"{label}: and faces the viewer", v.Facing, 1.0, 1e-12);
                }
                else if (face.Normal.Z < -0.5)
                {
                    Check.Near($"{label}: the bottom is not visible", v.Visible, 0.0, 1e-12);
                }
                else
                {
                    // Edge-on and unobstructed: a zero-draft wall releases, so it is visible,
                    // and it does not face the viewer, which is how to find it.
                    Check.Near($"{label}: a side wall is visible edge-on", v.Visible, 1.0, 1e-12);
                    Check.Near($"{label}: and does not face the viewer", v.Facing, 0.0, 1e-12);
                }
            }

            FaceVisibility[] serial = box.VisibleFaces(Up, maxThreads: 1);
            Check.That(
                "one thread gives the same answer",
                serial.Zip(fromAbove).All(p => p.First.Visible == p.Second.Visible && p.First.Facing == p.Second.Facing));
        }

        // A VERTICAL through-bore: its wall runs along the pull, and the viewer sees down the
        // hole, so it releases from both sides.
        using (Shape block = Shape.Box(40.0, 40.0, 20.0))
        using (Shape tool = Shape.Cylinder(6.0, 40.0))
        using (Shape bore = tool.Translated(new Point3d(20.0, 20.0, -10.0)))
        using (Shape drilled = block - bore)
        {
            FaceInfo[] faces = drilled.GetFaceMap();
            int wall = faces.First(f => f.SurfaceType == SurfaceType.Cylinder).Index;

            Check.Greater("a vertical bore is visible from above", drilled.VisibleFaces(Up)[wall - 1].Visible, 0.99);
            Check.Greater("and from below", drilled.VisibleFaces(Down)[wall - 1].Visible, 0.99);
        }

        // A HORIZONTAL through-bore: the lower half of its wall faces up but is roofed by the
        // material above, the upper half faces down but is floored by the material below. Hidden
        // from both sides of the pull: an undercut.
        using (Shape block = Shape.Box(40.0, 40.0, 20.0))
        using (Shape tool = Shape.Cylinder(6.0, 60.0))
        using (Shape along = tool.Rotated(Point3d.Origin, Point3d.UnitY, Math.PI / 2.0))
        using (Shape bore = along.Translated(new Point3d(-10.0, 20.0, 10.0)))
        using (Shape drilled = block - bore)
        {
            FaceInfo[] faces = drilled.GetFaceMap();
            int wall = faces.First(f => f.SurfaceType == SurfaceType.Cylinder).Index;

            double above = drilled.VisibleFaces(Up, samplesPerSide: 16)[wall - 1].Visible;
            double below = drilled.VisibleFaces(Down, samplesPerSide: 16)[wall - 1].Visible;

            Check.Less("a horizontal bore is hidden from above", above, 0.02);
            Check.Less("and from below: an undercut", below, 0.02);

            int top = faces.First(f => f.Normal.Z > 0.5).Index;
            Check.Near("while the top face is still fully visible", drilled.VisibleFaces(Up)[top - 1].Visible, 1.0, 1e-12);
        }
    }
}
