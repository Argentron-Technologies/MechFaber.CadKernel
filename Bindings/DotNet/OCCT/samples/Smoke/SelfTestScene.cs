namespace MechFaber.CadKernel.OCCT.Smoke;

/// <summary>
/// The scene/BVH interference layer, the tessellation section path, and binary BREP.
/// </summary>
internal static class SelfTestScene
{
    private const double Pi = Math.PI;
    private static readonly Vector3d Up = new(0.0, 0.0, 1.0);

    internal static void Run(string scratch)
    {
        Interference();
        BroadPhase();
        Placement();
        Clearances();
        SelfTestSceneMotion.Run();
        SelfTestRays.Run();
        MeshSections();
        SectionMethodsAgree();
        BinaryBrep(scratch);
    }

    // ------------------------------------------------------------ overlaps

    private static void Interference()
    {
        Check.Section("scene: interference");

        using (Scene scene = Scene.Create())
        using (Shape a = Shape.Box(10.0, 10.0, 10.0))
        using (Shape b = Shape.Box(new Point3d(5.0, 0.0, 0.0), 10.0, 10.0, 10.0))
        using (Shape far = Shape.Box(new Point3d(500.0, 0.0, 0.0), 10.0, 10.0, 10.0))
        {
            Check.Equal("first part index", scene.Add(a, MeshingOptions.Default), 0);
            Check.Equal("second part index", scene.Add(b, MeshingOptions.Default), 1);
            Check.Equal("third part index", scene.Add(far, MeshingOptions.Default), 2);
            Check.Equal("scene size", scene.Count, 3);

            ScenePart part = scene.GetPart(0);
            Check.Equal("part faces", part.FaceCount, 6);
            Check.Equal("part triangles", part.TriangleCount, 12);

            // The broad-phase box is PADDED, so it must be strictly larger than the part.
            // If it is not, the padding is not being applied and the prefilter is unsound.
            Check.Greater("broad-phase box is padded", part.PaddedBounds.Size.X, 10.0);
            Check.Less("padding is small", part.PaddedBounds.Size.X, 11.0);

            (Interference[] hits, SceneStats stats) = scene.FindOverlaps();

            Check.Equal("one interfering pair", hits.Length, 1);
            Check.Equal("stats agree with the result count", stats.ResultsFound, 1);
            Check.Equal("three pairs in total", stats.PairsTotal, 3);
            Check.Equal("scene triangle count", stats.Triangles, 36);

            if (hits.Length == 1)
            {
                Check.Equal("the overlapping pair is 0 and 1", hits[0].FirstPart, 0);
                Check.Equal("...and 1", hits[0].SecondPart, 1);
                Check.Greater("faces were identified on the first", hits[0].FirstFacesHit, 0.0);
                Check.Greater("faces were identified on the second", hits[0].SecondFacesHit, 0.0);

                // The reported face index must join to the part's own face map, which is
                // the only thing that makes the result actionable rather than decorative.
                FaceInfo[] faces = a.GetFaceMap();
                Check.That(
                    "the reported face index exists in the face map",
                    faces.Any(f => f.Index == hits[0].FirstFace),
                    $"face {hits[0].FirstFace} of {faces.Length}");

                // The witness point is now recovered from the actual overlapping face pair
                // -- the minimum-distance point between their triangles -- so it lies IN THE
                // OVERLAP, x in [5, 10], not merely somewhere on the first part.
                //
                // This used to be the centroid of a triangle that took part in the overlap,
                // which a triangle spanning the whole 10 mm face satisfied with a centroid at
                // x = 3.33. The weaker claim was the honest one for that implementation; it
                // is no longer the strongest available.
                Check.Greater("witness point is inside the overlap", hits[0].At.X, 5.0 - 1e-6);
                Check.Less("witness point is inside the overlap", hits[0].At.X, 10.0 + 1e-6);
            }
        }

        // FEWER TRIANGLES THAN THE OTHER PART HAS FACES.
        //
        // This crashed w3wp in production, and it is worth stating exactly why, because the
        // shape of the mistake is reusable.
        //
        // BRepExtrema_OverlapTool::OverlapSubShapes1() is keyed by a face of part 1 and its
        // VALUE is the set of faces of PART 2 that this face overlaps -- faces, not triangles.
        // Reading that value as a triangle index into part 1's set and passing it to
        // BRepExtrema_TriangleSet::GetVertices, which does not bounds-check, returned a wrong
        // witness point whenever the index happened to be valid and took an access violation
        // whenever it did not.
        //
        // Every fixture in this suite hid it, because a box has 6 faces and 12 triangles, so
        // a face index is always a valid triangle index. This one is built so it cannot be:
        // ten separated boxes with the OVERLAPPING one last, which puts its faces at indices
        // 54-59, against a 12-triangle box. GetVertices(54) on a 12-element array is the
        // production crash, deterministically.
        using (Scene scene = Scene.Create())
        using (Shape small = Shape.Box(new Point3d(175.0, 0.0, 0.0), 10.0, 10.0, 10.0))
        {
            var boxes = new List<Shape>();

            try
            {
                // Order matters: 20 mm pitch keeps them separated, and the LAST one is the
                // only one that reaches the small box at x in [175, 185].
                for (int i = 0; i < 10; i++)
                {
                    boxes.Add(Shape.Box(new Point3d(i * 20.0, 0.0, 0.0), 10.0, 10.0, 10.0));
                }

                using Shape many = Shape.Compound(boxes);

                int first = scene.Add(small, MeshingOptions.Default);
                int second = scene.Add(many, MeshingOptions.Default);

                ScenePart smallPart = scene.GetPart(first);
                ScenePart manyPart = scene.GetPart(second);

                Check.Equal("the small part has 12 triangles", smallPart.TriangleCount, 12);
                Check.Equal("the many-faced part has 60 faces", manyPart.FaceCount, 60);
                Check.Greater(
                    "...which is more faces than the small part has triangles",
                    manyPart.FaceCount,
                    smallPart.TriangleCount);

                (Interference[] hits, _) = scene.FindOverlaps();

                Check.Equal("exactly one pair overlaps", hits.Length, 1);

                if (hits.Length == 1)
                {
                    // Both indices must be in range for their OWN part. The old code could
                    // report a second_face taken from the wrong map entirely.
                    Check.Greater("first face index is 1-based", hits[0].FirstFace, 0.0);
                    Check.Less(
                        "first face index is within the small part",
                        hits[0].FirstFace,
                        smallPart.FaceCount + 1.0);

                    Check.Greater("second face index is 1-based", hits[0].SecondFace, 0.0);
                    Check.Less(
                        "second face index is within the many-faced part",
                        hits[0].SecondFace,
                        manyPart.FaceCount + 1.0);

                    // The overlap is x in [180, 185] -- the last box only. A witness outside
                    // that is the wrong point even when it is not an out-of-range read.
                    Check.Greater("witness is in the real overlap", hits[0].At.X, 180.0 - 1e-6);
                    Check.Less("witness is in the real overlap", hits[0].At.X, 185.0 + 1e-6);

                    // And it must name a face of the LAST box, index 55-60 one-based. This is
                    // the assertion that pins the bug rather than its symptom: a face index
                    // small enough to double as a triangle index is exactly what used to
                    // make the defect invisible.
                    Check.Greater(
                        "the named face belongs to the overlapping box",
                        hits[0].SecondFace,
                        54.0);
                }
            }
            finally
            {
                foreach (Shape box in boxes)
                {
                    box.Dispose();
                }
            }
        }

        // Tolerance semantics. A 0.05 mm gap is not an overlap at tolerance 0, and IS one
        // at tolerance 0.2 -- which is what a clash report usually wants, because a
        // nominally flush joint tessellates to triangles microns apart.
        using (Scene scene = Scene.Create())
        using (Shape a = Shape.Box(10.0, 10.0, 10.0))
        using (Shape b = Shape.Box(new Point3d(10.05, 0.0, 0.0), 10.0, 10.0, 10.0))
        {
            scene.Add(a, MeshingOptions.Default);
            scene.Add(b, MeshingOptions.Default);

            Check.Equal("a 0.05 mm gap is not an overlap", scene.FindOverlaps(0.0).Results.Length, 0);
            Check.Equal("...but is within 0.2 mm", scene.FindOverlaps(0.2).Results.Length, 1);
        }

        // A part with no triangulation must fail LOUDLY. Every downstream failure here
        // reads as "found nothing", which is indistinguishable from a genuinely clean
        // assembly -- the most dangerous answer a clash detector can give.
        using (Scene scene = Scene.Create())
        using (Shape raw = Shape.Box(10.0, 10.0, 10.0))
        {
            Check.Throws<OcctException>(
                "an untessellated part is rejected", () => scene.Add(raw, options: null));
        }

        // ...and is accepted when the caller tessellated it themselves.
        using (Scene scene = Scene.Create())
        using (Shape meshed = Shape.Box(10.0, 10.0, 10.0))
        {
            using (meshed.Tessellate(MeshingOptions.Default))
            {
            }

            Check.Equal("a pre-tessellated part is accepted", scene.Add(meshed, options: null), 0);
        }
    }

    // ---------------------------------------------------------- broad phase

    private static void BroadPhase()
    {
        Check.Section("scene: broad phase");

        // Eight parts on a wide grid: every pair is separated, so the broad phase should
        // discard all 28 and the narrow phase should never run. This is the property the
        // whole design rests on -- if the rejection rate is not near 1 on scattered
        // geometry, the traversal is doing quadratic triangle work.
        using Scene scene = Scene.Create();
        var parts = new List<Shape>();

        try
        {
            for (int i = 0; i < 8; i++)
            {
                Shape part = Shape.Box(new Point3d(i * 100.0, 0.0, 0.0), 10.0, 10.0, 10.0);
                parts.Add(part);
                scene.Add(part, MeshingOptions.Default);
            }

            (Interference[] hits, SceneStats stats) = scene.FindOverlaps();

            Check.Equal("no overlaps on a scattered grid", hits.Length, 0);
            Check.Equal("28 pairs considered", stats.PairsTotal, 28);
            Check.Equal("all 28 rejected by boxes", stats.PairsRejected, 28);
            Check.Equal("nothing reached the narrow phase", stats.PairsTested, 0);
            Check.Near("rejection rate is 1", stats.RejectionRate, 1.0, 1e-12);

            // A clearance sweep with a cutoff smaller than the spacing must reject
            // everything too -- the cutoff feeds the SAME broad phase, which is what
            // keeps the two queries agreeing about which pairs are candidates.
            (Clearance[] gaps, SceneStats gapStats) = scene.FindClearances(maxDistance: 5.0);

            Check.Equal("no pair is within 5 mm", gaps.Length, 0);
            Check.Equal("and none was tested", gapStats.PairsTested, 0);

            // Widen the cutoff past the spacing and neighbours become candidates. 90 mm
            // gaps, so a 95 mm cutoff admits the 7 adjacent pairs.
            (Clearance[] near, SceneStats nearStats) = scene.FindClearances(maxDistance: 95.0);

            Check.Equal("adjacent pairs are found", near.Length, 7);
            Check.Greater("and more pairs were tested", nearStats.PairsTested, 0.0);
            Check.Less("but still not all of them", nearStats.PairsTested, 28.0);

            Check.That(
                "every gap is the 90 mm spacing",
                near.All(g => Math.Abs(g.Distance - 90.0) < 1e-9),
                string.Join(", ", near.Select(g => g.Distance.ToString("F6"))));
        }
        finally
        {
            foreach (Shape part in parts)
            {
                part.Dispose();
            }
        }
    }

    // ------------------------------------------------------------ placement

    private static void Placement()
    {
        Check.Section("scene: posing parts");

        // A 100 mm arm on a hinge at the origin, and a fixed post it will swing into.
        // At rest the arm points +X and clears the post; rotated 90 degrees it points +Y
        // and hits it. This is the shape of the fault a home-pose check cannot see.
        using Scene scene = Scene.Create();
        using Shape arm = Shape.Box(new Point3d(0.0, -5.0, -5.0), 100.0, 10.0, 10.0);
        // The post sits where the 90-degree pose ENDS UP, not where the arm sweeps through.
        // Rotating the arm 90 degrees about Z maps (x, y) to (-y, x), so it lands spanning
        // x -5..5 and y 0..100 -- near the hinge in x, not out at the arm's rest reach.
        // Placing the post at the rest reach instead gives a fixture that clashes only at
        // intermediate angles, which passes a sweep test while proving nothing about 90.
        using Shape post = Shape.Box(new Point3d(-10.0, 40.0, -20.0), 20.0, 20.0, 40.0);

        scene.Add(arm, MeshingOptions.Default);
        scene.Add(post, MeshingOptions.Default);

        Check.Equal("at rest the arm clears the post", scene.FindOverlaps().Results.Length, 0);

        BoundingBox rest = scene.GetPart(0).PaddedBounds;
        Check.Greater("at rest the arm extends along +X", rest.Size.X, 90.0);

        // Swing it 90 degrees about Z.
        scene.SetPlacement(0, Point3d.Origin, new Vector3d(0.0, 0.0, 1.0), Math.PI / 2.0);

        Check.Equal("one part needed rebuilding", scene.Refit(), 1);
        Check.Equal("and a second refit rebuilds nothing", scene.Refit(), 0);

        BoundingBox swung = scene.GetPart(0).PaddedBounds;
        Check.Greater("the swung arm extends along +Y", swung.Size.Y, 90.0);
        Check.Less("and no longer along +X", swung.Size.X, 20.0);

        Check.Equal("swung into the post", scene.FindOverlaps().Results.Length, 1);

        // The gate this exists for: a clash at 90 degrees that the rest pose misses.
        OverlapVolume buried = scene.OverlapVolume(0, 1, 64);
        Check.Greater("and the clash has real volume", buried.Volume, 100.0);
        Check.That("measured reliably", buried.IsReliable);

        // EXACT return to rest. Placement replaces rather than composes, so stepping a
        // joint through a range and back must land exactly where it started -- a composing
        // implementation drifts, and the drift is invisible until a sweep reports a clash
        // at the home pose.
        scene.SetPlacement(0, Point3d.Origin, new Vector3d(0.0, 0.0, 1.0), 0.0);
        scene.Refit();

        BoundingBox returned = scene.GetPart(0).PaddedBounds;
        Check.Near("return to rest is exact in x", returned.Min.X, rest.Min.X, 1e-12);
        Check.Near("return to rest is exact in y", returned.Min.Y, rest.Min.Y, 1e-12);
        Check.Near("return to rest is exact in z", returned.Min.Z, rest.Min.Z, 1e-12);
        Check.Equal("and it clears again", scene.FindOverlaps().Results.Length, 0);

        // Sweeping the range: 0 to 90 in 15-degree steps. Only the poses that actually
        // collide should report, and the arm must be clear again at the end.
        int posesWithClash = 0;
        for (int step = 0; step <= 6; step++)
        {
            double angle = step * Math.PI / 12.0;
            scene.SetPlacement(0, Point3d.Origin, new Vector3d(0.0, 0.0, 1.0), angle);

            if (scene.FindOverlaps().Results.Length > 0)
            {
                posesWithClash++;
            }
        }

        Check.Greater("the sweep finds clashing poses", posesWithClash, 0.0);
        Check.Less("but not every pose clashes", posesWithClash, 7.0);

        // Repeating the same sweep must give the same answer. If a pose composed, the
        // second pass would visit different geometry.
        int again = 0;
        for (int step = 0; step <= 6; step++)
        {
            scene.SetPlacement(0, Point3d.Origin, new Vector3d(0.0, 0.0, 1.0), step * Math.PI / 12.0);

            if (scene.FindOverlaps().Results.Length > 0)
            {
                again++;
            }
        }

        Check.Equal("a repeated sweep is identical", again, posesWithClash);

        // Pure translation, and ResetPlacement.
        scene.ResetPlacement(0);
        scene.SetPlacement(0, Point3d.Origin, new Vector3d(0.0, 0.0, 1.0), 0.0,
                           new Point3d(0.0, 45.0, 0.0));
        Check.Equal("translated into the post", scene.FindOverlaps().Results.Length, 1);

        scene.ResetPlacement(0);
        Check.Equal("reset clears the clash", scene.FindOverlaps().Results.Length, 0);

        Check.Throws<OcctException>(
            "an out-of-range part is rejected",
            () => scene.SetPlacement(9, Point3d.Origin, new Vector3d(0.0, 0.0, 1.0), 1.0));
        Check.Throws<OcctException>(
            "a zero rotation axis is rejected",
            () => scene.SetPlacement(0, Point3d.Origin, default, 1.0));
    }

    // ----------------------------------------------------------- clearances

    private static void Clearances()
    {
        Check.Section("scene: clearances");

        using (Scene scene = Scene.Create())
        using (Shape a = Shape.Box(10.0, 10.0, 10.0))
        using (Shape b = Shape.Box(new Point3d(20.0, 0.0, 0.0), 10.0, 10.0, 10.0))
        {
            scene.Add(a, MeshingOptions.Default);
            scene.Add(b, MeshingOptions.Default);

            (Clearance[] gaps, _) = scene.FindClearances(maxDistance: 50.0);

            Check.Equal("one gap", gaps.Length, 1);

            if (gaps.Length == 1)
            {
                // Planar faces tessellate exactly, so this is an equality and not an
                // approximation -- which makes it a real check on the triangle-triangle
                // distance rather than a loose sanity bound.
                Check.Near("gap between two plates", gaps[0].Distance, 10.0, 1e-9);
                Check.Near("witness on the first", gaps[0].OnFirst.X, 10.0, 1e-9);
                Check.Near("witness on the second", gaps[0].OnSecond.X, 20.0, 1e-9);
            }

            DistanceResult direct = scene.DistanceBetween(0, 1, maxDistance: 50.0);
            Check.Near("direct query agrees", direct.Distance, 10.0, 1e-9);

            // Beyond the cutoff the traversal stops early ON PURPOSE and reports the
            // cutoff, not the true distance. Documented, and asserted so it cannot quietly
            // start returning a real number that a caller might then trust.
            DistanceResult clipped = scene.DistanceBetween(0, 1, maxDistance: 4.0);
            Check.Near("a cutoff below the gap reports the cutoff", clipped.Distance, 4.0, 1e-12);

            Check.Throws<OcctException>(
                "a part has no clearance to itself", () => scene.DistanceBetween(0, 0));
            Check.Throws<OcctException>(
                "an out-of-range index is rejected", () => scene.DistanceBetween(0, 9));
        }

        // Overlapping parts read zero, matching Shape.DistanceTo's documented behaviour:
        // touching and interpenetrating are the same answer, and a boolean is what tells
        // them apart.
        using (Scene scene = Scene.Create())
        using (Shape a = Shape.Box(10.0, 10.0, 10.0))
        using (Shape b = Shape.Box(new Point3d(5.0, 0.0, 0.0), 10.0, 10.0, 10.0))
        {
            scene.Add(a, MeshingOptions.Default);
            scene.Add(b, MeshingOptions.Default);

            (Clearance[] gaps, _) = scene.FindClearances(maxDistance: 5.0);
            Check.Equal("overlapping parts report a gap", gaps.Length, 1);

            if (gaps.Length == 1)
            {
                Check.Near("and it is zero", gaps[0].Distance, 0.0, 1e-12);
            }
        }

        // Two spheres, where the mesh error is real and bounded. 20 mm centre distance,
        // radius 5 each, so the true gap is 10 -- and the tessellation is INSIDE the
        // spheres, so the measured gap must be slightly larger, never smaller.
        using (Scene scene = Scene.Create())
        using (Shape a = Shape.Sphere(5.0))
        using (Shape b = Shape.Sphere(5.0))
        using (Shape moved = b.Translated(new Point3d(20.0, 0.0, 0.0)))
        {
            scene.Add(a, MeshingOptions.Fine);
            scene.Add(moved, MeshingOptions.Fine);

            (Clearance[] gaps, _) = scene.FindClearances(maxDistance: 30.0);
            Check.Equal("one sphere gap", gaps.Length, 1);

            if (gaps.Length == 1)
            {
                Check.Greater("mesh gap is not under the true gap", gaps[0].Distance, 10.0 - 1e-9);
                Check.Less("and is within the deflection", gaps[0].Distance, 10.05);
            }
        }
    }

    // -------------------------------------------------------- mesh sections

    private static void MeshSections()
    {
        Check.Section("sections from the triangulation");

        const double i1 = 40.0 * 20.0 * 20.0 * 20.0 / 12.0;
        const double i2 = 20.0 * 40.0 * 40.0 * 40.0 / 12.0;

        using (Shape bar = Shape.Box(40.0, 20.0, 50.0))
        {
            using (bar.Tessellate(MeshingOptions.Default))
            {
            }

            SectionProperties s = bar.GetSectionProperties(
                new Point3d(20.0, 10.0, 25.0), Up, SectionMethod.Tessellation);

            // A prismatic section tessellates EXACTLY, so these are equalities. Nothing
            // here is approximate: the clip of a planar-faced box is the true rectangle.
            Check.NearRel("mesh section area", s.Area, 800.0, 1e-9);
            Check.NearRel("mesh I1", s.I1, i1, 1e-9);
            Check.NearRel("mesh I2", s.I2, i2, 1e-9);
            Check.NearRel("mesh Z1", s.Z1, i1 / 10.0, 1e-9);
            Check.NearRel("mesh Z2", s.Z2, i2 / 20.0, 1e-9);
            Check.NearRel("mesh C1", s.C1, 10.0, 1e-9);
            Check.NearRel("mesh C2", s.C2, 20.0, 1e-9);

            // No slab, so no thickness correction to get wrong -- the perpendicular-axis
            // theorem closes exactly rather than to a tolerance.
            Check.NearRel("mesh polar = I1 + I2", s.Polar, s.I1 + s.I2, 1e-12);
        }

        // Hollow: four separate wall strips in one plane. Each contributes its own loops,
        // and the inner loops subtract because the outward normal points into the cavity.
        using (Shape outer = Shape.Box(70.0, 88.0, 60.0))
        using (Shape core = Shape.Box(new Point3d(4.0, 4.0, -5.0), 62.0, 80.0, 70.0))
        using (Shape tube = outer - core)
        {
            using (tube.Tessellate(MeshingOptions.Default))
            {
            }

            SectionProperties s = tube.GetSectionProperties(
                new Point3d(35.0, 44.0, 30.0), Up, SectionMethod.Tessellation);

            Check.NearRel("hollow area, meshed", s.Area, (70.0 * 88.0) - (62.0 * 80.0), 1e-9);
        }

        // FAR from the origin. This is the case the boolean path failed on: a finite
        // cutting slab centred at the origin missed the part entirely and every sample
        // reported a miss, which is why 12 of 33 parts returned nothing. An infinite plane
        // has nothing to fall outside of, so this is not a fix but an absence of the
        // failure mode.
        using (Shape bar = Shape.Box(40.0, 20.0, 50.0))
        using (Shape remote = bar.Translated(new Point3d(5000.0, -3000.0, 8000.0)))
        {
            using (remote.Tessellate(MeshingOptions.Default))
            {
            }

            (SectionProperties s, double position) =
                remote.GetWeakestSection(Up, samples: 9, SectionMethod.Tessellation);

            Check.NearRel("far-from-origin area", s.Area, 800.0, 1e-9);
            Check.NearRel("far-from-origin modulus", s.ZMin, i1 / 10.0, 1e-9);
            Check.Greater("and the position is in the part", position, 8000.0);
            Check.Less("and the position is in the part", position, 8050.0);
        }

        // Rotation invariance, the defect that the principal-axis solve fixed. Shared
        // between both methods, so it must hold here too.
        using (Shape bar = Shape.Box(40.0, 20.0, 50.0))
        using (Shape turned = bar.Rotated(Point3d.Origin, Point3d.UnitZ, Pi / 3.0))
        using (Shape tilted = bar.Rotated(Point3d.Origin, Point3d.UnitZ, Pi / 6.0))
        {
            foreach ((Shape shape, string label) in new[]
                     {
                         (turned, "60-degree"),
                         (tilted, "30-degree"),
                     })
            {
                using (shape.Tessellate(MeshingOptions.Default))
                {
                }

                (SectionProperties s, double _) =
                    shape.GetWeakestSection(Up, samples: 5, SectionMethod.Tessellation);

                Check.NearRel($"{label} meshed area", s.Area, 800.0, 1e-9);
                Check.NearRel($"{label} meshed I1", s.I1, i1, 1e-9);
                Check.NearRel($"{label} meshed modulus", s.ZMin, i1 / 10.0, 1e-9);
            }
        }

        // An open shell has no closed section boundary, and every number derived from one
        // would be wrong. It must say so rather than report a plausible area -- this is the
        // one check that distinguishes "odd section" from "this was never a solid".
        using (Shape cube = Shape.Box(10.0, 10.0, 10.0))
        {
            Shape[] faces = cube.GetSubShapes(ShapeType.Face);

            try
            {
                using (faces[0].Tessellate(MeshingOptions.Default))
                {
                }

                Check.Throws<OcctException>(
                    "a non-watertight input is rejected",
                    () => faces[0].GetSectionProperties(
                        new Point3d(5.0, 5.0, 5.0), new Vector3d(1.0, 0.0, 0.0),
                        SectionMethod.Tessellation));
            }
            finally
            {
                foreach (Shape face in faces)
                {
                    face.Dispose();
                }
            }
        }

        // An untessellated shape must fail rather than silently report nothing.
        using (Shape raw = Shape.Box(10.0, 10.0, 10.0))
        {
            Check.Throws<OcctException>(
                "an untessellated shape is rejected",
                () => raw.GetSectionProperties(
                    new Point3d(5.0, 5.0, 5.0), Up, SectionMethod.Tessellation));
        }
    }

    // ------------------------------------------------- the two methods agree

    private static void SectionMethodsAgree()
    {
        Check.Section("sections: methods agree, and where they do not");

        // On a prismatic section the two must agree to within the boolean path's own
        // slab-integration noise. They share the principal-axis solve, so a disagreement
        // here means one of the two integrations is wrong, not that a convention differs.
        using (Shape bar = Shape.Box(40.0, 20.0, 50.0))
        {
            using (bar.Tessellate(MeshingOptions.Default))
            {
            }

            var at = new Point3d(20.0, 10.0, 25.0);

            SectionProperties mesh = bar.GetSectionProperties(at, Up, SectionMethod.Tessellation);
            SectionProperties exact = bar.GetSectionProperties(at, Up, SectionMethod.Exact);

            Check.NearRel("areas agree", mesh.Area, exact.Area, 1e-6);
            Check.NearRel("I1 agrees", mesh.I1, exact.I1, 1e-6);
            Check.NearRel("I2 agrees", mesh.I2, exact.I2, 1e-6);
            Check.NearRel("C1 agrees", mesh.C1, exact.C1, 1e-6);
            Check.NearRel("moduli agree", mesh.ZMin, exact.ZMin, 1e-6);
        }

        // On a CURVED outline they must NOT agree, and the direction of the disagreement
        // is the whole limitation: the clip sees an inscribed polygon, so it UNDER-reports
        // area. Quantified rather than merely documented, because a caller choosing a
        // method needs the magnitude, and because a future change that makes the mesh path
        // over-report would otherwise pass silently.
        using (Shape rod = Shape.Cylinder(10.0, 50.0))
        {
            using (rod.Tessellate(MeshingOptions.Default))
            {
            }

            var at = new Point3d(0.0, 0.0, 25.0);

            SectionProperties mesh = rod.GetSectionProperties(at, Up, SectionMethod.Tessellation);
            SectionProperties exact = rod.GetSectionProperties(at, Up, SectionMethod.Exact);

            const double trueArea = Pi * 100.0;

            Check.NearRel("the exact method gets the circle right", exact.Area, trueArea, 1e-4);
            Check.Less("the mesh method under-reports a circle", mesh.Area, trueArea);
            Check.Greater("but by less than 2 percent", mesh.Area, trueArea * 0.98);

            // A finer mesh must close the gap. If it does not, the error is not the
            // tessellation and the explanation above is wrong.
            using (rod.Tessellate(MeshingOptions.Fine))
            {
            }

            SectionProperties finer = rod.GetSectionProperties(at, Up, SectionMethod.Tessellation);

            Check.Greater("a finer mesh is closer", finer.Area, mesh.Area);
            Check.Greater("and within 0.1 percent", finer.Area, trueArea * 0.999);
            Check.Less("still never over", finer.Area, trueArea + 1e-9);
        }
    }

    // ---------------------------------------------------------- binary BREP

    private static void BinaryBrep(string scratch)
    {
        Check.Section("binary BREP");

        using Shape source = Shape.Box(40.0, 20.0, 50.0);
        using Shape drilled = Drill(source);

        double volume = drilled.Measure().Volume;

        string ascii = Path.Combine(scratch, "part.brep");
        string binary = Path.Combine(scratch, "part.bbrep");

        drilled.SaveBrep(ascii);
        drilled.SaveBinBrep(binary, withTriangles: false);

        Check.That("binary BREP written", new FileInfo(binary).Length > 0);

        using (Shape back = Shape.LoadBinBrep(binary))
        {
            Check.NearRel("binary round-trip volume", back.Measure().Volume, volume, 1e-12);
            Check.Equal(
                "binary round-trip faces", back.Count(ShapeType.Face), drilled.Count(ShapeType.Face));
            Check.Equal(
                "binary round-trip edges", back.Count(ShapeType.Edge), drilled.Count(ShapeType.Edge));
            Check.That("and it is still valid", back.IsValid);
        }

        // NOT asserting a size relationship, because it is geometry-dependent and this
        // fixture is the case that goes the "wrong" way: a plain drilled plate has tidy
        // coordinates, so ASCII comes out SMALLER (3,574 vs 5,802). On a filleted part the
        // ordering reverses hard -- 1,663,964 vs 57,709 -- because ASCII spends ~20
        // characters per B-spline pole. See --perf P4. Parse time is the reliable win, and
        // a self-test cannot assert timing without becoming a flaky benchmark.
        Check.Greater("both formats produced a file", new FileInfo(ascii).Length, 0.0);

        // The formats are not interchangeable, and each reader must SAY so rather than
        // failing with a parse error twelve megabytes in.
        Check.Throws<OcctException>(
            "the ASCII reader rejects a binary file", () => Shape.LoadBrep(binary).Dispose());

        try
        {
            Shape.LoadBinBrep(ascii).Dispose();
            Check.That("the binary reader rejects an ASCII file", false);
        }
        catch (OcctException e)
        {
            Check.That(
                "the binary reader names the right format",
                e.Message.Contains("ASCII", StringComparison.Ordinal),
                e.Message);
        }

        // Triangles can travel in the file, which removes the meshing cost from the
        // reader -- and meshing is the one cost in the pipeline that cannot be removed.
        using (drilled.Tessellate(MeshingOptions.Default))
        {
        }

        string withMesh = Path.Combine(scratch, "part-meshed.bbrep");
        drilled.SaveBinBrep(withMesh, withTriangles: true);

        using (Shape back = Shape.LoadBinBrep(withMesh))
        {
            Check.Greater(
                "triangles survive the round-trip", back.Measure().TriangleCount, 0.0);
            Check.Equal(
                "and there are the same number",
                back.Measure().TriangleCount,
                drilled.Measure().TriangleCount);
        }

        Check.Greater(
            "carrying triangles costs file size",
            new FileInfo(withMesh).Length,
            new FileInfo(binary).Length);

        // Non-ASCII paths, same as every other reader.
        string unicode = Path.Combine(scratch, "Träger_圖.bbrep");
        drilled.SaveBinBrep(unicode, withTriangles: false);

        using (Shape back = Shape.LoadBinBrep(unicode))
        {
            Check.NearRel("non-ASCII binary round-trip", back.Measure().Volume, volume, 1e-12);
        }
    }

    private static Shape Drill(Shape plate)
    {
        using Shape tool = Shape.Cylinder(4.0, 60.0);
        using Shape moved = tool.Translated(new Point3d(20.0, 10.0, -5.0));
        return plate.Subtract(moved);
    }
}
