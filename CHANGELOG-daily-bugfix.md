Changelog, daily-bugfix
=======================

The version of neosolve I run for my own work. When something gets in my way I
fix it, build a package from this branch, and carry on.

The operations this fork adds are the reason I use it: fillet, chamfer, shell,
loft, sweep and STEP are what make SolveSpace something I can build parts with,
and the native kernel cannot do them. Most of the work below is sewing up the
seam between the two kernels, and where a fix belongs upstream in SolveSpace it
goes there instead.

`CHANGELOG.md` beside this file is upstream's, up to the SolveSpace release this
branch is based on.

Where it stands
---------------

Modelling and display are in good order. Across the 190 sketches I model with,
every one loads, regenerates and renders, and the ones that still come out
invalid are invalid in upstream SolveSpace too.

STEP export works for OpenCASCADE models, which it did not before, and so do the
mesh and 2d exports, the section included. The weak spot is keeping a fillet on
the same edges after you edit an earlier sketch, see `Known limits`.

Unreleased
----------

* Boolean and NURBS fixes from SolveSpace after 3.3, picked rather than merged:
  the sketch refactor that came with them conflicts with the OpenCASCADE code
  and waits for the next release. Surfaces that meet tangent, trim curves on
  curved patches, skewed extrusions and helical sweeps now come out whole. In
  this build they show on native shapes such as a helix; without OpenCASCADE
  they cover everything.
* STEP export from the native kernel wrote every face boundary the wrong way
  round and declared a schema that does not hold its colours. OpenCASCADE based
  programs fixed it on import, a strict reader would not. Export of an
  OpenCASCADE model is unchanged.
* The test suite fails 1 check instead of 15. The saved files were compared
  with the tessellation an OpenCASCADE group saves for linking, and four
  reference images had been captured without labels and edges that are drawn
  now. The one left is a real bug, see `Known limits`.

[daily-2026-12-20](https://github.com/0xSeren/neosolve/releases/tag/daily-2026-12-20)
-------------------------------------------------------------------------------------

The first release from this repository. It also holds what was released on
dodox1/neosolve as
[daily-2026-10-02](https://github.com/dodox1/neosolve/releases/tag/daily-2026-10-02),
[daily-2026-10-11](https://github.com/dodox1/neosolve/releases/tag/daily-2026-10-11) and
[daily-2026-11-22](https://github.com/dodox1/neosolve/releases/tag/daily-2026-11-22).

* Based on SolveSpace 3.3. The upstream fixes that used to be picked one by one
  are merged now. Later upstream changes come in by merge where they can, and
  are picked where a merge would drag in work that is not ready. New from
  3.3: every face of a `.ttc` font collection is listed and can be used. A face
  other than the first is saved as `name.ttc#1`, which older SolveSpace and
  neosolve do not find, and they draw an X in place of the text.
* The window title says neosolve, not SolveSpace.

* A circular edge can be picked for a fillet or a chamfer. Clicking one used to
  report that the selection held no edge, because matching recognised straight
  edges only; the way round it was to select the face instead. Reported as issue
  #1.
* neosolve installs beside SolveSpace on Linux. Every file the package put on the
  system was named solvespace, so a package manager refused to have both and you
  had to remove the one you already use. It is neosolve and neosolve-cli now,
  with its own resources, desktop entry and icons, and the solver library as
  libnslvs. A .slvs still offers both programs to open it. Reported as issue #2.
* A missing imported STEP can be located, the way a missing linked sketch can.
  It used to be dropped without asking, the sketch built on it was deleted with
  everything after it, and saving made that permanent.
* Regenerate All reads an imported STEP again, so a changed file shows up
  without reopening the model.
* A failed import says why. A .step written by Export 3d Wireframe holds no
  solid, and the message now says so instead of only that it failed.
* A fillet, chamfer, shell, loft or sweep that OpenCASCADE builds broken is
  marked: the bad faces show as naked edges and the group says so. It used to
  report success and hand on an invalid solid. A slightly different size often
  goes through.
* Changing an angle a long way, 60 degrees to 30, no longer leaves the sketch
  unsolved with its points thrown far apart. Taken from SolveSpace, their
  #1247.
* The faces of an imported STEP can be clicked, and Sketch on Face fills a
  sketch with the face's outline as ordinary lines, arcs and curves you can
  dimension against. It used to offer only a box around the part.
* Sketch -> Section of Imported Solids cuts the visible imports with the active
  workplane and drops the section into the sketch.
* Export 2d Section cuts through an OpenCASCADE solid. It used to give only the
  outline of a face lying in the plane, and an empty file anywhere else.
* Faces stay pickable after editing a sketch that follows an extrude, and past
  a group whose solid is suppressed. A suppressed import is hidden everywhere,
  not only from the first extrude on.
* Undoing the deletion of a sketch keeps it in its workplane. It used to switch
  to drawing in 3d, which SolveSpace does too.
* An imported STEP set to assemble is a reference: shown and pickable in every
  later group, never merged into your part, and exported beside it unless
  suppressed. It used to vanish at the first extrude. Sketch on Face always
  draws its outline.
* A sketch on a face takes its axes from the way the part lies, so a bottom
  face no longer draws x upwards and a side face is not turned a quarter.
* Sketch in New Workplane on a selected face puts the plane on the face from
  any group.

[daily-2026-09-30](https://github.com/dodox1/neosolve/releases/tag/daily-2026-09-30)
------------------------------------------------------------------------------------

### Solid modelling

* STEP export works for anything built with OpenCASCADE, which is most models,
  and gives cleaner files than the native writer: a cone comes out as one
  conical surface rather than ten spline patches.
* A link or a helix after an extrude keeps the solid instead of deleting it from
  that group onwards. Ten millimetres of a real part had been missing from every
  export of it.
* An imported STEP goes where you put it. Its placement was applied only when
  there was already another solid to combine it with, so the first imported body
  sat at the coordinates of its own file from the next group onwards. Union,
  difference and intersection against an imported solid all work now.
* Opening a file no longer deletes a sketch made on an imported solid. The
  workplane's reference entities were not rebuilt before the first regeneration,
  so the sketch was pruned as dangling and everything after it went too - and
  saving made it permanent.
* A fillet or chamfer keeps the edges you chose when the file is reopened. They
  are saved now.
* A profile inside a profile comes out as a hole.
* A revolve of a full turn no longer leaves a seam, so booleans against it work.
* A two-sided extrude or revolve is built half each way around its sketch.
* A loft uses every contour of both profiles and keeps their holes.
* A fillet can be asked for by selecting a face, which is also the only way to
  reach a circular edge. The face is remembered as geometry, so it survives
  editing the sketch.
* Sketches are solved after undo, redo, paste, deleting a request, opening a
  file and creating a group. They were not before, so degrees of freedom froze
  and a contour you had just opened still reported itself closed.
* The chord tolerance works, and neighbouring faces of different size no longer
  tear the mesh between them.

### It now tells you when something did not work

* A fillet, chamfer or shell OpenCASCADE could not build marks the group and
  says what it tried, rather than producing a group that does nothing.
* A face the mesher gave up on is named and its boundary drawn, rather than
  leaving a hole you find at the printer.
* Asking for a fillet with something other than an edge selected reports it,
  instead of quietly rounding the whole solid.

### Display

* An OpenCASCADE solid draws its edges. It drew none at all, and the 2d exports
  lost them too.
* Rounded corners draw as one surface rather than showing every tessellation
  facet.
* The crown of a revolve shades evenly.
* A sketch with one contour inside another draws without dark wedges. The
  triangulation behind them is removed: it was wrong on any non-convex outline,
  and slower than what it replaced.
* Moving the mouse over the model no longer aborts the program.

### Files

* A file you were sent can no longer write anywhere in memory through a linked
  sketch, or hang the program with an STL claiming four billion triangles.
* A missing linked image no longer kills `solvespace-cli`. One sketch in ten
  here died that way, and all of them are fine once loading survives.

### Speed

* Extruding a patterned sketch is linear, not quadratic: a 22 by 20 grille went
  from 1 minute 10 seconds to 10 seconds.
* A laser cuts a third fewer duplicated contours.

### Housekeeping

* About says neosolve, links here rather than to solvespace.com, and names
  OpenCASCADE as its licence asks.
* CI is green on all three platforms, and Linux compiles the OpenCASCADE code,
  which no job did before.
* Regression tests for extrude with a hole, two-sided extrude and revolve,
  outlines, and the triangulator.

### Taken from SolveSpace

* The solver called good constraints incompatible once a sketch passed about
  three metres. Now about 77 km.
* Constraints the solver could not satisfy were deleted instead of reported.
* Several crashes and uninitialized reads.

Known limits
------------

* **Export 2d Section cuts the OpenCASCADE part of a model only.** A helix or a
  linked part is included only where it has a face lying in the plane, as in
  SolveSpace.
* **A section plane lying exactly on a face** draws that face's outline along
  with the cut, including edges between faces in that plane. Move the plane
  slightly to get a clean section.
* **A STEP with several bodies imports as one.** They share one placement and
  the faces of one can hide another's. Split the file beforehand if you need
  them apart.
* **Fillet and chamfer edges are stored by position**, so editing an earlier
  group can move them or make the bevel fail. Pick them again if it does. Faces
  are safe.
* **A workplane made on a face does not rotate with it.** One built from two
  edges and a point does.
* **A linked part arrives as a frozen mesh, not as geometry.** A part built with
  fillet, chamfer, shell, loft or sweep saves no surfaces, only triangles, so in
  the assembly its curves stay as coarse as they were when that part was saved
  and do not refine with the chord tolerance. Operations you add after the link
  are unaffected and work normally.
* **A linked part does not combine with a body built here.** Difference does not
  cut and the linked part is not drawn at all; union draws both, which looks like
  it worked, but they are two overlapping bodies rather than one. Assemble is the
  mode that behaves as intended for a linked part. None of them deletes your
  model any more, which is what they used to do. **The way round it is to export
  the part to STEP and Import it instead of linking**: an imported solid is real
  geometry and union, difference and intersection all work against it. You give
  up the live link.
* **Loft takes two profiles only**, pairs contours by nearest centre, has no
  ruled option and cannot loft to a point.
* **Filleting every edge is all or nothing**, and the default 1 mm ignores the
  size of the part. Try a smaller radius or fewer edges.
* **A fillet follows tangency, not the edge you picked.** It takes the whole run
  of edges tangent to each other through that one, so a rounded rectangle rounds
  its entire perimeter at once. To leave a corner out, keep it sharp in the
  sketch; the run then stops there. This is how OpenCASCADE's fillet works and
  not a choice neosolve makes.
* **A sweep result is never checked**, so impossible geometry gives a broken
  solid rather than a message.
* **Upstream SolveSpace cannot open a file containing these operations.** Files
  using only extrude, lathe and revolve open there normally.
* **Exports are not reproducible**; the tessellation is threaded. Set
  `OMP_NUM_THREADS=1` if you need the same bytes twice.
* **A sketch that used to solve after changing an angle can occasionally fail
  now.** The solver change taken for SolveSpace #1247 helps more sketches than
  it hurts, but the one from their #1105 no longer goes from 35 degrees to 20
  or 5. Upstream SolveSpace behaves the same.
* **Assemble fuses OpenCASCADE bodies into one.** An extrude, lathe or revolve
  set to assemble, and a step and repeat of one, is merged as a union, so bodies
  that should stay apart become one solid and the overlap between them is not
  shown. A STEP export then holds one body instead of several.
* **The test suite fails 1 check**, the assemble bug above. Built without
  OpenCASCADE it fails 14, because the reference files hold OpenCASCADE faces.
  See issue #13.
