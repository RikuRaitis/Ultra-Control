# Drawing curves and free curves (Move S)

The plot legend shows two kinds of curve that look alike but are different things:

- **Drawing: curve** is geometry from the SVG / DXF file, usually Bézier curves.
- **Free curve (Move S)** is a robot motion: the RC7 controller draws its own smooth
  curve through up to 200 pass points the app sends.

A drawing curve can only be approximated with Move S, not converted exactly. This page
explains why.

## Drawing: curve (from the file)

Any drawing segment that is not a straight line or a circular arc
([drawing.py](denso_robot_ui/plotter/drawing.py), `svg_paths` and `dxf_paths`):

- **SVG cubic Bézier** (`C` / `S`):
  B(t) = (1−t)³·P₀ + 3(1−t)²t·P₁ + 3(1−t)t²·P₂ + t³·P₃, t ∈ [0, 1].
  The curve passes through P₀ and P₃; P₁ and P₂ only pull it into shape.
- **SVG quadratic Bézier** (`Q` / `T`): B(t) = (1−t)²·P₀ + 2(1−t)t·P₁ + t²·P₂.
- **SVG elliptical arc** (`A`) with unequal radii. Equal radii make it a circular arc
  ("Drawing: arc").
- Source: W3C SVG specification, "Paths" chapter (SVG 1.1 and SVG 2).
- **DXF SPLINE** is a NURBS curve: degree, knot vector, control points and optional
  weights, or fit points. **DXF ELLIPSE** and polyline bulges also end up here.
  Source: Autodesk DXF Reference.
- ezdxf converts these DXF entities to cubic Béziers before the app sees them. As far as
  we know this is exact for ordinary cubic splines and approximate for others (ellipses,
  weighted splines). Not checked in the ezdxf source.
- After reading, the app samples every curve every 0.02 mm (`EXACT_STEP_MM`), so it
  counts as exact.

## Free curve (Move S, on the robot)

- **What is sent:** 1–200 pass points per curve (point 201 raises controller error
  26714), as joint poses, via RobSlave commands `ClrSplinePoint` 10007,
  `SetSplinePoint` 10008 and `Move S` 1003
  ([denso_client.py](denso_robot_ui/robot/denso_client.py)). The curve passes through
  every point.
- **What is unknown:** how the controller fills in the curve between points. DENSO does
  not document its free curve: not whether it interpolates in joint space or along the
  pen tip, not its end conditions, not its parameterisation. It takes no control points
  or tangents.
- **The app's stand-in** (`smooth_points` in [track.py](denso_robot_ui/plotter/track.py)),
  used for the preview, the simulation and choosing points: a cubic spline through the
  points, parameterised by chord length, with "not-a-knot" ends, or periodic ends when
  the curve closes. It is C² continuous at every point: direction and curvature are
  continuous.

## Bézier or spline?

Both are built from cubic polynomials, but they are defined differently:

| | Bézier chain (file) | Interpolating spline (Move S stand-in) |
|---|---|---|
| Passes through | only each segment's end points | every point |
| Shape set by | 2 free control points per segment | the neighbouring points (global) |
| Smoothness at joins | whatever the designer drew: corner (C⁰), same direction (G¹/C¹), ... | always C² |
| Circles and ellipses | exact if rational (weighted) | never exact |

## Why the conversion cannot be lossless

1. **Spline → Bézier is exact; Bézier → spline is not.** Any cubic spline can be
   rewritten as Bézier segments without loss. A general Bézier chain has more freedom
   (own control points per segment, corners allowed). A C² spline through a limited
   number of points cannot reproduce that exactly.
2. **Different parameters.** A Bézier advances by its own t; the spline by chord
   length. Even a single Bézier segment, reparameterised by arc length, is no longer a
   polynomial, so the spline only gets close.
3. **Circles and ellipses are not polynomials.** No cubic, Bézier or spline, draws them
   exactly. That is why circular arcs use Move C.
4. **The controller is a black box.** Its formula is undocumented, it only takes pass
   points (at most 200 per curve), and the points are joint poses: the robot's
   kinematics bend any curve between joint space and the paper.

## What the app does instead

- Only drawing curves become Move S. Straight lines stay Move L and circular arcs stay
  Move C, also where they join a curve smoothly (`runs` in
  [track.py](denso_robot_ui/plotter/track.py)). A circle is drawn with arcs; an ellipse
  is a free curve.
- It places points on the drawing curve itself, at least every 40 mm and every 45° of
  turn, and adds more wherever the stand-in spline and the drawing between two points
  are more than 0.05 mm (`SPLINE_TOLERANCE_MM`) apart. The check goes both ways: the
  curve may not leave the drawing, and it may not cut a piece of the drawing off. Each
  gap is compared only with the drawing between the same two points. Neighbouring gaps
  differ at most 3×, so the spline does not overshoot at tight bends.
- The check uses the same stand-in as the preview (periodic ends for a closed curve) and
  splits a curve over 200 points into Move S pieces exactly as the robot moves do, so
  each piece is checked as its own curve.
- On the Suunto logo at 300%, each Move S as the preview draws it against the SVG: 514
  pass points, maximum 0.048 mm, 99th percentile 0.041 mm. The earlier check let the
  preview curve leave the drawing by up to 0.42 mm.
- On the robot, Move S was measured as "about as accurate as Move C, not more"
  ([PenPlotterPlan.md](PenPlotterPlan.md)).
- The gap between the stand-in and the real controller curve cannot be computed. The
  way to measure it is to compare the actual pen track from the robot's feedback
  (orange in the view) with the drawing.
