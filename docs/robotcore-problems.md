# URDF problems view (robot.core)

When a URDF or xacro file finishes loading, the viewer checks the design and
lists what it finds in the **Problems** panel (toolbar button with a count).
On the robot itself (`ProblemOverlay.js`):

- Parts with problems glow red (error), amber (warning) or blue (note); errors
  and warnings pulse. Everything else fades out (**Fade the rest**). A mesh
  that is far too large (a millimetre mesh with scale 1) is drawn see-through
  so it does not hide the robot.
- A label floats over each problem part and each joint with problems
  (**Labels**). Click a label to frame that part.
- A joint with problems gets a ring around its axis, a centre of mass outside
  its link gets a magenta dot and a line from the link, and overlapping
  collision shapes get a filled box.
- Hovering a part, a ring, a dot, an overlap box or a label shows a tooltip
  with each problem, its severity and a one-line fix (`ProblemHints.js`).
  Hovering looks through faded parts and see-through meshes.
- A banner over the view gives the counts and says how many problems are not
  tied to a part (such as a transmission naming a missing joint).

Click a row to highlight the link (a joint row highlights its child link) and
frame it. **Check again** reruns the checks at the current joint pose.

All of this lives in `src/robotcore/`, so merging upstream robot_viewer stays
simple. `main.js` only creates the panel and calls it on `modelReady`, and
`URDFAdapter` keeps the expanded URDF text on the model (`model.sourceXML`).

## Checks

| Layer | File | What it checks |
| --- | --- | --- |
| Structure | `URDFChecker.js` | A port of robotBuilder's `urdf.util.validateRobot` with the same messages: names, materials, joint types, origins, axes, limits, mimic, the link tree (roots, loops, two parents), inertials (mass, positive definite, triangle inequality), geometry, missing meshes, transmissions and gazebo references. A few viewer-only notes: axis not unit length, zero joint range, link with a visual but no collision. |
| Geometry | `GeometryChecks.js` | Needs the loaded 3D robot. Centre of mass outside the link's own shapes; inertia more than 10x off a solid box of the link's size and mass; link or mesh size that suggests millimetres vs metres; collision shapes of non-adjacent bodies overlapping at the current pose (links joined by fixed joints count as one body). Skipped while the tree has more than one root, because urdf-loader assembles such a tree wrongly. |
| robot.core | `ProblemReport.js` | Reads `<robot>.issues.json` if it was dropped with the URDF and merges it in. Repeats of the same message are shown once. |

## Issue format

Every check, and the robot.core sidecar, uses one shape:

```json
{
  "severity": "error",
  "code": "joint-axis-zero",
  "message": "Joint 'shoulder' has a zero axis.",
  "joint": "shoulder",
  "source": "viewer"
}
```

- `severity`: `error`, `warning` or `info`.
- `code`: a stable short id (kebab-case).
- `message`: a full sentence for people.
- Target, any of: `link` (one link), `joint` (one joint), `links` (several links,
  such as the roots of a split tree or two overlapping links). These drive the
  click-to-highlight and the 3D outlines.
- `point` (optional): `[x, y, z]` in the link's frame, used for the COM dot.
- `source`: `viewer` or `robot.core`. The sidecar's own `source` is ignored and
  set to `robot.core`.

The sidecar file is either `{ "issues": [ ... ] }` or a bare array, named after
the URDF (`werobot_rover.urdf` -> `werobot_rover.issues.json`) and dropped
together with it.

## Tests

`tests/robotcore/urdf-problems.test.js` (run with `pnpm test`) loads
robotBuilder's example rover (no problems expected), a broken arm with known
mistakes, and a version with a valid tree for the geometry checks, and checks
the sidecar merge. `tests/robotcore/problem-overlay.test.js` loads
robotBuilder's bad arm example (`buildBadArmRobot`) and checks that each
problem lands on the right part, every check has a fix hint, the colours,
fading, labels and markers, the hover tooltip (including through the
see-through camera mesh) and that clearing restores every material.
