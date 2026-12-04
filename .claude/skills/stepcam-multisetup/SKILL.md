---
name: stepcam-multisetup
description: Program a part for CNC milling with stepCAM, especially parts that need more than one setup (machine the top, turn it over or onto its side, machine again). Use when asked to make G-code / CAM / toolpaths for a STEP part, plan setups or workholding, or check what a setup leaves. Inputs - a STEP file (always), optionally the part's CadQuery source and an engineering drawing (drawingeditor JSON and/or SVG).
---

# Programming multi-setup parts with stepCAM

stepCAM turns a STEP part into G-code for a 3-axis mill. You drive it from
Python (`python/stepcam.py`), never by writing `.stepcam.json` job files by
hand: those are an internal format (face indices, derived data). The job
files the API writes are for a person to open and check in the app.

## 0. Before you start

- Python with CadQuery: on this machine `~/cq-editor/bin/python`. Run scripts
  from the repository root with `sys.path.insert(0, "python")`.
- The `stepcam` program: `cargo build --release`, then point at it with
  `STEPCAM=$PWD/target/release/stepcam`. **Always set `STEPCAM`**: another,
  older `stepcam` on the PATH (e.g. `/usr/bin/stepcam`) wins otherwise and
  may not know newer options.
- Tool table (defaults; the user's machine may differ - ask, or read their
  settings JSON and pass `settings_file=`): end mills T1 Ø1×3, T2 Ø1.5×6,
  T3 Ø2×12, T4 Ø3×17, T5 Ø3.175×17 (Ø × flute length); ball noses T31–T36
  (Ø1, 1.5, 2, 2.5, 3, 3.175; Rough and Finish only); thread mills T11–T16
  (M2–M6); engraving bits T21–T23 (30/60/90°). A cut deeper than a tool's
  flute length is an error.

## 1. Read the inputs

- **STEP** (always): load it as the `Program` part. Look at its faces with
  CadQuery (snippet below) to see which way each feature faces.
- **CadQuery source** (if given): read it for design intent (which features
  matter, what is a hole vs a pocket). You may pass the CadQuery object to
  `Program` instead of the STEP; selectors then work the same way.
- **Drawing JSON** (drawingeditor, if given): read it as data before planning
  and write down: datums (A, B, C...), toleranced dimensions (and which
  features they belong to), surface-finish callouts, hole and thread
  callouts (e.g. M3×6, Ø4 H7), material, and notes (deburr, chamfers, "no
  tool marks on face X"). The schema is not fixed here: inspect the file,
  find those items, and say what you found and could not find.
- **Drawing SVG** (if given): a picture; look at it to check your reading of
  the JSON and the part. Don't parse geometry out of it.

## 2. Plan the setups

Group the part's features by the direction a tool must come from (only from
above, +Z, in each setup):

```python
import cadquery as cq
from collections import defaultdict
part = cq.importers.importStep("part.step")
by_dir = defaultdict(list)
for f in part.faces().vals():
    if f.geomType() == "PLANE":
        n = f.normalAt()
        key = max(("+X", n.x), ("-X", -n.x), ("+Y", n.y), ("-Y", -n.y), ("+Z", n.z), ("-Z", -n.z), key=lambda t: t[1])[0]
        by_dir[key].append((round(f.Center().z, 3), round(f.Area(), 1)))
    elif f.geomType() == "CYLINDER":
        by_dir["cyl"].append((f.Center().toTuple(), f.radius() if hasattr(f, "radius") else None))
bb = part.val().BoundingBox()
print(bb.xlen, bb.ylen, bb.zlen); print(dict(by_dir))
```

Rules of thumb:
- **As few setups as possible**; usually top (`up="+Z"`) then turned over
  (`up="-Z"`). Side setups (`"+X"`, `"-X"`, `"+Y"`, `"-Y"`) for holes or
  pockets in the sides.
- **Datums first**: cut the drawing's datum faces/features in setup 1 and
  locate later setups off them (the G-code origin on those faces; register
  features below). Toleranced or fine-finish faces: Finish op, small
  `stock_to_leave` in Rough, and ideally in the setup that also holds their
  datum.
- **Workholding between setups** - the part must still be held when setup 1
  ends:
  - leave a skin: Rough/Finish `bottom_z` a little above the part bottom
    and `overcut=0`; the next setup (turned over) removes the skin; or
  - mill tabs (`tabs(...)`), cut off by hand or in a later setup - never on
    a face the drawing marks as critical; or
  - Register (`register(style=...)`): dowel holes (`"holes"`) or the stock
    cut to a rectangle round the part (`"tabbed_rectangle"` / `"rectangle"`)
    for square reference edges to turn it over against. Register is always
    cut last in its setup.
  - Rough with `inside_only=True` clears pockets but not round the outside.
  stepCAM warns "no mill tabs" for any Rough that cuts round the outside;
  that is expected when you deliberately leave a skin, but say so.
- **Threads/holes** from callouts: `thread(holes)` (M2–M6), else pocket/bore.

## 3. Write the program

```python
import sys; sys.path.insert(0, "python")
from stepcam import Program

prog = Program("part.step", stock=(6, 6, 1), settings={"spindle_rpm": 12000})
top = prog.setup("top")                       # as modelled, +Z up
top.face(">Z", tool=5)
top.rough(tool=4, stock_to_leave=0.2, bottom_z=-7.0, overcut=0)
top.finish(tool=4, bottom_z=-7.0)
bot = prog.setup("bottom", up="-Z")           # turned over about X
bot.rough(tool=4, stock_to_leave=0.2)
bot.finish(tool=4)
res = prog.generate("out/part")               # simulates every setup
print(res.summary())
```

- In **each setup** the part's top is at Z0 and its bounding box corner at
  X0 Y0 (so Z values are negative). Selectors are in the setup's
  coordinates: `">Z"` is whatever faces up in that setup.
- `stock=` applies to the first setup (box sizes added to the part, or a
  stock model). Every later setup starts from the stock the one before it
  left (`<name>-<k>-<setup>-after.stl`), turned to suit.
- A setup is a `Job`: `face`, `pocket`, `profile`, `rough`, `finish`,
  `thread`, `thread_alike`, `engrave`, `tabs`, `omit`, `register`, `manual`.
  Their parameters are in the docstrings of `python/stepcam.py` (`help(Job.rough)`).
  Notable: `stock_to_leave`, `bottom_z`, `overcut` (≤ 0, Z offset below the
  bottom), `inside_only`, `strategy` ("standard" / "adaptive" / "mixed"),
  `z_step` (Finish), `tool` (a tool number).
- Per-setup origin/rapids: `prog.setup(..., origin_xy="bottom_left",
  origin_z="stock_top", rapid_above=10)`.

## 4. Check, fix, repeat

`res.summary()` lists each setup's program and simulation, then every face of
the part still not done. Check, in this order:
1. `res.ok`, then each setup's errors and warnings (`res.setups[k].warnings`).
2. **Gouges**: `simulation["gouged_cells"]` must be 0 in every setup.
3. **Events**: rapids through material, cuts deeper than the flutes - must be
   none; fix the op (tool, depth, start_z, rapid plane).
4. **Faces** (`res.faces`, in the part's own coordinates), by `status`:
   - `done` - cut to within the tolerance in some setup (`done_in`).
   - `partial` - reached and mostly cut. On a pocket or step wall this is
     usually the cutter's radius left in square inside corners (left ≈ the
     wall height near the corners): fine unless the drawing needs sharp
     corners (then a smaller tool or a note). With `stock_to_leave` and no
     Finish, everything stays partial/not cut by that amount.
   - `not cut` - a tool can reach it but no operation cut it: add one.
   - `not reached` - no setup can get a tool to it from above (underside,
     side holes, undercuts): add a setup facing it, or report it can't be
     milled on 3 axes.
5. Compare with the drawing: toleranced faces finished (`done`), threads
   present, nothing critical left `partial`.

Iterate until all of that holds or you know why not.

## 5. Report to the user

- The plan: setups (which side up, how it is held), and per setup the ops
  and tools, with the drawing items each one serves.
- The files: per setup `.nc`, `.stepcam.json` (open with `stepcam
  <file>.stepcam.json` to look and simulate), and the stock STL.
- The check results: gouges, events, warnings, faces left and why.
- Any assumption (tool table, material, workholding, unread drawing items).

**Never** call the G-code ready to run. Say it needs checking by a person in
stepCAM's simulator and on the machine (zeroing each setup, an air cut).

## Limits to keep in mind

- The simulator and the carried-over stock are height maps: one height per
  cell (≈ stock size / `detail`, default 300). They can't show undercuts,
  and hollows that end up underneath after turning the part over count as
  solid stock: later setups may cut some air there (safe, slower). Near-
  vertical faces are measured from beside them, to about a cell.
- No collision checks for holders, fixtures or vise jaws; tabs and skins are
  your responsibility.
- 3 axes only: anything not reachable from straight above in some setup
  can't be cut.
