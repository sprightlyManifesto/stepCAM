# stepCAM

Generates G-code for a 3-axis mill from STEP models: facing, pocketing, profiling, roughing, engraving, and helical boring + thread milling of M2–M6 holes, with a simulator.

    cargo run --release

**Deploying:** `cargo build --release` makes one self-contained program, `target/release/stepcam` (`stepcam.exe` on Windows), that can be copied to another machine and run. The user guide and fonts are built in.

- **Windows:** the C runtime is linked in (see [.cargo/config.toml](.cargo/config.toml)), so it needs no Visual C++ runtime installed. It is a GUI program, so no console window opens. Started from a terminal, its command-line output (usage, errors, `stepcam batch`) goes to that terminal. The prompt comes back straight away, so use `start /wait stepcam ...` in cmd to wait for it. It needs an OpenGL graphics driver, which Remote Desktop and some virtual machines lack.
- **Linux:** it runs on distributions with a glibc at least as new as the one it was built on. Build on the oldest one you need to support.
- **Linux desktop:** `./install-desktop.sh` adds stepCAM to the app grid with its icon, so it can be pinned to the dock and offered for STEP files; without it GNOME shows a cog. Give it the program's path if it isn't `target/release/stepcam`, or use `--uninstall` to remove it. The icon is [assets/stepcam.svg](assets/stepcam.svg).

**CadQuery scripting:** [python/stepcam.py](python/stepcam.py) builds step milling jobs from a CadQuery script, including parts made in several setups (`Program`, see [python/example_setups.py](python/example_setups.py)); the [stepcam-multisetup skill](.claude/skills/stepcam-multisetup/SKILL.md) lets an AI assistant plan and check them. It covers every Step Milling operation, and tabs and faces are picked with CadQuery selectors (see *Scripting from CadQuery* in the guide, and [python/example.py](python/example.py)).

The user guide is [docs/user-guide.md](docs/user-guide.md). It is also built into the app: click **❓ Help** (top right) or press **F1** to open it at the section for the current tab, with a contents list and search.

- **Tools & Settings** tab: Z heights, feeds/speeds (including the thread milling spindle speed, boring and threading feeds), and the editable tool tables (end mills and the thread mill for each size). **Save settings… / Load settings…** store all of it as a JSON file.
- **Fewer non-cutting moves** within each operation: holes are bored nearest-next and threaded in reverse (starting where boring ended), engraving goes to the nearest letter outline next and enters it at its nearest point, profiles and pockets start near where the tool is, and roughing cuts each layer's regions and outlines nearest-first. Roughing hops between cuts stay low (0.5 mm above the layer above) when they only pass over ground cleared on the layer above, instead of going up to the retract height.
- **Estimated run time** is shown next to the G-code line count. Every move speeds up and slows down at the **max acceleration** (default 200 mm/s²) up to its feed, or the **rapid rate** (default 3000 mm/min) for G0; both are set on the Tools & Settings tab. Corners slow down as on a typical controller (junction deviation 0.01 mm), so smooth paths keep their speed. Tool changes and spindle spin-up are not counted.
- Hole depth = thread length + 1 pitch. Threads are milled bottom-up (G03, climb) from
  Z = top − length, so they stop one pitch above the bottom of the hole.
- Tools (defaults, all editable): cutters T1–T5 (1x3, 1.5x6, 2x12, 3x17, 3.175x17), thread mills T11–T16 (M2…M6), engraving bits T21–T23 (tapered: 30° / 60° / 90° included angle with a 0.1 / 0.2 / 0.3 mm tip flat, each with a max depth). Add, remove and renumber end mills or change their Ø / flute length; operations using a tool follow the edit. Tool numbers must be unique across both tables.
- Each thread milling item bores all its holes first, then threads them.
- Jobs saved with the old Thread Milling tab still load: their thread groups become thread milling items in the operations list, with their typed locations.

## Step Milling tab

- **Import STEP…** loads a part (B-rep faces built from lines, circles, ellipses and B-splines; loose
  wire edges too). Flat faces are shaded; cylindrical, conical, spherical, toroidal, B-spline and linear-extrusion faces are meshed and shaded too (other surface types show as edges only). Inch files are scaled to mm.
- **Click** highlights a surface or an edge loop/chain; **Esc** clears it. **Right-click** opens the menu:
  - flat surface facing +Z → **Face** (clear everything above it inside the part's outside profile offset outwards by half the tool diameter) or
    **Pocket** (clear inside its outer boundary; inner loops ignored unless "keep islands" is ticked)
    or **Engrave text** (the tool centre follows the letter outlines, *depth* into the surface, in
    *depth per pass* steps). Options: text (several lines allowed), capital height, font (built-in
    Sans / Mono or **Browse…** for any .ttf / .otf), tool (an engraving bit or an end mill; the
    groove width at full depth is shown), left / center / right and top / center /
    bottom alignment, X / Y of the anchor point from the centre of the surface (default: where you
    right-clicked) and the text angle about the anchor (default: reading left to right in the
    current view, to the nearest 90°).
  - sloped flat surface (tilted but still facing upwards) → **Pocket**: cut down in depth-per-pass
    levels; at each level the area where the surface is below that level is cleared and its walls are
    cut to size (finish pass), leaving the slope as steps. Vertical and downward-facing surfaces have
    no milling operations. Curved surfaces can be picked (for highlighting) but have no surface operations; Rough follows them.
  - cylindrical hole → **Add to thread milling**: **Ctrl+click** (Cmd on macOS) holes to select
    several (Ctrl+click a selected hole to drop it), then right-click one of them. This adds a
    thread milling item to the list (thread, hole start Z, thread length, descent angle,
    milling cutter, locations), bored and
    thread milled in the step program. Locations come from the hole centres, start Z from the top
    of the hole, the size from the closest tap-drill or major Ø (M2–M6, within 0.3 mm; a tap-drill
    match wins, so Ø5 is M6), and the length from the modelled depth (blind holes: depth − 1 pitch,
    so the hole depth matches; through holes: the full depth). Holes of different size, top or
    depth become separate items. **Thread mill all alike holes** (same menu) does the same for
    every hole in the model with the right-clicked hole's Ø, depth and blind / through type,
    skipping holes that already have a thread milling item. Only full, vertical holes qualify - not bosses, slot ends, corner
    fillets or bores of other sizes. Mill tabs are not applied to these cycles.
    Every other operation leaves a thread-milled hole alone, wherever the items are in the list:
    its volume (thread major Ø, from the hole start Z down to the hole bottom) counts as solid for
    Rough, is an island in Pockets that contain it, and any other cut that would reach into it
    lifts over it at the hole start Z (like a mill tab). Untick the thread item to cut the hole
    with the other operations again.
  - any edge → **Add mill tab** (rectangle: width along the edge tangent, depth across it, Z height up
    from the edge). Every cut lifts over the tab, allowing for the cutter radius.
- Pocket strategies: **Standard** (offset passes) or **Adaptive clearing** (trochoidal loops). Entry styles:
  helix, zigzag or plunge. Roughing leaves the *finish pass* amount on the walls, then a climb-milled
  finishing pass cuts them to size at each depth.
- `testdata/pocket_block.step` is a sample part (made by `testdata/make_step.py`).

## Simulator tab

Plays a program against the stock and shows the material being cut away.

- **Simulate:** the step milling program, the thread milling program, or any G-code file (**Open G-code…**; tools are looked up in the tool tables).
- **Stock** is the step milling stock, or a box round the cutting moves (thread milling stock top = the groups' start Z). Tick **Custom stock** to type the box in.
- The stock is a height map with up to 150 / 300 / 500 / 800 cells along its longer side (**Detail**). Each move sweeps the real tool shape through it:
  - end mills and thread mills as flat cylinders;
  - engraving bits as cones with their tip flat.

  Arcs are followed to within 0.002 mm.
- **Playback:**
  - ⏮ ⏪ ▶/⏸ ⏩ ⏭ (Home, ←, Space, →, End): start, previous move, play/pause, next move, end.
  - The time slider scrubs, and **Speed** runs from 0.1× to 2000× machine time. Machine time comes from the run-time estimate, so the clock matches it.
  - Jumping back restores a saved snapshot instead of re-cutting from the start.
- **3D view:** shaded stock (uncut stock tan, cut surfaces bright, cut-through floor dark), the tool with its flutes and shank, and the path. **Path: All** shows what is still to come faintly, **Done** shows only the path cut so far. **Rapids / Milling / Threading** checkboxes show or hide each kind of move.
- **G-code panel:** follows playback (**Follow**). Clicking a line runs the simulation to the end of that line's move.
- **Machine panel:** time, line, tool, rapid / feed, X Y Z and material removed.
- **Compare with model** (step milling):
  - Colours the cut against the model's top surface: green within ±tolerance (default 0.02 mm), yellow to orange for stock left, red for gouges.
  - Gives the share of the part at size, the most stock left and any gouge depth.
- **Warnings**, listed as the simulation reaches them (click one to go there):
  - rapid (G0) moves through material;
  - cuts deeper than the tool's flute length. This includes walls beside the tool that stand higher than the flutes.
  - unknown tool numbers;
  - G20 / G91 (inch or incremental programs are not simulated).

## G-code ↔ 3D view

Click any line in the G-code listing (or move through it with the arrow keys)
and the move that line produces is highlighted in cyan in the 3D view of the
current tab — a hollow dot marks where the move starts, a filled dot where it
ends. Lines without motion (comments, tool changes, M codes) highlight nothing.
Esc clears the highlight.

## Placing the model (Step Milling)

Right-click any flat surface of the imported model:

* **Set Z…** (surfaces normal to Z) - type a Z (default 0) and press Apply or
  Enter; the whole model moves up or down so that surface sits at that Z.
* **Lay flat on this surface** - rotates the model so the surface faces down
  (as if resting on the table on it), keeps the part's XY centre, and puts the
  new top at Z0. Use Set Z afterwards to put it anywhere else.
* **Reset placement** - back to the STEP file's own coordinates.

The placement is saved in the job. Existing operations follow the model:
Face/Pocket depths, boundaries and Start Z move with their surface, tabs move
and turn with the part. Operations whose surface no longer faces +Z (or tabs
on an edge that became vertical) are disabled and listed in the status bar.

## Edge operations (Step Milling)

Right-clicking an edge (which selects its loop or chain) offers:

* **Pocket** - (closed, level loops) the same pocket operation as on a surface,
  bounded by the edge loop. The floor Z is editable.
* **Profile** - cut along the edges. *Tool position*: **on centre line** (tool
  centre follows the edges, any chain), **inside** or **outside** (tool offset
  by its radius so the cut edge lies on the edges; closed loops only). Climb
  milled: outside runs CW, inside CCW. Each depth level ramps down along the
  path at the ramp angle, then makes a full pass at depth; open chains ramp
  back and forth. Tabs are lifted over as usual.
* **Add mill tab**.

Default depths come from the solid: an edge on a rim (part outline, pocket or
hole top) cuts from that edge down to the bottom of the adjoining walls; an
edge on a floor cuts from the top of its walls down to it; a free wire cuts
1 mm deep. Edit Start Z / Bottom Z in the operation as needed.

## Stock (Step Milling)

The **Stock X / Y / Z** inputs under the Step Milling heading define the raw
material, drawn as an orange wire box in the 3D view:

* **Offset** ticked (default, all 0 = stock is the part's bounding box): the
  values are added to the part's bounding box - X and Y split evenly over both
  sides, Z added on top.
* **Offset** unticked: the values are the absolute stock size, centred on the
  part in XY.
* **Part in stock**: Bottom (default; part on the stock base, extra on top),
  Middle (extra split above and below) or Top (part top at the stock top,
  extra underneath). The stock box moves round the part; the part stays put.

Toggling Offset converts the values so the stock itself does not change. The
resulting size and stock top Z are shown next to the inputs, with a warning if
the stock is smaller than the part.

Facing clears everything above its surface inside the part's outside profile, offset outwards by half the tool diameter (plus *Extra past outline*). New operations that cut from
the top of the part start at the stock top, and operations whose Start Z is at
the stock top follow it when the stock changes.

## G-code origin (Step Milling)

The **G-code origin** row sets program zero:
- **XY:** Model 0, or the stock's centre, bottom left, bottom right, top left or top right.
- **Z:** Model 0, stock top or stock base.
- **X / Y / Z values:** typing one makes that axis Custom.

Right-click a wall, a flat surface, a straight edge along X or Y, a vertical edge, or a vertical hole to put the origin there. Right-click the origin marker for the presets.

Every X / Y / Z in the step milling G-code is written relative to the origin directly (no G10 / G53 / work offsets). The 3D views and the Simulator stay in model coordinates, and only the origin marker shows where it is.

## Rapid plane (Step Milling)

Step milling sets its own rapid plane: **Rapid plane** in the G-code origin
card (default +10 mm) is added to the highest point of the stock or the part,
whichever is higher, and the resulting Z is shown next to the input. It
follows stock and model changes automatically.

## Finishing (Step Milling)

**➕ Finish** (next to ➕ Rough) adds wall finishing after roughing:
- **Laps:** at every Z step (default 0.1 mm, plus every flat floor and the top and foot of every slope), from the part top down to the part bottom, one climb-milled lap round each part wall at tool radius + stock to leave (default 0). Nothing else is cut.
- **Links:** laps of the same wall on consecutive layers join with a short feed. Other moves retract, then come down to one roughing layer above the lap.
- **Warning:** a Finish with no enabled Rough before it in the list shows a warning, which batch mode and the Python `job.finish()` also report.

## Roughing (Step Milling)

**➕ Rough** (top of the Operations list) adds a roughing operation that
works layer by layer from the stock top (Start Z) down to the part bottom
(Bottom Z):

* Every layer clears everything down to that height except the part, inside
  the part's outside profile (seen from above) offset outwards by half the
  tool diameter: pockets, holes, open steps such as the area above a flange,
  and a band round the part just wide enough for the cutter to run round its
  outer walls. Stock further out (e.g. the corners of a square block around a
  round part) is left. The part's walls are the clearing's islands, climb
  milled at each layer.
* If the stock is taller than the part, roughing first faces it down to the
  part top + stock to leave (climb milled, in layer-height steps) over the
  same band - the outside profile offset outwards by half the tool diameter;
  the layers below carry on from there.
* Sloped and curved surfaces are followed: at each layer only the part of
  the surface above the layer (plus stock to leave) is kept, so slopes,
  domes, fillets and chamfers are roughed down in steps and the outside
  profile steps in and out with them. Curved surfaces of a type that can't
  be meshed still count as solid up to their highest point.
* **Layer height** sets the layer spacing; extra layers are added at every
  flat floor and at the top and foot of every sloped or curved surface, so they are
  roughed to their depth.
* **Clear voids** (default on): pockets, steps and counterbores - anything
  with a face below it - are always cleared. Unticked, holes that go right
  through the part are not cleared, only profiled (CCW, climb, at tool
  radius + stock to leave inside the hole wall), so the core can drop out;
  exterior contours are still profiled.
* **Overcut Z** (default 0) carries the last layer this far below Bottom Z,
  e.g. to cut the part free from the stock.
* **Stock to leave** stays on all walls and floors for later Face / Pocket /
  Profile finishing ops.
* Strategy (standard / adaptive), entry (helix / zigzag / plunge), stepover,
  feed, speed and ramp angle work as for pockets. Climb milled.
  * With **adaptive** (default stepover 20 %), the band round the outside profile is widened by the trochoid loops' diameter (0.8 × tool Ø). The stock facing covers the same band and ends with a lap round its edge.
  * **Narrow bands** (one island, like the band round the outside profile) get one pass per layer down the middle, each loop as wide as the band there. Wider areas get rings of loops from the walls.
  * Whatever the loops leave (middles of wide areas, square corners) is cleared with standard passes.
* **Finish each layer** (default on): a contour pass round the part's walls after each layer is cleared (not the band's outer limit). Untick it to clear only.

The part is seen from above: flat up-facing surfaces count at their Z,
sloped or curved surfaces at their highest point (so material is left
rather than gouged), and undercuts are not reachable. The op follows stock,
model placement and part changes automatically.
