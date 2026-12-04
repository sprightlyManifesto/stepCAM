# stepCAM User Guide

stepCAM turns a part into G-code for a 3-axis CNC mill. It imports a STEP model and machines it from above with facing, pocketing, profiling, roughing, engraving and thread milling (helical boring and thread milling of M2 to M6 holes).

The **Simulator** tab plays the program against a block of stock, so you can check it before it goes near the machine.

All units are millimetres. Programs are climb milled throughout, for a spindle turning clockwise (M3).

## Getting started

A typical step milling session:

1. On **Tools & Settings**, check that the tool table matches the tools in your machine. The tool numbers must match the machine's tool table.
2. On **Step Milling**, click **📂 Import STEP…** and open your part.
3. Place the part. Right-click its bottom face and choose **Lay flat on this surface**, or use **Set Z…** to put a surface at a chosen height.
4. Set the **Stock** size, for example 2 mm extra on every side.
5. Add operations. **➕ Rough** is usually first, and **➕ Finish** after it cleans up the walls. Then right-click surfaces and edges to add facing, pockets, profiles, engraving and thread milling.
6. Open **Simulator**, press ⏭ and check the result. Look for red gouges and for warnings.
7. Check the G-code file name at the top right of the Step Milling tab and click **💾 Save G-code**.
8. Open **🗂 Job ▾** next to it and click **💾 Save** to keep the whole job for later.

The G-code updates by itself whenever you change something, so there is no Generate button.

## The window

- **Tabs** along the top: **Step Milling**, **Manual**, **Nest**, **Simulator** and **Tools & Settings**. There is also a **❓ Help** button, which opens this guide (F1 does the same).
- **Status bar** along the bottom: status messages on every tab. On the Step Milling tab it also shows the G-code line count and the **Estimated run time**, or the errors that stop the program being generated.
- **Job and G-code files** are at the top right of the Step Milling tab:
  - **🗂 Job ▾:** the job file's name, with **📂 Load** and **💾 Save**.
  - The **G-code file** name, with **💾 Save G-code**.
- **G-code panel** on the right: the step milling program (not on the Manual tab, which is its own editor).
  - **📋 Copy** puts the whole program on the clipboard.
  - Click a line, or move through the lines with the arrow keys, to highlight its move in the 3D view.
- **3D view:** see the next section.

### Moving around the 3D view

- **Left-drag:** orbit.
- **Right-drag or middle-drag:** pan.
- **Scroll:** zoom in or out at the cursor.
- **Double-click:** fit everything in view.
- **Iso / Top / Front / Side / Fit** buttons: standard views.
- The small X / Y / Z arrows in the corner show which way the axes point.

### Toolpath colours

- **Red, faint:** rapid moves (G0).
- **Blue:** milling, including boring holes for threads.
- **Orange:** threading.
- **Pink:** the Register op's cuts (its holes or the rectangle round the job), so they stand apart from the milling. Its **Register** checkbox shows when the program has a Register op.
- **Cyan:** the move of the G-code line you clicked. A hollow dot marks where it starts, a filled dot where it ends.

The checkboxes above the view switch each kind on or off. **Esc** clears the selection and the highlight.

## Jobs and files

- **Job file** (`.stepcam.json`): the whole job, which includes:
  - step milling operations;
  - stock;
  - model placement;
  - machining settings and tool tables;
  - the path of the STEP file.

  **Load** opens the job and re-imports the STEP model from that path. Keep the STEP file where it was, or re-import it. Thread groups in jobs saved with the old Thread Milling tab become thread milling items in the operations list, with their typed locations.
- **Command line:** `stepcam part.stepcam.json` opens a job, and `stepcam -model part.step` (or `--model`, `-model=part.step`, or just `stepcam part.step`) imports a STEP model at start-up, as **Import STEP** does. Both can be given: the job is opened, then the model is loaded into it (a different model from the job's clears its operations).
- **G-code file:** the step milling program. Saving is refused while the program has errors.
- **File names:** importing a STEP file names the G-code file `<step name>.nc` and the job file `<step name>.stepcam.json`, in the folders they already point to. Loading a job names the G-code file after the job's STEP file; the job file keeps its name. You can still type any name.
- **Settings file:** **💾 Save settings… / 📂 Load settings…** on the Tools & Settings tab store only the machining settings and tool tables. Use this to share one tool table between jobs.

Typed paths are relative to the folder stepCAM was started from.

## Step Milling tab

The tab, from the top:

- **Header:** **📂 Import STEP…** on the left; the job and G-code files on the right.
- **Setup** strip (click its title to fold it away): three cards.
  - **Part:** the model's name and size, and the turn/tilt controls for the part.
  - **Stock:** box or STEP model, its size, and the turn/tilt controls for the stock.
  - **G-code origin:** program zero and the rapid plane.
- **Operations** on the left, the **3D view** in the middle and the **G-code** on the right.

### Importing a model

**📂 Import STEP…** reads `.step` / `.stp` files:

- **Surfaces:** flat, cylindrical, conical, spherical, toroidal, B-spline and extruded surfaces are shaded. Other surface types show as edges only.
- **Wires:** loose wire edges in the file are shown in purple and can be used for profiles.
- **Units:** inch files are converted to millimetres.

The status bar shows how many faces and edges were read.

### Selecting

- **Click** a surface or an edge to highlight it. Clicking an edge selects the whole loop or chain it belongs to.
- **Ctrl+click** (Cmd on macOS) cylindrical holes to select several. Ctrl+click a selected hole again to drop it.
- **Right-click** opens the menu for whatever is under the cursor. The menu shows what the item is, for example *Flat surface at Z5* or *Cylinder Ø6 (hole)*, and the operations that suit it.
- **Esc** clears the selection.

### Placing the model

Right-click a flat surface:

- **Set Z…** (surfaces facing straight up or down only): type a Z and press **Apply** or Enter. The whole model moves up or down so that the surface sits at that Z.
- **Lay flat on this surface:** turns the model so this surface faces down, as if the part were resting on the table on it. The part keeps its XY centre and its new top ends at Z0.
- **Reset placement:** back to the coordinates in the STEP file.

The placement is saved in the job, and the operations follow the model:

- Depths, boundaries and Start Z move with their surfaces.
- Tabs move and turn with the part.
- An operation whose surface no longer faces up is switched off and listed in the status bar.

### Stock

Set the raw material with the **Stock X / Y / Z** inputs. It is drawn as an orange wire box.

**⟲ [90°] ⟳** in the Stock card turns the stock left (anticlockwise, seen from above) or right by the angle in the middle (90° by default). A box stock turns about the part's centre in 90° steps, so its X and Y sizes swap. A STEP model stock turns about its own centre by any angle.

The turn controls form a cross round the angle: **⟲** and **⟳** either side, **▲** above and **▼** below, and **↺** in the top-right corner. **▲** and **▼** tilt the stock about the X axis by the same angle (▲: the +Y side up). A box stock tilts in 90° steps, so its Y and Z sizes swap. A STEP model stock tilts about its own centre by any angle. **↺**, shown for a STEP model stock, puts its turn and tilt back to 0 and keeps its shift.

- **Offset** ticked (the default): the values are added to the part's bounding box. X and Y are split over both sides and Z goes on top. All zeros means the stock is exactly the part's box.
- **Offset** unticked: the values are the absolute stock size, centred on the part in XY.
- **Part in stock:** where the part sits in the stock's height.
  - **Bottom** (the default): the part sits on the stock base, and the extra stock is on top, to be faced off.
  - **Middle:** the extra is split evenly above and below.
  - **Top:** the part's top is at the stock top, and the extra is underneath.

  The part stays where it is in model coordinates and the stock box moves round it. With the G-code origin at the stock top or base, program zero moves with it.

Switching Offset converts the numbers so the stock itself doesn't change. The resulting size and stock top are shown, with a warning if the stock is smaller than the part.

New operations that cut from the top start at the stock top, and follow it when you change the stock.

#### A STEP model as the stock

Pick **STEP model** instead of **Box** to use another file as the stock, for example a casting, a forging, or the part as it came off an earlier setup. Choose the file in the dialog that opens. It can be a STEP file, or an STL such as the stock an earlier setup left (written by the scripting API's `Program`, see *Several setups* under Scripting). Its edges are drawn in orange instead of the wire box.

- **Coordinates:** the stock model is read in the same coordinates as the part's STEP file, and the part's placement is applied to it as well, so it lays flat, turns and moves with the part. Export both from the same CAD assembly and they line up.
- **Shift X / Y / Z** moves the stock model from there. **Centre on part** shifts it so it is centred on the part in X and Y, with its base level with the part's.
- **Stock box:** the stock model's bounding box takes the box's place for everything that uses it: the stock top that operations start from, the rapid plane, the G-code origin presets and the nest. A warning shows if the part pokes out of the stock model.
- **Roughing** only cuts where the stock model has material. On each layer it clears the material above that layer, plus a tool diameter (and the stock to leave) past its edge, so the tool fits round a thin skin and cuts out past it. Air is left alone, such as a pocket that is already cast. Stock facing works the same way. The other operations cut as usual.
- **Simulator:** starts from the stock model's shape, its top surface seen from above, instead of a full block. On the Nest tab, every copy starts as its own stock model.
- **Change…** picks another file. **Box** goes back to the box stock.

The stock model's path is saved with the job and loaded again when the job is opened. The simulator works from above, so an undercut in the stock model counts as solid down to the base.

### Rapid plane

**Rapid plane** in the G-code origin card (default +10 mm) is added to the highest point of the stock or the part, whichever is higher. The resulting Z is shown next to the input. All rapids between cuts and all tool changes happen there.

### G-code origin

The **G-code origin** card sets program zero, the point that is X0 Y0 Z0 in the step milling G-code. Every X, Y and Z in the program is written relative to it. The offset is applied to the numbers directly: no G10, G53 or work-offset codes are used, so set your machine's work zero on the same point of the stock.

- **XY:** **Model 0** (the model's own zero) or a point of the stock seen from above: **Stock centre**, **Stock bottom left** (the default), **Stock bottom right**, **Stock top left** or **Stock top right**. Bottom is −Y and left is −X.
- **Z:** **Model 0**, **Stock top** (the default) or **Stock base**.

  New jobs take these modes from the **G-code origin (new jobs)** setting on the Tools & Settings tab. A job you open keeps its own.
- In the **Part** card, **⟲ [90°] ⟳** turns the part left (anticlockwise, seen from above) or right about the G-code origin, by the angle in the middle (90° by default). Its operations, tabs and a STEP model stock turn with it, and the stock box is worked out again round it.
- **▲** above and **▼** below the angle (the same cross as the Stock card's) tilt the part about the X axis by the same angle (▲: the +Y side up). The tilt keeps the part's XY centre and its top where they were. Its operations follow, as when it is laid flat; ops that no longer fit, such as edges that are no longer level, are turned off with a warning.
- **↺** (top right of the cross) puts the part back as it is in the STEP file, in its own orientation and position.
- **X / Y / Z:** where the origin is, in model coordinates. The stock presets follow the stock when it changes. Typing a value makes that axis **Custom**.

You can also set it from the model by right-clicking:

| Right-click | Menu entry | Sets |
|---|---|---|
| A flat wall facing ±X | **Set origin X** | X at the wall |
| A flat wall facing ±Y | **Set origin Y** | Y at the wall |
| A flat surface facing up or down | **Set origin Z** | Z at the surface |
| A straight edge along X | **Set origin Y** | Y at the edge |
| A straight edge along Y | **Set origin X** | X at the edge |
| A vertical edge | **Set origin X Y = this corner** | X and Y at the corner |
| A vertical hole or boss | **Set origin X Y = centre** | X and Y at its axis |

Setting one axis from the model leaves the other where it was. For example, pick the front wall for Y and the left wall for X.

The origin is drawn in the 3D view as a small X / Y / Z triad with a ringed dot. Right-click the dot for a menu of the presets. The 3D views and the Simulator always show the part, the stock and the toolpaths in model coordinates, so changing the origin moves only the marker and the numbers in the G-code.

### The operations list

Operations run from the top of the list down.

- **Checkbox:** include the operation in the program, or leave it out.
- **Click** an operation to open its settings and highlight it in the 3D view.
- **⬆ / ⬇:** reorder. **🗑:** remove.

Every operation has a **Tool** (from the tool table), **Feed** (mm/min) and **Speed** (rpm). Cuts are climb milled, and the order within each operation keeps non-cutting moves short.

## Step milling operations

### Rough

**➕ Rough** at the top of the operations list adds roughing. It clears the material layer by layer, from **Start Z** (the stock top) down to **Bottom Z** (the part bottom).

- **Where it cuts:** each layer clears everything down to that height except the part. This covers pockets, holes, open steps such as the area above a flange, and a band round the part just wide enough for the cutter to run round its outside walls. The band is the part's outline seen from above, offset outwards by half the tool diameter. Stock further out, such as the corners of a square block round a round part, is left alone.
- **Walls:** the part's walls are profiled at every layer.
- **Outside** (Standard strategy): where the band round the part's outside is just one cutter wide, each layer is a single pass round the part at the wall contour, always the same way round: **Climb** (default, clockwise with M3) or **Conventional**. Wider areas outside, such as above a flange, are still cleared with offset passes first.
- **Order:** each area is cut all the way down before the next: the band round the outside through all its layers, then each pocket, step or hole in turn. A layer is cut only once the cuts above it are done. Going down an area, the tool stays on the floor it has just cleared: it feeds across to the next layer's start, or goes straight down where it stands, instead of lifting out. Moves to another area travel 0.5 mm above the deepest layer cleared all along the way, and go up to the retract height only when no layer is clear.
- **Stock facing:** if the stock is taller than the part, roughing first faces it down to the part top (plus stock to leave) over the same band. The row shows the Z range, or *none*. **Facing** picks its pattern, as for the Face op (see Face below). Except with Spiral, a lap round the band's edge follows the facing.
- **Slopes and curves:** sloped and curved surfaces (fillets, chamfers, domes) are followed. They are roughed down in steps, and the outline steps in and out with them.
- **Tool:** an end mill, or a ball nose from the ball nose table (listed below the end mills). With a ball nose, each layer's paths allow for the ball's round end: on sloped and curved surfaces (a cylinder lying on its side, fillets, domes) it gets in closer than an end mill of the same Ø, without cutting into the part. It still leaves steps between layers, so use a smaller **Layer height** to follow curves more closely. It also leaves scallops between passes on floors, and a fillet of its radius at the foot of vertical walls. A Finish after it allows for that fillet when it rapids down. Only Rough and Finish ops take a ball nose; the others show an error.
- **Layer height:** the spacing of the layers. Extra layers are added at every flat floor and at the top and foot of every sloped or curved surface, so each one is roughed to its depth.
- **Stepover:** % of the cutter Ø between passes.
- **Stock to leave:** left on all walls and floors for finishing operations. The default is 0.
- **Clear voids** (default on): pockets, steps and counterbores are always cleared. When unticked, holes that go right through the part are only profiled round their wall, so the core can drop out.
- **Overcut Z:** a Z offset for the last layer from Bottom Z. The default, **-0.5**, cuts 0.5 mm below the part bottom so the outside profile goes cleanly through the stock (hold the part with mill tabs). Set it to 0 to stop at Bottom Z.
- **Strategy:** **Standard** (concentric offset passes) or **Adaptive clearing** (trochoidal loops). Choosing adaptive sets the stepover (its advance per loop) to 20 % if it was still at the standard 40 %. Switching back restores 40 %.
  - With adaptive clearing, the band round the outside profile is widened by the loops' diameter (0.8 × tool Ø), so the outside profile is cut with trochoidal loops too instead of a full-width slot. Facing covers the same wider band and finishes with a lap round its edge.
  - **Narrow bands**, such as the one round the outside profile (an area with one island whose loops would be no wider than 1.6 × the standard 0.4 × tool Ø): one pass per layer down the middle of the band, each loop as wide as the band there. This replaces a ring of loops along each side. The advance is scaled so the cut on the longer outer side stays at the stepover.
  - **Wider areas:** rings of loops spaced 1.4 × tool Ø apart from the walls, because one loop as wide as the area would mostly cut air.
  - **Leftovers:** whatever the loops leave (along the middle of wide areas, square corners a band's loop can't reach) is cleared first with standard passes at 40 % stepover.
- **Mixed** strategy: only the very outermost loop, round the band's outer edge against the uncut stock, is cut with adaptive clearing's trochoidal loops. Everything else is cut with standard offset passes at the stepover (default 40 %), first, inside out: the rest of the band round the outline, and the pockets, steps and cleared through holes inside the part. The outer loop's trochoids advance at half the stepover (20 %). The band is widened for the loops as with adaptive clearing. This avoids slotting the outer edge full width at a fraction of adaptive clearing's time.
- **Warning:** a Rough with **Inside only** off, in a job with no enabled mill tabs, shows "⚠ no mill tabs". Roughing round the outside down to the part's base cuts it free of the stock. Add mill tabs, or tick Inside only.
- **Inside only** (default off): no band round the outside profile, so the part's outside walls are not cut. Use it when the stock is already the part's size, or when the outside is cut by another operation. Everything inside the part's outline seen from above is still roughed: the stock above the part (faced over the outline only), pockets and holes, and fillets and chamfers on the outside edges. Along a fillet or chamfer the cutter runs up to one tool radius past the outline, so a band narrower than the tool is still cleared to the edge. Next to a vertical outside wall nothing is cut. Strips inside the outline narrower than 0.2 mm are left.
- **Finish each layer** (default on): after clearing each layer, a climb-milled pass round the part's walls at tool radius + stock to leave. This cleans up the scallops that adaptive clearing leaves. The outer limit of the band is not a wall and is left out. Untick it to clear only.
- **Entry:** **Helix**, **Zigzag** or **Plunge**. **Ramp angle** is the helix or zigzag angle.

Roughing sees the part from above, so undercuts can't be reached. Hops between cuts stay low (0.5 mm above the layer above) when they only pass over ground already cleared. Otherwise they go up to the retract height.

### Finish

**➕ Finish**, next to **➕ Rough**, adds wall finishing. It goes after the roughing ops in the list. At every layer, from the part top (**Start Z**) down to **Bottom Z**, it runs one climb-milled lap round each of the part's walls at the tool radius. Outside walls are cut clockwise, and pocket and hole walls anticlockwise. Nothing else is cut, so roughing has to clear the stock first.

- **Z step:** the height between laps, 0.1 mm by default. Extra laps are added at every flat floor and at the top and foot of every slope, as for Rough.
- **Stock to leave:** left on the walls. The default 0 cuts them to size.
- **Tool, Feed, Speed.** The tool can be a ball nose. Its laps allow for the round end, as in Rough, so with a fine Z step it follows sloped and curved surfaces (a cylinder on its side, fillets, domes) closely: within about 0.1 mm on a Ø5 cylinder with a Ø2 ball at 0.1 mm steps. A ball nose can't reach into the corner at the foot of a vertical wall, so it leaves a fillet of its radius there.
- **Warning:** a Finish with no enabled Rough above it in the list shows "⚠ no Rough op before this Finish". It would meet the full stock everywhere except the walls.

Slopes and curves are finished in Z steps, so they are left with cusps up to the step height. Curved walls keep the 0.06 mm margin that roughing also keeps from them to cover the model mesh. Each wall is finished all the way down before the next, and its laps on consecutive layers are joined by a short feed. Moves to another wall go up to the retract height, then come back down to one roughing layer above the lap (or to the Finish's Start Z without a Rough before it).

### Face

Right-click a flat surface that faces up and choose **Face**. Facing mills everything above that surface flat, down to it, in **Depth per pass** steps. It only cuts inside the part's outside outline offset outwards by half the tool diameter, and not out to the whole stock.

- **Pattern:** how the area is covered:
  - **Unidirectional:** rows all cut in +X (climb), stepping towards −Y, lifting and coming back between rows.
  - **Zigzag** (default): rows alternately +X and −X, stepping over at depth without lifting. Quicker, but every other row is conventional milling.
  - **Spiral:** loops following the area's edge, from the outside in, stepping in at depth (climb). Anything the loops leave along the middle of narrow parts is cleared at the end with loops of its own.
  - **Square spiral:** rectangles shrinking from the area's bounding box, outside in (climb), ending with a line down the middle. Where the area isn't rectangular, the rectangles are cut only where they fall inside it.
- **Extra past outline:** goes this much further out (default 0).
- **Stepover:** % of the cutter Ø between rows or loops. The spirals use at most 70 %, so the inner corners of their loops are still covered.
- **Start Z:** the top of the material, which follows the stock top.

Where the outline splits a row or loop, the tool only stays low between the pieces if it passes over ground already faced.

### Pocket

Right-click a flat surface that faces up and choose **Pocket**. The pocket clears the area inside the surface's outer boundary, down to the surface.

- **Islands:** inner loops, such as bosses in the pocket, are ignored by default and the whole area is cleared. Tick **keep N inner loop(s)** to leave them standing.
- **Strategy / Entry / Ramp angle / Stepover:** as for Rough.
- **Finish pass:** the amount left on the walls by the clearing passes. A climb-milled finishing pass then cuts the walls to size at each depth.
- **Depth per pass**, and **Start Z** (the top of the material).

You can also make a pocket from a closed, level loop of edges (right-click an edge, then **Pocket**). Its **Pocket floor Z** can then be edited.

**Sloped surfaces:** a flat surface that is tilted but still faces upwards can be pocketed too. Pocketing goes down in depth-per-pass levels. At each level it clears where the surface is below that level and cuts the walls to size, leaving the slope as steps. The row shows the Z range and the number of levels. Vertical surfaces, surfaces facing down and curved surfaces have no surface operations, but Rough follows them.

### Profile

Right-click an edge (which selects its loop or chain) and choose **Profile** to cut along it. **Tool position** sets where the tool runs:

- **on centre line:** the tool centre follows the edges. This works on any chain, open or closed.
- **inside / outside:** the tool is offset by its radius, so the edge of the cut lies on the edges. Closed loops only. **Direction** picks **Climb** (default: clockwise outside the loop, anticlockwise inside it, with M3) or **Conventional**, and every layer runs that way round.

On a closed loop each depth level is one lap: it ramps down at the **Ramp angle** in the first part of the lap and carries on at depth (more laps only if the ramp is longer than the loop). The next layer's ramp takes out what this one's left, and after the last layer the ramp's length is cut again at full depth. Open chains ramp back and forth, so their passes alternate direction.

The default depths come from the model:

- an edge on a rim (outline, pocket or hole top) cuts down to the bottom of the walls next to it;
- an edge on a floor cuts from the top of its walls down to it;
- a loose wire cuts 1 mm deep.

Change **Start Z** / **Bottom Z** if you need different depths. **Overcut Z** (default **-0.5**) takes the last pass that far below Bottom Z, so a profile round the part bottom cuts right through; set it to 0 to stop at Bottom Z.

### Engrave text

Right-click a flat surface that faces up and choose **Engrave text**. The tool centre follows the outlines of the letters.

- **Text:** one line of text per line.
- **Height:** the height of the capital letters.
- **Depth** below the surface, and **Depth per pass**.
- **Font:** built-in **Sans** or **Mono**, or **Browse…** for any `.ttf` / `.otf` file.
- **Tool:** an engraving bit or an end mill. **Line width** shows how wide the groove is at the surface. A tapered bit cuts wider the deeper it goes.
- **Horizontal align / Vertical align:** where the text sits relative to the anchor point. **Top** puts the top of the capitals on the anchor, and **Bottom** puts the baseline of the last line on it.
- **X / Y:** the anchor point, measured from the centre of the surface. It defaults to where you right-clicked.
- **Angle:** the text direction, anticlockwise from +X, turned about the anchor. It defaults to reading left to right in the current view, rounded to the nearest 90°. Turn the view before right-clicking to get the text the right way up.

Plunges run at half the feed.

### Thread milling from the model

Right-click a cylindrical hole and choose **Add to thread milling**. Ctrl+click several holes first to include them all. This adds a thread milling item to the operations list, filled in from the model:

- **Locations:** the hole centres. They are re-taken when the model moves.
- **Hole start Z:** the top of the hole.
- **Thread:** the closest match to the hole Ø, within 0.3 mm. A tap-drill match wins over a major-Ø match, so a Ø5 hole becomes M6.
- **Thread length:**
  - blind holes: the modelled depth minus one pitch, so the bored depth matches the model;
  - through holes: the full depth.

Holes with a different size, top or depth go into separate items.

An item's fields:

- **Thread:** M2, M2.5, M3, M4, M5 or M6.
- **Hole start Z:** the top of the material at the holes. All hole geometry is below it.
- **Thread length:** how deep the thread goes, from 0 to 100 mm.
- **Descent angle:** the helix angle while boring.
- **Milling cutter:** the end mill that bores the hole. Only cutters smaller than the tap-drill hole can be chosen.
- **Locations:** one per line, as `x, y` or `X10 Y20`.

How the holes are cut:

- **Hole depth:** the thread length plus one pitch.
- **Boring:** the hole is bored to the tap-drill Ø with a helix, in rings set by **Boring ring stepover** on Tools & Settings.
- **Threading:** the thread mill goes to the bottom of the thread and climbs out with G3, so the thread stops one pitch above the bottom of the hole.
- **Order:** an item's holes are all bored first, then all threaded. Boring visits the holes nearest-next, and threading runs the same route backwards, starting where boring ended.
- **Speeds and feeds:** the thread milling spindle speed, boring feed and threading feed are set on Tools & Settings.

**Thread mill all alike holes** (same menu) does this for every hole in the model with the same Ø, depth and blind or through type. Holes that already have a thread milling item are skipped.

Only full, vertical holes qualify. Bosses, slot ends, corner fillets and bores of other sizes don't.

**Other operations leave thread-milled holes alone**, wherever the items are in the list. The thread's volume (its major Ø, from the hole top down to the hole bottom) counts as solid:

- Rough treats it as part of the part.
- Pockets treat it as an island.
- Any other cut lifts over it.

Untick the thread item and the hole is cut by the other operations again. Mill tabs don't apply to thread milling.

### Register holes

**➕ Register** at the top of the operations list adds registration round the job, so the stock can be turned over and put back in the same place. It sits outside the normal order: it always stays at the end of the operations list and is always cut last, after every other operation. It has no ⬆ ⬇ arrows, and it moves to the end in jobs saved with it elsewhere. **Type** picks what it cuts:

- **Holes** (default): four holes at the rectangle's corners, for example for dowel pins. The settings below are for holes.
- **Tabbed rectangle:** the stock is cut to the rectangle (**Size X** × **Size Y**, round **Centre**). Its size starts as the part's size rounded up to the next 10 mm in X and Y, for example 70 × 50 round a 60 × 40 part, and stays when you switch between the two rectangles. The cut gives square reference edges to flip it against. It is cut as an outside profile: the tool runs outside the rectangle, climb milled, ramping in at the **Ramp angle**, **Depth per pass** at a time, at the **Feed**. A mill tab at the middle of each side holds it in the sheet. The tabs are 1 mm wide (along the cut), 1 mm high and 10 mm deep (across the cut) by default, standing on the stock bottom (**Tab bottom Z**). All four sizes are in the op's details. The tab depth must be at least the cutter Ø so the tab bridges the cut.
- **Rectangle (no tabs):** the same cut, right through.
- **The stock with a rectangle:** while an enabled Register op cuts either rectangle, a box stock grows to take it. It gets room for the rectangle, the cut outside it and as much again past that (two cutter Ø each side). The stock you had is remembered: switching back to Holes, turning the op off or deleting it puts it back. Changes to the stock while it is grown are dropped then. A STEP model stock is left as it is.

The warning below also applies to the rectangles: it shows if the rectangle doesn't go round the part's footprint.

- **Pattern:** the holes sit at the corners of a rectangle, **Spacing X** × **Spacing Y** centre to centre (100 × 100 by default, and again when you switch back to Holes), round **Centre** (the stock centre by default). The details list the four hole positions. When the part moves (placement), the centre moves with it.
- **Hole Ø:** 4 mm by default. Each hole is helix-bored at the **Ramp angle**, as threaded holes are bored, and finishes with a flat revolution at the bottom. The feed and stepover are the hole-milling settings.
- **Tool:** an end mill smaller than the hole. The default is the largest one up to 0.8 × the hole Ø: the 3.175 mm cutter for Ø4.
- **Depth:** from **Start Z** (the stock top, which it follows) to **Bottom Z**. By default it goes through the stock by the overcut, into the spoilboard.
- **Copies:** with several copies on the Nest tab, there is one set of holes, centred on the copies.
- **Simulator:** holes outside the stock are still shown. The simulated stock grows to take them in, 5 mm past the holes, as a sheet the stock's height. With a stock model, the extra area is flat at the stock top.
- **Warning:** "⚠ the registration cut reaches into the part's footprint" if a hole would cut into the part's bounding box, or a rectangle doesn't go round it. Make it bigger or move the centre.

### Mill tabs

Right-click an edge and choose **Add mill tab**. This adds a rectangular tab standing up from the edge at the clicked point:

- **Along the edge:** the width, along the edge's direction.
- **Across the edge:** the depth.
- **Z height:** how far the tab stands up from the edge.

A **level cylinder** (its axis normal to Z, such as a round bar lying down) can have tabs too: right-click its curved surface and choose **Add mill tab**. The tab is centred on the cylinder's centre line height, and sticks out from the cylinder's outside on the clicked side, at the clicked place along it, running along the cylinder. Holes don't get this option.

**Position** in a tab's details sets its height:

- **At the edge** (edge tabs) or **Cylinder centre line** (cylinder tabs): where it was put.
- **Part centre line:** centred half way up the part.
- **Part base:** standing up from the bottom of the part.

The tab's Z range is shown under it. It follows the part when the part moves.

New tabs are 1 mm high and 1.5 mm wide (along the edge), set by **Mill tab height / width (new tabs)** on the Tools & Settings tab.

Every cut lifts over the tab, allowing for the cutter radius, so the part stays attached to the stock. Tabs are drawn as green boxes.

### Omit area

Right-click any face of a pocket, hole or step (its floor, a wall, or a hole's wall) and choose **Omit area**. Every operation after the Omit op in the list then treats that area as filled in and leaves it uncut. Use it for features that are made another way, or later.

- **What is filled:** the cavity round the clicked face, made of the faces reached from it without going below its lowest point or through a flat surface above it. It is filled up to the lowest of those flat surfaces round its top (the pocket's rim), and everything below, such as a hole in a counterbore's floor, goes with it. Clicking a counterbore's floor fills the counterbore; clicking the hole below it fills only the hole, up to the counterbore floor.
- **The Omit op:** the first area makes an **Omit** op at the top of the list, and later ones are added to it. Each area is listed with its Z range and a 🗑 to stop omitting it, or right-click it again and choose **Stop omitting this area**. Move the op down the list to let the ops above it cut the area.
- **In the 3D view** the omitted faces are tinted red-brown.
- **How ops treat it:** roughing and finishing see solid material up to the fill's top; a pocket inside the area is skipped, and an area inside a pocket becomes an island; threaded holes inside it are left out. Any other cut that would reach into the area goes up over it at its top.
- A face with no higher flat surface round it, such as the part's top, cannot be omitted.

## Manual tab

The Manual tab is a G-code editor for writing and changing programs by hand. Each program is an operation of its own (**Manual: name**) in the Step Milling operations list, and goes into the program as it is written, at its place in the list. No STEP model is needed.

- **➕ New** starts a program with the units, a tool change, the spindle start and a move to Z10, as a new operation. **📂 Open G-code…** reads a program from a file into a new manual program, and **💾 Save as…** writes the current one to a file. The list next to the heading picks which program to edit (with the operations that run it), and **Name** renames it (when you leave the field).
- **➕ Manual** in the Step Milling operations list adds a Manual operation. If the job has no programs yet, it starts a new one and opens it here. Otherwise it stays on the Step Milling tab: **Program** in the operation's details picks one of the job's programs, or **➕ New program…** starts one and opens it here.
- **Shared programs:** operations with the same program run the same code. Editing or renaming the program changes it for all of them (each still starts where the operation before it leaves the tool). A program no operation runs any more is dropped.
- **Coordinates:** the code is in program coordinates, as it is sent to the machine (relative to the G-code origin). It is not moved when the part or the origin moves, and it is sent once, not once per nested copy.
- **Where it starts:** a program starts where the operation before it in the Step Milling list leaves the tool. If nothing comes before it, it starts above program X0 Y0, at the clearance height over the stock top (over Z0 with no model), and the program moves there before it runs. **Starts at** above the editor shows the point, and the backplot marks it **start**.
- **Incremental moves:** G91 moves (and G90 back to absolute) are followed from the start point, in the editor, the backplot, the simulator and the program. A program left in G91 (or with another arc plane) is followed by `G90 G17`, so the operations after it are absolute.
- **Arc planes:** G17 arcs use I and J, G18 (XZ) arcs I and K, and G19 (YZ) arcs J and K.
- **Removing a program:** 🗑 on its operation on the Step Milling tab. **✏ Edit on the Manual tab** there opens it here.

### The editor

- **Colours:** G0 is yellow, G1 / G2 / G3 green, other G codes blue, M codes purple, tool numbers orange, F and S teal and comments grey. Words that aren't G-code are red.
- **Line numbers** down the left are the program's own (with transforms worked out).
- **Red squiggles** underline every problem; hover over one to read it. They are shown only in the editor (not in the operations list), except that errors stop the program from being made and are listed with the operation.
  - Errors: words that aren't a letter and a number (put a space between words: `G1X5` is an error), unknown codes, a value given twice, an unclosed comment, an arc without its centre (R arcs aren't supported) or whose end isn't on its circle, a cut with no feed rate, and M6 without a T.
  - Warnings: a cut (G1 / G2 / G3) with the spindle off, a rapid through the stock, a spindle start with no speed, a cut with no tool loaded, a tool not in the tool tables, and codes the backplot doesn't draw (G20 inches, G53 machine coordinates, cutter compensation). The spindle is off at the start of a manual program: start it with `S… M3`.
- **Hover** over a T word for everything the tool tables say about the tool, or over a G or M code for what it does.
- **Fixing an arc's centre:** when an arc's end isn't on its circle, or it has no centre, the hover text offers a fix: right-click the line and choose **🔧 Fix the arc centre**. The centre (I J, I K or J K) is put square to the move before the arc, at the distance that makes the arc reach its end, so the arc carries on tangent to that move. G2 changes to G3 (or back) if the arc has to turn the other way to stay tangent. With no move before it in the arc's plane, the centre given is scaled along its own direction. With several broken arcs picked, they are all fixed.
- **Tool changes** (`T… M6`) are commented from the tool tables when you leave the line, for example `T4 M6 (endmill D3.175 flute 17)`. A comment of your own is kept. A tool description left from an older tool number is updated.
- **Tool numbers:** after typing T, a list of the tools in the tables comes up. **Tab** or a click puts the tool in (with M6 if the line has none), **↑ / ↓** choose and **Esc** closes it.

### Folding by tool

**Fold tools** above the editor has a button for each tool the program changes to. Click one to fold away all the code run with that tool, leaving its tool change line and a "⋯ n lines run with T… folded" line. The ▾ / ▸ mark next to a tool change line does the same. Click a folded line to unfold it.

### Mirror, rotate and copy down

Pick some lines (select them, or put the cursor on one), then right-click for Mirror and Rotate, or click **⇊ Copy down to…** above the editor:

- **⇋ Mirror…:** mirrors the moves in a line, given by a point on it (**Centre X / Y**) and its **Angle** from +X (90 = a vertical line: left and right swap). Arcs change direction (G2 ↔ G3).
- **⟲ Rotate…:** turns the moves by **Angle** (anticlockwise; negative turns clockwise) about **Centre X / Y**.
- **⇊ Copy down to…:** repeats the moves lower and lower down to **Final Z**. **Z layer height** is the most each copy goes down: the depth from the moves' lowest cut to Final Z is split into the fewest equal steps no bigger than it. For example, moves cutting at Z-1, copied to Z-5 with layers of at most 1.5, give 3 more copies, 1.3333 apart. Only heights at or below the moves' highest cut go down, so moves up to a clearance height stay where they are. Each copy starts with a `(layer k/n: Z…)` comment.

The centre starts at the middle of the picked moves. For Mirror and Rotate, **Keep the original moves too** leaves the original moves in front of the new ones. Mirror and Rotate turn incremental (G91) moves too, but only work with XY (G17) arcs. Copy down needs absolute (G90) moves.

The result is folded into one line that says what it does, for example "⇊ Copy down to Z-5: 3 more layers 1.3333 apart · 4 → 19 lines". Hover over it to change the values (the code is made again as you type), to **Make plain code** (replace it with the code it makes, which can no longer be changed this way) or to **Undo** it (back to the original moves). ▸ unfolds it to show the original moves, which can be edited, right-clicked and transformed again. The backplot shows the code they make.

### Backplot

The 3D view on the right draws the program from its start point, with the same controls as the other 3D views:

- **Green:** cutting moves (G1 / G2 / G3) with the spindle on.
- **Yellow:** rapids (G0).
- **Red:** rapids through the stock, and cutting moves with the spindle off.
- **Cyan:** the moves of the lines picked in the editor (every copy of a line in a transform).

The stock box, the model's edges (faint) and the G-code origin are drawn too, in program coordinates. Without a model, the stock is taken as everything below Z0. A rapid straight up is a retract, never through the stock. Click a move to put the editor's cursor on its line.

## Nest tab

The Nest tab lays out copies of the step milling job on a larger sheet of stock, and makes one program that cuts them all. Each copy sits in a box the size of the programmed stock, and can be turned to any angle of its own. By default there is one copy, on a sheet the size of the programmed stock, so the nested program is the step milling program itself.

- **Sheet:** tick **Same size as the programmed stock**, or untick it and type the sheet's **X** and **Y**. Its thickness is always the programmed stock's. The sheet's lower-left corner is where the programmed stock's is.
- **Grid:** **Columns**, **Rows**, the **Gap** between the copies' footprints, and the **Angle** every copy is laid out at. **Lay out** places them from the sheet's lower-left corner, and grows the sheet if they don't fit. **Fill sheet** fits as many columns and rows as the sheet holds.
- **Copies:** each copy's position and angle, with **⟳** to turn it 90° clockwise and a 🗑 to remove it. The position is the lower-left corner of the copy's footprint (its stock box as seen from above, turned), from the sheet's. The angle is anticlockwise, about the centre of the copy's stock box, and turning a copy keeps its footprint's centre where it was. **➕ Add copy** puts one to the right of the last, at the same angle, or starts a new row.
- **In the view:** drag a copy to move it (it settles to the nearest 0.1 mm), and right-click it to turn it 90° clockwise. Each copy's number sits at its stock's own lower-left corner, with its angle, so you can see which way round it is.
- **G-code origin:** by default the Step Milling tab's origin modes, applied to the sheet (bottom left of the sheet, say, rather than of one copy). Tick **Own origin** to pick other modes or type a position. The pink cross in the view marks it.
- **Warnings:** copies that overlap, or that hang off the sheet, are outlined in red and listed.
- **Program:** every op is cut on all the copies in turn, nearest copy next, so each tool is loaded once. A turned copy's cuts are turned with it, so they stay climb (or conventional) as programmed. Thread milling bores and threads every copy's holes in one go. The program marks each copy with a `(copy n)` comment.
- **💾 Save nested G-code…** saves it. The suggested name is `<step name>-nested<cols>x<rows>.nc` for a grid, for example `bracket-nested3x2.nc`, or `<step name>-nested<n>.nc` when the copies were placed by hand. **▶ Simulate** opens it in the Simulator tab, which compares the result with every copy of the part. The G-code panel shows the nested program while the Nest tab is open.

The nest is saved with the job.

## Simulator tab

The Simulator plays a program against the stock and shows the material being cut away.

### What to simulate

- **Simulate:** **Step milling** (the current program), **Nest** (the Nest tab's program, once that tab has been opened) or a G-code file opened with **📂 Open G-code…**. Tools in a file are looked up in the tool table by number.
- **Stock:** the step milling stock (shaped like the stock model, when there is one), the nest's sheet, or a box round the cutting moves for a file. Tick **Custom stock** to type the box in yourself.
- **Detail:** how fine the simulated stock is: Low, Medium, High or Fine, with 150 to 800 cells along its longer side. Higher detail shows small features better but redraws more slowly.
- **⟲ Restart:** starts again with fresh stock.
- **💾 Export STL…:** saves the simulated stock as it is now as a binary STL mesh, in model coordinates. At the end of the program, that is the milled part. The suggested name is `<step name>-milled.stl`, `<step name>-nested<cols>x<rows>-milled.stl` for the nest, or the G-code file's name plus `-milled` for a file. The mesh is closed (top surface, sides and bottom), so it can be measured, compared with the model or opened in a slicer. Like the simulation, it is a height map: one height per cell at the current **Detail**, with no undercuts. Fine detail makes large files (about 64 MB at 800 × 800 cells).

The simulation updates when the program, stock or tools change, and carries on from the same time.

### Playback

| Button | Key | What it does |
|---|---|---|
| ⏮ | Home | Back to the start |
| ⏪ | ← | Previous move |
| ▶ / ⏸ | Space | Play / pause |
| ⏩ | → | Next move |
| ⏭ | End | Run the whole program |

- **Speed:** from 0.1× to 2000× machine time.
- **Time slider:** drag it to scrub through the program.

Times come from the run-time estimate, so the clock matches the estimated run time. Long programs can take a moment to catch up after a jump (*simulating…* appears in the Machine panel).

### What you see

- **Stock:** tan for uncut stock, bright for cut surfaces, dark where the tool has cut right through.
- **Tool:** gold flutes and a grey shank, drawn at its current position.
- **Path:** **All** shows the path done so far in colour and the rest faintly, **Done** shows only what has been cut, and **Off** hides it. **Rapids**, **Milling** and **Threading** switch each kind of move on or off, in the same colours as the Step Milling view (threading is any feed move with a thread mill).
- **G-code panel:** highlights the running line and scrolls with it while **Follow** is ticked. Click a line to run the simulation to the end of that line's move.
- **Machine panel:** time, progress, line number, tool, rapid or feed, X Y Z, and material removed.

### Compare with model

For step milling the cut stock is compared with the model's top surface:

- **green:** at size, within ± the tolerance (default 0.02 mm);
- **yellow to orange:** stock left, from a little to 2 mm or more;
- **red:** a gouge, where the tool cut into the part.

The panel shows how much of the part's top area is at size, the most stock left, and any gouge depth. Untick **Colour by distance to the model** to see plain stock colours.

### Warnings

Problems are listed as the simulation reaches them. Press ⏭ to find them all, and click a warning to jump to it.

- **Rapid through material:** a G0 move cut stock. On a real machine that's a crash.
- **Deeper than the flutes:** the tool met material higher up than its flute length, either under the tool or in the wall beside it. The shank or holder would rub.
- **Unknown tool:** a tool number that isn't in the tool table. It is simulated as a Ø3 end mill.
- **G20 / G91:** inch or incremental programs aren't simulated correctly.

### Limits

- The stock is a height map, so undercuts can't be shown. A thread-milled hole shows as a plain bore at the thread's major Ø.
- Engraving bits are drawn with a 1/8" shank.
- Tool holders are not checked.

## Scripting from CadQuery

`python/stepcam.py` lets a CadQuery script build a step milling job. Faces and edges are chosen with CadQuery selectors instead of mouse clicks. Each operation is made exactly as the right-click menu would make it, so the defaults are the same, and the job opens in the app afterwards.

### Setting up

1. Build stepCAM: `cargo build --release`.
2. Make `stepcam.py` importable: copy it next to your script, add the `python/` folder to `PYTHONPATH`, or use `sys.path.insert`.
3. The module finds the `stepcam` program in this order:
   - the `binary=` argument;
   - the `STEPCAM` environment variable;
   - `stepcam` on the PATH;
   - the repository's own `target/release` build.

### Example

```
import cadquery as cq
from stepcam import Job

part = (cq.Workplane().rect(50, 30).extrude(8)
        .faces(">Z").workplane().rect(30, 14).cutBlind(-4))

job = Job(part, stock=(6, 6, 1))        # 3 mm per side, 1 mm on top
job.rough(tool=4, stock_to_leave=0.15)
job.face(">Z")
job.pocket(part.faces(">Z[-2]"), tool=3)
job.profile(part.faces("<Z"), side="outside", bottom_z=-0.2)
job.tabs(part.faces("<Z").edges("|X"), at=(0.25, 0.75), width=5, height=1.5)
res = job.generate("bracket.nc", simulate=True)
print(res.run_time_text, res.simulation["max_gouge"])
job.open()                               # look at it in stepCAM
```

`python/example.py` is a complete example with threads and engraving.

### The job

`Job(part, stock=(x, y, z), stock_offset=True, rapid_above=10, origin_xy=None, origin_z=None, settings_file=None, settings=None)`

- **part:** a CadQuery Workplane or Shape, in machine coordinates. Move and rotate it in CadQuery to place it on the machine.
- **stock:** with `stock_offset=True`, the values are added to the part's bounding box. With `False`, they are the absolute stock size. This is the same as the Stock inputs on the Step Milling tab.
- **stock_z_anchor:** `"bottom"` (default), `"middle"` or `"top"`, the same as **Part in stock**.
- **A stock model:** pass a CadQuery Workplane or Shape (exported beside the job as `<name>-stock.step`), or the path of a STEP file, as `stock`. It's in the same coordinates as the part. `stock_shift=(x, y, z)` moves it. For example `Job(part, stock=cq.Workplane().box(42, 32, 9, centered=(True, True, False)))`.
- **origin_xy / origin_z:** the G-code origin.
  - `origin_xy`: `"model"`, `"center"`, `"bottom_left"`, `"bottom_right"`, `"top_left"`, `"top_right"`, or an `(x, y)` pair.
  - `origin_z`: `"model"`, `"stock_top"`, `"stock_base"`, or a Z value.
  - Left out, they come from the settings: `"bottom_left"` and `"stock_top"` unless the settings file says otherwise.

  `result.origin` gives where it ended up, in model coordinates.
- **settings_file:** a settings file saved from Tools & Settings, holding your tool table.
- **settings:** overrides by name, for example `{"spindle_rpm": 12000, "coolant": False}`.

### Operations

Each method takes a selection: a selector string applied to the part (such as `">Z"`), a Workplane, a Shape, or a list of them. They are added to the job in the order you call them.

- `job.rough(**params)`
- `job.manual(code, name="Manual program")`: a hand-written program, as on the Manual tab, in program coordinates. Its errors stop `generate()`; its warnings are in `result.warnings`.
- `job.register(**params)`: the four registration holes. `hole_dia` (or `dia`), `spacing_x` / `spacing_y` (or `width` / `length`), `centre`, `start_z`, `bottom_z`, `ramp_angle` and `tool`. A hole on the part gives a warning in `result.warnings`.
- `job.finish(**params)`: wall finishing after roughing. `result.warnings` says if no `rough()` comes before it.
- `job.face(faces=">Z", **params)`: one Face per flat, up-facing face.
- `job.pocket(faces_or_edges, **params)`:
  - faces: flat or sloped faces that face up;
  - edges: closed, level loops, one pocket per loop.
- `job.profile(edges, side="outside", **params)`: one profile per edge chain. A face selects its outline.
- `job.engrave(face, text, at=(x, y), **params)`: `at` is the anchor point in machine coordinates.
- `job.thread(holes, **params)`: the selected cylindrical holes, as **Add to thread milling**.
- `job.thread_alike(hole, **params)`: every hole like the selected one, as **Thread mill all alike holes**.
- `job.omit(faces)`: **Omit area** for each selected face. The ops added after it treat those areas as filled in.
- `job.tabs(edges, at=0.5, **params)`: a mill tab on each selected edge, at the fraction `at` along it. Give a list, such as `at=(0.25, 0.75)`, for several tabs per edge. `position="edge"` (the default), `"centre"` or `"base"` sets its height, as **Position** does.

Every method also takes `enabled=False`, which adds the operation switched off.

**Parameters** use the field names shown in the app. These are accepted:

- **All operations:** `tool` (a tool number), `feed`, `speed`, `start_z`, `depth_per_pass`, `stepover` (%), `ramp_angle`, `strategy` (`"standard"` / `"adaptive"`), `entry` (`"helix"` / `"zigzag"` / `"plunge"`).
- **Rough:** `layer_height`, `stock_to_leave`, `bottom_z`, `overcut` (Z offset below `bottom_z`, default -0.5), `clear_voids`.
- **Finish:** `z_step` (default 0.1), `stock_to_leave`, `bottom_z`.
- **Face:** `extra` (past the outline).
- **Pocket:** `finish` (the finish pass amount), `keep_islands`, `floor_z` (pockets made from edges).
- **Profile:** `side` (`"outside"` / `"inside"` / `"center"`), `bottom_z`, `overcut` (Z offset below `bottom_z`, default -0.5).
- **Engrave:** `height`, `depth`, `font` (`"Sans"`, `"Mono"` or a font file), `align`, `valign`, `angle`, and `dx` / `dy` from the face centre instead of `at`.
- **Thread:** `thread` (`"M3"`), `length`, `start_z`, `descent_angle`. Here `tool` is the boring end mill.
- **Tabs:** `width` (along the edge), `depth` (across it), `height`.

Field names as saved in a job file are accepted too. A misspelt name is an error that lists the valid ones.

**Selector tips:**
- `">Z"` is the highest face, and `">Z[-2]"` the second highest (`">Z[0]"` is the lowest).
- `"%CYLINDER"` selects cylindrical faces, but fillets are cylinders too. Narrow the selection down, for example `part.faces("%CYLINDER").faces(">X")`.
- `part.faces("<Z").edges("|X")` selects the bottom outline edges that run along X, which suits tabs.

### Results

`job.generate("part.nc", job=None, step=None, simulate=False)` writes three files:
- the G-code;
- `part.stepcam.json`, which you can open with **Load** in the app or with `job.open()`;
- `part.step`, the exported model, which the job refers to.

It returns a result with:
- `ops` (the operation labels), `lines`, `run_time` (s) and `run_time_text`;
- `warnings`, and `gcode` (the program text).

With `simulate=True` (or `{"detail": 300, "tolerance": 0.02}`) the program also runs through the simulator, and `result.simulation` gives:
- `faces`, also `result.faces`: every face of the part, with whether a tool from above can reach it in this setup (`reachable_pct`), how much of it is cut to within the tolerance (`cut_pct`), the most stock left on it (`max_left`), and `done`. `result.faces_left` lists the faces not done;
- `stock_out`: with `"stock_out": "file.stl"` in the simulate options, the stock as it is at the end is written there, as a solid in the part file's coordinates, for a next setup to start from;
- `removed_mm3` and `at_size_pct`;
- `max_stock_left` and `max_stock_left_at` (where, as [x, y, z of the cut surface]), `max_gouge`, `max_gouge_at` and `gouged_cells`;
- `events`: rapids through material and cuts deeper than the flutes, each with its line number.

Threads and engraving count as gouges here, because the model has neither.

If stepCAM can't build the job, for example because a selection isn't on a suitable face or a parameter is unknown, `generate()` raises `StepCamError` with the reasons. Pass `check=False` to get a result with `ok=False` and `errors` instead.

### Several setups

A part that has to be turned over, or onto its side, is a `Program` of setups. Each setup's stock is what the setup before it left, so it only cuts what is still there:

```python
from stepcam import Program

prog = Program("bracket.step", stock=(6, 6, 1))      # a STEP file, or a CadQuery object
top = prog.setup("top")                               # as modelled: +Z up
top.rough(tool=4, stock_to_leave=0.2, bottom_z=-7.0, overcut=0)   # leave a skin to hold it
top.finish(tool=4, bottom_z=-7.0)
bottom = prog.setup("bottom", up="-Z")                # turned over about X
bottom.rough(tool=4, stock_to_leave=0.2)
bottom.finish(tool=4)
res = prog.generate("out")
print(res.summary())
```

- **`prog.setup(name, up="+Z", turn=0)`:** `up` is the side of the part facing up (`+Z`, `-Z`, `+X`, `-X`, `+Y` or `-Y`), then it is turned `turn` degrees about Z. In each setup the part's top is at Z0 and its bounding box's corner at X0 Y0, and selectors work in that setup's coordinates: `">Z"` is the face on top in that setup. A setup is a `Job`, with all its operations. Other `Job` settings, such as `origin_xy` or `settings`, can be given to the `Program` for every setup, or to one setup.
- **`prog.generate(dir, detail=300)`** writes, for setup *k*: `<name>-<k>-<setup>.nc`, its `.stepcam.json` job, its STEP, and `<name>-<k>-<setup>-after.stl`, the stock it leaves. The next setup starts from that STL, turned to suit (`-stock.stl`). Every setup is simulated.
- **The result:** `res.setups` holds each setup's result. `res.faces` lists every face of the part, in its own coordinates, with the setups that finished it (`done_in`) and a `status`:
  - **done:** cut to within the tolerance in some setup;
  - **partial:** reached and mostly cut. On a pocket wall this is usually the cutter's radius left in the square inside corners;
  - **not cut:** a tool can reach it, but no operation cut it;
  - **not reached:** no setup can get a tool to it from above.

  `res.faces_left` lists the faces not done, and `res.summary()` prints all of this with each setup's warnings and simulation problems.
- **Limits:** the stock carried from one setup to the next is a height map, so hollows that end up underneath when the part is turned over count as solid. The next setup may cut some air there, but never misses material.
- **Holding the part:** stepCAM doesn't check this. Leave a skin (as above), use mill tabs, or a Register op, so the part is still held when a setup ends.

`python/example_setups.py` is a complete example. For an AI assistant, the project's `stepcam-multisetup` skill (in `.claude/skills/`) describes how to plan the setups and check them.

### Without Python

The module runs `stepcam batch spec.json`, which reads a JSON description of the job and prints a JSON report. Faces and edges in the description are given as points on the model. The format is described at the top of `src/batch.rs`. `stepcam part.stepcam.json` opens a job in the app.

## Tools & Settings tab

### Machining settings

- **Thread milling: spindle speed, boring feed, threading feed:** for thread milling items. The boring feed is at the cutter centre. The threading feed is at the cutting edge, and the feed at the tool centre is reduced automatically.
- **Thread milling: default descent angle:** the helix angle new thread milling items start with.
- **Clearance above hole start Z (between holes):** how high the tool lifts between holes.
- **Plunge feed.**
- **Boring ring stepover (% of cutter Ø).**
- **Max acceleration (run-time estimate):** default 200 mm/s².
- **Rapid rate G0 (run-time estimate):** default 3000 mm/min.
- **Coolant (M8):** coolant on during cutting.
- **Tool length comp (G43 Hn):** adds `G43 Hn` after each tool change.
- **Face pattern:** the facing pattern new Face ops start with, and new Rough ops' stock facing (Zigzag by default).
- **Rough strategy:** the strategy new Rough ops start with (Standard by default), with its default stepover: 20 % for adaptive clearing, else 40 %.
- **G-code origin (new jobs):** the XY and Z origin modes a new job starts with (Stock bottom left and Stock top by default).
- **Mill tab height / width (new tabs):** 1 mm and 1.5 mm by default.
- **Overcut Z (new rough / profile):** -0.5 mm by default (0.5 mm below the bottom).

These apply to ops, tabs and jobs made afterwards. Existing ones keep their own values. In batch and Python they are the `face_pattern`, `rough_strategy`, `origin_xy`, `origin_z`, `tab_height` and `tab_width` settings. Batch and Python use the origin settings when no origin is given.

### Tool tables

Tool numbers must be unique across all the tables. Groups and operations follow their tool when you edit it.

- **Milling cutters (end mills):** tool number, **Cutter Ø** and **Flute length**. **➕ Add cutter** adds one. The defaults are T1 to T5: 1×3, 1.5×6, 2×12, 3×17 and 3.175×17.
- **Thread mills (single profile):** one for each thread size, with tool number, Ø (it must be smaller than the hole) and **Reach**. The defaults are T11 to T16 for M2 to M6.
- **Ball nose end mills:** tool number, **Ø** (the ball radius is half of it) and **Flute length**. **➕ Add ball nose** adds one. The defaults are T31 to T36: Ø1, 1.5, 2, 2.5, 3 and 3.175, with flutes three times the diameter (9.5 for Ø3.175). Rough and Finish ops can use them (see Rough and Finish); Manual programs can call them too. Both get a `ball nose` tool comment and are simulated with a round end.
- **Engraving bits (tapered):** tool number, **Included angle** (the full angle of the cone), **Tip flat Ø** and **Max depth**. **➕ Add engraving bit** adds one. The defaults are T21 to T23: 30°, 60° and 90°, with 0.1, 0.2 and 0.3 mm tips.

**⭐ Save as app defaults** saves the settings and tool tables to `~/.config/stepcam/settings.json` (`%APPDATA%\stepcam\settings.json` on Windows). The app starts with them, so your tool table and the defaults above are in place for every new job. A job you open still brings its own settings. **Reset all settings to defaults** puts everything back to the built-in values. Save as app defaults again afterwards to make that stick.

## The G-code

- **Header:** `G21 G90 G17 G94 G40 G49 G80`, which means metric, absolute coordinates, XY plane, feed per minute, and no compensation or canned cycles.
- **Tool changes:** `M5 M9` stops the spindle and coolant, the tool goes up to the rapid plane, then comes `Tn M6 (description)`, `G43 Hn` if tool length comp is on, `Sxxxx M3`, and `M8` if coolant is on.
- **End of program:** `M5`, `M9`, `M30`.
- **Moves:** only G0, G1, G2 and G3 (arcs use I/J), so nearly any controller can run the program.
- **Coordinates:** relative to the **G-code origin**.
- **Comments** in brackets name each operation.

**Estimated run time:** every move speeds up and slows down at the max acceleration, up to its feed or the rapid rate. Corners slow down as on a typical controller, so smooth paths keep their speed. Tool changes and spindle spin-up are not counted.

## Mouse and keyboard

| Input | Action |
|---|---|
| F1 | Open this help |
| Left-drag | Orbit the 3D view |
| Right-drag or middle-drag | Pan |
| Scroll | Zoom at the cursor |
| Double-click | Fit the view |
| Click | Select a surface or an edge (Step Milling) |
| Ctrl+click | Add or remove a hole from the selection |
| Right-click | Operations menu (Step Milling) |
| Esc | Clear the selection and the highlight |
| ↑ / ↓ in the G-code panel | Highlight the move of each line |
| Space / ← / → / Home / End | Simulator playback |

## Troubleshooting

- **"Cannot generate G-code":** the status bar at the bottom lists each problem, for example a tool that isn't in the tool table, a cutter too big for the hole, or an empty location list. Fix them and the program reappears.
- **The surface menu says "Only for surfaces normal to Z":** the model isn't sitting flat. Use **Lay flat on this surface** on its bottom face first.
- **A hole won't thread mill:** it must be a full, vertical cylinder of a size within 0.3 mm of an M2 to M6 tap drill or major Ø. Bosses and partial cylinders don't qualify.
- **The simulator shows a red gouge:** click the area's G-code line or use ⏪ / ⏩ to find the move. Check the operation's depths and tool, and the stock to leave.
- **The simulator warns about the flute length:** use a longer tool, or set a smaller Bottom Z range for that tool.
- **A job loads without its model:** the STEP file moved. Import it again. The placement and operations are kept.
