"""Example: a part made in two setups (machine the top, turn it over, machine
the bottom) with stepCAM's Program API.

Run with a Python that has CadQuery, from the repository root, after
`cargo build --release`:

    python python/example_setups.py [part.step]

With no argument it makes a 40 x 30 x 8 plate with a pocket on each side.
Writes out/setups/<name>-1-top.nc and <name>-2-bottom.nc, a .stepcam.json
job for each (open them in stepCAM to look and simulate), and the stock
each setup leaves (.stl). Prints a report: each setup's program and
simulation, and the faces of the part no setup finished.
"""

import sys
from pathlib import Path

import cadquery as cq

sys.path.insert(0, str(Path(__file__).resolve().parent))
from stepcam import Program  # noqa: E402

if len(sys.argv) > 1:
    part = sys.argv[1]  # a STEP file
else:
    part = (
        cq.Workplane()
        .rect(40, 30)
        .extrude(8)
        .faces(">Z").workplane().rect(16, 10).cutBlind(-3)  # top pocket
        .faces("<Z").workplane().center(5, 0).rect(10, 8).cutBlind(-2)  # bottom pocket
    )

prog = Program(part, stock=(6, 6, 1), name=None if isinstance(part, str) else "plate", settings={"spindle_rpm": 12000})

# Setup 1: as modelled, +Z up. In each setup the part's top is at Z0, so
# it runs from Z-8 to Z0 here. Rough down to 1 mm above the bottom and no
# further (overcut 0): the skin left there holds the part in the stock.
top = prog.setup("top")
top.rough(tool=4, stock_to_leave=0.2, bottom_z=-7.0, overcut=0)
top.finish(tool=4, bottom_z=-7.0)

# Setup 2: turned over about X (held by the sides cut in setup 1). It starts
# from the stock setup 1 left: the rough takes the skin off and cuts the
# bottom pocket, the finish cleans the walls.
bottom = prog.setup("bottom", up="-Z")
bottom.rough(tool=4, stock_to_leave=0.2)
bottom.finish(tool=4)

res = prog.generate(Path("out") / "setups")
print(res.summary())
