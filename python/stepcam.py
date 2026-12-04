"""stepCAM from CadQuery: build a step milling job in a CadQuery script.

Everything the Step Milling tab does is available. Faces and edges are
chosen with ordinary CadQuery selectors instead of mouse clicks, and that
includes placing mill tabs::

    import cadquery as cq
    from stepcam import Job

    part = cq.Workplane().rect(40, 30).extrude(8).faces(">Z").workplane().rect(20, 10).cutBlind(-4)

    job = Job(part, stock=(4, 4, 2))                  # 2 mm per side, 2 mm on top
    job.rough(tool=4, stock_to_leave=0.2)
    job.face(">Z")                                    # selector on the part...
    job.pocket(part.faces(">Z[1]"), tool=3)           # ...or a Workplane / Shape
    job.profile(part.faces("<Z"), side="outside")     # a face = its outline edges
    job.tabs(part.faces("<Z").edges("|Y"), width=4, height=1.5)
    job.engrave(">Z", "PART 7", height=4, at=(15, 10), tool=22)
    result = job.generate("part.nc", simulate=True)
    print(result.run_time_text, result.simulation["max_gouge"])

`generate()` exports the part to STEP next to the job file, and runs
`stepcam batch`. That builds each operation exactly as the app's
right-click menu would, then writes the G-code and a `.stepcam.json` job
that `job.open()` (or the app's Load button) opens in stepCAM.

The `stepcam` program is looked up in this order:
  1. the `binary=` argument;
  2. the `STEPCAM` environment variable;
  3. `stepcam` on the PATH;
  4. the repository's own `target/release` / `target/debug` build next to this file.

Parameters are given by name. Friendly names (`stepover`, `stock_to_leave`,
`extra`, `descent_angle`, `align`, ...) are translated. Any field name of the
operation as saved in a job file is also accepted as-is. Unknown names are
reported with the list of valid ones.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable, Optional, Sequence, Union

import cadquery as cq

__all__ = ["Job", "Result", "StepCamError", "find_binary", "Program", "Setup", "ProgramResult"]

# Friendly parameter names -> field names used by stepCAM (per operation).
_COMMON = {
    "stepover": "stepover_pct",
    "depth_per_pass": "depth_per_pass",
    "ramp": "ramp_angle",
}
_ALIASES = {
    "rough": {**_COMMON, "stock_to_leave": "allowance", "layer": "layer_height", "finish_each_layer": "finish_layers"},
    "finish": {"stock_to_leave": "allowance", "z_step": "layer_height", "step": "layer_height"},
    "face": {**_COMMON, "extra": "overlap", "extra_past_outline": "overlap"},
    "pocket": {**_COMMON, "finish_allowance": "finish", "floor_z": "z", "bottom_z": "z", "islands": "keep_islands"},
    "profile": {**_COMMON, "bottom_z": "z"},
    "register": {"bottom_z": "z", "center": "centre", "hole_dia": "dia", "spacing_x": "width", "spacing_y": "length"},
    "engrave": {"align": "h_align", "valign": "v_align", "dx": "x", "dy": "y"},
    "thread": {"descent_angle": "ramp_angle", "thread_length": "length", "hole_start_z": "start_z"},
    "tab": {"height": "z_height", "along": "width", "across": "depth"},
}
_ALIASES["thread_alike"] = _ALIASES["thread"]

Selection = Union[str, cq.Workplane, cq.Shape, Iterable[Any]]


class StepCamError(RuntimeError):
    """stepCAM could not build the job; `errors` lists why."""

    def __init__(self, errors: Sequence[str], report: Optional[dict] = None):
        self.errors = list(errors)
        self.report = report or {}
        super().__init__("stepCAM: " + "; ".join(self.errors))


@dataclass
class Result:
    """What `Job.generate()` produced."""

    ok: bool
    errors: list = field(default_factory=list)
    warnings: list = field(default_factory=list)
    #: Operations in the job, as listed in the app: [{"label": ..., "enabled": ...}].
    ops: list = field(default_factory=list)
    lines: int = 0
    #: Estimated run time (s) and as text ("12 min 05 s").
    run_time: float = 0.0
    run_time_text: str = ""
    gcode_path: Optional[str] = None
    job_path: Optional[str] = None
    step_path: Optional[str] = None
    #: Stock box {"min": [x, y, z], "max": [x, y, z]} (model coordinates).
    stock: dict = field(default_factory=dict)
    #: Program zero in model coordinates: the G-code is relative to it.
    origin: list = field(default_factory=list)
    #: With simulate=: removed_mm3, at_size_pct, max_stock_left, max_gouge,
    #: gouged_cells, events (rapids through material, cuts deeper than the
    #: flutes) and warnings.
    simulation: Optional[dict] = None
    report: dict = field(default_factory=dict)

    @property
    def faces(self) -> list:
        """Each face of the part after this setup (with simulate=): index,
        kind ("plane" / "cylinder" / "other"), centre, area, normal (planes),
        axis / radius / hole (cylinders), reachable_pct (how much of it a tool
        from above can reach in this setup), cut_pct, max_left (mm) and done
        (reached and cut to within the face tolerance). Coordinates are this
        setup's (the part as given to the Job)."""
        return (self.simulation or {}).get("faces", [])

    @property
    def faces_left(self) -> list:
        """The faces not done in this setup (see `faces`)."""
        return [f for f in self.faces if not f.get("done")]

    @property
    def gcode(self) -> str:
        """The program text."""
        if self.gcode_path:
            return Path(self.gcode_path).read_text()
        return self.report.get("gcode_text", "")


def find_binary(explicit: Optional[str] = None) -> str:
    """Path of the stepcam program (see the module docs for the search order)."""
    exe = "stepcam.exe" if sys.platform == "win32" else "stepcam"
    here = Path(__file__).resolve().parent.parent / "target"
    for c in (explicit, os.environ.get("STEPCAM"), shutil.which("stepcam"), here / "release" / exe, here / "debug" / exe):
        if c and Path(c).is_file():
            return str(c)
    raise FileNotFoundError("stepcam program not found: build it with `cargo build --release`, put it on the PATH, set STEPCAM, or pass binary=")


def _flatten(x: Any) -> list:
    if isinstance(x, cq.Workplane):
        return list(x.vals())
    if isinstance(x, (cq.Shape, cq.Vector)) or not isinstance(x, Iterable) or isinstance(x, (str, bytes)):
        return [x]
    out = []
    for y in x:
        out.extend(_flatten(y))
    return out


def _v(p: cq.Vector) -> list:
    return [round(p.x, 9), round(p.y, 9), round(p.z, 9)]


def _face_pick(f: cq.Face, at: Optional[Sequence[float]] = None) -> dict:
    """A point well inside the face (centroid of its largest mesh triangle), or
    the face's point under `at` (X, Y) for a flat face, with the normal."""
    verts, tris = f.tessellate(0.01, 0.2)
    if not tris:
        raise ValueError("cannot mesh a selected face")

    def area(t):
        a, b, c = (verts[i] for i in t)
        return (b - a).cross(c - a).Length

    a, b, c = (verts[i] for i in max(tris, key=area))
    p = (a + b + c) * (1.0 / 3.0)
    if at is not None:
        if len(at) == 3:
            p = cq.Vector(*at)
        else:
            p = cq.Vector(at[0], at[1], p.z)
    n = f.normalAt(p)
    return {"point": _v(p), "normal": _v(n)}


def _edge_picks(e: cq.Edge, at: Union[float, Sequence[float]] = 0.5) -> list:
    ts = [at] if isinstance(at, (int, float)) else list(at)
    out = []
    for t in ts:
        if not 0.0 <= t <= 1.0:
            raise ValueError(f"edge position {t} must be between 0 and 1")
        out.append({"point": _v(e.positionAt(t)), "tangent": _v(e.tangentAt(t))})
    return out


class Job:
    """A step milling job for a CadQuery part.

    part:           the part (Workplane or Shape), in machine coordinates (mm).
                    Move / rotate it in CadQuery to place it, or use `placement`.
    stock:          (x, y, z). With stock_offset=True (default) these are added
                    to the part's bounding box (X/Y split over both sides, Z on
                    top); with False they are the absolute stock size.
                    Or a stock model: a CadQuery Workplane / Shape (a casting,
                    the part from an earlier setup), or the path of a STEP
                    file, in the same coordinates as the part. Roughing then
                    only cuts where it has stock, and the simulator starts
                    from its shape.
    stock_shift:    (x, y, z) to move a stock model by (mm).
    stock_z_anchor: where the part sits in the stock's height: "bottom"
                    (default, part on the stock base, extra stock on top),
                    "middle" or "top" (part top at the stock top).
    rapid_above:    rapid plane height above the stock or part top (mm).
    settings_file:  a settings JSON saved from the app (Tools & Settings tab).
    settings:       overrides, by field name, e.g. {"spindle_rpm": 12000,
                    "coolant": False, "max_accel": 300}.
    origin_xy:      program X0 Y0: "model" (the part's own zero), "center",
                    "bottom_left", "bottom_right", "top_left", "top_right"
                    (of the stock, seen from above), or (x, y). Default: the
                    settings' origin_xy ("bottom_left" unless changed).
    origin_z:       program Z0: "model", "stock_top", "stock_base" or a Z
                    value. Default: the settings' origin_z ("stock_top"). The G-code is written relative to the origin
                    directly (no G10 / G53 / work offsets).
    placement:      optional {"rot": 3x3, "offset": [x, y, z]} applied to the model.
    binary:         path of the stepcam program (see find_binary()).
    """

    def __init__(
        self,
        part: Union[cq.Workplane, cq.Shape],
        *,
        stock: Union[Sequence[float], cq.Workplane, cq.Shape, str] = (0.0, 0.0, 0.0),
        stock_shift: Sequence[float] = (0.0, 0.0, 0.0),
        stock_offset: bool = True,
        stock_z_anchor: str = "bottom",
        rapid_above: float = 10.0,
        settings_file: Optional[str] = None,
        settings: Optional[dict] = None,
        origin_xy: Union[str, Sequence[float], None] = None,
        origin_z: Union[str, float, None] = None,
        placement: Optional[dict] = None,
        binary: Optional[str] = None,
    ):
        self.part = part
        #: stock model: a CadQuery object (exported at generate()) or a STEP path
        self.stock_model: Union[cq.Workplane, cq.Shape, str, None] = None
        self.stock_shift = [float(v) for v in stock_shift]
        if isinstance(stock, (cq.Workplane, cq.Shape, str, Path)):
            self.stock_model = str(Path(stock).resolve()) if isinstance(stock, (str, Path)) else stock
            stock = (0.0, 0.0, 0.0)
        self.stock = {"x": float(stock[0]), "y": float(stock[1]), "z": float(stock[2]), "offset": bool(stock_offset), "z_anchor": stock_z_anchor}
        self.rapid_above = float(rapid_above)
        self.settings_file = settings_file
        self.settings = dict(settings or {})
        self.placement = placement
        self.binary = binary
        # (left out: stepCAM uses the settings' defaults)
        self.origin: dict = {}
        at = [0.0, 0.0, 0.0]
        if isinstance(origin_xy, str):
            self.origin["xy"] = origin_xy
        elif origin_xy is not None:
            self.origin["xy"], at[0], at[1] = "custom", float(origin_xy[0]), float(origin_xy[1])
        if isinstance(origin_z, str):
            self.origin["z"] = origin_z
        elif origin_z is not None:
            self.origin["z"], at[2] = "custom", float(origin_z)
        if self.origin:
            self.origin["at"] = at
        self.ops: list = []
        self.job_path: Optional[str] = None

    # ------------------------------------------------------------ selection
    def _select(self, target: Selection, want: str) -> list:
        if isinstance(target, str):
            if not isinstance(self.part, cq.Workplane):
                raise TypeError("string selectors need the part as a cq.Workplane")
            target = self.part.faces(target) if want == "face" else self.part.edges(target)
        objs = _flatten(target)
        if not objs:
            raise ValueError(f"the selection matched no {want}s")
        return objs

    def _faces(self, target: Selection) -> list:
        objs = self._select(target, "face")
        bad = [type(o).__name__ for o in objs if not isinstance(o, cq.Face)]
        if bad:
            raise TypeError(f"expected faces, got {', '.join(sorted(set(bad)))}")
        return objs

    def _edges(self, target: Selection, faces_ok: bool) -> list:
        out = []
        for o in self._select(target, "edge"):
            if isinstance(o, cq.Edge):
                out.append(o)
            elif isinstance(o, cq.Wire):
                out.extend(o.Edges())
            elif faces_ok and isinstance(o, cq.Face):
                out.extend(o.outerWire().Edges())
            else:
                raise TypeError(f"expected edges{' or faces' if faces_ok else ''}, got {type(o).__name__}")
        return out

    def _add(self, kind: str, picks: list, params: dict, on: Optional[str] = None, enabled: bool = True) -> "Job":
        aliases = _ALIASES.get(kind, {})
        p = {}
        for k, v in params.items():
            if v is None:
                continue
            if k == "overcut" and kind in ("rough", "profile"):
                # a Z offset below the bottom (-0.5 = 0.5 mm below), as the app shows it
                if v > 0:
                    raise ValueError("overcut is a Z offset below the bottom: give it <= 0 (e.g. -0.5)")
                k, v = "overcut_z", -v
            p[aliases.get(k, k)] = v
        op = {"type": kind, "picks": picks, "params": p, "enabled": enabled}
        if on:
            op["on"] = on
        self.ops.append(op)
        return self

    # ----------------------------------------------------------- operations
    def rough(self, *, enabled: bool = True, **params) -> "Job":
        """Rough the whole part layer by layer (Rough on the Step Milling tab).

        tool (an end mill or a ball nose tool number), layer_height,
        stepover (%), stock_to_leave, feed, speed, ramp_angle, entry ("helix" / "zigzag" / "plunge"), strategy
        ("standard" / "adaptive" / "mixed": trochoids only on the outermost
        loop, standard passes elsewhere), start_z, bottom_z, overcut (Z offset of
        the last layer from bottom_z, default -0.5 from the settings: 0.5 mm
        below it), clear_voids,
        facing (pattern of the stock facing: "unidirectional" / "zigzag" /
        "spiral" / "square_spiral"), outside_dir ("climb" / "conventional":
        the single pass per layer round the outside, standard strategy),
        finish_each_layer (default True), inside_only (default False: no cut
        round the outside profile; the top and outside-edge fillets and
        chamfers are still cleared).
        """
        return self._add("rough", [], params, enabled=enabled)

    def register(self, *, enabled: bool = True, **params) -> "Job":
        """Registration round the job (Register on the Step Milling tab), to
        flip the stock over and put it back in the same place.

        style: "holes" (default: four holes helix-bored at the rectangle's
        corners, e.g. for dowel pins), "tabbed_rectangle" (the stock cut to
        the rectangle, square reference edges, held by a mill tab at the
        bottom of each side) or "rectangle" (cut right through, no tabs).

        tool (end mill, default the largest up to 0.8 x the hole), dia
        (default 4), width / length (X / Y: hole spacing centre to centre,
        default 100 x 100; or the rectangle's size, default the part's size
        rounded up to the next 10 mm - the stock grows to take it), centre ([x, y], default the
        stock centre), start_z (default the stock top), bottom_z (default
        through the stock by the overcut), ramp_angle; rectangles:
        depth_per_pass, feed; tabbed: tab_width (along the cut, default 1),
        tab_height (default 1), tab_depth (across the cut, default 10),
        tab_z (the tabs' bottom, default the stock bottom). A cut reaching
        into the part gives a warning.
        """
        return self._add("register", [], params, enabled=enabled)

    def manual(self, code: str, *, name: str = "Manual program", enabled: bool = True) -> "Job":
        """A hand-written G-code program (a Manual op, as on the Manual tab),
        sent as it is written. The code is in program coordinates (relative
        to the G-code origin); incremental (G91) moves start where the op
        before it leaves the tool, or above X0 Y0 at the clearance height
        over the stock top if it is the first. Its errors stop generate();
        its warnings (e.g. a cut with the spindle off) are in Result.warnings.
        """
        return self._add("manual", [], {"code": code, "name": name}, enabled=enabled)

    def finish(self, *, enabled: bool = True, **params) -> "Job":
        """Finish the part's walls after roughing (Finish on the Step Milling
        tab): one climb-milled lap round every wall at each Z step, from the
        part top down. Nothing else is cut, so add a rough() before it
        (stepCAM warns otherwise: see Result.warnings).

        tool (an end mill or a ball nose tool number), z_step (default 0.1 mm), stock_to_leave, feed, speed, start_z,
        bottom_z.
        """
        return self._add("finish", [], params, enabled=enabled)

    def face(self, faces: Selection = ">Z", *, enabled: bool = True, **params) -> "Job":
        """Face down to each flat, up-facing face.

        tool, stepover (%), depth_per_pass, extra (past the outline + tool
        radius), feed, speed, start_z, pattern ("unidirectional" / "zigzag" /
        "spiral" / "square_spiral").
        """
        return self._add("face", [_face_pick(f) for f in self._faces(faces)], params, enabled=enabled)

    def pocket(self, target: Selection, *, enabled: bool = True, **params) -> "Job":
        """Pocket down to flat or sloped up-facing faces, or inside closed,
        level loops of edges (one pocket per loop).

        tool, strategy, entry, stepover (%), finish (finish pass amount),
        depth_per_pass, ramp_angle, keep_islands, feed, speed, start_z,
        floor_z (edge pockets).
        """
        objs = self._select(target, "face")
        if all(isinstance(o, cq.Face) for o in objs):
            return self._add("pocket", [_face_pick(f) for f in objs], params, on="face", enabled=enabled)
        edges = self._edges(objs, faces_ok=False)
        return self._add("pocket", [p for e in edges for p in _edge_picks(e)], params, on="edge", enabled=enabled)

    def profile(self, edges: Selection, *, side: str = "outside", enabled: bool = True, **params) -> "Job":
        """Profile along level edge loops / chains (one profile per chain).
        A face selects its outer outline.

        side ("outside" / "inside" / "center"), direction ("climb" /
        "conventional", closed loops inside / outside), tool,
        depth_per_pass, ramp_angle, feed, speed, start_z, bottom_z, overcut
        (Z offset of the last pass from bottom_z, default -0.5 from the
        settings: 0.5 mm below it).
        """
        es = self._edges(edges, faces_ok=True)
        return self._add("profile", [p for e in es for p in _edge_picks(e)], {"side": side, **params}, enabled=enabled)

    def engrave(self, face: Selection, text: str, *, at: Optional[Sequence[float]] = None, enabled: bool = True, **params) -> "Job":
        """Engrave text into a flat, up-facing face.

        at: anchor point (X, Y) in machine coordinates (default: well inside
        the face); or give dx / dy from the face centre. height (capitals),
        depth, depth_per_pass, font ("Sans", "Mono" or a .ttf / .otf path),
        tool (an engraving bit or end mill number), align ("left" /
        "center" / "right"), valign ("top" / "center" / "bottom"), angle
        (degrees CCW from +X), feed, speed.
        """
        fs = self._faces(face)
        return self._add("engrave", [_face_pick(f, at) for f in fs], {"text": text, **params}, enabled=enabled)

    def thread(self, holes: Selection, *, enabled: bool = True, **params) -> "Job":
        """Bore and thread mill cylindrical holes (Add to thread milling).

        The size, start Z, length and locations come from the model. Holes of
        different size, top or depth become separate items. Override them
        with thread ("M3"), length, start_z, descent_angle and tool (the
        boring end mill).
        """
        return self._add("thread", [_face_pick(f) for f in self._faces(holes)], params, enabled=enabled)

    def thread_alike(self, hole: Selection, *, enabled: bool = True, **params) -> "Job":
        """Thread mill every hole in the model like the selected one (same Ø,
        depth and blind / through type), skipping holes already threaded."""
        return self._add("thread_alike", [_face_pick(f) for f in self._faces(hole)], params, enabled=enabled)

    def omit(self, faces: Selection, *, enabled: bool = True) -> "Job":
        """Omit areas (Omit area on the right-click menu): each selected face's
        pocket, hole or step is treated as filled in, up to the lowest flat
        surface round its top, by every op added after this one.

        Pick any face of the area: its floor, a wall, or a hole's wall.
        """
        return self._add("omit", [_face_pick(f) for f in self._faces(faces)], {}, enabled=enabled)

    def tabs(self, edges: Selection, *, at: Union[float, Sequence[float]] = 0.5, enabled: bool = True, **params) -> "Job":
        """Mill tabs on each selected edge, at fraction(s) `at` along it
        (0.5 = the middle; e.g. at=(0.25, 0.75) for two per edge).

        width (along the edge), depth (across it), height (up from the edge),
        position: "edge" (the default), "centre" (centred half way up the
        part) or "base" (up from the part's bottom). Every cut lifts over
        the tabs.
        """
        es = self._edges(edges, faces_ok=False)
        return self._add("tab", [p for e in es for p in _edge_picks(e, at)], params, enabled=enabled)

    # -------------------------------------------------------------- output
    def spec(
        self, step_path: str, gcode: Optional[str] = None, job: Optional[str] = None, simulate: Union[bool, dict] = False, stock_path: Optional[str] = None
    ) -> dict:
        """The `stepcam batch` request for this job (stock_path: the stock
        model's STEP file, when the stock is a CadQuery object)."""
        s: dict = {"step": str(step_path), "stock": self.stock, "rapid_above": self.rapid_above, "ops": self.ops}
        if isinstance(self.stock_model, str):
            stock_path = self.stock_model
        if self.stock_model is not None:
            if stock_path is None:
                raise ValueError("the stock model needs exporting: pass stock_path")
            s["stock_model"] = {"path": str(stock_path), "shift": self.stock_shift}
        if self.settings_file:
            s["settings_file"] = str(Path(self.settings_file).resolve())
        if self.settings:
            s["settings"] = self.settings
        if self.placement:
            s["placement"] = self.placement
        if self.origin:
            s["origin"] = self.origin
        if gcode:
            s["gcode_out"] = str(gcode)
        if job:
            s["job_out"] = str(job)
        if simulate:
            s["simulate"] = simulate if isinstance(simulate, dict) else {}
        return s

    def generate(
        self,
        gcode: Optional[str] = "part.nc",
        *,
        job: Optional[str] = None,
        step: Optional[str] = None,
        simulate: Union[bool, dict] = False,
        check: bool = True,
    ) -> Result:
        """Write the G-code (None: keep it in memory, see Result.gcode), the job
        file (default: next to the G-code as <name>.stepcam.json) and the
        part's STEP file (default <name>.step beside the job, which the job
        refers to) - and a CadQuery stock model's (<name>-stock.step).

        simulate: True or {"detail": 150..2000 cells, "tolerance": mm} runs
        the program through the simulator and fills Result.simulation.
        check: raise StepCamError when stepCAM reports errors.
        """
        base = Path(gcode or "part.nc").resolve()
        job_path = Path(job).resolve() if job else base.with_suffix(".stepcam.json")
        step_path = Path(step).resolve() if step else job_path.with_name(job_path.name.replace(".stepcam.json", "") + ".step")
        step_path.parent.mkdir(parents=True, exist_ok=True)
        cq.exporters.export(self.part, str(step_path))
        stock_path = None
        if self.stock_model is not None and not isinstance(self.stock_model, str):
            stock_path = step_path.with_name(step_path.stem + "-stock.step")
            cq.exporters.export(self.stock_model, str(stock_path))
        spec = self.spec(str(step_path), str(base) if gcode else None, str(job_path), simulate, str(stock_path) if stock_path else None)
        proc = subprocess.run([find_binary(self.binary), "batch", "-"], input=json.dumps(spec), capture_output=True, text=True)
        try:
            rep = json.loads(proc.stdout)
        except json.JSONDecodeError:
            raise StepCamError([f"stepcam batch failed (exit {proc.returncode}): {proc.stderr.strip() or proc.stdout.strip()}"])
        res = Result(
            ok=bool(rep.get("ok")),
            errors=rep.get("errors", []),
            warnings=rep.get("warnings", []),
            ops=rep.get("ops", []),
            lines=rep.get("lines", 0),
            run_time=rep.get("run_time", 0.0),
            run_time_text=rep.get("run_time_text", ""),
            gcode_path=rep.get("gcode"),
            job_path=rep.get("job"),
            step_path=str(step_path),
            stock=rep.get("stock", {}),
            origin=rep.get("origin", []),
            simulation=rep.get("simulation"),
            report=rep,
        )
        if res.ok:
            self.job_path = res.job_path
        if check and not res.ok:
            raise StepCamError(res.errors, rep)
        return res

    def open(self, job: Optional[str] = None) -> subprocess.Popen:
        """Open the generated job in the stepCAM app (to look at it or simulate it)."""
        path = job or self.job_path
        if not path:
            raise RuntimeError("generate() the job first (or pass job=)")
        return subprocess.Popen([find_binary(self.binary), str(path)])


# ---------------------------------------------------------------- setups
#: Which way of the part faces up (+Z) in a setup: the turn that does it
#: (axis, degrees, right-handed).
_UP = {
    "+Z": ((0.0, 0.0, 1.0), 0.0),
    "-Z": ((1.0, 0.0, 0.0), 180.0),
    "+Y": ((1.0, 0.0, 0.0), 90.0),
    "-Y": ((1.0, 0.0, 0.0), -90.0),
    "+X": ((0.0, 1.0, 0.0), -90.0),
    "-X": ((0.0, 1.0, 0.0), 90.0),
}


def _rot(axis: Sequence[float], deg: float) -> list:
    """3x3 rotation about a unit axis (right-handed, degrees)."""
    import math

    x, y, z = axis
    c, s_ = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    t = 1 - c
    return [
        [t * x * x + c, t * x * y - s_ * z, t * x * z + s_ * y],
        [t * x * y + s_ * z, t * y * y + c, t * y * z - s_ * x],
        [t * x * z - s_ * y, t * y * z + s_ * x, t * z * z + c],
    ]


def _mul(a: list, b: list) -> list:
    return [[sum(a[r][k] * b[k][c] for k in range(3)) for c in range(3)] for r in range(3)]


def _apply(m: list, p: Sequence[float]) -> list:
    return [sum(m[r][k] * p[k] for k in range(3)) for r in range(3)]


def _transpose(m: list) -> list:
    return [[m[c][r] for c in range(3)] for r in range(3)]


def _stl_read(path: str) -> list:
    """Triangles of a binary STL (as stepCAM writes them)."""
    import struct

    data = Path(path).read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    return [[struct.unpack_from("<3f", data, 84 + 50 * k + 12 + 12 * v) for v in range(3)] for k in range(n)]


def _stl_write(path: str, tris: list, header: str = "stepCAM") -> None:
    import struct

    out = bytearray(header.encode()[:80].ljust(80, b" "))
    out += struct.pack("<I", len(tris))
    for t in tris:
        out += struct.pack("<3f", 0.0, 0.0, 0.0)
        for p in t:
            out += struct.pack("<3f", *p)
        out += b"\0\0"
    Path(path).write_bytes(bytes(out))


class Setup(Job):
    """One setup of a `Program`: a `Job` for the part turned the way it sits
    on the machine in this setup. Selectors work in this setup's
    coordinates: ">Z" is the face on top in this setup. Add operations as for
    any Job. A point p of the part (as given to the Program) is at
    `rot` p + `offset` here."""

    name: str
    up: str
    turn: float
    rot: list
    offset: list
    result: Optional[Result]

    def to_part(self, p: Sequence[float]) -> list:
        """A point of this setup back in the part's own coordinates."""
        return _apply(_transpose(self.rot), [p[k] - self.offset[k] for k in range(3)])

    def dir_to_part(self, d: Sequence[float]) -> list:
        return _apply(_transpose(self.rot), d)


@dataclass
class ProgramResult:
    """What `Program.generate()` produced."""

    ok: bool
    #: The setups' results, in order (each a Result: gcode_path, job_path,
    #: warnings, simulation, faces, ...).
    setups: list
    #: Every face of the part, in the part's own coordinates, with
    #: done_in (the setups, 1-based, that finished it), best_reachable_pct,
    #: best_cut_pct, best_max_left and status: "done", "partial" (reached
    #: and mostly cut - e.g. a pocket wall with the cutter's radius left in
    #: its inside corners), "not cut" (reached, but no operation cut it) or
    #: "not reached" (no setup can get a tool to it from above).
    faces: list
    #: The faces no setup finished: what another setup (or a different
    #: operation) still has to cut.
    faces_left: list

    def summary(self) -> str:
        """A short text report: each setup's program, run time, simulation
        problems, and the faces still to do."""
        lines = []
        for k, r in enumerate(self.setups, 1):
            sim = r.simulation or {}
            ev = sim.get("events", [])
            lines.append(
                f"setup {k}: {Path(r.gcode_path).name if r.gcode_path else '-'} {r.lines} lines {r.run_time_text}; "
                f"gouge {sim.get('max_gouge', 0):.3f} mm ({sim.get('gouged_cells', 0)} cells); {len(ev)} events; {len(r.warnings)} warnings"
            )
            for w in r.warnings:
                lines.append(f"  warning: {w}")
            for e in ev:
                lines.append(f"  event: {e}")
        lines.append(f"faces left: {len(self.faces_left)} of {len(self.faces)}")
        for f in self.faces_left:
            c = ", ".join(f"{v:.2f}" for v in f["centre"])
            extra = f" normal {[round(v, 3) for v in f['normal']]}" if "normal" in f else (f" r{f.get('radius', 0):.3f} axis {[round(v, 3) for v in f.get('axis', [])]}" if f["kind"] == "cylinder" else "")
            lines.append(
                f"  face {f['index']} {f['status']}: {f['kind']} at ({c}){extra}, area {f['area']:.1f}; "
                f"best setup reached {f['best_reachable_pct']}%, cut {f['best_cut_pct']}%, left up to {f['best_max_left']} mm"
            )
        return "\n".join(lines)


class Program:
    """A part made in several setups (turned over, or on its side, between
    them). Each setup's stock is what the setup before it left, so later
    setups cut only what is still there; and `generate()` reports which
    faces of the part every setup finished, and which are still left::

        prog = Program("bracket.step", stock=(4, 4, 2))
        top = prog.setup("top")                  # the part as it is: +Z up
        top.rough(tool=4).finish(tool=4)
        bottom = prog.setup("bottom", up="-Z")   # turned over about X
        bottom.rough(tool=4).face("<Z")          # selectors in this setup's coordinates
        res = prog.generate("out")
        print(res.summary())

    part:   a STEP file (path), or a CadQuery Workplane / Shape.
    stock:  the first setup's stock, as for `Job` (box sizes, or a stock model).
    name:   file names start with this (default: the STEP file's name, or "part").
    Other keywords (settings, settings_file, origin_xy, origin_z, rapid_above,
    stock_offset, stock_z_anchor, binary) are given to every setup unless
    the setup sets its own.
    """

    def __init__(self, part: Union[str, Path, cq.Workplane, cq.Shape], *, stock: Any = (0.0, 0.0, 0.0), name: Optional[str] = None, **job_kwargs):
        if isinstance(part, (str, Path)):
            self.step_path = str(Path(part).resolve())
            self.part = cq.importers.importStep(self.step_path)
            self.name = name or Path(part).stem
        else:
            self.step_path = None
            self.part = part if isinstance(part, cq.Workplane) else cq.Workplane().add(part)
            self.name = name or "part"
        self.stock = stock
        self.job_kwargs = job_kwargs
        self.setups: list = []

    def setup(self, name: str, *, up: str = "+Z", turn: float = 0.0, **job_kwargs) -> Setup:
        """Add a setup: `up` is the side of the part facing up ("+Z", "-Z",
        "+X", "-X", "+Y", "-Y"), then the part is turned `turn` degrees about
        Z (anticlockwise seen from above). The part sits with its top at Z0
        and its bounding box's corner at X0 Y0. Returns the setup's Job."""
        if up not in _UP:
            raise ValueError(f"up must be one of {', '.join(_UP)}, not {up!r}")
        axis, deg = _UP[up]
        rot = _mul(_rot((0.0, 0.0, 1.0), turn), _rot(axis, deg))
        wp = self.part
        if deg:
            wp = wp.rotate((0, 0, 0), axis, deg)
        if turn:
            wp = wp.rotate((0, 0, 0), (0, 0, 1), turn)
        bb = wp.val().BoundingBox()
        offset = [-bb.xmin, -bb.ymin, -bb.zmax]
        wp = wp.translate(tuple(offset))
        kw = {**self.job_kwargs, **job_kwargs}
        if not self.setups:
            kw.setdefault("stock", self.stock)
        s = Setup(wp, **kw)
        s.name, s.up, s.turn, s.rot, s.offset, s.result = name, up, turn, rot, offset, None
        self.setups.append(s)
        return s

    def generate(self, out_dir: Union[str, Path] = ".", *, detail: int = 300, tolerance: float = 0.02, check: bool = True) -> ProgramResult:
        """Generate every setup in order into `out_dir`: <name>-<k>-<setup>.nc,
        its .stepcam.json job (open it in stepCAM to look), and the stock it
        leaves (<name>-<k>-<setup>-after.stl), which the next setup starts
        from (turned to suit it). Each setup is simulated (`detail` cells
        along the stock; `tolerance` for at size)."""
        if not self.setups:
            raise ValueError("add a setup first: Program.setup(...)")
        out = Path(out_dir).resolve()
        out.mkdir(parents=True, exist_ok=True)
        results = []
        for k, s in enumerate(self.setups):
            stem = f"{self.name}-{k + 1}-{s.name}".replace(" ", "_")
            if k > 0:
                # the stock the setup before left, turned the way this one sits
                prev, prev_res = self.setups[k - 1], results[k - 1]
                src = (prev_res.simulation or {}).get("stock_out")
                if not src:
                    raise StepCamError([f"setup {k} left no stock to carry over"])
                tris = [[_apply(s.rot, prev.to_part(p)) for p in t] for t in _stl_read(src)]
                tris = [[[p[i] + s.offset[i] for i in range(3)] for p in t] for t in tris]
                stock_path = out / f"{stem}-stock.stl"
                _stl_write(str(stock_path), tris, f"stepCAM stock for {stem}")
                s.stock_model = str(stock_path)
                s.stock = {"x": 0.0, "y": 0.0, "z": 0.0, "offset": True, "z_anchor": "bottom"}
            sim = {"detail": detail, "tolerance": tolerance, "stock_out": str(out / f"{stem}-after.stl")}
            res = s.generate(str(out / f"{stem}.nc"), simulate=sim, check=check)
            s.result = res
            results.append(res)
            if not res.ok:
                return ProgramResult(False, results, [], [])
        faces = self._merge_faces(results)
        return ProgramResult(all(r.ok for r in results), results, faces, [f for f in faces if not f["done_in"]])

    def _merge_faces(self, results: list) -> list:
        """Every face, in the part's own coordinates, with the setups that
        finished it. Faces are matched between setups by their place on the
        part (each setup's STEP is the same part, turned)."""
        merged: list = []
        for k, (s, r) in enumerate(zip(self.setups, results), 1):
            for f in r.faces:
                c = s.to_part(f["centre"])
                same = next((m for m in merged if m["kind"] == f["kind"] and abs(m["area"] - f["area"]) <= 0.02 * max(m["area"], 1e-6) + 1e-6 and sum((m["centre"][i] - c[i]) ** 2 for i in range(3)) < 0.05 ** 2), None)
                if same is None:
                    same = {k_: v for k_, v in f.items() if k_ not in ("done", "reachable_pct", "cut_pct", "max_left")}
                    same["centre"] = c
                    if "normal" in f:
                        same["normal"] = s.dir_to_part(f["normal"])
                    if "axis" in f:
                        same["axis"] = s.dir_to_part(f["axis"])
                    same.update(done_in=[], best_reachable_pct=0.0, best_cut_pct=0.0, best_max_left=None)
                    merged.append(same)
                if f.get("done"):
                    same["done_in"].append(k)
                same["best_reachable_pct"] = max(same["best_reachable_pct"], f.get("reachable_pct", 0.0))
                if f.get("reachable_pct", 0.0) > 0:
                    ml = f.get("max_left", 0.0)
                    same["best_max_left"] = ml if same["best_max_left"] is None else min(same["best_max_left"], ml)
                    same["best_cut_pct"] = max(same["best_cut_pct"], f.get("cut_pct", 0.0))
        for m in merged:
            m["status"] = "done" if m["done_in"] else ("partial" if m["best_cut_pct"] >= 50.0 else ("not cut" if m["best_reachable_pct"] > 0 else "not reached"))
        return merged

