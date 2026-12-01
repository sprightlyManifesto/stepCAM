//! Manual programs: hand-written G-code kept as an operation of its own in a
//! step milling job (the Manual tab edits it).
//!
//! A program is a list of blocks: plain text, and transforms (mirror, rotate,
//! copy down) of a body of blocks. A transform's code is made from its body
//! each time, so changing its values re-makes it. The code is in program
//! coordinates (as it is sent to the machine).
//!
//! `analyze` reads a program for the editor: syntax errors (with the columns
//! to underline), warnings, the moves for the backplot and the tool loaded at
//! every line.

use crate::gcode::fmt;
use crate::model::{Settings, ThreadSize};
use serde::{Deserialize, Serialize};

pub type P3 = [f64; 3];

/// A hand-edited program.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ManualOp {
    pub name: String,
    pub blocks: Vec<Block>,
}

impl Default for ManualOp {
    fn default() -> Self {
        ManualOp { name: "Manual program".into(), blocks: vec![Block::Text(String::new())] }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Block {
    Text(String),
    Xform(Xform),
}

/// Code made by transforming a body of blocks (shown folded in the editor).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Xform {
    pub kind: XKind,
    pub body: Vec<Block>,
    /// Unfolded in the editor.
    #[serde(default)]
    pub open: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum XKind {
    /// Mirror in the line through (cx, cy) at `angle` degrees from +X;
    /// `keep` leaves the original moves in front of the mirrored ones.
    Mirror { cx: f64, cy: f64, angle: f64, keep: bool },
    /// Rotate `angle` degrees (anticlockwise) about (cx, cy).
    Rotate { cx: f64, cy: f64, angle: f64, keep: bool },
    /// The moves, then copies of them stepped down to `final_z` in equal
    /// steps of at most `layer`.
    CopyDown { layer: f64, final_z: f64 },
}

/// Where a program line came from: the text block at `path` (block indices,
/// outermost first, through transform bodies) and its line there.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct SrcRef {
    pub path: Vec<usize>,
    pub line: usize,
}

/// A program as lines, with where each came from (None: made by a
/// transform, e.g. a copy's heading comment).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Flat {
    pub lines: Vec<String>,
    pub src: Vec<Option<SrcRef>>,
}

impl Flat {
    fn push(&mut self, line: String, src: Option<SrcRef>) {
        self.lines.push(line);
        self.src.push(src);
    }
    pub fn code(&self) -> String {
        let mut s = self.lines.join("\n");
        if !s.is_empty() {
            s.push('\n');
        }
        s
    }
}

/// Lines of a text block ("" has none).
pub fn text_lines(t: &str) -> Vec<&str> {
    if t.is_empty() {
        vec![]
    } else {
        t.split('\n').map(|l| l.strip_suffix('\r').unwrap_or(l)).collect()
    }
}

impl ManualOp {
    pub fn from_code(name: &str, code: &str) -> ManualOp {
        let code = code.replace("\r\n", "\n");
        ManualOp { name: name.into(), blocks: vec![Block::Text(code.trim_end_matches('\n').to_string())] }
    }

    pub fn flat(&self) -> Flat {
        flatten(&self.blocks)
    }

    /// The program text.
    pub fn code(&self) -> String {
        self.flat().code()
    }

    pub fn line_count(&self) -> usize {
        self.flat().lines.len()
    }
}

/// The end of a move: `target` words are positions (absolute) or
/// distances from `pos` (incremental, unknown if `pos` is); axes not given
/// stay where they are.
pub fn resolve(abs: bool, pos: [Option<f64>; 3], target: [Option<f64>; 3]) -> [Option<f64>; 3] {
    std::array::from_fn(|k| match target[k] {
        Some(t) if abs => Some(t),
        Some(d) => pos[k].map(|p| p + d),
        None => pos[k],
    })
}

/// Modal state while reading a program: positions (absolute, None until
/// known), motion G0-G3, incremental (G91), arc plane (17, 18, 19).
#[derive(Clone, Debug, PartialEq)]
pub struct Modal {
    pub pos: [Option<f64>; 3],
    pub motion: u8,
    pub inc: bool,
    pub plane: u8,
}

impl Default for Modal {
    fn default() -> Self {
        Modal { pos: [None; 3], motion: 0, inc: false, plane: 17 }
    }
}

impl Modal {
    /// The modes a line sets (before its moves).
    fn modes(&mut self, lx: &Lexed) -> bool {
        let mut machine = false;
        for t in lx.toks.iter().filter(|t| t.letter == 'G' && is_int(t.val)) {
            match t.val as i64 {
                g @ 0..=3 => self.motion = g as u8,
                g @ 17..=19 => self.plane = g as u8,
                90 => self.inc = false,
                91 => self.inc = true,
                53 => machine = true,
                _ => {}
            }
        }
        machine
    }

    pub fn scan(&mut self, line: &str) {
        let lx = lex(line);
        // (machine coordinates: not followed)
        if self.modes(&lx) {
            return;
        }
        let mut target = [None; 3];
        for t in &lx.toks {
            match t.letter {
                'X' => target[0] = Some(t.val),
                'Y' => target[1] = Some(t.val),
                'Z' => target[2] = Some(t.val),
                _ => {}
            }
        }
        self.pos = resolve(!self.inc, self.pos, target);
    }
}

/// Where a program leaves the machine, starting from `start`.
pub fn end_modal(code: &str, start: Modal) -> Modal {
    let mut m = start;
    for l in code.lines() {
        m.scan(l);
    }
    m
}

/// Where a manual program starts in a generated program (program
/// coordinates): where the code before its "(op N: " line leaves the tool,
/// if that is known in X, Y and Z.
pub fn start_in(gcode: &str, op_index: usize) -> Option<P3> {
    let mark = format!("(op {}: ", op_index + 1);
    let mut m = Modal::default();
    for l in gcode.lines() {
        if l.starts_with(&mark) {
            return match m.pos {
                [Some(x), Some(y), Some(z)] => Some([x, y, z]),
                _ => None,
            };
        }
        m.scan(l);
    }
    None
}

pub fn flatten(blocks: &[Block]) -> Flat {
    let mut out = Flat::default();
    flat_into(blocks, &mut vec![], &mut Modal::default(), &mut out);
    out
}

fn flat_into(blocks: &[Block], path: &mut Vec<usize>, st: &mut Modal, out: &mut Flat) {
    for (k, b) in blocks.iter().enumerate() {
        path.push(k);
        match b {
            Block::Text(t) => {
                for (i, l) in text_lines(t).into_iter().enumerate() {
                    st.scan(l);
                    out.push(l.to_string(), Some(SrcRef { path: path.clone(), line: i }));
                }
            }
            Block::Xform(x) => {
                let pre = st.clone();
                let mut body = Flat::default();
                flat_into(&x.body, path, &mut pre.clone(), &mut body);
                for (l, s) in x.generate(&body, &pre).0.into_iter() {
                    st.scan(&l);
                    out.push(l, s);
                }
            }
        }
        path.pop();
    }
}

/// A transform of one copy of the body.
#[derive(Clone, Copy, Debug)]
enum Tf {
    Same,
    /// p -> c + m (p - c); arcs change direction if `flip`.
    Plane { m: [[f64; 2]; 2], c: [f64; 2], flip: bool },
    /// Z at or below `top` goes down by `dz`.
    Down { dz: f64, top: f64 },
}

/// Copy down: (copies below the original, step, lowest Z of the body's cuts,
/// highest Z of them).
pub fn copy_down_plan(body: &Flat, pre: &Modal, layer: f64, final_z: f64) -> Result<(usize, f64, f64, f64), String> {
    let mut st = pre.clone();
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for l in &body.lines {
        st.scan(l);
        let moves = lex(l).toks.iter().any(|t| matches!(t.letter, 'X' | 'Y' | 'Z'));
        if moves && st.inc {
            return Err("copy down needs absolute moves (G90): the moves are incremental (G91)".into());
        }
        if moves && st.motion != 0 {
            if let Some(z) = st.pos[2] {
                lo = lo.min(z);
                hi = hi.max(z);
            }
        }
    }
    if !lo.is_finite() {
        return Err("no cutting moves (G1 / G2 / G3 with a Z) to copy down".into());
    }
    if !(layer > 0.0) {
        return Err("the layer height must be > 0".into());
    }
    let depth = lo - final_z;
    if depth <= 1e-9 {
        return Err(format!("the final Z {} must be below the moves' lowest cut Z{}", fmt(final_z), fmt(lo)));
    }
    let n = ((depth / layer) - 1e-9).ceil().max(1.0) as usize;
    Ok((n, depth / n as f64, lo, hi))
}

impl XKind {
    /// What the transform does, for its folded line.
    pub fn describe(&self) -> String {
        match *self {
            XKind::Mirror { cx, cy, angle, keep } => format!("⇋ Mirror in the line through X{} Y{} at {}°{}", fmt(cx), fmt(cy), fmt(angle), if keep { ", keeping the original" } else { "" }),
            XKind::Rotate { cx, cy, angle, keep } => format!("⟲ Rotate {}° about X{} Y{}{}", fmt(angle), fmt(cx), fmt(cy), if keep { ", keeping the original" } else { "" }),
            XKind::CopyDown { layer, final_z } => format!("⇊ Copy down to Z{} in layers of at most {}", fmt(final_z), fmt(layer)),
        }
    }
}

impl Xform {
    /// The generated lines, and a problem with the values (the body is then
    /// left as it is).
    pub fn generate(&self, body: &Flat, pre: &Modal) -> (Vec<(String, Option<SrcRef>)>, Option<String>) {
        let mut copies: Vec<(Option<String>, Tf)> = vec![];
        let mut problem = None;
        match self.kind {
            XKind::Mirror { cx, cy, angle, keep } => {
                let (s, c) = (2.0 * angle).to_radians().sin_cos();
                if keep {
                    copies.push((None, Tf::Same));
                }
                copies.push((keep.then(|| "(mirrored copy)".to_string()), Tf::Plane { m: [[c, s], [s, -c]], c: [cx, cy], flip: true }));
            }
            XKind::Rotate { cx, cy, angle, keep } => {
                let (s, c) = angle.to_radians().sin_cos();
                if keep {
                    copies.push((None, Tf::Same));
                }
                copies.push((keep.then(|| format!("(rotated {}° copy)", fmt(angle))), Tf::Plane { m: [[c, -s], [s, c]], c: [cx, cy], flip: false }));
            }
            XKind::CopyDown { layer, final_z } => {
                copies.push((None, Tf::Same));
                match copy_down_plan(body, pre, layer, final_z) {
                    Ok((n, step, lo, hi)) => {
                        for k in 1..=n {
                            let dz = step * k as f64;
                            copies.push((Some(format!("(layer {}/{}: Z{})", k + 1, n + 1, fmt(lo - dz))), Tf::Down { dz, top: hi }));
                        }
                    }
                    Err(e) => problem = Some(e),
                }
            }
        }
        if matches!(self.kind, XKind::Mirror { .. } | XKind::Rotate { .. }) {
            let mut st = pre.clone();
            for l in &body.lines {
                st.scan(l);
                if st.plane != 17 && (st.motion == 2 || st.motion == 3) && lex(l).toks.iter().any(|t| matches!(t.letter, 'X' | 'Y' | 'Z')) {
                    return (body.lines.iter().cloned().zip(body.src.iter().cloned()).collect(), Some("mirror and rotate only work on arcs in the XY plane (G17)".into()));
                }
            }
        }
        let mut out = vec![];
        let mut st = pre.clone();
        for (head, tf) in copies {
            if let Some(h) = head {
                out.push((h, None));
            }
            for (l, s) in body.lines.iter().zip(&body.src) {
                let before = st.clone();
                st.scan(l);
                out.push((transform_line(l, &before, tf), s.clone()));
            }
            // each copy starts from where the body starts
            st = pre.clone();
        }
        (out, problem)
    }

    /// Lines of code it makes.
    pub fn summary(&self, pre: &Modal) -> String {
        let body = flatten(&self.body);
        let (gen, problem) = self.generate(&body, pre);
        let mut s = self.kind.describe();
        if let XKind::CopyDown { layer, final_z } = self.kind {
            if let Ok((n, step, ..)) = copy_down_plan(&body, pre, layer, final_z) {
                s = format!("⇊ Copy down to Z{}: {} more layer{} {} apart", fmt(final_z), n, if n == 1 { "" } else { "s" }, fmt(step));
            }
        }
        match problem {
            Some(p) => format!("{s} - {p}"),
            None => format!("{s} · {} → {} lines", body.lines.len(), gen.len()),
        }
    }
}

/// One line with the transform applied. `st` is the modal state before it
/// (in the body's own coordinates).
fn transform_line(line: &str, st: &Modal, tf: Tf) -> String {
    if matches!(tf, Tf::Same) {
        return line.to_string();
    }
    let lx = lex(line);
    if !lx.errors.is_empty() {
        return line.to_string();
    }
    let mut md = st.clone();
    let machine = md.modes(&lx);
    if machine {
        return line.to_string();
    }
    let motion = md.motion;
    let inc = md.inc;
    let mut end = st.pos;
    for t in &lx.toks {
        match t.letter {
            'X' => end[0] = Some(t.val),
            'Y' => end[1] = Some(t.val),
            'Z' => end[2] = Some(t.val),
            _ => {}
        }
    }
    let get = |l: char| lx.toks.iter().find(|t| t.letter == l).map(|t| t.val);
    let has = |c: char| lx.toks.iter().any(|t| t.letter == c);
    let mut words: Vec<String> = vec![];
    match tf {
        Tf::Same => unreachable!(),
        Tf::Down { dz, top } => {
            for t in &lx.toks {
                if t.letter == 'Z' && t.val <= top + 1e-9 {
                    words.push(format!("Z{}", fmt(t.val - dz)));
                } else {
                    words.push(t.text.clone());
                }
            }
        }
        Tf::Plane { m, c, flip } => {
            let arc = motion == 2 || motion == 3;
            let xy = match (has('X') || has('Y'), end[0], end[1]) {
                // incremental: the distances turn, no centre
                (true, ..) if inc => {
                    let (dx, dy) = (get('X').unwrap_or(0.0), get('Y').unwrap_or(0.0));
                    Some(format!("X{} Y{}", fmt(m[0][0] * dx + m[0][1] * dy), fmt(m[1][0] * dx + m[1][1] * dy)))
                }
                (true, Some(x), Some(y)) => {
                    let (dx, dy) = (x - c[0], y - c[1]);
                    Some(format!("X{} Y{}", fmt(c[0] + m[0][0] * dx + m[0][1] * dy), fmt(c[1] + m[1][0] * dx + m[1][1] * dy)))
                }
                _ => None,
            };
            let ij = if arc && (has('I') || has('J')) {
                let (i, j) = (get('I').unwrap_or(0.0), get('J').unwrap_or(0.0));
                Some(format!("I{} J{}", fmt(m[0][0] * i + m[0][1] * j), fmt(m[1][0] * i + m[1][1] * j)))
            } else {
                None
            };
            let swapped = |g: u8| if g == 2 { "G3" } else { "G2" };
            let has_motion_g = lx.toks.iter().any(|t| t.letter == 'G' && is_int(t.val) && (0.0..=3.0).contains(&t.val));
            if flip && arc && !has_motion_g && (has('X') || has('Y') || has('Z')) {
                words.push(swapped(motion).to_string());
            }
            let (mut xy_done, mut ij_done) = (false, false);
            for t in &lx.toks {
                match t.letter {
                    'X' | 'Y' if xy.is_some() => {
                        if !xy_done {
                            words.push(xy.clone().unwrap());
                            xy_done = true;
                        }
                    }
                    'I' | 'J' if ij.is_some() => {
                        if !ij_done {
                            words.push(ij.clone().unwrap());
                            ij_done = true;
                        }
                    }
                    'G' if flip && is_int(t.val) && (t.val == 2.0 || t.val == 3.0) => words.push(swapped(t.val as u8).to_string()),
                    _ => words.push(t.text.clone()),
                }
            }
        }
    }
    let mut s = words.join(" ");
    for c in &lx.comments {
        if !s.is_empty() {
            s.push(' ');
        }
        s.push_str(c);
    }
    s
}

// ------------------------------------------------------------------ lexing

/// A word: letter and value, its text and character columns [start, end).
#[derive(Clone, Debug, PartialEq)]
pub struct Tok {
    pub letter: char,
    pub val: f64,
    pub text: String,
    pub col: (usize, usize),
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Lexed {
    pub toks: Vec<Tok>,
    /// Comments as written, "(...)" or "; ...".
    pub comments: Vec<String>,
    /// Character columns [start, end) and message.
    pub errors: Vec<(usize, usize, String)>,
}

fn is_int(v: f64) -> bool {
    (v - v.round()).abs() < 1e-9
}

const LETTERS: &str = "GMTSFXYZIJKRPQHDNOL";

pub fn lex(line: &str) -> Lexed {
    let ch: Vec<char> = line.chars().collect();
    let mut out = Lexed::default();
    let mut i = 0;
    while i < ch.len() {
        let c = ch[i];
        if c == '(' {
            match ch[i + 1..].iter().position(|&d| d == ')') {
                Some(k) => {
                    out.comments.push(ch[i..=i + 1 + k].iter().collect());
                    i += k + 2;
                }
                None => {
                    out.errors.push((i, ch.len(), "comment not closed: add ')'".into()));
                    out.comments.push(ch[i..].iter().collect::<String>() + ")");
                    break;
                }
            }
            continue;
        }
        if c == ';' {
            out.comments.push(ch[i..].iter().collect());
            break;
        }
        if c.is_whitespace() {
            i += 1;
            continue;
        }
        if c == ')' {
            out.errors.push((i, i + 1, "')' without a '('".into()));
            i += 1;
            continue;
        }
        let start = i;
        while i < ch.len() && !ch[i].is_whitespace() && ch[i] != '(' && ch[i] != ';' {
            i += 1;
        }
        let text: String = ch[start..i].iter().collect();
        if text == "%" {
            continue;
        }
        let letter = c.to_ascii_uppercase();
        let num = &text[c.len_utf8()..];
        if !c.is_ascii_alphabetic() || !LETTERS.contains(letter) {
            out.errors.push((start, i, format!("'{text}' is not a G-code word (a letter and a number, e.g. X10)")));
            continue;
        }
        if num.is_empty() {
            out.errors.push((start, i, format!("{letter} needs a number")));
            continue;
        }
        let ok_chars = num.chars().all(|d| d.is_ascii_digit() || matches!(d, '.' | '-' | '+'));
        match num.parse::<f64>() {
            Ok(val) if ok_chars => out.toks.push(Tok { letter, val, text, col: (start, i) }),
            _ => out.errors.push((
                start,
                i,
                if num.chars().any(|d| d.is_ascii_alphabetic()) {
                    format!("'{text}': put a space between words")
                } else {
                    format!("'{num}' is not a number")
                },
            )),
        }
    }
    out
}

// ------------------------------------------------------------------ analysis

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SegKind {
    /// G1 / G2 / G3 with the spindle on.
    Feed,
    Rapid,
    /// A rapid through the stock, or a feed move with the spindle off.
    Bad,
}

#[derive(Clone, Debug)]
pub struct Seg {
    pub line: usize,
    pub kind: SegKind,
    pub pts: Vec<[f32; 3]>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Diag {
    pub line: usize,
    /// Character columns [start, end); end = usize::MAX for the rest of the line.
    pub col: (usize, usize),
    pub msg: String,
    pub error: bool,
}

#[derive(Clone, Debug, Default)]
pub struct Analysis {
    pub segs: Vec<Seg>,
    pub diags: Vec<Diag>,
    /// Tool loaded at each line (after its own tool change).
    pub tool: Vec<Option<u32>>,
    /// Lines with a tool change (M6).
    pub change: Vec<bool>,
    pub bounds: Option<(P3, P3)>,
    /// Arcs whose centre can be fixed, by line.
    pub fixes: std::collections::HashMap<usize, Fix>,
}

impl Analysis {
    pub fn errors(&self) -> impl Iterator<Item = &Diag> {
        self.diags.iter().filter(|d| d.error)
    }
    #[cfg(test)]
    pub fn warnings(&self) -> impl Iterator<Item = &Diag> {
        self.diags.iter().filter(|d| !d.error)
    }
}

/// Stock the rapids must stay out of: a box (program coordinates); None = below Z0.
pub type StockBox = Option<(P3, P3)>;

fn seg_in_box(a: P3, b: P3, lo: P3, hi: P3) -> bool {
    // slab test on the open box
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for k in 0..3 {
        let d = b[k] - a[k];
        if d.abs() < 1e-12 {
            if a[k] <= lo[k] + 1e-6 || a[k] >= hi[k] - 1e-6 {
                return false;
            }
            continue;
        }
        let (mut u, mut v) = ((lo[k] - a[k]) / d, (hi[k] - a[k]) / d);
        if u > v {
            std::mem::swap(&mut u, &mut v);
        }
        t0 = t0.max(u);
        t1 = t1.min(v);
        if t0 >= t1 - 1e-9 {
            return false;
        }
    }
    // more than a touch
    let len = (0..3).map(|k| (b[k] - a[k]).powi(2)).sum::<f64>().sqrt();
    (t1 - t0) * len > 1e-4
}

const ARC_STEP: f64 = std::f64::consts::PI / 24.0;

/// Points along a move (arcs split up), start first.
fn move_points(motion: u8, plane: u8, a: P3, e: P3, off: P3) -> Vec<P3> {
    let mut v = vec![a];
    if motion == 2 || motion == 3 {
        v.extend(crate::gcode::arc_points(motion == 2, plane, a, e, off, |_| ARC_STEP));
    } else {
        v.push(e);
    }
    v
}

/// The centre words of an arc plane (G17 I J, G18 I K, G19 J K).
pub fn centre_letters(plane: u8) -> [char; 2] {
    match plane {
        18 => ['I', 'K'],
        19 => ['J', 'K'],
        _ => ['I', 'J'],
    }
}

/// A suggested change to a line (an arc's centre that reaches its end).
#[derive(Clone, Debug, PartialEq)]
pub struct Fix {
    /// The line as it would be.
    pub line: String,
    /// What changes.
    pub what: String,
}

/// Direction a move leaves its end in (in 3D; arcs: the tangent in their
/// plane).
fn end_dir(motion: u8, plane: u8, a: P3, e: P3, off: P3) -> Option<P3> {
    let d = if motion == 2 || motion == 3 {
        let (u, v, _) = crate::gcode::plane_axes(plane);
        let r = [e[u] - (a[u] + off[u]), e[v] - (a[v] + off[v])];
        let t = if motion == 3 { [-r[1], r[0]] } else { [r[1], -r[0]] };
        let mut d = [0.0; 3];
        d[u] = t[0];
        d[v] = t[1];
        d
    } else {
        [e[0] - a[0], e[1] - a[1], e[2] - a[2]]
    };
    let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    (l > 1e-9).then(|| [d[0] / l, d[1] / l, d[2] / l])
}

/// A centre for the arc on `line` from `a` to `e` that reaches `e`: on the
/// line through `a` square to the move before (`before`, so the arc carries
/// on tangent to it, turning G2 / G3 if the arc has to), or else along the
/// centre given (`off`), scaled. Returns the line with the new centre (and
/// motion), the offset and the motion.
fn arc_fix(line: &str, motion: u8, plane: u8, a: P3, e: P3, off: P3, before: Option<P3>) -> Option<(Fix, P3, u8)> {
    let (u, v, _) = crate::gcode::plane_axes(plane);
    let d = [e[u] - a[u], e[v] - a[v]];
    let dd = d[0] * d[0] + d[1] * d[1];
    if dd < 1e-12 {
        return None;
    }
    let t = before.map(|b| [b[u], b[v]]).filter(|t| t[0].hypot(t[1]) > 1e-6);
    let (n, new_motion, how) = match t {
        Some(t) => {
            let l = t[0].hypot(t[1]);
            // anticlockwise square to the way in
            let n = [-t[1] / l, t[0] / l];
            let den = 2.0 * (n[0] * d[0] + n[1] * d[1]);
            if den.abs() < 1e-9 {
                return None;
            }
            let k = dd / den;
            ([n[0] * k, n[1] * k], if k > 0.0 { 3 } else { 2 }, "tangent to the move before")
        }
        None => {
            let o = [off[u], off[v]];
            let l = o[0].hypot(o[1]);
            if l < 1e-9 {
                return None;
            }
            let den = 2.0 * (o[0] * d[0] + o[1] * d[1]) / l;
            if den.abs() < 1e-9 {
                return None;
            }
            let k = dd / den / l;
            ([o[0] * k, o[1] * k], motion, "its direction kept")
        }
    };
    let mut no = [0.0; 3];
    no[u] = n[0];
    no[v] = n[1];
    let lx = lex(line);
    let letters = centre_letters(plane);
    let mut sorted = [(letters[0], no["IJK".find(letters[0]).unwrap()]), (letters[1], no["IJK".find(letters[1]).unwrap()])];
    sorted.sort_by_key(|x| x.0);
    let centre = format!("{}{} {}{}", sorted[0].0, fmt(sorted[0].1), sorted[1].0, fmt(sorted[1].1));
    let gword = |g: u8| format!("G{g}");
    let mut words: Vec<String> = vec![];
    let has_g = lx.toks.iter().any(|t| t.letter == 'G' && is_int(t.val) && (t.val == 2.0 || t.val == 3.0));
    if !has_g && new_motion != motion {
        words.push(gword(new_motion));
    }
    let mut placed = false;
    let last_axis = lx.toks.iter().rposition(|t| matches!(t.letter, 'X' | 'Y' | 'Z'));
    for (k, t) in lx.toks.iter().enumerate() {
        match t.letter {
            l if letters.contains(&l) => {}
            'G' if is_int(t.val) && (t.val == 2.0 || t.val == 3.0) => words.push(gword(new_motion)),
            _ => words.push(t.text.clone()),
        }
        if Some(k) == last_axis && !placed {
            words.push(centre.clone());
            placed = true;
        }
    }
    if !placed {
        words.push(centre.clone());
    }
    let mut out = words.join(" ");
    for c in &lx.comments {
        out.push(' ');
        out.push_str(c);
    }
    let r = n[0].hypot(n[1]);
    let turn = if new_motion != motion { format!(", G{new_motion} instead of G{motion}") } else { String::new() };
    Some((Fix { line: out, what: format!("{centre} (radius {}, {how}{turn})", fmt(r)) }, no, new_motion))
}

pub fn analyze(lines: &[String], s: &Settings, stock: StockBox, start: P3) -> Analysis {
    let mut an = Analysis::default();
    let (lo, hi) = stock.unwrap_or(([f64::NEG_INFINITY; 3], [f64::INFINITY, f64::INFINITY, 0.0]));
    let mut pos: [Option<f64>; 3] = start.map(Some);
    let mut motion = 0u8;
    let mut plane = 17u8;
    let mut inc = false;
    let mut feed: Option<f64> = None;
    let mut speed = 0.0;
    let mut spindle = false;
    let mut tool: Option<u32> = None;
    let mut pending: Option<u32> = None;
    let mut warned_no_tool = false;
    // the way the last move went at its end (for tangent arcs)
    let mut dir: Option<P3> = None;
    fn grow(b: &mut Option<(P3, P3)>, p: P3) {
        match b {
            None => *b = Some((p, p)),
            Some((l, h)) => {
                for k in 0..3 {
                    l[k] = l[k].min(p[k]);
                    h[k] = h[k].max(p[k]);
                }
            }
        }
    }
    for (ln, line) in lines.iter().enumerate() {
        let lx = lex(line);
        macro_rules! diag {
            ($col:expr, $msg:expr, $error:expr) => {
                an.diags.push(Diag { line: ln, col: $col, msg: $msg, error: $error })
            };
        }
        for (a, b, m) in &lx.errors {
            diag!((*a, *b), m.clone(), true);
        }
        let mut seen: Vec<char> = vec![];
        let mut motion_words = 0;
        let mut no_move = false;
        let mut machine = false;
        let mut change = false;
        let mut target: [Option<f64>; 3] = [None; 3];
        let mut off = [0.0; 3];
        let mut centre_given: Vec<char> = vec![];
        let mut has_r = None;
        for t in &lx.toks {
            if "XYZIJKFSTRPQH".contains(t.letter) {
                if seen.contains(&t.letter) {
                    diag!(t.col, format!("{} given twice", t.letter), true);
                }
                seen.push(t.letter);
            }
            match t.letter {
                'G' => {
                    let g = t.val;
                    if !is_int(g) {
                        diag!(t.col, format!("G{} is not a G code stepCAM knows", fmt(g)), true);
                        continue;
                    }
                    match g as i64 {
                        0..=3 => {
                            motion = g as u8;
                            motion_words += 1;
                            if motion_words == 2 {
                                diag!(t.col, "two motion codes (G0-G3) on one line".into(), true);
                            }
                        }
                        17..=19 => plane = g as u8,
                        90 => inc = false,
                        91 => inc = true,
                        53 => machine = true,
                        4 | 28 => no_move = true,
                        21 | 40 | 43 | 49 | 54..=59 | 80 | 94 => {}
                        20 => diag!(t.col, "inch units are not drawn (shown as mm)".into(), false),
                        41 | 42 => diag!(t.col, "cutter compensation is not drawn".into(), false),
                        _ => diag!(t.col, format!("G{} is not a G code stepCAM knows", g as i64), true),
                    }
                }
                'M' => {
                    if !is_int(t.val) {
                        diag!(t.col, format!("M{} is not an M code stepCAM knows", fmt(t.val)), true);
                        continue;
                    }
                    match t.val as i64 {
                        0 | 1 | 7 | 8 | 9 => {}
                        3 | 4 => {}
                        5 | 2 | 30 => {}
                        6 => change = true,
                        m => diag!(t.col, format!("M{m} is not an M code stepCAM knows"), false),
                    }
                }
                'T' => {
                    if !is_int(t.val) || t.val < 0.0 {
                        diag!(t.col, "the tool number must be a whole number".into(), true);
                    } else {
                        let n = t.val as u32;
                        pending = Some(n);
                        if tool_kind(s, n).is_none() {
                            diag!(t.col, format!("T{n} is not in the tool tables"), false);
                        }
                    }
                }
                'S' => {
                    if t.val < 0.0 {
                        diag!(t.col, "the spindle speed must be >= 0".into(), true);
                    }
                    speed = t.val;
                }
                'F' => {
                    if !(t.val > 0.0) {
                        diag!(t.col, "the feed rate must be > 0".into(), true);
                    }
                    feed = Some(t.val);
                }
                'X' => target[0] = Some(t.val),
                'Y' => target[1] = Some(t.val),
                'Z' => target[2] = Some(t.val),
                'I' | 'J' | 'K' => {
                    off["IJK".find(t.letter).unwrap()] = t.val;
                    centre_given.push(t.letter);
                }
                'R' => has_r = Some(t.col),
                _ => {}
            }
        }
        // spindle after the speed on the line
        for t in lx.toks.iter().filter(|t| t.letter == 'M' && is_int(t.val)) {
            match t.val as i64 {
                3 | 4 => {
                    spindle = speed > 0.0;
                    if speed <= 0.0 {
                        diag!(t.col, "the spindle is started without a speed: add S".into(), false);
                    }
                }
                5 | 2 | 30 => spindle = false,
                _ => {}
            }
        }
        if change {
            match pending {
                Some(n) => tool = Some(n),
                None => diag!((0, usize::MAX), "tool change (M6) without a tool number (T)".into(), true),
            }
        }
        an.tool.push(tool);
        an.change.push(change);
        let moves = target.iter().any(|t| t.is_some());
        if !moves || no_move {
            continue;
        }
        if machine {
            // machine coordinates: where it goes is not known here
            diag!((0, usize::MAX), "G53 (machine coordinates) moves are not drawn".into(), false);
            pos = [None; 3];
            dir = None;
            continue;
        }
        let arc = motion == 2 || motion == 3;
        let letters = centre_letters(plane);
        let has_centre = letters.iter().any(|l| centre_given.contains(l));
        let mut centre_bad = None;
        if arc {
            if let Some(c) = has_r {
                diag!(c, "R arcs are not supported: give the centre with I J K".into(), true);
            } else if !has_centre {
                centre_bad = Some(format!("an arc needs its centre: {} and {}", letters[0], letters[1]));
            }
        }
        let end = resolve(!inc, pos, target);
        let (Some(x), Some(y), Some(z)) = (pos[0], pos[1], pos[2]) else {
            pos = end;
            continue;
        };
        let a = [x, y, z];
        let e = [end[0].unwrap_or(x), end[1].unwrap_or(y), end[2].unwrap_or(z)];
        if arc && has_r.is_none() && centre_bad.is_none() {
            let (u, v, _) = crate::gcode::plane_axes(plane);
            let c = [a[u] + off[u], a[v] + off[v]];
            let (r0, r1) = ((a[u] - c[0]).hypot(a[v] - c[1]), (e[u] - c[0]).hypot(e[v] - c[1]));
            if (r0 - r1).abs() > 0.01 {
                centre_bad = Some(format!("the arc's end is not on its circle: radius {} at the start, {} at the end", fmt(r0), fmt(r1)));
            }
        }
        // the way the arc goes on from here: as fixed, if it has a fix
        let mut fixed: Option<(P3, u8)> = None;
        if let Some(msg) = centre_bad {
            match arc_fix(line, motion, plane, a, e, off, dir) {
                Some((f, no, m)) => {
                    diag!((0, usize::MAX), format!("{msg}\nFix (right-click the line): {}", f.what), true);
                    an.fixes.insert(ln, f);
                    fixed = Some((no, m));
                }
                None => diag!((0, usize::MAX), msg, true),
            }
        }
        let drawn = if arc && has_r.is_none() && has_centre { motion } else { motion.min(1) };
        let pts = move_points(drawn, plane, a, e, off);
        dir = match fixed {
            Some((no, m)) => end_dir(m, plane, a, e, no),
            None => end_dir(drawn, plane, a, e, off),
        }
        .or(dir);
        let kind = if motion == 0 {
            // (straight up is a retract, never through the stock)
            let up = (e[0] - a[0]).abs() < 1e-9 && (e[1] - a[1]).abs() < 1e-9 && e[2] >= a[2];
            if !up && pts.windows(2).any(|w| seg_in_box(w[0], w[1], lo, hi)) {
                diag!((0, usize::MAX), "rapid move through the stock".into(), false);
                SegKind::Bad
            } else {
                SegKind::Rapid
            }
        } else {
            if feed.is_none() {
                diag!((0, usize::MAX), "no feed rate for this move: add F".into(), true);
            }
            if tool.is_none() && !warned_no_tool {
                warned_no_tool = true;
                diag!((0, usize::MAX), "cutting with no tool loaded: add T… M6 before it".into(), false);
            }
            if spindle {
                SegKind::Feed
            } else {
                diag!((0, usize::MAX), "the spindle is off during this move: start it with S… M3".into(), false);
                SegKind::Bad
            }
        };
        if pts.windows(2).all(|w| w[0] == w[1]) {
            // (not moving)
            pos = end;
            continue;
        }
        for p in &pts {
            grow(&mut an.bounds, *p);
        }
        an.segs.push(Seg { line: ln, kind, pts: pts.iter().map(|p| [p[0] as f32, p[1] as f32, p[2] as f32]).collect() });
        pos = end;
    }
    an
}

/// Tool and spindle at the end of a program: (tool loaded, spindle on).
pub fn end_state(code: &str) -> (Option<u32>, bool) {
    let (mut tool, mut pending, mut spindle) = (None, None, false);
    for line in code.lines() {
        let lx = lex(line);
        for t in &lx.toks {
            if t.letter == 'T' && t.val >= 0.0 {
                pending = Some(t.val as u32);
            }
        }
        for t in lx.toks.iter().filter(|t| t.letter == 'M' && is_int(t.val)) {
            match t.val as i64 {
                3 | 4 => spindle = true,
                5 | 2 | 30 => spindle = false,
                6 => tool = pending.or(tool),
                _ => {}
            }
        }
    }
    (tool, spindle)
}

// ------------------------------------------------------------------ tools

pub enum ToolKind {
    EndMill(crate::model::Cutter),
    ThreadMill(ThreadSize, crate::model::ThreadMill),
    Engraver(crate::model::Engraver),
    BallMill(crate::model::BallMill),
}

pub fn tool_kind(s: &Settings, t: u32) -> Option<ToolKind> {
    if let Some(c) = s.cutters.iter().find(|c| c.tool == t) {
        return Some(ToolKind::EndMill(*c));
    }
    for (i, m) in s.thread_mills.iter().enumerate() {
        let n = if m.tool == 0 { 11 + i as u32 } else { m.tool };
        if n == t {
            return Some(ToolKind::ThreadMill(ThreadSize::ALL[i.min(ThreadSize::ALL.len() - 1)], m.clone()));
        }
    }
    if let Some(b) = s.ball_mills.iter().find(|b| b.tool == t) {
        return Some(ToolKind::BallMill(*b));
    }
    s.engravers.iter().find(|e| e.tool == t).map(|e| ToolKind::Engraver(*e))
}

/// The comment put on a tool change line.
pub fn tool_comment(s: &Settings, t: u32) -> Option<String> {
    Some(match tool_kind(s, t)? {
        ToolKind::EndMill(c) => format!("endmill D{} flute {}", fmt(c.dia), fmt(c.flute)),
        ToolKind::ThreadMill(sz, m) => format!("thread mill {} D{} reach {}", sz.name(), fmt(m.dia), fmt(m.reach)),
        ToolKind::BallMill(b) => format!("ball nose D{} flute {}", fmt(b.dia), fmt(b.flute)),
        ToolKind::Engraver(e) => format!("engraver {}deg tip D{} max depth {}", fmt(e.angle), fmt(e.tip), fmt(e.max_depth)),
    })
}

/// Everything the tool tables say about tool `t`.
pub fn tool_info(s: &Settings, t: u32) -> String {
    match tool_kind(s, t) {
        None => format!("T{t}: not in the tool tables (Tools & Settings)"),
        Some(ToolKind::EndMill(c)) => format!("T{t}: flat end mill\nDiameter Ø{} mm (radius {})\nFlute length {} mm", fmt(c.dia), fmt(c.dia / 2.0), fmt(c.flute)),
        Some(ToolKind::ThreadMill(sz, m)) => format!("T{t}: thread mill for {}\nDiameter Ø{} mm\nReach {} mm\nPitch {} mm", sz.name(), fmt(m.dia), fmt(m.reach), fmt(sz.pitch())),
        Some(ToolKind::BallMill(b)) => format!("T{t}: ball nose end mill\nDiameter Ø{} mm (ball radius {})\nFlute length {} mm", fmt(b.dia), fmt(b.dia / 2.0), fmt(b.flute)),
        Some(ToolKind::Engraver(e)) => format!(
            "T{t}: engraving bit\nIncluded angle {}°\nTip Ø{} mm\nDeepest cut {} mm (Ø{} wide there)",
            fmt(e.angle),
            fmt(e.tip),
            fmt(e.max_depth),
            fmt(e.width_at(e.max_depth))
        ),
    }
}

/// Every tool in the tables: (number, comment).
pub fn all_tools(s: &Settings) -> Vec<(u32, String)> {
    let mut v: Vec<u32> = s.cutters.iter().map(|c| c.tool).chain(s.engravers.iter().map(|e| e.tool)).chain(s.ball_mills.iter().map(|b| b.tool)).collect();
    for (i, m) in s.thread_mills.iter().enumerate() {
        v.push(if m.tool == 0 { 11 + i as u32 } else { m.tool });
    }
    v.sort_unstable();
    v.dedup();
    v.into_iter().filter_map(|t| tool_comment(s, t).map(|c| (t, c))).collect()
}

/// Comment the tool change lines from the tool tables: a line with T… M6
/// gets "(tool description)" if it has no comment, or if its comment is the
/// description of a tool (left from an older tool number). `skip` is left
/// alone (the line being typed). Returns the new text and each changed
/// line's change in length (chars), or None if nothing changed.
pub fn auto_comment(text: &str, s: &Settings, skip: Option<usize>) -> Option<(String, Vec<(usize, isize)>)> {
    let known: Vec<String> = all_tools(s).into_iter().map(|(_, c)| format!("({c})")).collect();
    let mut changed = vec![];
    let mut out: Vec<String> = vec![];
    for (i, line) in text.split('\n').enumerate() {
        let mut new = line.to_string();
        if Some(i) != skip {
            let lx = lex(line);
            let t = lx.toks.iter().find(|t| t.letter == 'T' && t.val >= 0.0 && is_int(t.val)).map(|t| t.val as u32);
            let m6 = lx.toks.iter().any(|t| t.letter == 'M' && t.val == 6.0);
            if let (Some(t), true, true) = (t, m6, lx.errors.is_empty()) {
                if let Some(c) = tool_comment(s, t) {
                    let want = format!("({c})");
                    let stale = match lx.comments.as_slice() {
                        [] => true,
                        [one] => one != &want && known.contains(one),
                        _ => false,
                    };
                    if stale {
                        let code = line.find(['(', ';']).map_or(line, |k| &line[..k]).trim_end();
                        new = format!("{code} {want}");
                    }
                }
            }
        }
        if new != line {
            changed.push((i, new.chars().count() as isize - line.chars().count() as isize));
        }
        out.push(new);
    }
    (!changed.is_empty()).then(|| (out.join("\n"), changed))
}

/// What a G or M word does (editor hover).
pub fn describe_word(letter: char, v: f64) -> Option<&'static str> {
    if !is_int(v) {
        return None;
    }
    Some(match (letter, v as i64) {
        ('G', 0) => "G0: rapid move",
        ('G', 1) => "G1: straight cutting move at the feed rate F",
        ('G', 2) => "G2: clockwise arc, centre I J from the start",
        ('G', 3) => "G3: anticlockwise arc, centre I J from the start",
        ('G', 4) => "G4: dwell P seconds",
        ('G', 17) => "G17: arcs in the XY plane",
        ('G', 20) => "G20: inch units",
        ('G', 21) => "G21: millimetre units",
        ('G', 28) => "G28: go home",
        ('G', 40) => "G40: cutter compensation off",
        ('G', 43) => "G43: tool length offset H",
        ('G', 49) => "G49: tool length offset off",
        ('G', 53) => "G53: move in machine coordinates",
        ('G', 54..=59) => "G54-G59: work offset",
        ('G', 80) => "G80: cancel canned cycle",
        ('G', 90) => "G90: absolute positions",
        ('G', 91) => "G91: incremental positions",
        ('G', 94) => "G94: feed in mm per minute",
        ('M', 0) => "M0: program stop",
        ('M', 1) => "M1: optional stop",
        ('M', 2) => "M2: program end",
        ('M', 3) => "M3: spindle on, clockwise, at speed S",
        ('M', 4) => "M4: spindle on, anticlockwise, at speed S",
        ('M', 5) => "M5: spindle off",
        ('M', 6) => "M6: tool change to tool T",
        ('M', 7) => "M7: mist coolant on",
        ('M', 8) => "M8: flood coolant on",
        ('M', 9) => "M9: coolant off",
        ('M', 30) => "M30: program end and rewind",
        _ => return None,
    })
}

/// Put back together after edits: neighbouring text blocks joined, a text
/// block (perhaps empty) before, between and after transforms to type in.
pub fn normalize(blocks: &mut Vec<Block>) {
    let mut out: Vec<Block> = vec![];
    for b in blocks.drain(..) {
        match b {
            Block::Text(t) => match out.last_mut() {
                Some(Block::Text(prev)) => {
                    if prev.is_empty() {
                        *prev = t;
                    } else if !t.is_empty() {
                        prev.push('\n');
                        prev.push_str(&t);
                    }
                }
                _ => out.push(Block::Text(t)),
            },
            Block::Xform(mut x) => {
                normalize(&mut x.body);
                if !matches!(out.last(), Some(Block::Text(_))) {
                    out.push(Block::Text(String::new()));
                }
                out.push(Block::Xform(x));
            }
        }
    }
    if !matches!(out.last(), Some(Block::Text(_))) {
        out.push(Block::Text(String::new()));
    }
    *blocks = out;
}

/// The block at `path`.
pub fn block_at<'a>(blocks: &'a mut Vec<Block>, path: &[usize]) -> Option<&'a mut Block> {
    let (&first, rest) = path.split_first()?;
    let b = blocks.get_mut(first)?;
    if rest.is_empty() {
        return Some(b);
    }
    match b {
        Block::Xform(x) => block_at(&mut x.body, rest),
        Block::Text(_) => None,
    }
}

/// The list holding the block at `path`, and its index there.
pub fn parent_of<'a>(blocks: &'a mut Vec<Block>, path: &[usize]) -> Option<(&'a mut Vec<Block>, usize)> {
    let (&last, up) = path.split_last()?;
    if up.is_empty() {
        return Some((blocks, last));
    }
    match block_at(blocks, up)? {
        Block::Xform(x) => Some((&mut x.body, last)),
        Block::Text(_) => None,
    }
}

/// Wrap lines [a, b) of the text block at `path` in a transform.
pub fn wrap(blocks: &mut Vec<Block>, path: &[usize], a: usize, b: usize, kind: XKind) -> bool {
    let Some((list, k)) = parent_of(blocks, path) else { return false };
    let Some(Block::Text(t)) = list.get(k) else { return false };
    let lines = text_lines(t);
    if a >= b || b > lines.len() {
        return false;
    }
    let before = lines[..a].join("\n");
    let sel = lines[a..b].join("\n");
    let after = lines[b..].join("\n");
    list.splice(k..=k, [Block::Text(before), Block::Xform(Xform { kind, body: vec![Block::Text(sel)], open: false }), Block::Text(after)]);
    normalize(blocks);
    true
}

/// Replace the transform at `path` with its generated code (`keep_code`)
/// or with its body as it was (undo the transform).
pub fn unwrap(blocks: &mut Vec<Block>, path: &[usize], keep_code: bool) -> bool {
    let pre = modal_before(blocks, path);
    let Some((list, k)) = parent_of(blocks, path) else { return false };
    let Some(Block::Xform(x)) = list.get(k).cloned() else { return false };
    let with = if keep_code {
        let code: Vec<String> = x.generate(&flatten(&x.body), &pre).0.into_iter().map(|(l, _)| l).collect();
        vec![Block::Text(code.join("\n"))]
    } else {
        x.body
    };
    list.splice(k..=k, with);
    normalize(blocks);
    true
}

/// Modal state just before the block at `path` (outer transforms' bodies in
/// their own coordinates).
pub fn modal_before(blocks: &[Block], path: &[usize]) -> Modal {
    let mut st = Modal::default();
    let mut list = blocks;
    for (depth, &k) in path.iter().enumerate() {
        let mut tmp = Flat::default();
        let mut pre_path: Vec<usize> = path[..depth].to_vec();
        flat_into(&list[..k.min(list.len())], &mut pre_path, &mut st, &mut tmp);
        match list.get(k) {
            Some(Block::Xform(x)) if depth + 1 < path.len() => list = &x.body,
            _ => break,
        }
    }
    st
}

#[cfg(test)]
mod tests {
    use super::*;

    fn s() -> Settings {
        Settings::default()
    }

    #[test]
    fn lexes_words_comments_and_errors() {
        let l = lex("G1 X1.5 Y-2 (go) ; rest");
        assert_eq!(l.toks.iter().map(|t| t.text.as_str()).collect::<Vec<_>>(), ["G1", "X1.5", "Y-2"]);
        assert_eq!(l.comments, ["(go)", "; rest"]);
        assert!(l.errors.is_empty());
        let l = lex("G1X5 Q W3 (open");
        let cols: Vec<(usize, usize)> = l.errors.iter().map(|e| (e.0, e.1)).collect();
        assert_eq!(cols, [(0, 4), (5, 6), (7, 9), (10, 15)]);
        assert!(l.errors[0].2.contains("space"));
    }

    const START: P3 = [0.0, 0.0, 5.0];

    fn lines(code: &str) -> Vec<String> {
        code.lines().map(str::to_string).collect()
    }

    #[test]
    fn colours_moves_and_warns_about_the_spindle() {
        let code = "G0 X0 Y0 Z5\nG1 Z-1 F100\nT1 M6\nS10000 M3\nG1 X10\nG0 Z-0.5\nG0 X20 Y10\nG0 Z5\nG2 X20 Y20 I0 J5\nM5\nG1 X0";
        let an = analyze(&lines(code), &s(), None, START);
        let kinds: Vec<(usize, SegKind)> = an.segs.iter().map(|g| (g.line, g.kind)).collect();
        assert_eq!(kinds, [(1, SegKind::Bad), (4, SegKind::Feed), (5, SegKind::Rapid), (6, SegKind::Bad), (7, SegKind::Rapid), (8, SegKind::Feed), (10, SegKind::Bad)]);
        let warn: Vec<usize> = an.warnings().map(|d| d.line).collect();
        assert!(warn.contains(&1) && warn.contains(&6) && warn.contains(&10), "{:?}", an.diags);
        assert!(!warn.contains(&5), "a rapid straight up is a retract");
        assert_eq!(an.tool[1], None);
        assert_eq!(an.tool[4], Some(1));
        assert!(an.change[2]);
        assert_eq!(an.errors().count(), 0, "{:?}", an.diags);
    }

    #[test]
    fn finds_syntax_and_arc_errors() {
        let code = "G0 X0 Y0 Z1\nG1 Z0 F50 F60\nG2 X10 Y0 I3 J0\nG3 X1 Y1 R1\nG7\nM6";
        let an = analyze(&lines(code), &s(), None, START);
        let errs: Vec<(usize, &str)> = an.errors().map(|d| (d.line, d.msg.as_str())).collect();
        assert!(errs.iter().any(|(l, m)| *l == 1 && m.contains("twice")));
        assert!(errs.iter().any(|(l, m)| *l == 2 && m.contains("circle")));
        assert!(errs.iter().any(|(l, m)| *l == 3 && m.contains("R arcs")));
        assert!(errs.iter().any(|(l, _)| *l == 4));
        assert!(errs.iter().any(|(l, m)| *l == 5 && m.contains("T")));
    }

    #[test]
    fn rapids_through_a_stock_box() {
        let stock = Some(([0.0, 0.0, -5.0], [10.0, 10.0, 0.0]));
        let an = analyze(&lines("G0 X-5 Y5 Z-1\nG0 X15\nG0 Z1\nG0 X-5"), &s(), stock, [-5.0, 5.0, 10.0]);
        let kinds: Vec<SegKind> = an.segs.iter().map(|g| g.kind).collect();
        assert_eq!(kinds, [SegKind::Rapid, SegKind::Bad, SegKind::Rapid, SegKind::Rapid]);
    }

    fn prog(body: &str, kind: XKind) -> ManualOp {
        ManualOp {
            name: "t".into(),
            blocks: vec![Block::Text("G0 X0 Y0 Z5".into()), Block::Xform(Xform { kind, body: vec![Block::Text(body.into())], open: false }), Block::Text("M30".into())],
        }
    }

    #[test]
    fn copy_down_in_equal_layers() {
        let body = "G0 X0 Y0 Z1\nG1 Z-1 F100\nG1 X10\nG0 Z1";
        let p = prog(body, XKind::CopyDown { layer: 1.5, final_z: -5.0 });
        let flat = p.flat();
        // 4 mm more in layers of at most 1.5: 3 layers of 1.3333
        let zs: Vec<&str> = flat.lines.iter().filter(|l| l.starts_with("G1 Z")).map(|s| s.as_str()).collect();
        assert_eq!(zs, ["G1 Z-1 F100", "G1 Z-2.3333 F100", "G1 Z-3.6667 F100", "G1 Z-5 F100"]);
        // the clearance moves stay up
        assert_eq!(flat.lines.iter().filter(|l| *l == "G0 Z1" || *l == "G0 X0 Y0 Z1").count(), 8);
        assert_eq!(flat.lines.len(), 1 + 4 * 4 + 3 + 1);
        assert!(flat.lines.contains(&"(layer 4/4: Z-5)".to_string()));
        // every body line maps back to its source in each copy
        let back: Vec<_> = flat.src.iter().flatten().filter(|s| s.path == vec![1, 0] && s.line == 1).collect();
        assert_eq!(back.len(), 4);
        let Block::Xform(x) = &p.blocks[1] else { panic!() };
        assert!(x.summary(&Modal::default()).contains("3 more layers"));
    }

    #[test]
    fn copy_down_refuses_a_final_z_above_the_cut() {
        let p = prog("G1 Z-3 F100\nG1 X5", XKind::CopyDown { layer: 1.0, final_z: -2.0 });
        let Block::Xform(x) = &p.blocks[1] else { panic!() };
        let (gen, problem) = x.generate(&flatten(&x.body), &Modal::default());
        assert!(problem.unwrap().contains("below"));
        assert_eq!(gen.len(), 2);
    }

    #[test]
    fn mirror_flips_arcs_and_rotate_turns_them() {
        let body = "G1 X10 Y0 Z-1 F100\nG2 X10 Y10 I0 J5\nX0";
        let m = prog(body, XKind::Mirror { cx: 0.0, cy: 0.0, angle: 90.0, keep: false }).flat();
        assert_eq!(&m.lines[1..4], ["G1 X-10 Y0 Z-1 F100", "G3 X-10 Y10 I0 J5", "G3 X0 Y10"]);
        let r = prog(body, XKind::Rotate { cx: 0.0, cy: 0.0, angle: 90.0, keep: true }).flat();
        assert_eq!(r.lines[4], "(rotated 90° copy)");
        assert_eq!(&r.lines[5..8], ["G1 X0 Y10 Z-1 F100", "G2 X-10 Y10 I-5 J0", "X-10 Y0"]);
        // the arcs still end on their circles
        let an = analyze(&r.lines, &s(), None, START);
        assert!(!an.diags.iter().any(|d| d.msg.contains("circle")), "{:?}", an.diags);
    }

    #[test]
    fn wraps_and_unwraps_selected_lines() {
        let mut p = ManualOp::from_code("p", "G0 X0 Y0 Z5\nG1 Z-1 F100\nG1 X10\nM30\n");
        assert!(wrap(&mut p.blocks, &[0], 1, 3, XKind::CopyDown { layer: 1.0, final_z: -3.0 }));
        assert_eq!(p.blocks.len(), 3);
        assert_eq!(p.flat().lines.len(), 1 + 2 * 3 + 2 + 1);
        let mut q = p.clone();
        assert!(unwrap(&mut q.blocks, &[1], false));
        assert_eq!(q.code(), "G0 X0 Y0 Z5\nG1 Z-1 F100\nG1 X10\nM30\n");
        assert!(unwrap(&mut p.blocks, &[1], true));
        assert_eq!(p.blocks.len(), 1);
        assert!(p.code().contains("(layer 3/3: Z-3)"));
    }

    #[test]
    fn comments_tool_changes_from_the_table() {
        let st = s();
        let c = &st.cutters[0];
        let text = format!("T{} M6\nT{} M6 (my own)\nT{} M6", c.tool, c.tool, c.tool);
        let (out, changed) = auto_comment(&text, &st, Some(2)).unwrap();
        let want = format!("T{} M6 ({})", c.tool, tool_comment(&st, c.tool).unwrap());
        assert_eq!(out.lines().next().unwrap(), want);
        assert_eq!(out.lines().nth(1).unwrap(), format!("T{} M6 (my own)", c.tool));
        assert_eq!(changed.len(), 1);
        // a stale description follows the tool number
        let other = st.cutters.iter().find(|o| o.tool != c.tool).unwrap();
        let stale = format!("T{} M6 ({})", other.tool, tool_comment(&st, c.tool).unwrap());
        let (out, _) = auto_comment(&stale, &st, None).unwrap();
        assert_eq!(out, format!("T{} M6 ({})", other.tool, tool_comment(&st, other.tool).unwrap()));
        assert!(auto_comment(&out, &st, None).is_none());
        assert!(tool_info(&st, c.tool).contains("Flute length"));
    }

    #[test]
    fn incremental_moves_go_from_the_start() {
        let an = analyze(&lines("S1000 M3\nG91 G1 X10 F100\nY5\nG90 G1 X0\nG91 G0 Z0"), &s(), None, [2.0, 3.0, 4.0]);
        let ends: Vec<[f32; 3]> = an.segs.iter().map(|g| *g.pts.last().unwrap()).collect();
        assert_eq!(ends, [[12.0, 3.0, 4.0], [12.0, 8.0, 4.0], [0.0, 8.0, 4.0]]);
        assert!(!an.diags.iter().any(|d| d.msg.contains("incremental")), "{:?}", an.diags);
    }

    #[test]
    fn arcs_in_other_planes() {
        let an = analyze(&lines("S1000 M3\nG1 X0 Y0 Z0 F100\nG18 G2 X10 Z0 I5 K0\nG19 G3 Y5 Z5 J0 K5"), &s(), None, START);
        assert_eq!(an.errors().count(), 0, "{:?}", an.diags);
        let arc = &an.segs[1];
        assert!(arc.pts.iter().all(|p| p[1] == 0.0));
        assert!(arc.pts.iter().any(|p| (p[2].abs() - 5.0).abs() < 0.01), "it goes round in Z");
        // a centre in the wrong letters for the plane
        let an = analyze(&lines("G1 X0 Y0 Z0 F100\nG18 G2 X10 J5"), &s(), None, START);
        assert!(an.errors().any(|d| d.msg.contains("I and K")), "{:?}", an.diags);
    }

    #[test]
    fn arc_centres_are_fixed_tangent_to_the_move_before() {
        let fix = |code: &str| {
            let an = analyze(&lines(code), &s(), None, [0.0; 3]);
            let l = code.lines().count() - 1;
            an.fixes.get(&l).map(|f| f.line.clone())
        };
        // the end is not on the circle: the centre goes square to +X
        assert_eq!(fix("G1 X10 F100\nG3 X20 Y10 I3 J3").as_deref(), Some("G3 X20 Y10 I0 J10"));
        // turning the wrong way: G2 becomes G3
        assert_eq!(fix("G1 X10 F100\nG2 X20 Y10 I0 J4 (c)").as_deref(), Some("G3 X20 Y10 I0 J10 (c)"));
        // no centre at all
        assert_eq!(fix("G1 X10 F100\nG3 X20 Y10").as_deref(), Some("G3 X20 Y10 I0 J10"));
        // nothing before it: the centre's direction is kept, scaled
        assert_eq!(fix("G2 X10 Y0 I3 J0 F100").as_deref(), Some("G2 X10 Y0 I5 J0 F100"));
        // in the XZ plane, after a move down
        assert_eq!(fix("G1 Z-2 F100\nG18 G2 X4 Z-4 I1 K1").as_deref(), Some("G18 G2 X4 Z-4 I2.5 K0"));
        // fixed lines are fine
        for code in ["G1 X10 F100\nG3 X20 Y10 I0 J10", "G1 Z-2 F100\nG18 G2 X4 Z-4 I2.5 K0"] {
            let an = analyze(&lines(code), &s(), None, [0.0; 3]);
            assert!(an.fixes.is_empty() && an.errors().count() == 0, "{:?}", an.diags);
        }
        // the hover text says what the fix does
        let an = analyze(&lines("G1 X10 F100\nG3 X20 Y10 I3 J3"), &s(), None, [0.0; 3]);
        assert!(an.errors().any(|d| d.msg.contains("Fix") && d.msg.contains("radius 10")), "{:?}", an.diags);
    }

    #[test]
    fn starts_from_the_generated_program() {
        assert_eq!(start_in("G0 Z10\nG0 X1 Y2\nG91 G0 X1\nG90\n(op 2: Manual: m)\nG0 X9", 1), Some([2.0, 2.0, 10.0]));
        assert_eq!(start_in("G0 Z10\n(op 1: Manual: m)", 0), None);
    }

    #[test]
    fn mirrors_incremental_moves_and_refuses_to_copy_them_down() {
        let m = prog("G91 G1 X10 Y5 F100", XKind::Mirror { cx: 100.0, cy: 0.0, angle: 90.0, keep: false }).flat();
        assert_eq!(m.lines[1], "G91 G1 X-10 Y5 F100");
        let x = Xform { kind: XKind::CopyDown { layer: 1.0, final_z: -5.0 }, body: vec![Block::Text("G91 G1 Z-1 F100".into())], open: false };
        assert!(x.summary(&Modal::default()).contains("absolute"));
    }

    #[test]
    fn end_state_tracks_the_tool_and_spindle() {
        assert_eq!(end_state("T3 M6\nS1000 M3\nG1 X1"), (Some(3), true));
        assert_eq!(end_state("T3 M6\nS1000 M3\nM5"), (Some(3), false));
    }
}
