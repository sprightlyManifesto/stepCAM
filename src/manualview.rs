//! The Manual tab: a G-code editor (highlighting, red squiggles under errors,
//! tool info on hover, tool number completion, folding) beside a backplot of
//! the program. Each program is a Manual op of the step milling job.

use crate::gcode::fmt;
use crate::manual::{self, Analysis, Block, Diag, Flat, ManualOp, SegKind, SrcRef, XKind, Xform};
use crate::model::Settings;
use crate::step::Model;
use crate::stepmill::{OpKind, StepOp};
use crate::view3d::View3d;
use eframe::egui::{self, text::CCursor, text::CCursorRange, text::LayoutJob, Color32, FontId, Id, Rect, Sense, Stroke, TextFormat, Vec2};
use std::collections::{BTreeSet, HashMap, HashSet};
use std::rc::Rc;

/// What the tab needs from the job besides the ops.
pub struct Inputs<'a> {
    pub settings: &'a Settings,
    /// Stock box in program coordinates (None: no model, stock is below Z0).
    pub stock: Option<([f64; 3], [f64; 3])>,
    /// The model and the program origin (model coordinates) to draw it at.
    pub model: Option<(&'a Model, [f64; 3])>,
    /// The latest generated program ("" if there is none) and its number:
    /// a program starts where the ops before it leave the tool.
    pub gcode: &'a str,
    pub gen: u64,
    /// Where a program with no ops before it starts (program coordinates).
    pub default_start: [f64; 3],
}

/// Lines [a, b) of the text block at `path`.
#[derive(Clone, Debug, PartialEq)]
struct Sel {
    path: Vec<usize>,
    a: usize,
    b: usize,
}

struct Dialog {
    sel: Sel,
    kind: XKind,
}

struct Completion {
    run: Id,
    /// Char range of the T word in the run's text.
    word: (usize, usize),
    items: Vec<(u32, String)>,
    pick: usize,
    rect: Rect,
}

/// Changes to the program's blocks, made after drawing them.
enum Act {
    /// Replace a transform with its code (true) or with its body (false).
    Unwrap(Vec<usize>, bool),
}

pub struct ManualTab {
    /// Index of the program's op in the job.
    pub op: Option<usize>,
    view: View3d,
    /// Tools whose code is folded away.
    folded: BTreeSet<u32>,
    sel: Option<Sel>,
    dialog: Option<Dialog>,
    /// Put the text cursor on this line (picked in the backplot).
    pending: Option<SrcRef>,
    /// Transform whose hover box is open, and the box's area.
    hover: Option<(Vec<usize>, Rect)>,
    completion: Option<Completion>,
    /// T word the completion was dismissed for (run, word start).
    dismissed: Option<(Id, usize)>,
    cache: Option<(u64, Rc<Analysis>)>,
    /// Where each program starts (by op), and whether an op before it
    /// sets that; worked out from program `starts_gen`.
    starts: HashMap<usize, ([f64; 3], bool)>,
    starts_gen: Option<u64>,
    /// The name being typed (op, text): applied when the field is left.
    name_buf: Option<(usize, String)>,
}

impl Default for ManualTab {
    fn default() -> Self {
        let mut view = View3d::default();
        view.show_model = true;
        ManualTab { op: None, view, folded: BTreeSet::new(), sel: None, dialog: None, pending: None, hover: None, completion: None, dismissed: None, cache: None, starts: HashMap::new(), starts_gen: None, name_buf: None }
    }
}

/// What every part of the editor needs to know about the program.
struct Info<'a> {
    flat: &'a Flat,
    an: &'a Analysis,
    /// First / every program line made from a source line.
    first: HashMap<SrcRef, usize>,
    all: HashMap<SrcRef, Vec<usize>>,
    /// Program lines folded away (a folded tool's code).
    hidden: Vec<bool>,
    /// Diagnostics by source line (columns only if the line is unchanged).
    diags: HashMap<SrcRef, Vec<(Diag, bool)>>,
    /// Folded line of each transform.
    summaries: HashMap<Vec<usize>, String>,
    op: usize,
}

const GUTTER: f32 = 56.0;

fn hash_of(h: impl std::hash::Hash) -> u64 {
    use std::hash::Hasher;
    let mut s = std::collections::hash_map::DefaultHasher::new();
    h.hash(&mut s);
    s.finish()
}

struct Palette {
    rapid: Color32,
    feed: Color32,
    other_g: Color32,
    m: Color32,
    tool: Color32,
    fs: Color32,
    ij: Color32,
    comment: Color32,
    bad: Color32,
    text: Color32,
}

fn palette(dark: bool, text: Color32) -> Palette {
    if dark {
        Palette {
            rapid: Color32::from_rgb(230, 200, 70),
            feed: Color32::from_rgb(110, 210, 110),
            other_g: Color32::from_rgb(120, 170, 255),
            m: Color32::from_rgb(215, 130, 230),
            tool: Color32::from_rgb(255, 160, 60),
            fs: Color32::from_rgb(90, 200, 200),
            ij: Color32::from_rgb(170, 170, 200),
            comment: Color32::from_gray(130),
            bad: Color32::from_rgb(255, 90, 90),
            text,
        }
    } else {
        Palette {
            rapid: Color32::from_rgb(160, 120, 0),
            feed: Color32::from_rgb(20, 130, 30),
            other_g: Color32::from_rgb(30, 80, 200),
            m: Color32::from_rgb(150, 40, 160),
            tool: Color32::from_rgb(200, 90, 0),
            fs: Color32::from_rgb(0, 120, 120),
            ij: Color32::from_rgb(90, 90, 120),
            comment: Color32::from_gray(120),
            bad: Color32::from_rgb(200, 30, 30),
            text,
        }
    }
}

/// Coloured G-code (no wrapping).
fn highlight(text: &str, p: &Palette, font: FontId) -> LayoutJob {
    let mut job = LayoutJob::default();
    job.wrap.max_width = f32::INFINITY;
    let fmt_of = |c: Color32| TextFormat { font_id: font.clone(), color: c, ..Default::default() };
    let ch: Vec<char> = text.chars().collect();
    let mut i = 0;
    let push = |job: &mut LayoutJob, s: &[char], c: Color32| {
        if !s.is_empty() {
            job.append(&s.iter().collect::<String>(), 0.0, fmt_of(c));
        }
    };
    while i < ch.len() {
        let c = ch[i];
        if c == '(' {
            let end = ch[i..].iter().position(|&d| d == ')' || d == '\n').map_or(ch.len(), |k| if ch[i + k] == ')' { i + k + 1 } else { i + k });
            push(&mut job, &ch[i..end], p.comment);
            i = end;
        } else if c == ';' {
            let end = ch[i..].iter().position(|&d| d == '\n').map_or(ch.len(), |k| i + k);
            push(&mut job, &ch[i..end], p.comment);
            i = end;
        } else if c.is_whitespace() {
            push(&mut job, &ch[i..i + 1], p.text);
            i += 1;
        } else {
            let end = ch[i..].iter().position(|&d| d.is_whitespace() || d == '(' || d == ';').map_or(ch.len(), |k| i + k);
            let word = &ch[i..end];
            let rest: String = word[1..].iter().collect();
            let v = rest.parse::<f64>().ok();
            let col = match (c.to_ascii_uppercase(), v) {
                ('G', Some(v)) if v == 0.0 => p.rapid,
                ('G', Some(v)) if v == 1.0 || v == 2.0 || v == 3.0 => p.feed,
                ('G', Some(_)) => p.other_g,
                ('M', Some(_)) => p.m,
                ('T', Some(_)) => p.tool,
                ('F' | 'S', Some(_)) => p.fs,
                ('I' | 'J' | 'K' | 'R', Some(_)) => p.ij,
                ('N' | 'O', Some(_)) => p.comment,
                ('X' | 'Y' | 'Z' | 'P' | 'Q' | 'H' | 'D' | 'L', Some(_)) => p.text,
                _ if word == ['%'] => p.comment,
                _ => p.bad,
            };
            push(&mut job, word, col);
            i = end;
        }
    }
    job
}

/// Zigzag underline from x0 to x1 at y.
fn squiggle(painter: &egui::Painter, x0: f32, x1: f32, y: f32, color: Color32) {
    let (step, amp) = (3.0, 1.5);
    let mut pts = vec![];
    let mut x = x0;
    let mut up = true;
    while x < x1 {
        pts.push(egui::pos2(x, y + if up { -amp } else { amp }));
        up = !up;
        x += step;
    }
    pts.push(egui::pos2(x1, y + if up { -amp } else { amp }));
    if pts.len() >= 2 {
        painter.add(egui::Shape::line(pts, Stroke::new(1.2_f32, color)));
    }
}

/// Char index of the start of each line of `text`.
fn line_starts(text: &str) -> Vec<usize> {
    let mut v = vec![0];
    for (i, c) in text.chars().enumerate() {
        if c == '\n' {
            v.push(i + 1);
        }
    }
    v
}

fn line_of(starts: &[usize], idx: usize) -> usize {
    starts.partition_point(|&s| s <= idx).saturating_sub(1)
}

fn summaries(blocks: &[Block]) -> HashMap<Vec<usize>, String> {
    fn walk(root: &[Block], list: &[Block], path: &mut Vec<usize>, out: &mut HashMap<Vec<usize>, String>) {
        for (k, b) in list.iter().enumerate() {
            if let Block::Xform(x) = b {
                path.push(k);
                out.insert(path.clone(), x.summary(&manual::modal_before(root, path)));
                walk(root, &x.body, path, out);
                path.pop();
            }
        }
    }
    let mut out = HashMap::new();
    walk(blocks, blocks, &mut vec![], &mut out);
    out
}

/// Open every transform along `path` (to show a line inside it).
fn open_along(blocks: &mut [Block], path: &[usize]) {
    let mut list = blocks;
    for &k in path {
        match list.get_mut(k) {
            Some(Block::Xform(x)) => {
                x.open = true;
                list = &mut x.body;
            }
            _ => break,
        }
    }
}

impl ManualTab {
    /// Where program `oi` starts (program coordinates), and whether an op
    /// before it leaves the tool there. While the job's program can't be
    /// made (e.g. this one has an error) the last start found is kept.
    fn start(&mut self, oi: usize, inp: &Inputs) -> ([f64; 3], bool) {
        if !inp.gcode.is_empty() && self.starts_gen != Some(inp.gen) {
            self.starts.clear();
            self.starts_gen = Some(inp.gen);
        }
        if inp.gcode.is_empty() {
            return self.starts.get(&oi).copied().unwrap_or((inp.default_start, false));
        }
        *self.starts.entry(oi).or_insert_with(|| match manual::start_in(inp.gcode, oi) {
            Some(p) => (p, true),
            None => (inp.default_start, false),
        })
    }

    fn analysis(&mut self, flat: &Flat, inp: &Inputs, start: [f64; 3]) -> Rc<Analysis> {
        let key = hash_of((&flat.lines, inp.stock.map(|(a, b)| [a, b].map(|p| p.map(f64::to_bits))), start.map(f64::to_bits), serde_json::to_string(inp.settings).unwrap_or_default()));
        if let Some((k, an)) = &self.cache {
            if *k == key {
                return an.clone();
            }
        }
        let an = Rc::new(manual::analyze(&flat.lines, inp.settings, inp.stock, start));
        self.cache = Some((key, an.clone()));
        an
    }

    /// The tab. Returns a status message (text, is an error).
    pub fn ui(&mut self, ui: &mut egui::Ui, ops: &mut Vec<StepOp>, inp: &Inputs) -> Option<(String, bool)> {
        let mut status = None;
        let uses: Vec<usize> = ops.iter().enumerate().filter(|(_, o)| matches!(o.kind, OpKind::Manual(_))).map(|(i, _)| i).collect();
        if self.op.map_or(true, |i| !uses.contains(&i)) {
            self.op = uses.first().copied();
            self.sel = None;
        }
        let first_op = self.op;
        let before: Option<ManualOp> = self.op.and_then(|i| program_of(ops, i).cloned());
        ui.horizontal(|ui| {
            ui.heading("Manual");
            let progs = programs(ops);
            if let Some(cur) = &before {
                egui::ComboBox::from_id_salt("manual_prog").selected_text(&cur.name).show_ui(ui, |ui| {
                    for (name, at) in &progs {
                        let label = format!("{name}  ·  op{} {}", if at.len() == 1 { "" } else { "s" }, at.iter().map(|i| (i + 1).to_string()).collect::<Vec<_>>().join(", "));
                        if ui.selectable_label(*name == cur.name, label).clicked() && *name != cur.name {
                            self.op = Some(at[0]);
                            self.sel = None;
                            self.name_buf = None;
                        }
                    }
                });
            }
            if ui.button("➕ New").on_hover_text("Start a new program: it is added to the operations on the Step Milling tab").clicked() {
                ops.push(StepOp { enabled: true, kind: OpKind::Manual(new_program(inp.settings, ops)) });
                self.op = Some(ops.len() - 1);
                self.sel = None;
            }
            if ui.button("📂 Open G-code…").on_hover_text("Read a program from a file into a new manual program").clicked() {
                if let Some(p) = rfd::FileDialog::new().set_title("Open G-code").add_filter("G-code", &["nc", "gcode", "ngc", "tap", "txt", "NC"]).add_filter("All files", &["*"]).pick_file() {
                    match std::fs::read_to_string(&p) {
                        Ok(code) => {
                            let name = p.file_stem().map(|n| n.to_string_lossy().to_string()).unwrap_or_else(|| "program".into());
                            let mut m = ManualOp::from_code(&unique_name(ops, &name, None), &code);
                            if let Some(Block::Text(t)) = m.blocks.first_mut() {
                                if let Some((c, _)) = manual::auto_comment(t, inp.settings, None) {
                                    *t = c;
                                }
                            }
                            ops.push(StepOp { enabled: true, kind: OpKind::Manual(m) });
                            self.op = Some(ops.len() - 1);
                            self.sel = None;
                            self.view.needs_fit = true;
                            status = Some((format!("Opened {}", p.display()), false));
                        }
                        Err(e) => status = Some((format!("Could not read {}: {e}", p.display()), true)),
                    }
                }
            }
            if let Some(OpKind::Manual(m)) = self.op.map(|i| &ops[i].kind) {
                if ui.button("💾 Save as…").on_hover_text("Write this program to a file").clicked() {
                    if let Some(p) = rfd::FileDialog::new().set_title("Save program").set_file_name(format!("{}.nc", m.name)).add_filter("G-code", &["nc", "gcode", "ngc", "tap"]).save_file() {
                        status = Some(match std::fs::write(&p, m.code()) {
                            Ok(()) => (format!("Saved {}", p.display()), false),
                            Err(e) => (format!("Could not save {}: {e}", p.display()), true),
                        });
                    }
                }
            }
        });
        let Some(oi) = self.op else {
            ui.add_space(8.0);
            ui.weak("No manual programs. ➕ New starts one and 📂 Open G-code… reads one from a file. Each program is an operation on the Step Milling tab, sent as it is written. No STEP model is needed.");
            return status;
        };
        let shared: Vec<usize> = match &ops[oi].kind {
            OpKind::Manual(m) => uses.iter().copied().filter(|&i| program_of(ops, i).map_or(false, |p| p.name == m.name)).collect(),
            _ => vec![],
        };
        let mut rename: Option<String> = None;
        let OpKind::Manual(m) = &mut ops[oi].kind else { return status };
        // a line picked in the backplot: show it
        if let Some(p) = &self.pending {
            open_along(&mut m.blocks, &p.path);
        }
        let flat = m.flat();
        let (start, after_op) = self.start(oi, inp);
        let an = self.analysis(&flat, inp, start);
        if let Some(p) = &self.pending {
            if let Some(&l) = flat.src.iter().position(|s| s.as_ref() == Some(p)).as_ref() {
                if let Some(t) = an.tool[l] {
                    self.folded.remove(&t);
                }
            }
        }
        let mut copy_down: Option<Dialog> = None;
        ui.horizontal(|ui| {
            ui.label("Name");
            let mut buf = match &self.name_buf {
                Some((i, b)) if *i == oi => b.clone(),
                _ => m.name.clone(),
            };
            let r = ui.add(egui::TextEdit::singleline(&mut buf).desired_width(180.0));
            let r = if shared.len() > 1 {
                r.on_hover_text(format!("Ops {} run this program: changing it changes them all", shared.iter().map(|i| (i + 1).to_string()).collect::<Vec<_>>().join(", ")))
            } else {
                r
            };
            if r.lost_focus() {
                self.name_buf = None;
                if buf.trim() != m.name && !buf.trim().is_empty() {
                    rename = Some(buf.trim().to_string());
                }
            } else if r.has_focus() {
                self.name_buf = Some((oi, buf));
            }
            if shared.len() > 1 {
                ui.weak(format!("(ops {})", shared.iter().map(|i| (i + 1).to_string()).collect::<Vec<_>>().join(", ")));
            }
            ui.separator();
            let sel = self.sel.clone().filter(|s| s.b > s.a);
            let r = ui.add_enabled(sel.is_some(), egui::Button::new("⇊ Copy down to…"));
            let r = r.on_hover_text("Repeat the picked lines' moves lower and lower down to a final Z, in equal steps no bigger than a layer height").on_disabled_hover_text("Pick (select) the lines to copy down first");
            if r.clicked() {
                if let Some(s) = sel {
                    let bottom = sel_bottom(&flat, &an, &s);
                    copy_down = Some(Dialog { kind: XKind::CopyDown { layer: 1.0, final_z: inp.stock.map_or(bottom - 3.0, |b| b.0[2]) }, sel: s });
                }
            }
            ui.separator();
            ui.weak(format!("Starts at X{} Y{} Z{}", fmt(start[0]), fmt(start[1]), fmt(start[2]))).on_hover_text(if after_op {
                "Where the operations before this one on the Step Milling tab leave the tool (incremental G91 moves start from here)"
            } else {
                "No operation before this one: above program X0 Y0, the clearance height over the stock top (over Z0 with no stock). The program moves there before it runs."
            });
            ui.separator();
            let tools: BTreeSet<u32> = an.tool.iter().zip(&an.change).filter(|(_, c)| **c).filter_map(|(t, _)| *t).collect();
            if !tools.is_empty() {
                ui.label("Fold tools");
                for t in tools {
                    let folded = self.folded.contains(&t);
                    if ui.selectable_label(folded, format!("{} T{t}", if folded { "▸" } else { "▾" })).on_hover_text(format!("{}\n\nClick to fold / unfold all the code run with this tool", manual::tool_info(inp.settings, t))).clicked() {
                        if folded {
                            self.folded.remove(&t);
                        } else {
                            self.folded.insert(t);
                        }
                    }
                }
            }
        });
        if copy_down.is_some() {
            self.dialog = copy_down;
        }

        // the editor
        let mut acts: Vec<Act> = vec![];
        let width = (ui.available_width() * 0.5).max(300.0);
        egui::SidePanel::left("manual_editor").resizable(true).default_width(width).min_width(240.0).show_inside(ui, |ui| {
            let info = Info {
                flat: &flat,
                an: &an,
                first: {
                    let mut h = HashMap::new();
                    for (l, s) in flat.src.iter().enumerate() {
                        if let Some(s) = s {
                            h.entry(s.clone()).or_insert(l);
                        }
                    }
                    h
                },
                all: {
                    let mut h: HashMap<SrcRef, Vec<usize>> = HashMap::new();
                    for (l, s) in flat.src.iter().enumerate() {
                        if let Some(s) = s {
                            h.entry(s.clone()).or_default().push(l);
                        }
                    }
                    h
                },
                hidden: (0..flat.lines.len()).map(|l| !an.change[l] && an.tool[l].map_or(false, |t| self.folded.contains(&t))).collect(),
                diags: {
                    let mut h: HashMap<SrcRef, Vec<(Diag, bool)>> = HashMap::new();
                    for d in &an.diags {
                        if let Some(s) = &flat.src[d.line] {
                            let same = source_text(&m.blocks, s).map_or(false, |t| t == flat.lines[d.line]);
                            let v = h.entry(s.clone()).or_default();
                            if !v.iter().any(|(e, _)| e.msg == d.msg) {
                                v.push((d.clone(), same));
                            }
                        }
                    }
                    h
                },
                summaries: summaries(&m.blocks),
                op: oi,
            };
            egui::ScrollArea::both().id_salt("manual_code").auto_shrink([false, false]).show(ui, |ui| {
                ui.spacing_mut().item_spacing.y = 0.0;
                self.blocks_ui(ui, &mut m.blocks, &mut vec![], &info, inp, &mut acts);
                ui.add_space(40.0);
            });
        });
        let mut changed = false;
        for a in acts {
            changed |= match a {
                Act::Unwrap(p, keep) => manual::unwrap(&mut m.blocks, &p, keep),
            };
        }
        if changed {
            self.sel = None;
            self.hover = None;
        }
        self.pending = None;

        // the backplot
        let sel_lines: HashSet<usize> = match &self.sel {
            Some(s) => flat.src.iter().enumerate().filter(|(_, r)| r.as_ref().map_or(false, |r| r.path == s.path && r.line >= s.a && r.line < s.b)).map(|(l, _)| l).collect(),
            None => HashSet::new(),
        };
        if let Some(line) = self.backplot(ui, &an, &sel_lines, inp, start) {
            if let Some(src) = flat.src.get(line).cloned().flatten() {
                self.sel = Some(Sel { path: src.path.clone(), a: src.line, b: src.line + 1 });
                self.pending = Some(src);
            }
        }

        // a transform's values
        if let Some(d) = &mut self.dialog {
            let mut open = true;
            let mut ok = false;
            let title = match d.kind {
                XKind::Mirror { .. } => "Mirror",
                XKind::Rotate { .. } => "Rotate",
                XKind::CopyDown { .. } => "Copy down to",
            };
            egui::Window::new(title).collapsible(false).resizable(false).open(&mut open).show(ui.ctx(), |ui| {
                ui.label(format!("Lines {} to {} (the lines picked)", d.sel.a + 1, d.sel.b));
                kind_fields(ui, &mut d.kind);
                ui.horizontal(|ui| {
                    ok = ui.button("OK").clicked();
                    if ui.button("Cancel").clicked() {
                        d.sel.b = d.sel.a; // (closes)
                    }
                });
            });
            if ok {
                let (s, k) = (d.sel.clone(), d.kind);
                let OpKind::Manual(m) = &mut ops[oi].kind else { unreachable!() };
                if manual::wrap(&mut m.blocks, &s.path, s.a, s.b, k) {
                    self.sel = None;
                }
                self.dialog = None;
            } else if !open || d.sel.b == d.sel.a {
                self.dialog = None;
            }
        }
        // every op running this program runs the program as it is now
        if let Some(b) = before.as_ref().filter(|_| first_op == Some(oi)) {
            if let Some(now) = program_of(ops, oi).cloned() {
                if now.blocks != b.blocks {
                    for i in uses.iter().copied().filter(|&i| i != oi) {
                        if let OpKind::Manual(p) = &mut ops[i].kind {
                            if p.name == b.name {
                                p.blocks = now.blocks.clone();
                            }
                        }
                    }
                }
            }
            if let Some(new) = rename {
                rename_program(ops, &b.name, &new);
            }
        }
        status
    }

    fn blocks_ui(&mut self, ui: &mut egui::Ui, blocks: &mut Vec<Block>, path: &mut Vec<usize>, info: &Info, inp: &Inputs, acts: &mut Vec<Act>) {
        for k in 0..blocks.len() {
            path.push(k);
            match &mut blocks[k] {
                Block::Text(t) => self.text_ui(ui, t, path, info, inp),
                Block::Xform(x) => self.xform_ui(ui, x, path, info, inp, acts),
            }
            path.pop();
        }
    }

    fn fold_row(&mut self, ui: &mut egui::Ui, n: usize, tool: Option<u32>, inp: &Inputs) {
        ui.horizontal(|ui| {
            ui.add_space(GUTTER);
            let t = tool.map_or(String::new(), |t| format!(" with T{t}"));
            let r = ui.add(egui::Label::new(egui::RichText::new(format!("⋯ {n} line{} run{t} folded", if n == 1 { "" } else { "s" })).monospace().weak().background_color(ui.visuals().faint_bg_color)).sense(Sense::click()));
            let r = match tool {
                Some(t) => r.on_hover_text(format!("{}\n\nClick to unfold", manual::tool_info(inp.settings, t))),
                None => r,
            };
            if r.clicked() {
                if let Some(t) = tool {
                    self.folded.remove(&t);
                }
            }
        });
    }

    fn text_ui(&mut self, ui: &mut egui::Ui, t: &mut String, path: &[usize], info: &Info, inp: &Inputs) {
        let lines: Vec<String> = manual::text_lines(t).into_iter().map(str::to_string).collect();
        let n = lines.len();
        let src = |l: usize| SrcRef { path: path.to_vec(), line: l };
        let hid: Vec<bool> = (0..n).map(|l| info.first.get(&src(l)).map_or(false, |&f| info.hidden[f])).collect();
        let mut runs: Vec<(usize, usize, bool)> = vec![];
        let mut a = 0;
        while a < n {
            let mut b = a;
            while b < n && hid[b] == hid[a] {
                b += 1;
            }
            runs.push((a, b, hid[a]));
            a = b;
        }
        if runs.is_empty() {
            runs.push((0, 0, false));
        }
        for (a, b, h) in runs {
            if h {
                let tool = info.first.get(&src(a)).and_then(|&f| info.an.tool[f]);
                self.fold_row(ui, b - a, tool, inp);
                continue;
            }
            if let Some(new) = self.run_ui(ui, &lines[a..b], path, a, info, inp) {
                let mut v: Vec<&str> = lines[..a].iter().map(String::as_str).collect();
                v.extend(manual::text_lines(&new));
                v.extend(lines[b..].iter().map(String::as_str));
                *t = v.join("\n");
                break;
            }
        }
    }

    /// One editable run of lines [a, a + lines.len()) of the text block at
    /// `path`. Returns its new text if it was edited.
    fn run_ui(&mut self, ui: &mut egui::Ui, lines: &[String], path: &[usize], a: usize, info: &Info, inp: &Inputs) -> Option<String> {
        let id = Id::new(("manual_run", info.op, path.to_vec(), a));
        let mut text = lines.join("\n");
        let before = text.clone();
        let font = egui::TextStyle::Monospace.resolve(ui.style());
        let pal = palette(ui.visuals().dark_mode, ui.visuals().text_color());
        let src = |l: usize| SrcRef { path: path.to_vec(), line: a + l };

        // keys for the completion list (before the editor takes them)
        let mut accept: Option<u32> = None;
        if let Some(c) = &mut self.completion {
            if c.run == id && ui.memory(|m| m.has_focus(id)) {
                ui.input_mut(|i| {
                    if i.consume_key(egui::Modifiers::NONE, egui::Key::ArrowDown) {
                        c.pick = (c.pick + 1) % c.items.len().max(1);
                    }
                    if i.consume_key(egui::Modifiers::NONE, egui::Key::ArrowUp) {
                        c.pick = (c.pick + c.items.len().max(1) - 1) % c.items.len().max(1);
                    }
                    if i.consume_key(egui::Modifiers::NONE, egui::Key::Tab) {
                        accept = c.items.get(c.pick).map(|x| x.0);
                    }
                    if i.consume_key(egui::Modifiers::NONE, egui::Key::Escape) {
                        self.dismissed = Some((id, c.word.0));
                    }
                });
            }
        }
        if let (Some(t), Some(c)) = (accept, self.completion.take()) {
            text = accept_tool(&text, c.word, t);
            let end = line_end_after(&text, c.word.0);
            set_cursor(ui.ctx(), id, end, end);
        }
        // a line picked in the backplot
        let mut scroll_to: Option<usize> = None;
        if let Some(p) = &self.pending {
            if p.path == path && p.line >= a && p.line < a + lines.len().max(1) {
                let l = p.line - a;
                let starts = line_starts(&text);
                let s0 = starts[l.min(starts.len() - 1)];
                let s1 = s0 + lines.get(l).map_or(0, |x| x.chars().count());
                set_cursor(ui.ctx(), id, s0, s1);
                ui.memory_mut(|m| m.request_focus(id));
                scroll_to = Some(l);
            }
        }

        let mut layouter = |ui: &egui::Ui, s: &str, _w: f32| {
            let job = highlight(s, &pal, font.clone());
            ui.fonts(|f| f.layout_job(job))
        };
        let out = ui
            .horizontal_top(|ui| {
                ui.add_space(GUTTER);
                egui::TextEdit::multiline(&mut text)
                    .id(id)
                    .code_editor()
                    .frame(false)
                    .margin(Vec2::new(2.0, 0.0))
                    .desired_rows(1)
                    .desired_width(f32::INFINITY)
                    .hint_text(if lines.is_empty() && a == 0 && path.len() == 1 && path[0] == 0 { "Type G-code here" } else { "" })
                    .layouter(&mut layouter)
                    .show(ui)
            })
            .inner;
        let resp = &out.response;
        let painter = ui.painter();
        let starts = line_starts(&text);
        let row_rect = |l: usize| -> Rect {
            let i = starts.get(l).copied().unwrap_or(0);
            out.galley.pos_from_ccursor(CCursor::new(i)).translate(out.galley_pos.to_vec2())
        };
        let changed = text != before;

        // gutter: line numbers, fold marks on tool changes
        if !changed {
            for l in 0..lines.len() {
                let r = row_rect(l);
                let Some(&fl) = info.first.get(&src(l)) else { continue };
                let x = out.galley_pos.x - 18.0;
                painter.text(egui::pos2(x, r.center().y), egui::Align2::RIGHT_CENTER, format!("{}", fl + 1), FontId::monospace(font.size * 0.85), ui.visuals().weak_text_color());
                if info.an.change.get(fl) == Some(&true) {
                    if let Some(t) = info.an.tool[fl] {
                        let folded = self.folded.contains(&t);
                        let mr = Rect::from_center_size(egui::pos2(out.galley_pos.x - 9.0, r.center().y), Vec2::splat(12.0));
                        let mresp = ui.interact(mr, id.with(("fold", l)), Sense::click());
                        painter.text(mr.center(), egui::Align2::CENTER_CENTER, if folded { "▸" } else { "▾" }, FontId::proportional(font.size), if mresp.hovered() { ui.visuals().strong_text_color() } else { ui.visuals().weak_text_color() });
                        if mresp.on_hover_text(format!("Fold / unfold the code run with T{t}")).clicked() {
                            if folded {
                                self.folded.remove(&t);
                            } else {
                                self.folded.insert(t);
                            }
                        }
                    }
                }
                // squiggles
                if let Some(ds) = info.diags.get(&src(l)) {
                    let len = lines[l].chars().count();
                    let lead = lines[l].chars().take_while(|c| c.is_whitespace()).count();
                    for (d, same) in ds {
                        let (c0, c1) = if *same && d.col.1 != usize::MAX { (d.col.0.min(len), d.col.1.min(len)) } else { (lead.min(len), len) };
                        let (c0, c1) = if c1 <= c0 { (0, len.max(1)) } else { (c0, c1) };
                        let p0 = out.galley.pos_from_ccursor(CCursor::new(starts[l] + c0)).translate(out.galley_pos.to_vec2());
                        let p1 = out.galley.pos_from_ccursor(CCursor::new(starts[l] + c1)).translate(out.galley_pos.to_vec2());
                        let x1 = if p1.min.x > p0.min.x + 2.0 { p1.min.x } else { p0.min.x + 8.0 };
                        squiggle(painter, p0.min.x, x1, p0.max.y - 1.0, pal.bad);
                    }
                }
            }
        }
        if let Some(l) = scroll_to {
            ui.scroll_to_rect(row_rect(l).expand(30.0), Some(egui::Align::Center));
        }

        // the lines picked (follows the text cursor)
        let picked = || -> Option<Sel> {
            let c = out.cursor_range?;
            let (i0, i1) = {
                let (p, q) = (c.primary.ccursor.index, c.secondary.ccursor.index);
                (p.min(q), p.max(q))
            };
            let l0 = line_of(&starts, i0);
            let mut l1 = line_of(&starts, i1);
            if i1 > i0 && l1 > l0 && starts[l1] == i1 {
                l1 -= 1;
            }
            let n = manual::text_lines(&text).len();
            (n > 0).then(|| Sel { path: path.to_vec(), a: a + l0.min(n - 1), b: a + l1.min(n - 1) + 1 })
        };
        if resp.has_focus() || resp.secondary_clicked() {
            if let Some(s) = picked() {
                self.sel = Some(s);
            }
        }

        // right-click: transforms of the picked lines, arc fixes
        let mut fixes: Vec<(usize, String)> = vec![];
        let sel_here = self.sel.clone().filter(|s| s.path == path && s.a >= a && s.b <= a + lines.len());
        resp.context_menu(|ui| match &sel_here {
            Some(s) => {
                ui.weak(if s.b - s.a == 1 { format!("Line {}", s.a + 1) } else { format!("{} lines", s.b - s.a) });
                let center = sel_center(info, s);
                for (label, kind, hover) in [
                    ("⇋ Mirror…", XKind::Mirror { cx: center[0], cy: center[1], angle: 90.0, keep: false }, "Mirror the moves in a line (centre and angle of the line)"),
                    ("⟲ Rotate…", XKind::Rotate { cx: center[0], cy: center[1], angle: 90.0, keep: false }, "Rotate the moves about a centre"),
                ] {
                    if ui.button(label).on_hover_text(hover).clicked() {
                        self.dialog = Some(Dialog { sel: s.clone(), kind });
                        ui.close_menu();
                    }
                }
                // arcs whose centre can be fixed (in this run of lines)
                let fixable: Vec<(usize, &manual::Fix)> = (s.a..s.b).filter_map(|l| fix_of(info, &src_of(path, l), &lines[l - a]).map(|f| (l, f))).collect();
                if !fixable.is_empty() {
                    ui.separator();
                    let label = if fixable.len() == 1 { format!("🔧 Fix the arc centre on line {}", info.first[&src_of(path, fixable[0].0)] + 1) } else { format!("🔧 Fix {} arc centres", fixable.len()) };
                    let hover: Vec<String> = fixable.iter().map(|(l, f)| format!("line {}: {}", info.first[&src_of(path, *l)] + 1, f.what)).collect();
                    if ui.button(label).on_hover_text(format!("Scale the centre (I J K) so the arc reaches its end, carrying on tangent to the move before it:\n{}", hover.join("\n"))).clicked() {
                        fixes = fixable.iter().map(|(l, f)| (l - a, f.line.clone())).collect();
                        ui.close_menu();
                    }
                }
            }
            None => {
                ui.weak("Pick some lines first");
            }
        });

        if !fixes.is_empty() {
            let mut v: Vec<String> = manual::text_lines(&text).into_iter().map(str::to_string).collect();
            for (l, new) in fixes {
                if let Some(x) = v.get_mut(l) {
                    *x = new;
                }
            }
            text = v.join("\n");
        }

        // hover: problems, tool info, what a code does
        if resp.hovered() && !changed {
            if let Some(pos) = resp.hover_pos() {
                let cur = out.galley.cursor_from_pos(pos - out.galley_pos);
                let idx = cur.ccursor.index;
                let l = line_of(&starts, idx);
                let col = idx - starts[l];
                let mut tips: Vec<String> = vec![];
                if let Some(ds) = info.diags.get(&src(l)) {
                    for (d, same) in ds {
                        if !*same || d.col.1 == usize::MAX || (col >= d.col.0 && col <= d.col.1) {
                            tips.push(format!("{} {}", if d.error { "✖" } else { "⚠" }, d.msg));
                        }
                    }
                }
                if let Some(line) = lines.get(l) {
                    let lx = manual::lex(line);
                    if let Some(tk) = lx.toks.iter().find(|tk| col >= tk.col.0 && col <= tk.col.1) {
                        match tk.letter {
                            'T' if tk.val >= 0.0 => tips.push(manual::tool_info(inp.settings, tk.val as u32)),
                            'G' | 'M' => {
                                if let Some(d) = manual::describe_word(tk.letter, tk.val) {
                                    tips.push(d.to_string());
                                }
                            }
                            _ => {}
                        }
                    }
                }
                if !tips.is_empty() {
                    egui::show_tooltip_at_pointer(ui.ctx(), ui.layer_id(), id.with("tip"), |ui| {
                        for t in tips {
                            ui.label(t);
                        }
                    });
                }
            }
        }

        // tool number completion after a T
        let mut completion_here = false;
        if resp.has_focus() {
            if let Some(c) = out.cursor_range {
                let i = c.primary.ccursor.index;
                if c.primary.ccursor.index == c.secondary.ccursor.index {
                    let ch: Vec<char> = text.chars().collect();
                    let mut s = i;
                    while s > 0 && !ch[s - 1].is_whitespace() && ch[s - 1] != ')' {
                        s -= 1;
                    }
                    let word: String = ch[s..i].iter().collect();
                    let at_end = i == ch.len() || ch[i].is_whitespace();
                    let is_t = word.len() >= 1 && word.starts_with(['T', 't']) && word[1..].chars().all(|d| d.is_ascii_digit());
                    if is_t && at_end && self.dismissed != Some((id, s)) {
                        let digits = &word[1..];
                        let items: Vec<(u32, String)> = manual::all_tools(inp.settings).into_iter().filter(|(n, _)| n.to_string().starts_with(digits)).collect();
                        if !items.is_empty() {
                            let r = out.galley.pos_from_ccursor(CCursor::new(i)).translate(out.galley_pos.to_vec2());
                            let pick = self.completion.as_ref().filter(|c| c.run == id && c.word.0 == s).map_or(0, |c| c.pick.min(items.len() - 1));
                            self.completion = Some(Completion { run: id, word: (s, i), items, pick, rect: Rect::from_min_size(r.left_bottom(), Vec2::new(320.0, 10.0)) });
                            completion_here = true;
                        }
                    }
                }
            }
        }
        let mut clicked_item: Option<u32> = None;
        if let Some(c) = &mut self.completion {
            let pointer_in = ui.ctx().pointer_latest_pos().map_or(false, |p| c.rect.expand(4.0).contains(p));
            if c.run == id && (completion_here || pointer_in) {
                let area = egui::Area::new(id.with("complete")).order(egui::Order::Foreground).fixed_pos(c.rect.min).show(ui.ctx(), |ui| {
                    egui::Frame::popup(ui.style()).show(ui, |ui| {
                        ui.weak("Tab: use · ↑↓: choose · Esc: close");
                        for (k, (n, desc)) in c.items.iter().enumerate() {
                            let r = ui.selectable_label(k == c.pick, egui::RichText::new(format!("T{n}  {desc}")).monospace());
                            if r.on_hover_text(manual::tool_info(inp.settings, *n)).clicked() {
                                clicked_item = Some(*n);
                            }
                        }
                    });
                });
                c.rect = area.response.rect;
            } else if c.run == id {
                self.completion = None;
            }
        }
        if let (Some(t), Some(c)) = (clicked_item, self.completion.take()) {
            text = accept_tool(&text, c.word, t);
            let end = line_end_after(&text, c.word.0);
            set_cursor(ui.ctx(), id, end, end);
            ui.memory_mut(|m| m.request_focus(id));
        }

        // comment tool changes from the tool table, except on the line being typed
        let cursor_line = out.cursor_range.filter(|_| resp.has_focus()).map(|c| line_of(&starts, c.primary.ccursor.index));
        if text != before || resp.lost_focus() {
            if let Some((new, deltas)) = manual::auto_comment(&text, inp.settings, cursor_line) {
                if let (Some(cl), Some(c)) = (cursor_line, out.cursor_range) {
                    let shift: isize = deltas.iter().filter(|(l, _)| *l < cl).map(|(_, d)| *d).sum();
                    let i = (c.primary.ccursor.index as isize + shift).max(0) as usize;
                    set_cursor(ui.ctx(), id, i, i);
                }
                text = new;
            }
        }
        (text != before).then_some(text)
    }

    fn xform_ui(&mut self, ui: &mut egui::Ui, x: &mut Xform, path: &[usize], info: &Info, inp: &Inputs, acts: &mut Vec<Act>) {
        let lines: Vec<usize> = info.flat.src.iter().enumerate().filter(|(_, s)| s.as_ref().map_or(false, |s| s.path.starts_with(path))).map(|(l, _)| l).collect();
        if !lines.is_empty() && lines.iter().all(|&l| info.hidden[l]) {
            self.fold_row(ui, lines.len(), info.an.tool[lines[0]], inp);
            return;
        }
        let summary = info.summaries.get(path).cloned().unwrap_or_default();
        let problem = summary.contains(" - ");
        let r = ui
            .horizontal(|ui| {
                ui.add_space(GUTTER - 18.0);
                if ui.small_button(if x.open { "▾" } else { "▸" }).on_hover_text(if x.open { "Fold: hide the moves it is made from" } else { "Unfold: show (and edit) the moves it is made from" }).clicked() {
                    x.open = !x.open;
                }
                let first = lines.first().map_or(String::new(), |l| format!("{}: ", l + 1));
                let bg = if problem { Color32::from_rgba_unmultiplied(220, 60, 60, 40) } else { Color32::from_rgba_unmultiplied(90, 140, 255, 40) };
                ui.add(egui::Label::new(egui::RichText::new(format!("{first}{summary}")).monospace().background_color(bg)).sense(Sense::hover()))
            })
            .inner;
        // the values box: open while the pointer is on the line or the box
        let pointer = ui.ctx().pointer_latest_pos();
        let keep = matches!(&self.hover, Some((p, rect)) if p == path && (pointer.map_or(false, |q| rect.expand(10.0).contains(q)) || ui.ctx().dragged_id().is_some()));
        if r.hovered() || keep {
            let area = egui::Area::new(Id::new(("xform_box", info.op, path.to_vec()))).order(egui::Order::Foreground).fixed_pos(r.rect.left_bottom() + Vec2::new(0.0, 2.0)).show(ui.ctx(), |ui| {
                egui::Frame::popup(ui.style()).show(ui, |ui| {
                    ui.strong(match x.kind {
                        XKind::Mirror { .. } => "Mirror",
                        XKind::Rotate { .. } => "Rotate",
                        XKind::CopyDown { .. } => "Copy down to",
                    });
                    kind_fields(ui, &mut x.kind);
                    ui.weak(&summary);
                    ui.horizontal(|ui| {
                        if ui.button("Make plain code").on_hover_text("Replace it with the code it makes (no longer folded or changeable)").clicked() {
                            acts.push(Act::Unwrap(path.to_vec(), true));
                        }
                        if ui.button("Undo").on_hover_text("Remove the transform, keeping the moves it was made from").clicked() {
                            acts.push(Act::Unwrap(path.to_vec(), false));
                        }
                    });
                });
            });
            self.hover = Some((path.to_vec(), area.response.rect.union(r.rect)));
        } else if matches!(&self.hover, Some((p, _)) if p == path) {
            self.hover = None;
        }
        if x.open {
            ui.horizontal_top(|ui| {
                ui.add_space(GUTTER - 18.0);
                let (rect, _) = ui.allocate_exact_size(Vec2::new(3.0, 0.0), Sense::hover());
                let top = rect.top();
                let inner = ui.vertical(|ui| {
                    ui.add_space(2.0);
                    let mut p = path.to_vec();
                    self.blocks_ui(ui, &mut x.body, &mut p, info, inp, acts);
                    ui.add_space(2.0);
                });
                ui.painter().line_segment([egui::pos2(rect.center().x, top), egui::pos2(rect.center().x, inner.response.rect.bottom())], Stroke::new(2.0_f32, Color32::from_rgba_unmultiplied(90, 140, 255, 120)));
            });
        }
    }

    /// The backplot; returns the program line of a move clicked.
    fn backplot(&mut self, ui: &mut egui::Ui, an: &Analysis, sel: &HashSet<usize>, inp: &Inputs, start: [f64; 3]) -> Option<usize> {
        let dark = ui.visuals().dark_mode;
        let (feed, rapid, bad, pick) = seg_colors(dark);
        ui.horizontal(|ui| {
            self.view.view_buttons(ui);
            ui.separator();
            ui.colored_label(feed, "━ cutting");
            ui.colored_label(rapid, "━ rapid");
            ui.colored_label(bad, "━ rapid through stock / spindle off").on_hover_text(if inp.stock.is_some() { "Rapids through the stock box, and feed moves with the spindle off" } else { "Rapids below Z0 (no model, so the stock is taken as everything below Z0), and feed moves with the spindle off" });
            ui.colored_label(pick, "━ picked lines");
        });
        let (mut min, mut max) = ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]);
        let mut grow = |p: [f64; 3]| {
            for k in 0..3 {
                min[k] = min[k].min(p[k] as f32);
                max[k] = max[k].max(p[k] as f32);
            }
        };
        if let Some((a, b)) = an.bounds {
            grow(a);
            grow(b);
        }
        grow(start);
        if let Some((a, b)) = inp.stock {
            grow(a);
            grow(b);
        }
        if !min[0].is_finite() {
            min = [-10.0, -10.0, -5.0];
            max = [10.0, 10.0, 5.0];
        }
        let grid_z = inp.stock.map_or(min[2], |s| s.0[2] as f32);
        let segs = &an.segs;
        let resp = self.view.scene(ui, min, max, grid_z, |v, p, rect| {
            let f3 = |q: [f64; 3]| [q[0] as f32, q[1] as f32, q[2] as f32];
            if let Some((m, o)) = inp.model {
                let st = Stroke::new(1.0_f32, Color32::from_gray(if dark { 95 } else { 175 }));
                for e in &m.edges {
                    let pts: Vec<egui::Pos2> = e.pts.iter().map(|q| v.project(rect, f3([q[0] - o[0], q[1] - o[1], q[2] - o[2]]))).collect();
                    if pts.len() >= 2 {
                        p.add(egui::Shape::line(pts, st));
                    }
                }
            }
            if let Some((a, b)) = inp.stock {
                let st = Stroke::new(1.0_f32, Color32::from_rgb(200, 140, 60).gamma_multiply(0.7));
                let c = |i: usize| [if i & 1 == 0 { a[0] } else { b[0] }, if i & 2 == 0 { a[1] } else { b[1] }, if i & 4 == 0 { a[2] } else { b[2] }];
                for (i, j) in [(0, 1), (2, 3), (4, 5), (6, 7), (0, 2), (1, 3), (4, 6), (5, 7), (0, 4), (1, 5), (2, 6), (3, 7)] {
                    p.line_segment([v.project(rect, f3(c(i))), v.project(rect, f3(c(j)))], st);
                }
            }
            for s in segs {
                let c = match s.kind {
                    SegKind::Feed => feed,
                    SegKind::Rapid => rapid.gamma_multiply(0.8),
                    SegKind::Bad => bad,
                };
                let pts: Vec<egui::Pos2> = s.pts.iter().map(|q| v.project(rect, *q)).collect();
                p.add(egui::Shape::line(pts, Stroke::new(if s.kind == SegKind::Rapid { 1.0_f32 } else { 1.6 }, c)));
            }
            for s in segs.iter().filter(|s| sel.contains(&s.line)) {
                let pts: Vec<egui::Pos2> = s.pts.iter().map(|q| v.project(rect, *q)).collect();
                p.add(egui::Shape::line(pts, Stroke::new(3.5_f32, pick)));
            }
            v.draw_origin(p, rect, [0.0; 3]);
            // where the program starts
            let q = v.project(rect, f3(start));
            p.circle(q, 4.0, rapid, Stroke::new(1.0_f32, Color32::BLACK));
            p.text(q + Vec2::new(6.0, -6.0), egui::Align2::LEFT_BOTTOM, "start", FontId::proportional(11.0), rapid);
        });
        if !resp.clicked() {
            return None;
        }
        let pos = resp.interact_pointer_pos()?;
        let rect = resp.rect;
        let mut best: Option<(f32, usize)> = None;
        for s in segs {
            for w in s.pts.windows(2) {
                let (a, b) = (self.view.project(rect, w[0]), self.view.project(rect, w[1]));
                let ab = b - a;
                let t = if ab.length_sq() < 1e-6 { 0.0 } else { ((pos - a).dot(ab) / ab.length_sq()).clamp(0.0, 1.0) };
                let d = (a + ab * t - pos).length();
                if d < 8.0 && best.map_or(true, |bb| d < bb.0) {
                    best = Some((d, s.line));
                }
            }
        }
        best.map(|b| b.1)
    }
}

fn seg_colors(dark: bool) -> (Color32, Color32, Color32, Color32) {
    if dark {
        (Color32::from_rgb(70, 210, 90), Color32::from_rgb(235, 205, 50), Color32::from_rgb(240, 60, 60), Color32::from_rgb(0, 230, 255))
    } else {
        (Color32::from_rgb(20, 150, 40), Color32::from_rgb(190, 150, 0), Color32::from_rgb(210, 30, 30), Color32::from_rgb(0, 150, 200))
    }
}

/// The value fields of a transform.
fn kind_fields(ui: &mut egui::Ui, k: &mut XKind) {
    egui::Grid::new(ui.next_auto_id()).num_columns(2).show(ui, |ui| {
        let num = |ui: &mut egui::Ui, label: &str, v: &mut f64, suffix: &str, hover: &str| {
            ui.label(label);
            ui.add(egui::DragValue::new(v).speed(0.1).max_decimals(4).suffix(suffix)).on_hover_text(hover);
            ui.end_row();
        };
        match k {
            XKind::Mirror { cx, cy, angle, keep } => {
                num(ui, "Centre X", cx, " mm", "A point on the mirror line");
                num(ui, "Centre Y", cy, " mm", "A point on the mirror line");
                num(ui, "Angle of the line", angle, "°", "From +X, anticlockwise: 90 = a vertical line (left and right swap), 0 = horizontal (front and back swap)");
                ui.label("");
                ui.checkbox(keep, "Keep the original moves too").on_hover_text("The original moves, then the mirrored ones");
                ui.end_row();
            }
            XKind::Rotate { cx, cy, angle, keep } => {
                num(ui, "Centre X", cx, " mm", "Centre of the rotation");
                num(ui, "Centre Y", cy, " mm", "Centre of the rotation");
                num(ui, "Angle", angle, "°", "Anticlockwise seen from above (negative: clockwise)");
                ui.label("");
                ui.checkbox(keep, "Keep the original moves too").on_hover_text("The original moves, then the rotated ones");
                ui.end_row();
            }
            XKind::CopyDown { layer, final_z } => {
                num(ui, "Z layer height (max)", layer, " mm", "The most each copy goes down: the depth is split into the fewest equal steps no bigger than this");
                num(ui, "Final Z", final_z, " mm", "The last copy's deepest cut");
            }
        }
    });
}

/// XY centre of the moves of the picked lines (0, 0 if none).
fn sel_center(info: &Info, s: &Sel) -> [f64; 2] {
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for l in s.a..s.b {
        for &fl in info.all.get(&SrcRef { path: s.path.clone(), line: l }).map(|v| &v[..1.min(v.len())]).unwrap_or(&[]) {
            for g in info.an.segs.iter().filter(|g| g.line == fl) {
                for p in &g.pts {
                    for k in 0..2 {
                        lo[k] = lo[k].min(p[k] as f64);
                        hi[k] = hi[k].max(p[k] as f64);
                    }
                }
            }
        }
    }
    if lo[0].is_finite() {
        [((lo[0] + hi[0]) / 2.0 * 1000.0).round() / 1000.0, ((lo[1] + hi[1]) / 2.0 * 1000.0).round() / 1000.0]
    } else {
        [0.0, 0.0]
    }
}

/// Lowest Z of the picked lines' moves (0 if none).
fn sel_bottom(flat: &Flat, an: &Analysis, s: &Sel) -> f64 {
    let mut z = f64::INFINITY;
    for l in s.a..s.b {
        let r = SrcRef { path: s.path.clone(), line: l };
        if let Some(fl) = flat.src.iter().position(|x| x.as_ref() == Some(&r)) {
            for g in an.segs.iter().filter(|g| g.line == fl) {
                for p in &g.pts {
                    z = z.min(p[2] as f64);
                }
            }
        }
    }
    if z.is_finite() {
        (z * 1000.0).round() / 1000.0
    } else {
        0.0
    }
}

fn src_of(path: &[usize], line: usize) -> SrcRef {
    SrcRef { path: path.to_vec(), line }
}

/// The fix for a source line's arc, if it has one and the line is as
/// written there (not changed by a transform).
fn fix_of<'a>(info: &'a Info, src: &SrcRef, text: &str) -> Option<&'a manual::Fix> {
    let &fl = info.first.get(src)?;
    (info.flat.lines[fl] == text).then(|| info.an.fixes.get(&fl)).flatten()
}

/// The text of a source line.
fn source_text(blocks: &[Block], s: &SrcRef) -> Option<String> {
    let mut list = blocks;
    for (d, &k) in s.path.iter().enumerate() {
        match list.get(k)? {
            Block::Xform(x) if d + 1 < s.path.len() => list = &x.body,
            Block::Text(t) if d + 1 == s.path.len() => return manual::text_lines(t).get(s.line).map(|l| l.to_string()),
            _ => return None,
        }
    }
    None
}

fn set_cursor(ctx: &egui::Context, id: Id, a: usize, b: usize) {
    let mut st = egui::TextEdit::load_state(ctx, id).unwrap_or_default();
    st.cursor.set_char_range(Some(CCursorRange::two(CCursor::new(a), CCursor::new(b))));
    egui::TextEdit::store_state(ctx, id, st);
}

/// `text` with the T word at chars [w0, w1) set to tool `t` (and M6 added
/// if the line has none).
fn accept_tool(text: &str, w: (usize, usize), t: u32) -> String {
    let ch: Vec<char> = text.chars().collect();
    let mut s: String = ch[..w.0].iter().collect();
    s.push_str(&format!("T{t}"));
    let rest: String = ch[w.1.min(ch.len())..].iter().collect();
    let line_start = ch[..w.0].iter().rposition(|&c| c == '\n').map_or(0, |k| k + 1);
    let line: String = ch[line_start..].iter().take_while(|&&c| c != '\n').collect();
    let has_m6 = manual::lex(&line).toks.iter().any(|tk| tk.letter == 'M' && tk.val == 6.0);
    if !has_m6 {
        s.push_str(" M6");
    }
    s.push_str(&rest);
    s
}

/// Char index of the end of the line holding char `i`.
fn line_end_after(text: &str, i: usize) -> usize {
    let ch: Vec<char> = text.chars().collect();
    let mut k = i.min(ch.len());
    while k < ch.len() && ch[k] != '\n' {
        k += 1;
    }
    k
}

/// A new program to start from (named apart from the job's programs).
pub fn new_program(s: &Settings, ops: &[StepOp]) -> ManualOp {
    let t = s.cutters.first().map_or(1, |c| c.tool);
    let text = format!("G21 G90 G17\nT{t} M6\nS{} M3\nG0 Z10\n", s.spindle_rpm.round() as i64);
    let text = manual::auto_comment(&text, s, None).map_or(text, |(t, _)| t);
    let mut n = programs(ops).len() + 1;
    while programs(ops).iter().any(|(p, _)| *p == format!("Manual program {n}")) {
        n += 1;
    }
    ManualOp { name: format!("Manual program {n}"), blocks: vec![Block::Text(text)] }
}

/// The program of a Manual op.
fn program_of(ops: &[StepOp], i: usize) -> Option<&ManualOp> {
    match &ops.get(i)?.kind {
        OpKind::Manual(m) => Some(m),
        _ => None,
    }
}

/// The job's programs: each name once, with the ops that run it. Ops with
/// the same program name run the same program.
pub fn programs(ops: &[StepOp]) -> Vec<(String, Vec<usize>)> {
    let mut out: Vec<(String, Vec<usize>)> = vec![];
    for (i, o) in ops.iter().enumerate() {
        if let OpKind::Manual(m) = &o.kind {
            match out.iter_mut().find(|(n, _)| *n == m.name) {
                Some((_, v)) => v.push(i),
                None => out.push((m.name.clone(), vec![i])),
            }
        }
    }
    out
}

/// `base`, or `base 2`, `base 3`... if another program (not `except`) has it.
fn unique_name(ops: &[StepOp], base: &str, except: Option<&str>) -> String {
    let taken = |n: &str| programs(ops).iter().any(|(p, _)| p == n && Some(p.as_str()) != except);
    if !taken(base) {
        return base.to_string();
    }
    (2..).map(|k| format!("{base} {k}")).find(|n| !taken(n)).unwrap()
}

/// Rename a program in every op that runs it (kept apart from the others).
pub fn rename_program(ops: &mut [StepOp], old: &str, new: &str) {
    let new = unique_name(ops, new, Some(old));
    for o in ops.iter_mut() {
        if let OpKind::Manual(m) = &mut o.kind {
            if m.name == old {
                m.name = new.clone();
            }
        }
    }
}

/// Make op `i` run the program called `name` (the job's copy of it).
pub fn use_program(ops: &mut [StepOp], i: usize, name: &str) {
    let Some(p) = ops.iter().find_map(|o| match &o.kind {
        OpKind::Manual(m) if m.name == name => Some(m.clone()),
        _ => None,
    }) else {
        return;
    };
    if let OpKind::Manual(m) = &mut ops[i].kind {
        *m = p;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn completing_a_tool_number_adds_m6_once() {
        assert_eq!(accept_tool("G0 X1\nT", (6, 7), 3), "G0 X1\nT3 M6");
        assert_eq!(accept_tool("T1 M6", (0, 2), 4), "T4 M6");
        assert_eq!(line_end_after("ab\ncd", 3), 5);
    }

    #[test]
    fn highlights_every_char_once() {
        let p = palette(true, Color32::WHITE);
        let text = "G0 X1 (c)\nG1 Y2 ; x\nT3 M6 Q?";
        let job = highlight(text, &p, FontId::monospace(12.0));
        assert_eq!(job.text, text);
        // the bad word is red
        let bad = job.sections.iter().find(|s| &job.text[s.byte_range.clone()] == "Q?").unwrap();
        assert_eq!(bad.format.color, p.bad);
    }

    /// Run the tab for a few frames with no window (catches panics in drawing).
    fn frames(tab: &mut ManualTab, ops: &mut Vec<StepOp>, s: &Settings, n: usize) {
        let ctx = egui::Context::default();
        for _ in 0..n {
            let input = egui::RawInput { screen_rect: Some(Rect::from_min_size(egui::Pos2::ZERO, Vec2::new(1400.0, 900.0))), ..Default::default() };
            let _ = ctx.run(input, |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let inp = Inputs { settings: s, stock: Some(([0.0, 0.0, -10.0], [50.0, 40.0, 0.0])), model: None, gcode: "", gen: 0, default_start: [0.0, 0.0, 5.0] };
                    tab.ui(ui, ops, &inp);
                });
            });
        }
    }

    #[test]
    fn draws_programs_with_folds_and_transforms() {
        let s = Settings::default();
        let t = s.cutters[0].tool;
        let mut m = ManualOp::from_code("p", &format!("T{t} M6\nS9000 M3\nG0 X0 Y0 Z5\nG1 Z-1 F100\nG1 X10\nG2 X20 Y0 I5 J0\nG0 Z5 Q\nM5\nG1 X0"));
        assert!(manual::wrap(&mut m.blocks, &[0], 3, 6, XKind::CopyDown { layer: 1.0, final_z: -4.0 }));
        let mut ops = vec![StepOp { enabled: true, kind: OpKind::Manual(m) }];
        let mut tab = ManualTab::default();
        frames(&mut tab, &mut ops, &s, 3);
        assert_eq!(tab.op, Some(0));
        // open the transform, fold the tool, pick a line in the body, open a dialog
        if let OpKind::Manual(m) = &mut ops[0].kind {
            if let Block::Xform(x) = &mut m.blocks[1] {
                x.open = true;
            }
        }
        tab.pending = Some(SrcRef { path: vec![1, 0], line: 1 });
        tab.sel = Some(Sel { path: vec![1, 0], a: 0, b: 2 });
        tab.dialog = Some(Dialog { sel: Sel { path: vec![2], a: 0, b: 1 }, kind: XKind::Rotate { cx: 0.0, cy: 0.0, angle: 90.0, keep: true } });
        frames(&mut tab, &mut ops, &s, 3);
        tab.folded.insert(t);
        frames(&mut tab, &mut ops, &s, 3);
        // no programs at all
        let mut none: Vec<StepOp> = vec![];
        let mut tab = ManualTab::default();
        frames(&mut tab, &mut none, &s, 2);
        assert_eq!(tab.op, None);
    }

    #[test]
    fn ops_share_programs_by_name() {
        let s = Settings::default();
        let op = |m: ManualOp| StepOp { enabled: true, kind: OpKind::Manual(m) };
        let mut ops = vec![op(new_program(&s, &[]))];
        let second = new_program(&s, &ops);
        assert_eq!(second.name, "Manual program 2");
        ops.push(op(second));
        ops.push(op(ManualOp::from_code("drill", "G0 X0 Y0 Z5")));
        // op 2 runs "drill" too: one program, two ops
        use_program(&mut ops, 1, "drill");
        assert_eq!(programs(&ops), [("Manual program 1".to_string(), vec![0]), ("drill".to_string(), vec![1, 2])]);
        assert_eq!(program_of(&ops, 1).unwrap().code(), "G0 X0 Y0 Z5\n");
        // renaming renames it everywhere, kept apart from the other names
        rename_program(&mut ops, "drill", "Manual program 1");
        assert_eq!(programs(&ops)[1], ("Manual program 1 2".to_string(), vec![1, 2]));
        assert_eq!(unique_name(&ops, "x", None), "x");
        // drawing a shared program
        let mut tab = ManualTab::default();
        tab.op = Some(2);
        frames(&mut tab, &mut ops, &s, 2);
        assert_eq!(tab.op, Some(2));
    }

    #[test]
    fn new_programs_comment_their_tool() {
        let s = Settings::default();
        let m = new_program(&s, &[]);
        assert!(m.code().lines().nth(1).unwrap().contains("(endmill"));
        assert_eq!(manual::analyze(&m.flat().lines, &s, None, [0.0, 0.0, 5.0]).errors().count(), 0);
    }
}
