//! stepCAM - G-code generator for thread milling and 2.5D step milling.

// Windows: a GUI program, so no console window opens behind it (see
// attach_console for the command line)
#![cfg_attr(windows, windows_subsystem = "windows")]

mod batch;
mod engrave;
mod estimate;
mod gcode;
mod help;
mod manual;
mod manualview;
mod model;
mod nest;
mod sim;
mod simview;
mod step;
mod stock;
mod surface;
mod stepmill;
mod toolpath;
mod view3d;

use eframe::egui;
use model::{Cutter, Job, Settings, ThreadGroup, ThreadSize};
use stepmill::{Entry, FaceOp, OriginXY, OriginZ, MillTab, OpKind, PocketOp, ProfileOp, ProfileSide, RoughOp, StepJob, StepOp, Strategy};
use engrave::{EngraveOp, EngraveTool, HAlign, VAlign};
use view3d::{ModelViz, Pick};

/// The app icon (assets/stepcam.png, drawn from assets/stepcam.svg).
fn app_icon() -> egui::IconData {
    eframe::icon_data::from_png_bytes(include_bytes!("../assets/stepcam.png")).unwrap_or_default()
}

/// Windows GUI programs get no console: when started from a terminal with
/// nothing redirected, write to that terminal (usage, errors, batch output).
/// Redirected output (pipes, files, as python/stepcam.py uses) is left alone.
#[cfg(windows)]
fn attach_console() {
    #[link(name = "kernel32")]
    extern "system" {
        fn AttachConsole(process_id: u32) -> i32;
        fn GetStdHandle(which: u32) -> isize;
    }
    const ATTACH_PARENT_PROCESS: u32 = u32::MAX;
    const STD_OUTPUT_HANDLE: u32 = -11i32 as u32;
    const STD_ERROR_HANDLE: u32 = -12i32 as u32;
    // SAFETY: plain Win32 calls with constant arguments
    unsafe {
        let none = |h: isize| h == 0 || h == -1;
        if none(GetStdHandle(STD_OUTPUT_HANDLE)) && none(GetStdHandle(STD_ERROR_HANDLE)) {
            // fails (harmlessly) when started from Explorer: no parent console
            AttachConsole(ATTACH_PARENT_PROCESS);
        }
    }
}

fn main() -> eframe::Result<()> {
    #[cfg(windows)]
    attach_console();
    let args: Vec<String> = std::env::args().skip(1).collect();
    // headless: `stepcam batch spec.json` (used by python/stepcam.py)
    if args.first().map(String::as_str) == Some("batch") {
        std::process::exit(batch::main(&args[1..]));
    }
    // `stepcam [job.stepcam.json] [-model part.step]`
    let (job_arg, model_arg) = match parse_args(&args) {
        Ok(a) => a,
        Err(e) => {
            eprintln!("stepcam: {e}\n\nusage: stepcam [job.stepcam.json] [-model part.step]\n       stepcam batch spec.json");
            std::process::exit(2);
        }
    };
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1400.0, 850.0])
            .with_title(concat!("stepCAM ", env!("CARGO_PKG_VERSION")))
            // the desktop matches the window to stepCAM.desktop by this
            // (StartupWMClass), and shows that file's icon (GNOME on Wayland)
            .with_app_id("stepCAM")
            // the window / taskbar icon elsewhere (Windows, X11)
            .with_icon(app_icon()),
        ..Default::default()
    };
    eframe::run_native("stepCAM", options, Box::new(move |_cc| {
        let mut app = StepCamApp::default();
        app.apply_app_defaults();
        if let Some(p) = job_arg {
            app.job_path = p;
            app.load_job();
            app.tab = Tab::StepMilling;
        }
        if let Some(p) = model_arg {
            app.import_step_path(p);
            app.tab = Tab::StepMilling;
        }
        Ok(Box::new(app))
    }))
}

/// The job file and the STEP model (`-model path`, `--model path` or
/// `-model=path`) given on the command line.
fn parse_args(args: &[String]) -> Result<(Option<String>, Option<String>), String> {
    let (mut job, mut model) = (None, None);
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "-model" | "--model" => match it.next() {
                Some(p) => model = Some(p.clone()),
                None => return Err(format!("{a} needs the STEP file to load")),
            },
            _ => {
                if let Some(p) = a.strip_prefix("-model=").or_else(|| a.strip_prefix("--model=")) {
                    model = Some(p.to_string());
                } else if a.ends_with(".json") {
                    job = Some(a.clone());
                } else if [".step", ".stp"].iter().any(|e| a.to_lowercase().ends_with(e)) {
                    model = Some(a.clone());
                } else {
                    return Err(format!("don't know what to do with {a:?}"));
                }
            }
        }
    }
    if let Some(m) = &mut model {
        if !std::path::Path::new(m.as_str()).is_file() {
            return Err(format!("no STEP file {m:?}"));
        }
        // (saved jobs find it from anywhere)
        if let Ok(p) = std::fs::canonicalize(m.as_str()) {
            *m = p.to_string_lossy().into_owned();
        }
    }
    Ok((job, model))
}

#[derive(PartialEq, Clone, Copy)]
enum Tab {
    StepMilling,
    Manual,
    Nest,
    Simulator,
    Settings,
}

/// Highlighted model geometry in the step milling view.
#[derive(Default)]
struct Selection {
    edges: Vec<usize>,
    /// Highlighted faces (several with Ctrl-click on holes).
    faces: Vec<usize>,
}

enum OpAction {
    Select(usize),
    Remove(usize),
    MoveUp(usize),
    MoveDown(usize),
    EditManual(usize),
    /// Run the program of this name.
    UseProgram(usize, String),
    /// Start a new program and edit it.
    NewProgram(usize),
}

struct StepCamApp {
    job: Job,
    tab: Tab,
    /// Estimated run time of `step_gcode` (s).
    step_gcode_time: f64,
    status: String,
    status_is_error: bool,
    job_path: String,

    // step milling
    /// Model as read from the file, before placement.
    step_raw: Option<step::Model>,
    /// Model in machine coordinates (raw + job placement).
    step_model: Option<step::Model>,
    /// Value of the "Set Z" input in the surface menu.
    set_z_value: f64,
    /// Stock top seen last frame (ops starting there follow stock changes).
    last_stock_top: Option<f64>,
    /// Part bottom seen last frame (rough ops ending there follow the part).
    last_part_bottom: Option<f64>,
    /// Part top seen last frame (finish ops starting there follow the part).
    last_part_top: Option<f64>,
    step_gcode: String,
    step_errors: Vec<String>,
    step_generated_from: Option<(StepJob, Settings)>,
    /// Counts the programs generated (the Manual tab reads where its
    /// programs start from the latest).
    step_gen: u64,
    step_toolpath: toolpath::Toolpath,
    step_view: view3d::View3d,
    step_gcode_path: String,
    sel: Selection,
    menu_pick: Option<Pick>,
    /// Model point under the cursor at the last right-click.
    menu_point: Option<[f64; 3]>,
    /// Model faces for roughing (rebuilt when the model changes).
    rough_cache: Option<Vec<stepmill::RoughFace>>,
    /// Stock model as read from its file (path, model).
    stock_raw: Option<(String, step::Model)>,
    /// What the placed stock shape was built from (path, part placement,
    /// shift), and whether that worked.
    stock_shape_key: Option<((String, step::Placement, [u64; 2], [f64; 3]), bool)>,
    /// Angles in the stock and origin rows' turn controls (degrees).
    stock_turn: f64,
    part_turn: f64,
    sim: simview::SimTab,
    help: help::Help,
    manual: manualview::ManualTab,

    // nest
    nest_view: nest::NestView,
    nest_gcode: String,
    nest_errors: Vec<String>,
    /// Estimated run time of `nest_gcode` (s).
    nest_time: f64,
    nest_generated_from: Option<(StepJob, Settings, nest::Nest, ([f64; 3], [f64; 3]))>,
    /// Part outline seen from above, and the model it is of (min, max, faces).
    nest_outline: Option<(([u64; 3], [u64; 3], usize), Vec<Vec<[f64; 2]>>)>,
}

impl Default for StepCamApp {
    fn default() -> Self {
        StepCamApp {
            job: Job::default(),
            tab: Tab::StepMilling,
            step_gcode_time: 0.0,
            status: String::new(),
            status_is_error: false,
            job_path: "job.stepcam.json".into(),
            step_raw: None,
            step_model: None,
            set_z_value: 0.0,
            last_stock_top: None,
            stock_raw: None,
            stock_shape_key: None,
            stock_turn: 90.0,
            part_turn: 90.0,
            last_part_bottom: None,
            last_part_top: None,
            step_gcode: String::new(),
            step_errors: Vec::new(),
            step_generated_from: None,
            step_gen: 0,
            step_toolpath: Default::default(),
            step_view: view3d::View3d::default(),
            step_gcode_path: "step.nc".into(),
            sel: Selection::default(),
            menu_pick: None,
            menu_point: None,
            rough_cache: None,
            sim: Default::default(),
            help: Default::default(),
            manual: Default::default(),
            nest_view: nest::NestView::new(),
            nest_gcode: String::new(),
            nest_errors: Vec::new(),
            nest_time: 0.0,
            nest_generated_from: None,
            nest_outline: None,
        }
    }
}

impl StepCamApp {
    fn set_status(&mut self, msg: impl Into<String>, error: bool) {
        self.status = msg.into();
        self.status_is_error = error;
    }

    fn stock_box(&self) -> Option<([f64; 3], [f64; 3])> {
        self.step_model.as_ref().map(|m| self.job.step.stock_box(m.min, m.max))
    }

    /// Load the stock model (once per file) and place it with the part.
    fn sync_stock_model(&mut self) {
        let sm = self.job.step.stock_model.clone();
        if !sm.is_set() {
            self.job.step.stock_shape = None;
            return;
        }
        let key = (sm.path.clone(), self.job.step.placement, [sm.angle.to_bits(), sm.tilt.to_bits()], sm.shift);
        let built = self.stock_shape_key.as_ref().is_some_and(|(k, ok)| k == &key && (!ok || self.job.step.stock_shape.is_some()));
        if built {
            return;
        }
        if self.stock_raw.as_ref().map(|(p, _)| p) != Some(&sm.path) {
            match stock::load_model(&sm.path) {
                Ok(m) => self.stock_raw = Some((sm.path.clone(), m)),
                Err(e) => {
                    self.set_status(format!("Could not import the stock model: {e}"), true);
                    self.job.step.stock_shape = None;
                    self.stock_shape_key = Some((key, false));
                    return;
                }
            }
        }
        let raw = &self.stock_raw.as_ref().unwrap().1;
        match stock::StockShape::new(raw, &self.job.step.placement, &sm) {
            Ok(shape) => {
                self.job.step.stock_shape = Some(std::sync::Arc::new(shape));
                self.stock_shape_key = Some((key, true));
            }
            Err(e) => {
                self.set_status(format!("Stock model {}: {e}", sm.path), true);
                self.job.step.stock_shape = None;
                self.stock_shape_key = Some((key, false));
            }
        }
    }

    /// Pick a STEP file as the stock.
    fn import_stock_model(&mut self) {
        let Some(path) = rfd::FileDialog::new().set_title("Stock model (STEP, or STL such as an earlier setup's result)").add_filter("STEP / STL", &["step", "stp", "STEP", "STP", "stl", "STL"]).add_filter("All files", &["*"]).pick_file() else {
            return;
        };
        let path = path.to_string_lossy().to_string();
        self.job.step.stock_model = stock::StockModel { path: path.clone(), ..Default::default() };
        self.stock_raw = None;
        self.stock_shape_key = None;
        self.sync_stock_model();
        if let Some(s) = &self.job.step.stock_shape {
            self.set_status(format!("Stock model {path}: {} x {} x {}", gcode::fmt(s.max[0] - s.min[0]), gcode::fmt(s.max[1] - s.min[1]), gcode::fmt(s.max[2] - s.min[2])), false);
        }
    }

    /// Keep operations in step with the stock: facing covers the stock, and
    /// ops that started at the old stock top start at the new one.
    fn sync_stock(&mut self) {
        self.sync_stock_model();
        // a Register rectangle needs the stock round it
        if let Some(m) = &self.step_model {
            if let Some(msg) = stepmill::fit_stock_to_register(&mut self.job.step, (m.min, m.max)) {
                self.set_status(msg, false);
            }
        }
        let top = self.stock_box().map(|b| b.1[2]);
        if self.job.step.stock_top != top {
            self.job.step.stock_top = top;
        }
        let Some((smin, smax)) = self.stock_box() else { return };
        self.job.step.origin.resolve(smin, smax);
        let region = [smin[0], smin[1], smax[0], smax[1]];
        let model = self.step_model.as_ref().unwrap();
        let part_bottom = model.min[2];
        let part_top = model.max[2];
        if self.rough_cache.is_none() && self.job.step.ops.iter().any(|o| matches!(o.kind, OpKind::Rough(_) | OpKind::Finish(_))) {
            self.rough_cache = Some(stepmill::rough_faces(model));
        }
        for op in &mut self.job.step.ops {
            match &mut op.kind {
                OpKind::Tab(t) => t.place_z(Some((part_bottom, part_top))),
                OpKind::Face(f) => f.region = region,
                OpKind::Rough(r) | OpKind::Finish(r) => {
                    if r.stock_region != region {
                        r.stock_region = region;
                    }
                    let f = self.rough_cache.as_ref().unwrap();
                    if &r.faces != f {
                        r.faces = f.clone();
                    }
                    // a bottom at the part bottom follows the part
                    if let Some(old) = self.last_part_bottom {
                        if (r.bottom_z - old).abs() < 1e-6 {
                            r.bottom_z = part_bottom;
                        }
                    }
                }
                _ => {}
            }
            // finishing from the part top follows it
            if let (OpKind::Finish(r), Some(old)) = (&mut op.kind, self.last_part_top) {
                if (r.start_z - old).abs() < 1e-6 {
                    r.start_z = part_top;
                }
            }
        }
        self.last_part_bottom = Some(part_bottom);
        self.last_part_top = Some(part_top);
        if let Some(old) = self.last_stock_top {
            if (old - smax[2]).abs() > 1e-9 {
                for op in &mut self.job.step.ops {
                    let start = match &mut op.kind {
                        OpKind::Face(f) => &mut f.start_z,
                        OpKind::Pocket(p) => &mut p.start_z,
                        OpKind::Profile(p) => &mut p.start_z,
                        OpKind::Rough(r) => &mut r.start_z,
                        OpKind::Register(r) => &mut r.start_z,
                        OpKind::Finish(_) | OpKind::Tab(_) | OpKind::Engrave(_) | OpKind::Thread(_) | OpKind::Omit(_) | OpKind::Manual(_) => continue,
                    };
                    if (*start - old).abs() < 1e-6 {
                        *start = smax[2];
                    }
                }
            }
        }
        self.last_stock_top = Some(smax[2]);
    }

    /// Highest point of the stock and part (falls back to the ops' Start Z
    /// when no model is loaded).
    fn step_top(&self) -> f64 {
        match (&self.step_model, self.stock_box()) {
            (Some(m), Some((_, smax))) => m.max[2].max(smax[2]),
            _ => self
                .job
                .step
                .ops
                .iter()
                .filter_map(|o| match &o.kind {
                    OpKind::Face(f) => Some(f.start_z),
                    OpKind::Pocket(p) => Some(p.start_z),
                    OpKind::Profile(p) => Some(p.start_z),
                    OpKind::Rough(r) | OpKind::Finish(r) => Some(r.start_z),
                    OpKind::Tab(t) => Some(t.top()),
                    OpKind::Engrave(g) => Some(g.z),
                    OpKind::Thread(t) => Some(t.group.start_z),
                    OpKind::Register(r) => Some(r.start_z),
                    OpKind::Omit(_) | OpKind::Manual(_) => None,
                })
                .fold(0.0, f64::max),
        }
    }

    /// Settings for step milling: the rapid plane sits `rapid_above` over
    /// the highest point of the stock / part.
    fn step_settings(&self) -> Settings {
        let mut s = self.job.settings.clone();
        s.safe_z = self.step_top() + self.job.step.rapid_above;
        s
    }

    /// Regenerate the program if the job changed; true if it did.
    fn regenerate_step_if_changed(&mut self) -> bool {
        self.sync_stock();
        let settings = self.step_settings();
        if self.step_generated_from.as_ref().map_or(false, |(j, s)| j == &self.job.step && s == &settings) {
            return false;
        }
        let was_empty = self.step_toolpath.is_empty();
        match stepmill::generate(&self.job.step, &settings) {
            Ok(code) => {
                // the program is relative to the origin: draw it where it cuts
                self.step_toolpath = toolpath::parse(&code);
                let o = self.job.step.origin.at;
                self.step_toolpath.translate([o[0] as f32, o[1] as f32, o[2] as f32]);
                self.step_gcode_time = estimate::estimate(&code, settings.rapid_rate, settings.max_accel);
                self.step_gcode = code;
                self.step_errors.clear();
            }
            Err(errs) => {
                self.step_gcode.clear();
                self.step_toolpath = Default::default();
                self.step_errors = errs;
            }
        }
        if was_empty && !self.step_toolpath.is_empty() && self.step_model.is_none() {
            self.step_view.needs_fit = true;
        }
        self.step_generated_from = Some((self.job.step.clone(), settings));
        self.step_gen += 1;
        true
    }

    /// Regenerate the nested program if the job or the nest changed.
    fn regenerate_nest_if_changed(&mut self) {
        let Some(stock) = self.stock_box() else {
            self.nest_gcode.clear();
            self.nest_errors = vec!["import a STEP model first".into()];
            return;
        };
        self.regenerate_step_if_changed();
        let settings = self.step_settings();
        let key = (self.job.step.clone(), settings.clone(), self.job.nest.clone(), stock);
        if self.nest_generated_from.as_ref() == Some(&key) {
            return;
        }
        // one copy as programmed: the step milling program itself
        let res = if self.job.nest.is_single() {
            if self.step_errors.is_empty() {
                Ok(self.step_gcode.clone())
            } else {
                Err(self.step_errors.clone())
            }
        } else {
            self.job.nest.code(&self.job.step, &settings, stock)
        };
        match res {
            Ok(code) => {
                self.nest_time = estimate::estimate(&code, settings.rapid_rate, settings.max_accel);
                self.nest_gcode = code;
                self.nest_errors.clear();
            }
            Err(e) => {
                self.nest_gcode.clear();
                self.nest_errors = e;
            }
        }
        self.nest_generated_from = Some(key);
    }

    fn nest_tab(&mut self, ui: &mut egui::Ui) {
        let (Some(stock), Some(model)) = (self.stock_box(), self.step_model.as_ref()) else {
            ui.weak("Import a STEP model and add operations on the Step Milling tab, then lay out copies of it here.");
            return;
        };
        let mk = (model.min.map(f64::to_bits), model.max.map(f64::to_bits), model.faces.len());
        if self.nest_outline.as_ref().map_or(true, |(k, _)| *k != mk) {
            self.nest_outline = Some((mk, stepmill::part_outline(&stepmill::rough_faces(model))));
        }
        self.regenerate_nest_if_changed();
        let cx = nest::Ctx {
            stock,
            step_origin: &self.job.step.origin,
            outline: &self.nest_outline.as_ref().unwrap().1,
            toolpath: &self.step_toolpath,
            run_time: self.nest_time,
            errors: &self.nest_errors,
        };
        match self.nest_view.ui(ui, &mut self.job.nest, &cx) {
            Some(nest::Action::SaveGcode) => self.save_nest_gcode(),
            Some(nest::Action::Simulate) => {
                self.sim.source = simview::Source::Nest;
                self.tab = Tab::Simulator;
            }
            None => {}
        }
    }

    fn save_nest_gcode(&mut self) {
        self.regenerate_nest_if_changed();
        if !self.nest_errors.is_empty() {
            self.set_status("Cannot save the nested G-code: fix the errors listed", true);
            return;
        }
        let name = nest_file_name(&self.output_stem(), &self.job.nest);
        let Some(path) = rfd::FileDialog::new().set_title("Save nested G-code").add_filter("G-code", &["nc", "ngc", "gcode", "tap"]).set_file_name(name).save_file() else { return };
        match std::fs::write(&path, &self.nest_gcode) {
            Ok(()) => self.set_status(format!("Saved nested G-code ({} copies) to {}", self.job.nest.copies.len(), path.display()), false),
            Err(e) => self.set_status(format!("Error saving {}: {e}", path.display()), true),
        }
    }

    fn save_gcode(&mut self) {
        self.regenerate_step_if_changed();
        let (code, errors, path) = (&self.step_gcode, &self.step_errors, self.step_gcode_path.clone());
        if !errors.is_empty() {
            self.set_status("Cannot save G-code: fix the errors listed above", true);
            return;
        }
        match std::fs::write(&path, code) {
            Ok(()) => self.set_status(format!("Saved G-code to {path}"), false),
            Err(e) => self.set_status(format!("Error saving {path}: {e}"), true),
        }
    }

    fn load_step_model(&mut self, path: &str) -> bool {
        match step::load(path) {
            Ok(m) => {
                self.set_status(
                    format!("Imported {path}: {} faces, {} edges{}", m.faces.len(), m.edges.len(), if m.unit_scale != 1.0 { format!(" (scaled ×{} to mm)", m.unit_scale) } else { String::new() }),
                    false,
                );
                self.step_model = Some(m.transformed(&self.job.step.placement));
                self.rough_cache = None;
                self.step_raw = Some(m);
                self.sel = Selection::default();
                self.step_view.needs_fit = true;
                true
            }
            Err(e) => {
                self.set_status(format!("Could not import STEP: {e}"), true);
                false
            }
        }
    }

    /// Move the model to a new placement and carry the operations with it.
    fn apply_placement(&mut self, new: step::Placement, what: &str) {
        let Some(raw) = &self.step_raw else { return };
        let old = self.job.step.placement;
        let model = raw.transformed(&new);
        let warnings = refresh_ops(&mut self.job.step.ops, &model, &old, &new);
        self.job.step.placement = new;
        self.step_model = Some(model);
        self.rough_cache = None;
        self.sel = Selection::default();
        self.menu_pick = None;
        self.step_view.needs_fit = true;
        if warnings.is_empty() {
            self.set_status(what, false);
        } else {
            self.set_status(format!("{what} - {}", warnings.join("; ")), true);
        }
    }

    fn menu_action(&mut self, action: MenuAction) {
        let Some(model) = &self.step_model else { return };
        let pl = self.job.step.placement;
        match action {
            MenuAction::SetZ(fi, z) => {
                let dz = z - model.faces[fi].z();
                self.apply_placement(pl.translated([0.0, 0.0, dz]), &format!("Model moved {} mm in Z - surface now at Z{}", gcode::fmt(dz), gcode::fmt(z)));
            }
            MenuAction::LayFlat(fi) => {
                let r = step::rotation_to_down(model.faces[fi].normal);
                let centre = |m: &step::Model| [(m.min[0] + m.max[0]) / 2.0, (m.min[1] + m.max[1]) / 2.0, m.max[2]];
                let before = centre(model);
                let rotated = pl.rotated(&r);
                let after = centre(&self.step_raw.as_ref().unwrap().transformed(&rotated));
                // keep the XY centre where it was, put the new top at Z0
                let moved = rotated.translated([before[0] - after[0], before[1] - after[1], -after[2]]);
                self.apply_placement(moved, "Model laid flat on the surface (top at Z0)");
            }
            MenuAction::ResetPlacement => self.apply_placement(Default::default(), "Model placement reset to the STEP file coordinates"),
            MenuAction::SetOrigin(x, y, z) => {
                self.job.step.origin.set(x, y, z);
                let at = self.job.step.origin.at;
                self.set_status(format!("G-code origin at X{} Y{} Z{} (model coordinates)", gcode::fmt(at[0]), gcode::fmt(at[1]), gcode::fmt(at[2])), false);
            }
            MenuAction::OriginModes(xy, z) => {
                let o = &mut self.job.step.origin;
                if let Some(xy) = xy {
                    o.xy = xy;
                }
                if let Some(z) = z {
                    o.z = z;
                }
                if let Some((a, b)) = self.stock_box() {
                    self.job.step.origin.resolve(a, b);
                }
            }
        }
    }

    fn import_step(&mut self) {
        let Some(path) = rfd::FileDialog::new().set_title("Import STEP file").add_filter("STEP", &["step", "stp", "STEP", "STP"]).add_filter("All files", &["*"]).pick_file() else {
            return;
        };
        self.import_step_path(path.to_string_lossy().to_string());
    }

    /// Load a STEP model as the job's part (a different file clears the ops).
    fn import_step_path(&mut self, path: String) {
        let new_file = path != self.job.step.step_path;
        let old_placement = self.job.step.placement;
        if new_file {
            self.job.step.placement = Default::default();
        }
        if !self.load_step_model(&path) {
            self.job.step.placement = old_placement;
        } else {
            if new_file && !self.job.step.ops.is_empty() {
                self.job.step.ops.clear();
                self.status.push_str(" - operations cleared (they belonged to the previous model)");
            }
            self.job.step.step_path = path;
            if new_file {
                self.name_outputs(true);
            }
        }
    }

    /// Name for output files: the STEP file's name, else the G-code file's.
    fn output_stem(&self) -> String {
        let stem = |p: &str| std::path::Path::new(p).file_stem().map(|s| s.to_string_lossy().into_owned()).filter(|s| !s.is_empty());
        stem(&self.job.step.step_path).or_else(|| stem(&self.step_gcode_path)).unwrap_or_else(|| "step".into())
    }

    /// Name the G-code file (and the job file, with `job`) after the STEP
    /// file, keeping the folders they are in.
    fn name_outputs(&mut self, job: bool) {
        let stem = self.output_stem();
        let rename = |path: &str, name: String| -> String {
            let dir = std::path::Path::new(path).parent().filter(|d| !d.as_os_str().is_empty());
            dir.map_or(name.clone(), |d| d.join(&name).to_string_lossy().into_owned())
        };
        self.step_gcode_path = rename(&self.step_gcode_path, format!("{stem}.nc"));
        if job {
            self.job_path = rename(&self.job_path, format!("{stem}.stepcam.json"));
        }
    }

    fn save_job(&mut self) {
        let res = serde_json::to_string_pretty(&self.job)
            .map_err(|e| e.to_string())
            .and_then(|s| std::fs::write(&self.job_path, s).map_err(|e| e.to_string()));
        match res {
            Ok(()) => self.set_status(format!("Saved job to {}", self.job_path), false),
            Err(e) => self.set_status(format!("Error saving job: {e}"), true),
        }
    }

    fn load_job(&mut self) {
        let res = std::fs::read_to_string(&self.job_path)
            .map_err(|e| e.to_string())
            .and_then(|s| serde_json::from_str::<Job>(&s).map_err(|e| e.to_string()));
        match res {
            Ok(mut job) => {
                job.normalize();
                let moved = migrate_thread_groups(&mut job);
                self.job = job;
                self.set_status(format!("Loaded job from {}", self.job_path), false);
                if moved > 0 {
                    self.status += &format!(" ({moved} thread milling group(s) from the old Thread Milling tab are now thread items in the operations list)");
                }
                self.step_model = None;
                self.step_raw = None;
                self.rough_cache = None;
                let sp = self.job.step.step_path.clone();
                if !sp.is_empty() {
                    // its G-code is named after its model (the job file keeps its name)
                    self.name_outputs(false);
                    let msg = self.status.clone();
                    if self.load_step_model(&sp) {
                        self.set_status(format!("{msg}; model {sp}"), false);
                    }
                }
            }
            Err(e) => self.set_status(format!("Error loading job: {e}"), true),
        }
    }

    /// Job file (load / save) and G-code file (save), for the Step Milling header.
    fn file_controls(&mut self, ui: &mut egui::Ui) {
        if ui.add_enabled(self.step_errors.is_empty() && !self.step_gcode.is_empty(), egui::Button::new("💾 Save G-code")).on_hover_text("Save the step milling program to the file named here").on_disabled_hover_text("Nothing to save: see the errors in the status bar").clicked() {
            self.save_gcode();
        }
        ui.add(egui::TextEdit::singleline(&mut self.step_gcode_path).desired_width(170.0)).on_hover_text("G-code file (named after the STEP file when one is imported)");
        ui.separator();
        let job = std::path::Path::new(&self.job_path).file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
        let mut act = None;
        ui.menu_button(format!("🗂 Job: {job} ▾"), |ui| {
            ui.label("Job file (the whole job: model, stock, operations, nest, settings)");
            ui.add(egui::TextEdit::singleline(&mut self.job_path).desired_width(320.0));
            ui.horizontal(|ui| {
                if ui.button("📂 Load").clicked() {
                    act = Some(false);
                    ui.close_menu();
                }
                if ui.button("💾 Save").clicked() {
                    act = Some(true);
                    ui.close_menu();
                }
            });
        });
        match act {
            Some(true) => self.save_job(),
            Some(false) => self.load_job(),
            None => {}
        }
    }

    /// The status bar: on the Step Milling tab the program's size and run
    /// time (or why it can't be made), then the last message.
    fn status_bar(&mut self, ui: &mut egui::Ui) {
        if self.tab == Tab::StepMilling {
            let errors = &self.step_errors;
            if !errors.is_empty() {
                ui.colored_label(ui.visuals().error_fg_color, format!("✖ Cannot generate G-code:\n  {}", errors.join("\n  ")));
            }
        }
        ui.horizontal(|ui| {
            if self.tab == Tab::StepMilling && self.step_errors.is_empty() {
                ui.label(format!("G-code {} lines", self.step_gcode.lines().count()));
                ui.separator();
                ui.strong(format!("Estimated run time {}", estimate::format_time(self.step_gcode_time))).on_hover_text(format!(
                    "Max acceleration {} mm/s², rapids at {} mm/min (Tools & Settings). Corners slow down as on a typical controller; tool changes and spindle spin-up are not counted.",
                    gcode::fmt(self.job.settings.max_accel),
                    gcode::fmt(self.job.settings.rapid_rate)
                ));
                ui.separator();
            }
            if !self.status.is_empty() {
                let color = if self.status_is_error { ui.visuals().error_fg_color } else { ui.visuals().text_color() };
                ui.colored_label(color, &self.status);
            }
            if self.tab == Tab::StepMilling {
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.weak("Click to highlight · right-click a surface or edge to add operations · Esc clears");
                });
            }
        });
    }

    fn step_milling_tab(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.heading("Step Milling");
            if ui.button("📂 Import STEP…").clicked() {
                self.import_step();
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                self.file_controls(ui);
            });
        });
        egui::CollapsingHeader::new(egui::RichText::new("Setup").strong()).id_salt("step_setup").default_open(true).show(ui, |ui| {
            ui.with_layout(egui::Layout::left_to_right(egui::Align::Min).with_main_wrap(true), |ui| {
                card(ui, "Part", |ui| self.part_card(ui));
                card(ui, "Stock", |ui| self.stock_card(ui));
                card(ui, "G-code origin", |ui| self.origin_card(ui));
            });
        });
        ui.add_space(2.0);

        egui::SidePanel::left("step_ops").resizable(true).default_width(340.0).min_width(260.0).show_inside(ui, |ui| {
            self.ops_list(ui);
        });

        let tabs: Vec<MillTab> = self
            .job
            .step
            .ops
            .iter()
            .filter(|o| o.enabled)
            .filter_map(|o| if let OpKind::Tab(t) = &o.kind { Some(t.clone()) } else { None })
            .collect();
        let Some(model) = self.step_model.take() else {
            self.step_view.ui(ui, &self.step_toolpath, None);
            return;
        };
        let stock = self.job.step.stock_box(model.min, model.max);
        let stock_edges = self.job.step.stock_shape.clone().filter(|_| self.job.step.stock_model.is_set());
        let omit_faces: Vec<usize> = self.job.step.ops.iter().filter(|o| o.enabled && matches!(o.kind, OpKind::Omit(_))).flat_map(|o| o.faces()).collect();
        let viz = ModelViz { model: &model, sel_edges: &self.sel.edges, sel_faces: &self.sel.faces, omit_faces: &omit_faces, tabs: &tabs, stock: Some(stock), stock_edges: stock_edges.as_ref().map(|s| &s.edges[..]), origin: Some(self.job.step.origin.at) };
        let out = self.step_view.ui(ui, &self.step_toolpath, Some(&viz));
        // Ctrl / Cmd + click adds cylindrical holes to the selection (or
        // removes them); right-clicking a selected hole keeps the selection
        let ctrl = ui.input(|i| i.modifiers.ctrl || i.modifiers.command);
        for (pick, right) in [(out.left_pick.clone(), false), (out.right_pick.clone(), true)] {
            let Some(pick) = pick else { continue };
            let hole = match &pick {
                Some(Pick::Face(f)) if model.faces[*f].cyl.is_some() => Some(coaxial_faces(&model, *f)),
                _ => None,
            };
            let holes_only = self.sel.edges.is_empty() && self.sel.faces.iter().all(|&f| model.faces.get(f).map_or(false, |f| f.cyl.is_some()));
            self.sel = match (&pick, hole) {
                (_, Some(group)) if ctrl && holes_only => {
                    let mut faces = std::mem::take(&mut self.sel.faces);
                    if !right && group.iter().all(|f| faces.contains(f)) {
                        faces.retain(|f| !group.contains(f));
                    } else {
                        for f in group {
                            if !faces.contains(&f) {
                                faces.push(f);
                            }
                        }
                    }
                    Selection { edges: vec![], faces }
                }
                (Some(Pick::Face(f)), Some(_)) if right && self.sel.faces.contains(f) => std::mem::take(&mut self.sel),
                (_, Some(group)) => Selection { edges: vec![], faces: group },
                (Some(Pick::Face(f)), None) => Selection { edges: vec![], faces: vec![*f] },
                (Some(Pick::Edge { edge, .. }), _) => Selection { edges: model.edge_chain(*edge).0, faces: vec![] },
                (Some(Pick::Origin), _) => std::mem::take(&mut self.sel),
                (None, _) => Selection::default(),
            };
        }
        if let Some(p) = out.right_pick {
            self.menu_pick = p;
            self.menu_point = out.right_point;
        }
        let ops = &mut self.job.step.ops;
        let pick = self.menu_pick.clone();
        let set_z = &mut self.set_z_value;
        let placed = !self.job.step.placement.is_identity();
        let stock_top = stock.1[2];
        let sel_faces = self.sel.faces.clone();
        let click = self.menu_point;
        let reading = self.step_view.reading_angle();
        let settings = self.job.settings.clone();
        let origin = self.job.step.origin;
        let mut action = None;
        let n_before = ops.len();
        out.response.context_menu(|ui| {
            action = context_menu(ui, &model, &pick, ops, set_z, placed, stock_top, &sel_faces, &settings, click, reading, &origin);
        });
        // new ops default to a 3.175 cutter: use the closest one in the tool table
        let bits = &self.job.settings.engravers;
        for op in self.job.step.ops.iter_mut().skip(n_before) {
            if let OpKind::Engrave(g) = &mut op.kind {
                g.tool = match bits.first() {
                    Some(&b) => EngraveTool::Bit(b),
                    None => EngraveTool::EndMill(self.job.settings.cutters.iter().copied().min_by(|a, b| a.dia.total_cmp(&b.dia)).unwrap_or(Cutter::C1x3)),
                };
            }
        }
        let table = &self.job.settings.cutters;
        for op in self.job.step.ops.iter_mut().skip(n_before) {
            if let Some(c) = op.cutter_mut() {
                if !table.iter().any(|t| t.id == c.id) {
                    if let Some(&best) = table.iter().min_by(|a, b| (a.dia - c.dia).abs().total_cmp(&(b.dia - c.dia).abs())) {
                        *c = best;
                    }
                }
            }
        }
        self.step_model = Some(model);
        if let Some(a) = action {
            self.menu_action(a);
        }
    }

    fn add_rough_op(&mut self) {
        let (Some(model), Some(stock)) = (&self.step_model, self.stock_box()) else { return };
        let op = rough_op(model, stock, &self.job.settings);
        // roughing goes before the other cutting ops
        let at = rough_insert_at(&self.job.step.ops);
        self.job.step.ops.insert(at, StepOp { enabled: true, kind: OpKind::Rough(op) });
    }

    fn add_register_op(&mut self) {
        let (Some(model), Some(stock)) = (&self.step_model, self.stock_box()) else { return };
        let op = register_op(model, stock, &self.job.settings);
        // outside the normal order: always cut last
        self.job.step.ops.push(StepOp { enabled: true, kind: OpKind::Register(op) });
    }

    fn add_finish_op(&mut self) {
        let (Some(model), Some(stock)) = (&self.step_model, self.stock_box()) else { return };
        let op = finish_op(model, stock, &self.job.settings);
        let at = finish_insert_at(&self.job.step.ops);
        self.job.step.ops.insert(at, StepOp { enabled: true, kind: OpKind::Finish(op) });
    }

    /// The Part card: the model, its size, and turning / tilting it.
    fn part_card(&mut self, ui: &mut egui::Ui) {
        let mut turn = None;
        ui.horizontal_top(|ui| {
            ui.vertical(|ui| match &self.step_model {
                Some(m) => {
                    let name = std::path::Path::new(&self.job.step.step_path).file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
                    ui.label(&name).on_hover_text(&self.job.step.step_path);
                    ui.label(format!("{} × {} × {}", gcode::fmt(m.max[0] - m.min[0]), gcode::fmt(m.max[1] - m.min[1]), gcode::fmt(m.max[2] - m.min[2])));
                    ui.weak(format!("{} faces, {} edges", m.faces.len(), m.edges.len())).on_hover_text(format!(
                        "X {:.3} … {:.3}\nY {:.3} … {:.3}\nZ {:.3} … {:.3}",
                        m.min[0], m.max[0], m.min[1], m.max[1], m.min[2], m.max[2]
                    ));
                }
                None => {
                    ui.weak("no model loaded");
                    ui.weak("📂 Import STEP… above");
                }
            });
            ui.add_space(8.0);
            ui.add_enabled_ui(self.step_model.is_some(), |ui| {
                turn = turn_buttons(ui, &mut self.part_turn, "the part", Some("Put the part back as it is in the STEP file (its own orientation and position)"));
            });
        });
        match turn {
            Some(Turn::Z(d)) => self.turn_part(d),
            Some(Turn::X(d)) => self.tilt_part(d),
            Some(Turn::Reset) => self.menu_action(MenuAction::ResetPlacement),
            None => {}
        }
    }

    /// The Stock card: a box (sizes) or a STEP model (file, shift), its size,
    /// and turning / tilting it.
    fn stock_card(&mut self, ui: &mut egui::Ui) {
        let model_box = self.step_model.as_ref().map(|m| (m.min, m.max));
        let mut use_model = self.job.step.stock_model.is_set();
        let mut browse = false;
        let mut centre = false;
        let mut turn = None;
        ui.horizontal_top(|ui| {
            ui.vertical(|ui| {
                ui.horizontal(|ui| {
                    let was = use_model;
                    ui.selectable_value(&mut use_model, false, "Box").on_hover_text("A block sized from the part's bounding box");
                    ui.selectable_value(&mut use_model, true, "STEP model")
                        .on_hover_text("A STEP file as the stock - a casting, or the part from an earlier setup. Roughing only cuts where it has stock and the simulator starts from its shape.");
                    if use_model && !was {
                        browse = true;
                        use_model = false;
                    } else if !use_model && was {
                        self.job.step.stock_model = Default::default();
                    }
                });
                let size_line = |ui: &mut egui::Ui, a: [f64; 3], b: [f64; 3]| {
                    ui.weak(format!("= {} × {} × {}  (Z{} to Z{})", gcode::fmt(b[0] - a[0]), gcode::fmt(b[1] - a[1]), gcode::fmt(b[2] - a[2]), gcode::fmt(a[2]), gcode::fmt(b[2])));
                };
                if use_model {
                    let shape = self.job.step.stock_shape.clone();
                    let issues = model_box.map(|(min, max)| self.job.step.stock_issues(min, max)).unwrap_or_default();
                    let sm = &mut self.job.step.stock_model;
                    ui.horizontal(|ui| {
                        let name = std::path::Path::new(&sm.path).file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
                        ui.label(format!("📦 {name}")).on_hover_text(&sm.path);
                        if ui.small_button("Change…").clicked() {
                            browse = true;
                        }
                    });
                    ui.horizontal(|ui| {
                        ui.label("Shift").on_hover_text("Moves the stock model after the part's placement (it is in the same coordinates as the part's STEP file)");
                        for (k, a) in ["X", "Y", "Z"].iter().enumerate() {
                            ui.add(egui::DragValue::new(&mut sm.shift[k]).speed(0.1).max_decimals(3).prefix(format!("{a} ")));
                        }
                    });
                    ui.horizontal(|ui| {
                        centre = ui.small_button("Centre on part").on_hover_text("Shift the stock model so it is centred on the part in X and Y and its base is level with the part's").clicked();
                        match &shape {
                            Some(sh) => size_line(ui, sh.min, sh.max),
                            None => {
                                ui.colored_label(ui.visuals().warn_fg_color, "⚠ not loaded");
                            }
                        }
                    });
                    for e in &issues {
                        ui.colored_label(ui.visuals().warn_fg_color, format!("⚠ {e}"));
                    }
                } else {
                    let st = &mut self.job.step.stock;
                    let hover = if st.offset { "Added to the part's bounding box (X/Y split over both sides, Z on top)" } else { "Absolute stock size" };
                    ui.horizontal(|ui| {
                        for (a, v) in [("X", &mut st.x), ("Y", &mut st.y), ("Z", &mut st.z)] {
                            ui.add(egui::DragValue::new(v).speed(0.1).max_decimals(3).prefix(format!("{a} "))).on_hover_text(hover);
                        }
                        let was = *st;
                        let toggled = ui
                            .checkbox(&mut st.offset, "Offset")
                            .on_hover_text("On: the values are added to the part's bounding box.\nOff: the values are the absolute size of the stock.")
                            .changed();
                        // switching mode keeps the same stock: convert the values
                        if let (true, Some((min, max))) = (toggled, model_box) {
                            let part = [max[0] - min[0], max[1] - min[1], max[2] - min[2]];
                            let sign = if st.offset { -1.0 } else { 1.0 };
                            st.x = was.x + sign * part[0];
                            st.y = was.y + sign * part[1];
                            st.z = was.z + sign * part[2];
                        }
                    });
                    ui.horizontal(|ui| {
                        ui.label("Part in stock");
                        egui::ComboBox::from_id_salt("stock_z_anchor")
                            .selected_text(st.z_anchor.name())
                            .show_ui(ui, |ui| {
                                for a in stepmill::ZAnchor::ALL {
                                    ui.selectable_value(&mut st.z_anchor, a, a.name());
                                }
                            })
                            .response
                            .on_hover_text("Where the part sits in the stock's height: Top = part top at the stock top (extra stock below), Middle = extra split evenly, Bottom = part bottom on the stock base (extra stock on top)");
                    });
                    if let Some((min, max)) = model_box {
                        let (a, b) = st.bounds(min, max);
                        size_line(ui, a, b);
                        for e in st.issues(min, max) {
                            ui.colored_label(ui.visuals().warn_fg_color, format!("⚠ {e}"));
                        }
                    }
                }
            });
            ui.add_space(8.0);
            let reset = self.job.step.stock_model.is_set().then_some("Put the stock model's turn and tilt back to 0 (its shift is kept)");
            turn = turn_buttons(ui, &mut self.stock_turn, "the stock", reset);
        });
        if let (true, Some(s), Some((min, max))) = (centre, self.job.step.stock_shape.clone(), model_box) {
            let sm = &mut self.job.step.stock_model;
            sm.shift[0] += (min[0] + max[0]) / 2.0 - (s.min[0] + s.max[0]) / 2.0;
            sm.shift[1] += (min[1] + max[1]) / 2.0 - (s.min[1] + s.max[1]) / 2.0;
            sm.shift[2] += min[2] - s.min[2];
        }
        match turn {
            Some(Turn::Z(d)) => self.turn_stock(d),
            Some(Turn::X(d)) => self.tilt_stock(d),
            Some(Turn::Reset) => {
                let sm = &mut self.job.step.stock_model;
                (sm.angle, sm.tilt) = (0.0, 0.0);
                self.set_status("Stock model turn and tilt reset", false);
            }
            None => {}
        }
        if browse {
            self.import_stock_model();
        }
    }

    /// Turn the stock by `deg` (anticlockwise seen from above): a stock
    /// model about its centre, a box (90° steps) about the part's centre.
    fn turn_stock(&mut self, deg: f64) {
        if self.job.step.stock_model.is_set() {
            let sm = &mut self.job.step.stock_model;
            sm.angle = (sm.angle + deg).rem_euclid(360.0);
            if sm.angle > 180.0 + 1e-9 {
                sm.angle -= 360.0;
            }
            let a = sm.angle;
            self.set_status(format!("Stock model turned to {}°", gcode::fmt(a)), false);
            return;
        }
        let q = deg / 90.0;
        if (q - q.round()).abs() > 1e-9 {
            self.set_status("A box stock turns in 90° steps - pick a STEP model stock to turn it by other angles", true);
            return;
        }
        if q.round() as i64 % 2 != 0 {
            let st = &mut self.job.step.stock;
            if st.offset {
                // the same stock box turned: its X size becomes the old Y size
                if let Some(m) = &self.step_model {
                    let (px, py) = (m.max[0] - m.min[0], m.max[1] - m.min[1]);
                    (st.x, st.y) = (py + st.y - px, px + st.x - py);
                }
            } else {
                (st.x, st.y) = (st.y, st.x);
            }
        }
        self.set_status(format!("Stock turned {}°", gcode::fmt(deg)), false);
    }

    /// Tilt the stock by `deg` about the X axis (+Y rises): a stock model
    /// about its centre, a box (90° steps) by swapping its Y and Z sizes.
    fn tilt_stock(&mut self, deg: f64) {
        if self.job.step.stock_model.is_set() {
            let sm = &mut self.job.step.stock_model;
            sm.tilt = (sm.tilt + deg).rem_euclid(360.0);
            if sm.tilt > 180.0 + 1e-9 {
                sm.tilt -= 360.0;
            }
            let a = sm.tilt;
            self.set_status(format!("Stock model tilted to {}° about X", gcode::fmt(a)), false);
            return;
        }
        let q = deg / 90.0;
        if (q - q.round()).abs() > 1e-9 {
            self.set_status("A box stock tilts in 90° steps - pick a STEP model stock to tilt it by other angles", true);
            return;
        }
        if q.round() as i64 % 2 != 0 {
            let st = &mut self.job.step.stock;
            if st.offset {
                // the same stock box tilted: its Y size becomes the old Z size
                if let Some(m) = &self.step_model {
                    let (py, pz) = (m.max[1] - m.min[1], m.max[2] - m.min[2]);
                    (st.y, st.z) = (pz + st.z - py, py + st.y - pz);
                }
            } else {
                (st.y, st.z) = (st.z, st.y);
            }
        }
        self.set_status(format!("Stock tilted {}° about X", gcode::fmt(deg)), false);
    }

    /// Tilt the part (and its operations) by `deg` about the X axis (+Y
    /// rises), keeping its XY centre and its top where they are.
    fn tilt_part(&mut self, deg: f64) {
        let (Some(model), Some(raw)) = (&self.step_model, &self.step_raw) else { return };
        let (s, c) = deg.to_radians().sin_cos();
        let r = [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]];
        let centre = |m: &step::Model| [(m.min[0] + m.max[0]) / 2.0, (m.min[1] + m.max[1]) / 2.0, m.max[2]];
        let before = centre(model);
        let rotated = self.job.step.placement.rotated(&r);
        let after = centre(&raw.transformed(&rotated));
        let moved = rotated.translated([before[0] - after[0], before[1] - after[1], before[2] - after[2]]);
        self.apply_placement(moved, &format!("Part tilted {}° about X (centre and top kept)", gcode::fmt(deg)));
    }

    /// Turn the part (and its operations and stock model) by `deg`
    /// (anticlockwise seen from above) about the G-code origin.
    fn turn_part(&mut self, deg: f64) {
        let p = self.job.step.origin.at;
        let (s, c) = deg.to_radians().sin_cos();
        let r = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]];
        let turned = [c * p[0] - s * p[1], s * p[0] + c * p[1]];
        let pl = self.job.step.placement.rotated(&r).translated([p[0] - turned[0], p[1] - turned[1], 0.0]);
        self.apply_placement(pl, &format!("Part turned {}° about the G-code origin", gcode::fmt(deg)));
    }

    /// The G-code origin card: program zero (modes and point) and the rapid plane.
    fn origin_card(&mut self, ui: &mut egui::Ui) {
        let stock = self.stock_box();
        let rapid_z = self.step_settings().safe_z;
        let o = &mut self.job.step.origin;
        ui.horizontal(|ui| {
            ui.label("XY").on_hover_text(
                "Program zero: every X / Y / Z in the step milling G-code is written relative to this point \
                 (directly, no G10 / G53 / work offsets). The 3D views and the simulator stay in model coordinates.",
            );
            egui::ComboBox::from_id_salt("origin_xy").selected_text(o.xy.name()).show_ui(ui, |ui| {
                for m in OriginXY::ALL {
                    ui.selectable_value(&mut o.xy, m, m.name());
                }
            });
            ui.label("Z");
            egui::ComboBox::from_id_salt("origin_z").selected_text(o.z.name()).show_ui(ui, |ui| {
                for m in OriginZ::ALL {
                    ui.selectable_value(&mut o.z, m, m.name());
                }
            });
        });
        ui.horizontal(|ui| {
            for (k, a) in ["X", "Y", "Z"].iter().enumerate() {
                let mut v = o.at[k];
                if ui.add(egui::DragValue::new(&mut v).speed(0.1).max_decimals(4).prefix(format!("{a} "))).on_hover_text("Typing a value makes this axis Custom").changed() {
                    let mut set = [None; 3];
                    set[k] = Some(v);
                    o.set(set[0], set[1], set[2]);
                }
            }
        });
        ui.weak("or right-click a face, edge, hole or the marker");
        if let Some((a, b)) = stock {
            o.resolve(a, b);
        }
        ui.horizontal(|ui| {
            ui.label("Rapid plane").on_hover_text("Height of the rapid plane above the highest point of the stock or the part, whichever is higher");
            ui.add(egui::DragValue::new(&mut self.job.step.rapid_above).speed(0.1).max_decimals(3).prefix("+").suffix(" mm"));
            ui.weak(format!("= Z{}", gcode::fmt(rapid_z)));
        });
    }

    fn ops_list(&mut self, ui: &mut egui::Ui) {
        ui.heading("Operations");
        ui.horizontal_wrapped(|ui| {
            let have_model = self.step_model.is_some();
            if ui
                .add_enabled(have_model, egui::Button::new("➕ Rough"))
                .on_hover_text("Rough the part layer by layer: clears the material inside the part (pockets, steps) and profiles all exterior contours")
                .on_disabled_hover_text("Import a STEP model first")
                .clicked()
            {
                self.add_rough_op();
            }
            if ui
                .add_enabled(have_model, egui::Button::new("➕ Finish"))
                .on_hover_text("Finish the part's walls after roughing: a lap round every wall at each fine Z step (default 0.1 mm), nothing else")
                .on_disabled_hover_text("Import a STEP model first")
                .clicked()
            {
                self.add_finish_op();
            }
            if ui
                .add_enabled(have_model, egui::Button::new("➕ Register"))
                .on_hover_text("Registration round the job, to flip the stock with good references: 4 x Ø4 holes 100 x 100 apart (e.g. dowel pins), or the stock cut to a rectangle round the part, with or without tabs (pick in its details). Always cut last, after every other operation")
                .on_disabled_hover_text("Import a STEP model first")
                .clicked()
            {
                self.add_register_op();
            }
            if ui
                .button("➕ Manual")
                .on_hover_text("A hand-written G-code program (no model needed): pick one of the job's programs in its details, or a new one, edited on the Manual tab")
                .clicked()
            {
                let first = manualview::programs(&self.job.step.ops).is_empty();
                let m = manualview::new_program(&self.job.settings, &self.job.step.ops);
                self.job.step.ops.push(StepOp { enabled: true, kind: OpKind::Manual(m) });
                // the first program: straight to the editor
                if first {
                    self.manual.op = Some(self.job.step.ops.len() - 1);
                    self.tab = Tab::Manual;
                }
            }
        });
        let s = self.step_settings();
        let part_box = self.step_model.as_ref().map(|m| (m.min, m.max));
        let ops = &mut self.job.step.ops;
        if ops.is_empty() {
            ui.weak("Right-click a flat surface (Face / Pocket / Engrave text) or an edge (Pocket / Profile / Add mill tab) in the 3D view.");
            return;
        }
        let tabs_top = ops
            .iter()
            .filter(|o| o.enabled)
            .filter_map(|o| if let OpKind::Tab(t) = &o.kind { Some(t.top()) } else { None })
            .fold(f64::NEG_INFINITY, f64::max);
        // (Register ops stay at the end: the others move among themselves)
        stepmill::register_last(ops);
        let n_normal = ops.iter().filter(|o| !matches!(o.kind, OpKind::Register(_))).count();
        let mut finish_warn = stepmill::op_warnings(ops, &s);
        if let Some((lo, hi)) = part_box {
            for (k, o) in ops.iter().enumerate() {
                if let OpKind::Register(r) = &o.kind {
                    if o.enabled && r.hits_part(lo, hi) {
                        finish_warn.push((k, "the registration cut reaches into the part's footprint: make it bigger or move the centre".into()));
                    }
                }
            }
        }
        let progs = manualview::programs(ops);
        let mut action = None;
        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
            for (i, op) in ops.iter_mut().enumerate() {
                ui.push_id(i, |ui| {
                    egui::Frame::group(ui.style()).show(ui, |ui| {
                        ui.set_width(ui.available_width());
                        ui.horizontal(|ui| {
                            ui.checkbox(&mut op.enabled, "").on_hover_text("Include in the program");
                            if ui.selectable_label(false, egui::RichText::new(format!("{}. {}", i + 1, op.label())).strong()).on_hover_text("Highlight in the 3D view").clicked() {
                                action = Some(OpAction::Select(i));
                            }
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                if ui.small_button("🗑").on_hover_text("Remove").clicked() {
                                    action = Some(OpAction::Remove(i));
                                }
                                if matches!(op.kind, OpKind::Register(_)) {
                                    ui.weak("always last").on_hover_text("Register ops sit outside the normal order: they are always cut after every other operation");
                                } else {
                                    if ui.add_enabled(i + 1 < n_normal, egui::Button::new("⬇").small()).clicked() {
                                        action = Some(OpAction::MoveDown(i));
                                    }
                                    if ui.add_enabled(i > 0, egui::Button::new("⬆").small()).clicked() {
                                        action = Some(OpAction::MoveUp(i));
                                    }
                                }
                            });
                        });
                        if let OpKind::Manual(m) = &op.kind {
                            ui.horizontal(|ui| {
                                ui.label("Program");
                                egui::ComboBox::from_id_salt(("manual_program", i)).selected_text(&m.name).show_ui(ui, |ui| {
                                    for (name, at) in &progs {
                                        let label = format!("{name}  ·  op{} {}", if at.len() == 1 { "" } else { "s" }, at.iter().map(|k| (k + 1).to_string()).collect::<Vec<_>>().join(", "));
                                        if ui.selectable_label(*name == m.name, label).clicked() && *name != m.name {
                                            action = Some(OpAction::UseProgram(i, name.clone()));
                                        }
                                    }
                                    ui.separator();
                                    if ui.selectable_label(false, "➕ New program…").on_hover_text("Start a new program for this op and open it on the Manual tab").clicked() {
                                        action = Some(OpAction::NewProgram(i));
                                    }
                                })
                                .response
                                .on_hover_text("The program this op runs. Ops with the same program run the same code: editing it changes them all. A program no op runs any more is dropped.");
                            });
                        }
                        op_params(ui, i, &mut op.kind, &s.cutters, &s.engravers, &s.ball_mills);
                        if matches!(op.kind, OpKind::Manual(_)) && ui.button("✏ Edit on the Manual tab").clicked() {
                            action = Some(OpAction::EditManual(i));
                        }
                        if op.enabled {
                            for e in stepmill::validate(op, &s, tabs_top) {
                                ui.colored_label(ui.visuals().error_fg_color, format!("✖ {e}"));
                            }
                            for (_, w) in finish_warn.iter().filter(|(k, _)| *k == i) {
                                ui.colored_label(ui.visuals().warn_fg_color, format!("⚠ {w}"));
                            }
                        }
                    });
                });
                ui.add_space(4.0);
            }
        });
        match action {
            Some(OpAction::Select(i)) => {
                self.sel = Selection { edges: ops[i].edges().to_vec(), faces: ops[i].faces() };
            }
            Some(OpAction::Remove(i)) => {
                ops.remove(i);
            }
            Some(OpAction::MoveUp(i)) => ops.swap(i, i - 1),
            Some(OpAction::MoveDown(i)) => ops.swap(i, i + 1),
            Some(OpAction::EditManual(i)) => {
                self.manual.op = Some(i);
                self.tab = Tab::Manual;
            }
            Some(OpAction::UseProgram(i, name)) => manualview::use_program(ops, i, &name),
            Some(OpAction::NewProgram(i)) => {
                let m = manualview::new_program(&self.job.settings, ops);
                ops[i].kind = OpKind::Manual(m);
                self.manual.op = Some(i);
                self.tab = Tab::Manual;
            }
            None => {}
        }
    }

    /// The saved app defaults (Tools & Settings, Save as app defaults) for
    /// a new job, and the origin modes they give.
    fn apply_app_defaults(&mut self) {
        let mut s = self.job.settings.clone();
        if let Some(p) = app_defaults_path() {
            match std::fs::read_to_string(&p).map(|j| serde_json::from_str::<Settings>(&j)) {
                Ok(Ok(saved)) => s = saved,
                Ok(Err(e)) => self.set_status(format!("Could not read the app defaults {}: {e}", p.display()), true),
                Err(_) => {} // none saved
            }
        }
        self.apply_app_defaults_from(s);
    }

    fn apply_app_defaults_from(&mut self, s: Settings) {
        self.job.settings = s;
        self.job.normalize();
        self.job.step.origin.xy = self.job.settings.origin_xy;
        self.job.step.origin.z = self.job.settings.origin_z;
    }

    fn save_app_defaults(&mut self) {
        let Some(p) = app_defaults_path() else {
            self.set_status("Could not find a folder for the app defaults (no HOME / APPDATA)", true);
            return;
        };
        let res = serde_json::to_string_pretty(&self.job.settings)
            .map_err(|e| e.to_string())
            .and_then(|j| p.parent().map_or(Ok(()), std::fs::create_dir_all).map_err(|e| e.to_string()).and_then(|_| std::fs::write(&p, j).map_err(|e| e.to_string())));
        match res {
            Ok(()) => self.set_status(format!("Saved the app defaults to {} - the app starts with them", p.display()), false),
            Err(e) => self.set_status(format!("Could not save the app defaults: {e}"), true),
        }
    }

    fn save_settings(&mut self) {
        let Some(path) = rfd::FileDialog::new().set_title("Save settings").add_filter("JSON", &["json"]).set_file_name("stepcam-settings.json").save_file() else {
            return;
        };
        let res = serde_json::to_string_pretty(&self.job.settings).map_err(|e| e.to_string()).and_then(|j| std::fs::write(&path, j).map_err(|e| e.to_string()));
        match res {
            Ok(()) => self.set_status(format!("Saved settings to {}", path.display()), false),
            Err(e) => self.set_status(format!("Could not save settings: {e}"), true),
        }
    }

    fn load_settings(&mut self) {
        let Some(path) = rfd::FileDialog::new().set_title("Load settings").add_filter("JSON", &["json"]).add_filter("All files", &["*"]).pick_file() else {
            return;
        };
        let res = std::fs::read_to_string(&path).map_err(|e| e.to_string()).and_then(|j| serde_json::from_str::<Settings>(&j).map_err(|e| e.to_string()));
        match res {
            Ok(s) => {
                self.job.settings = s;
                self.job.normalize();
                self.set_status(format!("Loaded settings from {}", path.display()), false);
            }
            Err(e) => self.set_status(format!("Could not load settings: {e}"), true),
        }
    }

    fn settings_tab(&mut self, ui: &mut egui::Ui) {
        let mut action: Option<u8> = None;
        let s = &mut self.job.settings;
        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
            ui.heading("Machining settings");
            egui::Grid::new("settings").num_columns(2).spacing([16.0, 6.0]).show(ui, |ui| {
                fn row(ui: &mut egui::Ui, label: &str, v: &mut f64, speed: f64, suffix: &str) {
                    ui.label(label);
                    ui.add(egui::DragValue::new(v).speed(speed).max_decimals(3).suffix(suffix));
                    ui.end_row();
                }
                // thread milling items (bore + thread)
                row(ui, "Thread milling: spindle speed", &mut s.spindle_rpm, 10.0, " rpm");
                row(ui, "Thread milling: boring feed (cutter centre)", &mut s.bore_feed, 1.0, " mm/min");
                row(ui, "Thread milling: threading feed (cutting edge)", &mut s.thread_feed, 1.0, " mm/min");
                row(ui, "Thread milling: default descent angle", &mut s.ramp_angle, 0.1, "°");
                row(ui, "Clearance above hole start Z (between holes)", &mut s.clearance, 0.1, " mm");
                row(ui, "Plunge feed", &mut s.plunge_feed, 1.0, " mm/min");
                row(ui, "Boring ring stepover (% of cutter Ø)", &mut s.bore_stepover_pct, 0.5, " %");
                row(ui, "Max acceleration (run-time estimate)", &mut s.max_accel, 1.0, " mm/s²");
                row(ui, "Rapid rate G0 (run-time estimate)", &mut s.rapid_rate, 10.0, " mm/min");
                ui.label("Coolant (M8)");
                ui.checkbox(&mut s.coolant, "");
                ui.end_row();
                ui.label("Tool length comp (G43 Hn)");
                ui.checkbox(&mut s.tool_length_comp, "");
                ui.end_row();
                // step milling defaults for new ops
                ui.label("Face pattern (new Face ops, roughing's stock facing)");
                egui::ComboBox::from_id_salt("default_face_pattern").selected_text(s.face_pattern.name()).show_ui(ui, |ui| {
                    for k in stepmill::FacingPattern::ALL {
                        ui.selectable_value(&mut s.face_pattern, k, k.name()).on_hover_text(k.hover());
                    }
                });
                ui.end_row();
                ui.label("Rough strategy (new Rough ops)");
                egui::ComboBox::from_id_salt("default_rough_strategy").selected_text(strategy_name(s.rough_strategy)).show_ui(ui, |ui| {
                    for k in [Strategy::Standard, Strategy::Adaptive, Strategy::Mixed] {
                        ui.selectable_value(&mut s.rough_strategy, k, strategy_name(k));
                    }
                });
                ui.end_row();
                ui.label("G-code origin (new jobs)");
                ui.horizontal(|ui| {
                    ui.label("XY");
                    egui::ComboBox::from_id_salt("default_origin_xy").selected_text(s.origin_xy.name()).show_ui(ui, |ui| {
                        for m in OriginXY::ALL.into_iter().filter(|m| *m != OriginXY::Custom) {
                            ui.selectable_value(&mut s.origin_xy, m, m.name());
                        }
                    });
                    ui.label("Z");
                    egui::ComboBox::from_id_salt("default_origin_z").selected_text(s.origin_z.name()).show_ui(ui, |ui| {
                        for m in OriginZ::ALL.into_iter().filter(|m| *m != OriginZ::Custom) {
                            ui.selectable_value(&mut s.origin_z, m, m.name());
                        }
                    });
                });
                ui.end_row();
                row(ui, "Mill tab height (new tabs)", &mut s.tab_height, 0.1, " mm");
                row(ui, "Mill tab width (new tabs)", &mut s.tab_width, 0.1, " mm");
                overcut_num(ui, "Overcut Z (new rough / profile)", &mut s.overcut, "Z offset below Bottom Z given to new Rough and Profile ops: -0.5 cuts 0.5 mm below");
            });
            for is in gcode::validate_settings(s) {
                ui.colored_label(ui.visuals().error_fg_color, format!("✖ {}", is.msg));
            }

            ui.add_space(12.0);
            ui.heading("Milling cutters (end mills)");
            ui.weak("Used for hole milling and step milling. Groups and operations follow edits by tool number.");
            let mut remove = None;
            egui::Grid::new("cutters").striped(true).num_columns(5).spacing([16.0, 4.0]).show(ui, |ui| {
                for h in ["Tool", "Ø", "Flute length", "", ""] {
                    ui.strong(h);
                }
                ui.end_row();
                for (k, c) in s.cutters.iter_mut().enumerate() {
                    ui.horizontal(|ui| {
                        ui.label("T");
                        ui.add(egui::DragValue::new(&mut c.tool).range(1..=999).speed(0.1));
                    });
                    ui.add(egui::DragValue::new(&mut c.dia).range(0.01..=100.0).speed(0.01).max_decimals(3).suffix(" mm"));
                    ui.add(egui::DragValue::new(&mut c.flute).range(0.01..=500.0).speed(0.1).max_decimals(3).suffix(" mm"));
                    ui.weak(c.name());
                    if ui.small_button("🗑").on_hover_text("Remove from the tool table").clicked() {
                        remove = Some(k);
                    }
                    ui.end_row();
                }
            });
            if let Some(k) = remove {
                s.cutters.remove(k);
            }
            if ui.button("➕ Add cutter").clicked() {
                let used = s.used_tool_numbers();
                let tool = (1..).find(|n| !used.contains(n)).unwrap();
                let last = s.cutters.last().copied().unwrap_or(Cutter::C3x17);
                let id = s.new_cutter_id();
                s.cutters.push(Cutter { id, tool, ..last });
            }

            ui.add_space(12.0);
            ui.heading("Ball nose end mills");
            ui.weak("Round-ended cutters for 3D surfaces and fillets. Programs that call them (e.g. in the Manual tab) are simulated with the ball shape.");
            let mut remove = None;
            egui::Grid::new("ball_mills").striped(true).num_columns(5).spacing([16.0, 4.0]).show(ui, |ui| {
                for h in ["Tool", "Ø", "Flute length", "", ""] {
                    ui.strong(h);
                }
                ui.end_row();
                for (k, b) in s.ball_mills.iter_mut().enumerate() {
                    ui.horizontal(|ui| {
                        ui.label("T");
                        ui.add(egui::DragValue::new(&mut b.tool).range(1..=999).speed(0.1));
                    });
                    ui.add(egui::DragValue::new(&mut b.dia).range(0.01..=100.0).speed(0.01).max_decimals(3).suffix(" mm"))
                        .on_hover_text("Cutting diameter; the ball radius is half of it");
                    ui.add(egui::DragValue::new(&mut b.flute).range(0.01..=500.0).speed(0.1).max_decimals(3).suffix(" mm"));
                    ui.weak(b.name());
                    if ui.small_button("🗑").on_hover_text("Remove from the tool table").clicked() {
                        remove = Some(k);
                    }
                    ui.end_row();
                }
            });
            if let Some(k) = remove {
                s.ball_mills.remove(k);
            }
            if ui.button("➕ Add ball nose").clicked() {
                let used = s.used_tool_numbers();
                let tool = (31..).chain(1..).find(|n| !used.contains(n)).unwrap();
                let last = s.ball_mills.last().copied().unwrap_or_default();
                let id = s.new_ball_mill_id();
                s.ball_mills.push(model::BallMill { id, tool, ..last });
            }

            ui.add_space(12.0);
            ui.heading("Engraving bits (tapered)");
            ui.weak("V-shaped bits with a flat tip, used by Engrave text. The groove is tip Ø + 2 x depth x tan(angle / 2) wide.");
            let mut remove = None;
            egui::Grid::new("engravers").striped(true).num_columns(6).spacing([16.0, 4.0]).show(ui, |ui| {
                for h in ["Tool", "Included angle", "Tip flat Ø", "Max depth", "", ""] {
                    ui.strong(h);
                }
                ui.end_row();
                for (k, b) in s.engravers.iter_mut().enumerate() {
                    ui.horizontal(|ui| {
                        ui.label("T");
                        ui.add(egui::DragValue::new(&mut b.tool).range(1..=999).speed(0.1));
                    });
                    ui.add(egui::DragValue::new(&mut b.angle).range(1.0..=179.0).speed(0.5).max_decimals(2).suffix("°"))
                        .on_hover_text("Full angle of the cone, edge to edge");
                    ui.add(egui::DragValue::new(&mut b.tip).range(0.0..=20.0).speed(0.005).max_decimals(3).suffix(" mm"))
                        .on_hover_text("Diameter of the flat on the bottom of the bit");
                    ui.add(egui::DragValue::new(&mut b.max_depth).range(0.01..=50.0).speed(0.05).max_decimals(3).suffix(" mm"))
                        .on_hover_text("Deepest cut the taper allows");
                    ui.weak(b.name());
                    if ui.small_button("🗑").on_hover_text("Remove from the tool table").clicked() {
                        remove = Some(k);
                    }
                    ui.end_row();
                }
            });
            if let Some(k) = remove {
                s.engravers.remove(k);
            }
            if ui.button("➕ Add engraving bit").clicked() {
                let used = s.used_tool_numbers();
                let tool = (21..).chain(1..).find(|n| !used.contains(n)).unwrap();
                let last = s.engravers.last().copied().unwrap_or_default();
                let id = s.new_engraver_id();
                s.engravers.push(model::Engraver { id, tool, ..last });
            }

            ui.add_space(12.0);
            ui.heading("Thread mills (single profile)");
            egui::Grid::new("thread_mills").striped(true).num_columns(5).spacing([16.0, 4.0]).show(ui, |ui| {
                for h in ["Tool", "Thread", "Hole Ø", "Cutter Ø", "Reach"] {
                    ui.strong(h);
                }
                ui.end_row();
                for t in ThreadSize::ALL {
                    let tm = &mut s.thread_mills[t.index()];
                    ui.horizontal(|ui| {
                        ui.label("T");
                        ui.add(egui::DragValue::new(&mut tm.tool).range(1..=999).speed(0.1));
                    });
                    ui.label(format!("{} x {}", t.name(), gcode::fmt(t.pitch())));
                    ui.label(format!("{} mm", gcode::fmt(t.hole_dia())));
                    let r = ui.add(egui::DragValue::new(&mut tm.dia).range(0.1..=t.hole_dia()).speed(0.01).max_decimals(3).suffix(" mm"));
                    if tm.dia >= t.hole_dia() {
                        r.on_hover_text("must be smaller than the hole");
                    }
                    ui.add(egui::DragValue::new(&mut tm.reach).range(0.0..=100.0).speed(0.1).max_decimals(3).suffix(" mm"));
                    ui.end_row();
                }
            });
            for e in s.tool_issues() {
                ui.colored_label(ui.visuals().error_fg_color, format!("✖ {e}"));
            }

            ui.add_space(12.0);
            ui.separator();
            ui.horizontal(|ui| {
                if ui.button("💾 Save settings…").on_hover_text("Save the machining settings and tool tables as JSON").clicked() {
                    action = Some(0);
                }
                if ui.button("📂 Load settings…").on_hover_text("Load machining settings and tool tables from JSON").clicked() {
                    action = Some(1);
                }
                if ui.button("⭐ Save as app defaults").on_hover_text(format!("The app starts with these settings (and the tool tables){}", app_defaults_path().map(|p| format!(" - saved to {}", p.display())).unwrap_or_default())).clicked() {
                    action = Some(2);
                }
                if ui.button("Reset all settings to defaults").clicked() {
                    *s = model::Settings::default();
                }
            });
        });
        match action {
            Some(0) => self.save_settings(),
            Some(1) => self.load_settings(),
            Some(_) => self.save_app_defaults(),
            None => {}
        }
    }
}

impl eframe::App for StepCamApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.job.sync_cutters();
        self.regenerate_step_if_changed();
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.sel = Selection::default();
            self.step_view.highlight_line = None;
        }
        egui::TopBottomPanel::top("top").show(ctx, |ui| {
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ui.heading("stepCAM");
                ui.separator();
                ui.selectable_value(&mut self.tab, Tab::StepMilling, "Step Milling");
                ui.selectable_value(&mut self.tab, Tab::Manual, "Manual");
                ui.selectable_value(&mut self.tab, Tab::Nest, "Nest");
                ui.selectable_value(&mut self.tab, Tab::Simulator, "Simulator");
                ui.selectable_value(&mut self.tab, Tab::Settings, "Tools & Settings");
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.button("❓ Help").on_hover_text("User guide for this tab (F1)").clicked() {
                        self.help.open_at(match self.tab {
                            Tab::StepMilling => "Step Milling tab",
                            Tab::Manual => "Manual tab",
                            Tab::Nest => "Nest tab",
                            Tab::Simulator => "Simulator tab",
                            Tab::Settings => "Tools & Settings tab",
                        });
                    }
                });
            });
            ui.add_space(4.0);
        });
        egui::TopBottomPanel::bottom("status").show(ctx, |ui| {
            ui.add_space(2.0);
            self.status_bar(ui);
            ui.add_space(2.0);
        });

        // (the Manual tab is its own code)
        egui::SidePanel::right("gcode")
            .resizable(true)
            .default_width(380.0)
            .show_animated(ctx, self.tab != Tab::Manual, |ui| {
                if self.tab == Tab::Simulator {
                    self.sim.code_panel(ui);
                    return;
                }
                if self.tab == Tab::Nest {
                    let code = &self.nest_gcode;
                    ui.horizontal(|ui| {
                        ui.heading("Nested G-code");
                        if ui.add_enabled(!code.is_empty(), egui::Button::new("📋 Copy")).clicked() {
                            ui.output_mut(|o| o.copied_text = code.clone());
                        }
                    });
                    egui::ScrollArea::both().auto_shrink([false, false]).show(ui, |ui| {
                        ui.add(egui::TextEdit::multiline(&mut code.as_str()).id_source("nest_gcode_text").code_editor().desired_width(f32::INFINITY));
                    });
                    return;
                }
                let (code, view) = (&self.step_gcode, &mut self.step_view);
                ui.horizontal(|ui| {
                    ui.heading("G-code");
                    if ui.add_enabled(!code.is_empty(), egui::Button::new("📋 Copy")).clicked() {
                        ui.output_mut(|o| o.copied_text = code.clone());
                    }
                    match view.highlight_line {
                        Some(l) => ui.weak(format!("line {} highlighted", l + 1)),
                        None => ui.weak("click a line to highlight its move"),
                    };
                });
                egui::ScrollArea::both().auto_shrink([false, false]).show(ui, |ui| {
                    let out = egui::TextEdit::multiline(&mut code.as_str())
                        .id_source("step_gcode_text")
                        .code_editor()
                        .desired_width(f32::INFINITY)
                        .show(ui);
                    // follow the text cursor (mouse click or arrow keys)
                    if out.response.has_focus() {
                        if let Some(c) = out.cursor_range {
                            view.highlight_line = Some(c.primary.pcursor.paragraph);
                        }
                    }
                });
            });

        egui::CentralPanel::default().show(ctx, |ui| match self.tab {
            Tab::StepMilling => self.step_milling_tab(ui),
            Tab::Manual => {
                // program coordinates: the model and stock less the origin
                let o = self.job.step.origin.at;
                let less = |p: [f64; 3]| [p[0] - o[0], p[1] - o[1], p[2] - o[2]];
                let stock = self.stock_box().map(|(a, b)| (less(a), less(b)));
                let inp = manualview::Inputs {
                    settings: &self.job.settings,
                    stock,
                    model: self.step_model.as_ref().map(|m| (m, o)),
                    gcode: if self.step_errors.is_empty() { &self.step_gcode } else { "" },
                    gen: self.step_gen,
                    default_start: stepmill::manual_default_start(&self.job.step, &self.job.settings, o),
                };
                if let Some((msg, err)) = self.manual.ui(ui, &mut self.job.step.ops, &inp) {
                    self.status = msg;
                    self.status_is_error = err;
                }
            }
            Tab::Nest => self.nest_tab(ui),
            Tab::Simulator => {
                // the nest's program when simulating it (or to offer it)
                if self.sim.source == simview::Source::Nest || self.nest_generated_from.is_some() {
                    self.regenerate_nest_if_changed();
                }
                let step_stock = self.stock_box();
                let nest_stock = step_stock.map(|s| self.job.nest.sheet(s));
                let nest_origin = step_stock.map_or([0.0; 3], |s| self.job.nest.origin_at(&self.job.step.origin, s));
                let nest_places = step_stock.map(|s| self.job.nest.placements(s)).unwrap_or_default();
                // registration holes outside the stock: simulate a sheet
                // big enough to take them
                let (step_stock, step_fill) = sim_sheet(step_stock, stepmill::register_extent(&self.job.step, &[stepmill::Placed::default()], SHEET_MARGIN));
                let step_name = self.output_stem();
                let nest_name = nest_file_name(&step_name, &self.job.nest);
                let (nest_stock, nest_fill) = sim_sheet(nest_stock, stepmill::register_extent(&self.job.step, &nest_places, SHEET_MARGIN));
                let inp = simview::Inputs {
                    step_code: if self.step_errors.is_empty() { &self.step_gcode } else { "" },
                    settings: &self.job.settings,
                    model: self.step_model.as_ref(),
                    step_stock,
                    step_origin: self.job.step.origin.at,
                    nest_code: if self.nest_errors.is_empty() { &self.nest_gcode } else { "" },
                    nest_stock,
                    nest_origin,
                    nest_copies: &nest_places,
                    stock_tris: self.job.step.stock_shape.as_ref().filter(|_| self.job.step.stock_model.is_set()).map(|s| &s.tris[..]),
                    step_fill: &step_fill,
                    nest_fill: &nest_fill,
                    step_name: &step_name,
                    nest_name: nest_name.trim_end_matches(".nc"),
                };
                self.sim.ui(ui, &inp);
            }
            Tab::Settings => self.settings_tab(ui),
        });
        self.help.show(ctx);
        // edits made this frame (a digit typed into a value box changes the
        // job straight away, with no further input to wake the next frame):
        // regenerate now and draw again so the toolpath follows at once
        if self.regenerate_step_if_changed() {
            ctx.request_repaint();
        }
    }
}

enum MenuAction {
    SetZ(usize, f64),
    LayFlat(usize),
    ResetPlacement,
    /// Program zero at these coordinates (None = keep that axis).
    SetOrigin(Option<f64>, Option<f64>, Option<f64>),
    /// Program zero presets.
    OriginModes(Option<OriginXY>, Option<OriginZ>),
}

/// Jobs saved with the old Thread Milling tab: its groups become thread
/// milling items in the step milling operations list (with their typed
/// locations). Returns how many were moved.
fn migrate_thread_groups(job: &mut Job) -> usize {
    let n = job.groups.len();
    for g in job.groups.drain(..) {
        job.step.ops.push(StepOp { enabled: true, kind: OpKind::Thread(stepmill::ThreadOp { faces: vec![], group: g }) });
    }
    n
}

/// XY outline and top Z of an edge chain; None if the chain is not level.
fn chain_outline(model: &step::Model, edges: &[usize]) -> Option<(Vec<[f64; 2]>, f64)> {
    let pl = model.chain_polyline(edges);
    if pl.len() < 2 {
        return None;
    }
    let (lo, hi) = pl.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| (lo.min(p[2]), hi.max(p[2])));
    if hi - lo > 1e-3 {
        return None;
    }
    Some((pl.iter().map(|p| [p[0], p[1]]).collect(), hi))
}

/// Default (bottom Z, start Z) for an op on an edge chain at height `z`:
/// a rim edge cuts down to the bottom of its walls, a floor edge cuts from
/// the top of its walls, a free wire gets 1 mm deep.
fn edge_depths(model: &step::Model, edges: &[usize], z: f64) -> (f64, f64) {
    let walls: Vec<&step::Face> = edges
        .iter()
        .filter_map(|&e| model.edges.get(e))
        .flat_map(|e| e.faces.iter())
        .filter_map(|&f| model.faces.get(f))
        .filter(|f| !f.is_horizontal())
        .collect();
    let (lo, hi) = walls
        .iter()
        .flat_map(|f| f.loops.iter().flat_map(|l| l.pts.iter()))
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| (lo.min(p[2]), hi.max(p[2])));
    if walls.is_empty() || !lo.is_finite() {
        (z - 1.0, z)
    } else if lo < z - 1e-6 {
        (lo, z)
    } else if hi > z + 1e-6 {
        (z, hi)
    } else {
        (z - 1.0, z)
    }
}

/// Pocket geometry for a flat surface facing up (flat floor) or tilted
/// upwards (sloped floor); None for vertical or down-facing surfaces.
fn face_pocket(f: &step::Face, face_id: usize, start_z: f64) -> Option<PocketOp> {
    if !f.planar || f.normal[2] <= 1e-6 || f.tris.is_empty() {
        return None;
    }
    let xy = |l: &step::Loop| l.pts.iter().map(|p| [p[0], p[1]]).collect::<Vec<_>>();
    let low = |l: &step::Loop| l.pts.iter().map(|p| p[2]).fold(f64::INFINITY, f64::min);
    let outer = f.outer_loop()?;
    let inner: Vec<&step::Loop> = f.loops.iter().filter(|l| !l.outer).collect();
    let flat = f.is_up_horizontal();
    Some(PocketOp {
        face_id,
        z: if flat { f.z() } else { low(outer) },
        outer: xy(outer),
        islands: inner.iter().map(|l| xy(l)).collect(),
        islands_z: if flat { vec![] } else { inner.iter().map(|l| low(l)).collect() },
        floor: if flat { vec![] } else { f.tris.clone() },
        start_z,
        ..Default::default()
    })
}

/// A vertical hole found on the model (several faces can make one hole,
/// e.g. two half cylinders).
#[derive(Clone, Debug, PartialEq)]
struct Hole {
    x: f64,
    y: f64,
    dia: f64,
    top: f64,
    bottom: f64,
    /// Has a floor (blind) rather than going right through.
    blind: bool,
    faces: Vec<usize>,
    /// 10 degree sectors round the axis covered by the faces (36 = full hole).
    sectors: u64,
}

impl Hole {
    /// Goes all the way round (not a slot end or a partial bore).
    fn full(&self) -> bool {
        self.sectors.count_ones() >= 35
    }
}

/// Cylindrical faces sharing the axis and radius of face `fi` (the pieces of
/// one hole or boss), `fi` first.
fn coaxial_faces(model: &step::Model, fi: usize) -> Vec<usize> {
    let Some(c) = model.faces.get(fi).and_then(|f| f.cyl) else { return vec![fi] };
    let mut out = vec![fi];
    for (k, f) in model.faces.iter().enumerate() {
        let Some(d) = f.cyl else { continue };
        if k == fi || (d.r - c.r).abs() > 1e-4 || d.hole != c.hole {
            continue;
        }
        // same axis line: parallel, and d's origin on c's axis
        let par = (c.axis[0] * d.axis[0] + c.axis[1] * d.axis[1] + c.axis[2] * d.axis[2]).abs() > 0.9999;
        let v = [d.origin[0] - c.origin[0], d.origin[1] - c.origin[1], d.origin[2] - c.origin[2]];
        let t = v[0] * c.axis[0] + v[1] * c.axis[1] + v[2] * c.axis[2];
        let off = [v[0] - t * c.axis[0], v[1] - t * c.axis[1], v[2] - t * c.axis[2]];
        if par && (off[0] * off[0] + off[1] * off[1] + off[2] * off[2]).sqrt() < 1e-3 {
            out.push(k);
        }
    }
    out
}

/// The vertical holes among `faces`, coaxial pieces merged.
fn holes_of(model: &step::Model, faces: &[usize]) -> Vec<Hole> {
    let mut holes: Vec<Hole> = vec![];
    for &fi in faces {
        let Some(f) = model.faces.get(fi) else { continue };
        let Some(c) = f.cyl.filter(|c| c.hole && c.vertical()) else { continue };
        let (lo, hi) = f.loops.iter().flat_map(|l| l.pts.iter()).fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| (lo.min(p[2]), hi.max(p[2])));
        if !lo.is_finite() || hi - lo < 1e-6 {
            continue;
        }
        // the face at the bottom rim: a floor (or drill point) means blind,
        // a downward face means it comes out of the bottom
        let below = f
            .loops
            .iter()
            .flat_map(|l| l.edges.iter())
            .filter_map(|&e| model.edges.get(e))
            .filter(|e| e.pts.iter().all(|p| (p[2] - lo).abs() < 1e-4))
            .flat_map(|e| e.faces.iter().copied())
            .filter(|&g| g != fi)
            .filter_map(|g| model.faces.get(g))
            .filter(|g| g.cyl.map_or(true, |d| (d.r - c.r).abs() > 1e-4))
            .collect::<Vec<_>>();
        let blind = below.is_empty() || below.iter().any(|g| !g.planar || g.normal[2] > 0.5);
        let (x, y) = (c.origin[0], c.origin[1]);
        let mut sectors = 0u64;
        for p in f.loops.iter().flat_map(|l| l.pts.iter()).chain(f.tris.iter().flatten()) {
            let a = (p[1] - y).atan2(p[0] - x).to_degrees().rem_euclid(360.0);
            sectors |= 1 << ((a / 10.0) as u64).min(35);
        }
        match holes.iter_mut().find(|h| (h.x - x).hypot(h.y - y) < 1e-3 && (h.dia - 2.0 * c.r).abs() < 1e-4) {
            Some(h) => {
                if lo < h.bottom - 1e-6 {
                    h.blind = blind;
                }
                h.top = h.top.max(hi);
                h.bottom = h.bottom.min(lo);
                h.faces.push(fi);
                h.sectors |= sectors;
            }
            None => holes.push(Hole { x, y, dia: 2.0 * c.r, top: hi, bottom: lo, blind, faces: vec![fi], sectors }),
        }
    }
    holes
}

/// How close a modelled hole must be to a size's tap-drill or major diameter.
const THREAD_DIA_TOL: f64 = 0.3;

/// Every threadable hole in the model like the one face `fi` belongs to (same
/// Ø, depth and blind / through), less the holes that already have a thread
/// milling item; also returns how many alike holes were already threaded.
fn alike_holes(model: &step::Model, fi: usize, ops: &[StepOp]) -> (Vec<Hole>, usize) {
    let Some(h0) = holes_of(model, &coaxial_faces(model, fi)).into_iter().next() else { return (vec![], 0) };
    if hole_problem(&h0).is_some() {
        return (vec![], 0);
    }
    let threaded: Vec<usize> = ops.iter().filter_map(|o| if let OpKind::Thread(t) = &o.kind { Some(t.faces.iter().copied()) } else { None }).flatten().collect();
    let all: Vec<usize> = (0..model.faces.len()).filter(|&k| model.faces[k].cyl.is_some()).collect();
    let alike: Vec<Hole> = holes_of(model, &all)
        .into_iter()
        .filter(|h| hole_problem(h).is_none())
        .filter(|h| (h.dia - h0.dia).abs() < 1e-3 && ((h.top - h.bottom) - (h0.top - h0.bottom)).abs() < 1e-3 && h.blind == h0.blind)
        .collect();
    let n = alike.len();
    let fresh: Vec<Hole> = alike.into_iter().filter(|h| !h.faces.iter().any(|f| threaded.contains(f))).collect();
    let done = n - fresh.len();
    (fresh, done)
}

/// Thread size for a modelled hole: the closest tap-drill or major diameter,
/// a tap-drill match winning a tie (Ø5 = M6 tap drill, not M5 major).
/// None when no size is within THREAD_DIA_TOL.
fn thread_for(dia: f64) -> Option<ThreadSize> {
    let d = |t: ThreadSize| (dia - t.hole_dia()).abs().min((dia - t.major_dia()).abs() + 0.01);
    ThreadSize::ALL.iter().copied().min_by(|a, b| d(*a).total_cmp(&d(*b))).filter(|&t| d(t) <= THREAD_DIA_TOL + 0.01)
}

/// Why a hole can't be threaded (None: it can).
fn hole_problem(h: &Hole) -> Option<String> {
    if !h.full() {
        Some(format!("Ø{} is not a full hole (slot end or partial bore)", gcode::fmt(h.dia)))
    } else if thread_for(h.dia).is_none() {
        Some(format!("Ø{} doesn't match a thread size (M2 to M6, tap drill or major Ø)", gcode::fmt(h.dia)))
    } else {
        None
    }
}

/// Thread length for a hole: blind holes leave the last pitch unthreaded
/// (hole depth = thread + 1 pitch = the modelled depth), through holes are
/// threaded all the way.
fn thread_length(h: &Hole, t: ThreadSize) -> f64 {
    let depth = h.top - h.bottom;
    let l = if h.blind { depth - t.pitch() } else { depth };
    ((if l > 0.0 { l } else { depth * 0.5 }).min(100.0) * 1000.0).round() / 1000.0
}

/// One thread milling item per (size, top, length); locations from the holes.
fn thread_ops(holes: &[Hole], s: &Settings) -> Vec<stepmill::ThreadOp> {
    let mut out: Vec<stepmill::ThreadOp> = vec![];
    for h in holes {
        let Some(thread) = thread_for(h.dia).filter(|_| h.full()) else { continue };
        let (start_z, length) = (h.top, thread_length(h, thread));
        let loc = format!("{}, {}\n", gcode::fmt(h.x), gcode::fmt(h.y));
        match out.iter_mut().find(|o| o.group.thread == thread && (o.group.start_z - start_z).abs() < 1e-6 && (o.group.length - length).abs() < 1e-6) {
            Some(o) => {
                o.group.locations.push_str(&loc);
                o.faces.extend(&h.faces);
            }
            None => out.push(stepmill::ThreadOp {
                faces: h.faces.clone(),
                group: ThreadGroup {
                    thread,
                    start_z,
                    length,
                    ramp_angle: s.ramp_angle,
                    cutter: Cutter::default_for(&s.cutters, thread),
                    locations: loc,
                },
            }),
        }
    }
    out
}

/// A new engraving on face `fi`: anchored at the clicked point (as an offset
/// from the surface centre), turned to `angle` degrees.
fn new_engrave(fi: usize, f: &step::Face, click: Option<[f64; 3]>, angle: f64) -> EngraveOp {
    let origin = face_center(f);
    let round = |v: f64| (v * 1000.0).round() / 1000.0;
    let (x, y) = click.map_or((0.0, 0.0), |p| (round(p[0] - origin[0]), round(p[1] - origin[1])));
    EngraveOp { face_id: fi, z: f.z(), origin, x, y, angle, ..Default::default() }
}

/// Centre of a face's outer boundary (bounding box centre, XY).
fn face_center(f: &step::Face) -> [f64; 2] {
    let pts = f.outer_loop().map(|l| l.pts.as_slice()).unwrap_or(&[]);
    if pts.is_empty() {
        return [f.origin[0], f.origin[1]];
    }
    let (lo, hi) = pts.iter().fold(([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]), |(lo, hi), p| {
        ([lo[0].min(p[0]), lo[1].min(p[1])], [hi[0].max(p[0]), hi[1].max(p[1])])
    });
    [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0]
}

/// Re-derive operation geometry after the model moved from `old` to `new`.
/// Returns warnings for operations that no longer make sense (they are disabled).
fn refresh_ops(ops: &mut [StepOp], model: &step::Model, old: &step::Placement, new: &step::Placement) -> Vec<String> {
    let mut warnings = Vec::new();
    let mut outline: Option<Vec<Vec<[f64; 2]>>> = None; // part outline, worked out once if needed
    let region = [model.min[0], model.min[1], model.max[0], model.max[1]];
    for (i, op) in ops.iter_mut().enumerate() {
        let face_any = op.face_id().and_then(|fi| model.faces.get(fi));
        let face = face_any.filter(|f| f.is_up_horizontal());
        let mut ok = true;
        match &mut op.kind {
            OpKind::Face(f) => match face {
                Some(fc) => {
                    f.start_z += fc.z() - f.z;
                    f.z = fc.z();
                    f.region = region;
                    f.outline = outline.get_or_insert_with(|| stepmill::part_outline(&stepmill::rough_faces(model))).clone();
                }
                None => ok = false,
            },
            OpKind::Pocket(p) if p.edges.is_empty() => match face_any.and_then(|fc| face_pocket(fc, p.face_id, 0.0)) {
                Some(n) => {
                    p.start_z += n.z - p.z;
                    (p.z, p.outer, p.islands, p.islands_z, p.floor) = (n.z, n.outer, n.islands, n.islands_z, n.floor);
                }
                None => ok = false,
            },
            OpKind::Pocket(p) => match chain_outline(model, &p.edges) {
                Some((outline, z)) => {
                    let dz = z - p.edge_z;
                    (p.z, p.start_z, p.edge_z) = (p.z + dz, p.start_z + dz, z);
                    p.outer = outline;
                }
                None => ok = false,
            },
            OpKind::Profile(p) => match chain_outline(model, &p.edges) {
                Some((outline, z)) => {
                    let dz = z - p.edge_z;
                    (p.z, p.start_z, p.edge_z) = (p.z + dz, p.start_z + dz, z);
                    p.path = outline;
                }
                None => ok = false,
            },
            OpKind::Rough(_) | OpKind::Finish(_) => {} // re-synced from the model every frame
            OpKind::Manual(_) => {} // in program coordinates
            // the pattern moves with the part
            OpKind::Register(r) => {
                let c = new.point(old.inv_point([r.centre[0], r.centre[1], 0.0]));
                r.centre = [c[0], c[1]];
            }
            // typed locations (no model holes): left as they are
            OpKind::Thread(t) if t.faces.is_empty() => {}
            OpKind::Thread(t) => {
                // locations follow the holes; start Z moves with them
                let holes = holes_of(model, &t.faces);
                if holes.len() == t.group.parse_locations().map(|l| l.len()).unwrap_or(usize::MAX) && !holes.is_empty() {
                    let top = holes.iter().map(|h| h.top).fold(f64::NEG_INFINITY, f64::max);
                    t.group.start_z = top;
                    t.group.locations = holes.iter().map(|h| format!("{}, {}\n", gcode::fmt(h.x), gcode::fmt(h.y))).collect();
                } else {
                    ok = false;
                }
            }
            OpKind::Engrave(g) => match face {
                Some(fc) => {
                    g.z = fc.z();
                    g.origin = face_center(fc);
                }
                None => ok = false,
            },
            // the areas follow their faces
            OpKind::Omit(m) => {
                for f in &mut m.fills {
                    match stepmill::omit_fill(model, f.face) {
                        Ok(n) => *f = n,
                        Err(_) => ok = false,
                    }
                }
            }
            OpKind::Tab(t) => {
                let (x, y) = (t.center[0], t.center[1]);
                let mv = |z: &mut stepmill::TabZ| {
                    if let stepmill::TabZ::Bottom(v) | stepmill::TabZ::Line(v) = z {
                        *v = new.point(old.inv_point([x, y, *v]))[2];
                    }
                };
                mv(&mut t.z_at);
                mv(&mut t.own_z);
                t.center = new.point(old.inv_point(t.center));
                let d = new.dir(old.inv_dir([t.angle.cos(), t.angle.sin(), 0.0]));
                if d[0].hypot(d[1]) > 1e-6 {
                    t.angle = d[1].atan2(d[0]);
                } else {
                    ok = false;
                }
            }
        }
        if !ok {
            op.enabled = false;
            warnings.push(format!(
                "op {} disabled: {}",
                i + 1,
                if !op.edges().is_empty() {
                    "its edges are no longer level"
                } else if matches!(op.kind, OpKind::Thread(_)) {
                    "its holes are no longer vertical"
                } else if matches!(op.kind, OpKind::Omit(_)) {
                    "an omitted area can no longer be filled in from above"
                } else if matches!(op.kind, OpKind::Pocket(_)) {
                    "its surface is now vertical or faces down"
                } else {
                    "its surface no longer faces +Z"
                }
            ));
        }
    }
    warnings
}

/// Right-click menu in the step milling view.
#[allow(clippy::too_many_arguments)]
/// Ops cutting from the part top start at the stock top instead.
fn from_top(model: &step::Model, stock_top: f64, start: f64) -> f64 {
    if start >= model.max[2] - 1e-6 {
        start.max(stock_top)
    } else {
        start
    }
}

/// Face op down to flat surface `fi`.
fn face_op(model: &step::Model, fi: usize, stock_top: f64, settings: &Settings) -> FaceOp {
    let z = model.faces[fi].z();
    FaceOp {
        pattern: settings.face_pattern,
        face_id: fi,
        z,
        region: [model.min[0], model.min[1], model.max[0], model.max[1]],
        outline: stepmill::part_outline(&stepmill::rough_faces(model)),
        start_z: if stock_top > z + 1e-6 { stock_top } else { z + 1.0 },
        ..Default::default()
    }
}

/// Pocket bounded by the closed, level edge loop through `edge`.
fn edge_pocket(model: &step::Model, edge: usize, stock_top: f64) -> Result<PocketOp, String> {
    let (chain, closed) = model.edge_chain(edge);
    let Some((outer, z)) = chain_outline(model, &chain) else { return Err("Edges must be level (constant Z)".into()) };
    if !closed {
        return Err("Needs a closed loop of edges".into());
    }
    let (bottom, start) = edge_depths(model, &chain, z);
    Ok(PocketOp { face_id: usize::MAX, z: bottom, start_z: from_top(model, stock_top, start), outer, edges: chain, edge_z: z, ..Default::default() })
}

/// Profile along the level edge loop / chain through `edge`.
fn edge_profile(model: &step::Model, edge: usize, stock_top: f64, settings: &Settings) -> Result<ProfileOp, String> {
    let (chain, closed) = model.edge_chain(edge);
    let Some((path, z)) = chain_outline(model, &chain) else { return Err("Edges must be level (constant Z)".into()) };
    let (bottom, start) = edge_depths(model, &chain, z);
    Ok(ProfileOp {
        path,
        closed,
        edge_z: z,
        side: if closed { ProfileSide::Outside } else { ProfileSide::Center },
        z: bottom,
        start_z: from_top(model, stock_top, start),
        edges: chain,
        overcut_z: settings.overcut,
        ..Default::default()
    })
}

/// A titled card in the setup strip.
fn card(ui: &mut egui::Ui, title: &str, body: impl FnOnce(&mut egui::Ui)) {
    egui::Frame::group(ui.style()).show(ui, |ui| {
        ui.vertical(|ui| {
            ui.strong(title);
            body(ui);
        });
    });
}

/// What the turn buttons ask for (degrees).
#[derive(Clone, Copy, Debug, PartialEq)]
enum Turn {
    /// About Z: + anticlockwise seen from above.
    Z(f64),
    /// About X: + raises +Y (right-hand rule).
    X(f64),
    /// Back to no rotation.
    Reset,
}

/// The turn controls as a cross round the angle, reset in the top right:
///
/// ```text
///        ▲     ↺
///   ⟲  [90°]   ⟳
///        ▼
/// ```
///
/// ⟲ ⟳ turn `what` about Z by the angle (left / right), ▲ ▼ tilt it about
/// X, ↺ resets its rotation (`reset`: its hover text; None: no reset).
fn turn_buttons(ui: &mut egui::Ui, angle: &mut f64, what: &str, reset: Option<&str>) -> Option<Turn> {
    let mut out = None;
    let a = *angle;
    let (side, mid) = (egui::vec2(24.0, 18.0), egui::vec2(64.0, 18.0));
    let sym = |s: &str| egui::Button::new(s).small();
    egui::Grid::new(("turn_cross", what)).num_columns(3).spacing([2.0, 1.0]).show(ui, |ui| {
        // top: tilt up, reset
        ui.add_sized(side, egui::Label::new(""));
        if ui.add_sized(mid, sym("▲")).on_hover_text(format!("Tilt {what} about the X axis by +{}° (+Y side up)", gcode::fmt(a))).clicked() {
            out = Some(Turn::X(a));
        }
        match reset {
            Some(hover) => {
                if ui.add_sized(side, sym("↺")).on_hover_text(hover).clicked() {
                    out = Some(Turn::Reset);
                }
            }
            None => {
                ui.add_sized(side, egui::Label::new(""));
            }
        }
        ui.end_row();
        // middle: turn left, the angle, turn right
        if ui.add_sized(side, sym("⟲")).on_hover_text(format!("Turn {what} left by {}° (anticlockwise, seen from above)", gcode::fmt(a))).clicked() {
            out = Some(Turn::Z(a));
        }
        ui.add_sized(mid, egui::DragValue::new(angle).range(0.0..=360.0).speed(1.0).max_decimals(3).suffix("°"))
            .on_hover_text("Angle the turn (⟲ ⟳, about Z) and tilt (▲ ▼, about X) buttons turn by");
        if ui.add_sized(side, sym("⟳")).on_hover_text(format!("Turn {what} right by {}° (clockwise, seen from above)", gcode::fmt(a))).clicked() {
            out = Some(Turn::Z(-a));
        }
        ui.end_row();
        // bottom: tilt down
        ui.add_sized(side, egui::Label::new(""));
        if ui.add_sized(mid, sym("▼")).on_hover_text(format!("Tilt {what} about the X axis by -{}° (+Y side down)", gcode::fmt(a))).clicked() {
            out = Some(Turn::X(-a));
        }
        ui.add_sized(side, egui::Label::new(""));
        ui.end_row();
    });
    out
}

/// Where the app defaults are kept: the user's config folder.
fn app_defaults_path() -> Option<std::path::PathBuf> {
    let env = |k: &str| std::env::var_os(k).filter(|v| !v.is_empty()).map(std::path::PathBuf::from);
    let dir = if cfg!(windows) { env("APPDATA") } else { env("XDG_CONFIG_HOME").or_else(|| env("HOME").map(|h| h.join(".config"))) };
    dir.map(|d| d.join("stepcam").join("settings.json"))
}

/// Mill tab on `edge` at `point`, `angle` = edge tangent in XY (radians).
fn mill_tab(model: &step::Model, edge: usize, point: [f64; 3], angle: f64, settings: &Settings) -> MillTab {
    let z = stepmill::TabZ::Bottom(point[2]);
    MillTab { center: point, angle, edges: model.edge_chain(edge).0, z_height: settings.tab_height, width: settings.tab_width, z_at: z, own_z: z, ..Default::default() }
}

/// A cylinder's axis direction in XY (unit), if it lies level (normal to Z).
fn level_axis(c: &step::Cyl) -> Option<[f64; 2]> {
    let l = c.axis[0].hypot(c.axis[1]);
    (c.axis[2].abs() < 1e-4 && l > 1e-9).then(|| [c.axis[0] / l, c.axis[1] / l])
}

/// Mill tab on the outside of a level cylinder: on its centre line height,
/// on the side of the cylinder and at the place along it nearest `click`,
/// running along the cylinder and sticking out from it.
fn cylinder_tab(c: &step::Cyl, click: [f64; 3], settings: &Settings) -> Option<MillTab> {
    let a = level_axis(c)?;
    let o = c.origin;
    let t = (click[0] - o[0]) * a[0] + (click[1] - o[1]) * a[1];
    let foot = [o[0] + a[0] * t, o[1] + a[1] * t];
    // square to the axis, towards the click
    let n = [-a[1], a[0]];
    let side = if (click[0] - foot[0]) * n[0] + (click[1] - foot[1]) * n[1] < 0.0 { -1.0 } else { 1.0 };
    let centre = [foot[0] + n[0] * c.r * side, foot[1] + n[1] * c.r * side, o[2]];
    let z = stepmill::TabZ::Line(o[2]);
    let mut tab = MillTab { center: centre, angle: a[1].atan2(a[0]), z_height: settings.tab_height, width: settings.tab_width, z_at: z, own_z: z, ..Default::default() };
    tab.place_z(None);
    Some(tab)
}

/// Holes for "Add to thread milling" on cylinder face `fi` (plus the
/// Ctrl-selected `sel_faces`): usable holes, why none can be used, and
/// how many selected faces were skipped.
struct HolePick {
    holes: Vec<Hole>,
    why: Option<String>,
    skipped: usize,
}

fn pick_holes(model: &step::Model, fi: usize, sel_faces: &[usize]) -> HolePick {
    let Some(c) = model.faces[fi].cyl.filter(|_| !model.faces[fi].planar) else {
        return HolePick { holes: vec![], why: Some("Not a cylindrical surface".into()), skipped: 0 };
    };
    let mut faces: Vec<usize> = sel_faces.iter().copied().filter(|&g| model.faces.get(g).map_or(false, |g| g.cyl.is_some())).collect();
    for g in coaxial_faces(model, fi) {
        if !faces.contains(&g) {
            faces.push(g);
        }
    }
    let found = holes_of(model, &faces);
    let problems: Vec<String> = found.iter().filter_map(hole_problem).collect();
    let holes: Vec<Hole> = found.into_iter().filter(|h| hole_problem(h).is_none()).collect();
    let why = if !c.hole {
        Some("Only holes can be thread milled (this is the outside of a boss)".to_string())
    } else if !c.vertical() {
        Some("The hole's axis is not vertical - lay the model flat first".to_string())
    } else if holes.is_empty() {
        Some(problems.first().cloned().unwrap_or_else(|| "No vertical holes selected".into()))
    } else {
        None
    };
    let skipped = faces.iter().filter(|f| !holes.iter().any(|h| h.faces.contains(f))).count();
    HolePick { holes, why, skipped }
}

/// Roughing for the whole part in `stock`, with the cutter nearest the
/// default Ø from the tool table.
/// Suggested name for the nested G-code: "<stem>-nested<cols>x<rows>.nc"
/// for a grid of copies, else "<stem>-nested<n>.nc" (n copies placed by hand).
fn nest_file_name(stem: &str, nest: &nest::Nest) -> String {
    let n = nest.copies.len();
    if nest.cols * nest.rows == n && n > 0 {
        format!("{stem}-nested{}x{}.nc", nest.cols, nest.rows)
    } else {
        format!("{stem}-nested{n}.nc")
    }
}

/// Stock beyond the registration holes in the simulator (mm).
const SHEET_MARGIN: f64 = 5.0;

/// The simulator's stock box grown to take in the XY box `ext` (e.g. the
/// registration holes), at the stock's height, and the flat top of the
/// added area as triangles (for a stock model, which only fills its own box).
fn sim_sheet(stock: Option<([f64; 3], [f64; 3])>, ext: Option<([f64; 2], [f64; 2])>) -> (Option<([f64; 3], [f64; 3])>, Vec<[[f64; 3]; 3]>) {
    let (Some((lo, hi)), Some((elo, ehi))) = (stock, ext) else { return (stock, vec![]) };
    let glo = [lo[0].min(elo[0]), lo[1].min(elo[1]), lo[2]];
    let ghi = [hi[0].max(ehi[0]), hi[1].max(ehi[1]), hi[2]];
    if glo == lo && ghi == hi {
        return (stock, vec![]);
    }
    let z = hi[2];
    let quad = |x0: f64, y0: f64, x1: f64, y1: f64| -> Vec<[[f64; 3]; 3]> {
        if x1 - x0 < 1e-9 || y1 - y0 < 1e-9 {
            return vec![];
        }
        vec![[[x0, y0, z], [x1, y0, z], [x1, y1, z]], [[x0, y0, z], [x1, y1, z], [x0, y1, z]]]
    };
    // the ring round the stock box: below, above, left, right of it
    let mut tris = quad(glo[0], glo[1], ghi[0], lo[1]);
    tris.extend(quad(glo[0], hi[1], ghi[0], ghi[1]));
    tris.extend(quad(glo[0], lo[1], lo[0], hi[1]));
    tris.extend(quad(hi[0], lo[1], ghi[0], hi[1]));
    (Some((glo, ghi)), tris)
}

/// Registration holes: four Ø4 holes 100 x 100 apart round the stock's
/// centre, through the stock (plus the overcut), with the largest end mill
/// that leaves room in the hole.
fn register_op(model: &step::Model, stock: ([f64; 3], [f64; 3]), settings: &Settings) -> stepmill::RegisterOp {
    let (smin, smax) = stock;
    let d = stepmill::RegisterOp::default();
    let mut ends: Vec<Cutter> = settings.cutters.clone();
    ends.sort_by(|a, b| a.dia.total_cmp(&b.dia));
    let cutter = ends.iter().rev().copied().find(|c| c.dia <= d.dia * 0.8).or_else(|| ends.first().copied()).unwrap_or(Cutter::C1x3);
    stepmill::RegisterOp {
        cutter,
        centre: [(smin[0] + smax[0]) / 2.0, (smin[1] + smax[1]) / 2.0],
        start_z: smax[2],
        z: smin[2] - settings.overcut.max(0.0),
        ramp_angle: settings.ramp_angle,
        // a tabbed rectangle's tabs stand on the stock bottom
        tab_z: smin[2],
        fit: stepmill::register_fit(model.min, model.max),
        ..d
    }
}

fn rough_op(model: &step::Model, stock: ([f64; 3], [f64; 3]), settings: &Settings) -> RoughOp {
    let (smin, smax) = stock;
    let mut op = RoughOp {
        stock_region: [smin[0], smin[1], smax[0], smax[1]],
        start_z: smax[2],
        bottom_z: model.min[2],
        faces: stepmill::rough_faces(model),
        strategy: settings.rough_strategy,
        facing: settings.face_pattern,
        overcut_z: settings.overcut,
        ..Default::default()
    };
    // (the strategy's own default stepover)
    op.stepover_pct = stepmill::stepover_for(stepmill::Strategy::Standard, op.strategy, op.stepover_pct);
    let table = &settings.cutters;
    if !table.iter().any(|t| t.id == op.cutter.id) {
        if let Some(&best) = table.iter().min_by(|a, b| (a.dia - op.cutter.dia).abs().total_cmp(&(b.dia - op.cutter.dia).abs())) {
            op.cutter = best;
        }
    }
    op
}

/// Finishing of the part's walls from the part top down, in fine steps.
fn finish_op(model: &step::Model, stock: ([f64; 3], [f64; 3]), settings: &Settings) -> RoughOp {
    let mut op = rough_op(model, stock, settings);
    op.overcut_z = 0.0;
    op.start_z = model.max[2];
    op.layer_height = stepmill::FINISH_STEP;
    op.allowance = 0.0;
    op
}

/// Where a new finishing op goes: after the last roughing / finishing op.
fn finish_insert_at(ops: &[StepOp]) -> usize {
    ops.iter().rposition(|o| matches!(o.kind, OpKind::Rough(_) | OpKind::Finish(_))).map_or_else(|| rough_insert_at(ops), |k| k + 1)
}

/// "Omit area" (or "Stop omitting") for face `fi`.
fn omit_items(ui: &mut egui::Ui, model: &step::Model, fi: usize, ops: &mut Vec<StepOp>) {
    ui.separator();
    let owner = ops.iter().position(|o| matches!(&o.kind, OpKind::Omit(m) if m.fills.iter().any(|f| f.faces.contains(&fi))));
    if let Some(oi) = owner {
        if ui.button("Stop omitting this area").on_hover_text(format!("Take it out of op {}", oi + 1)).clicked() {
            if let OpKind::Omit(m) = &mut ops[oi].kind {
                m.fills.retain(|f| !f.faces.contains(&fi));
            }
            ui.close_menu();
        }
        return;
    }
    let fill = stepmill::omit_fill(model, fi);
    let hover = match &fill {
        Ok(f) => format!(
            "The ops after the Omit op treat this pocket / hole / step as filled in, from Z{} up to Z{} (the lowest surface round its top), and leave it uncut",
            gcode::fmt(f.bottom),
            gcode::fmt(f.top)
        ),
        Err(_) => String::new(),
    };
    if ui
        .add_enabled(fill.is_ok(), egui::Button::new("Omit area"))
        .on_hover_text(hover)
        .on_disabled_hover_text(fill.as_ref().err().cloned().unwrap_or_default())
        .clicked()
    {
        if let Ok(f) = fill {
            add_omit(ops, f);
        }
        ui.close_menu();
    }
}

/// Add an area to the last Omit op, or to a new one at the top of the list
/// (so every op after it treats the area as filled in).
fn add_omit(ops: &mut Vec<StepOp>, f: stepmill::Fill) {
    match ops.iter_mut().rev().find_map(|o| if let OpKind::Omit(m) = &mut o.kind { Some(m) } else { None }) {
        Some(m) => m.fills.push(f),
        None => ops.insert(0, StepOp { enabled: true, kind: OpKind::Omit(stepmill::OmitOp { fills: vec![f] }) }),
    }
}

/// Where a new roughing op goes: before the other cutting ops.
fn rough_insert_at(ops: &[StepOp]) -> usize {
    ops.iter().position(|o| !matches!(o.kind, OpKind::Tab(_) | OpKind::Omit(_) | OpKind::Rough(_))).unwrap_or(ops.len())
}

fn context_menu(
    ui: &mut egui::Ui,
    model: &step::Model,
    pick: &Option<Pick>,
    ops: &mut Vec<StepOp>,
    set_z: &mut f64,
    placed: bool,
    stock_top: f64,
    sel_faces: &[usize],
    settings: &Settings,
    click: Option<[f64; 3]>,
    reading_angle: f64,
    origin: &stepmill::Origin,
) -> Option<MenuAction> {
    let mut action = None;
    // placement entries for any flat surface
    let placement_items = |ui: &mut egui::Ui, fi: usize, action: &mut Option<MenuAction>, set_z: &mut f64| {
        let f = &model.faces[fi];
        ui.separator();
        ui.add_enabled_ui(f.is_horizontal(), |ui| {
            ui.menu_button("Set Z…", |ui| {
                ui.label("Move the model so this surface is at:");
                ui.horizontal(|ui| {
                    ui.label("Z");
                    let r = ui.add(egui::DragValue::new(set_z).speed(0.1).suffix(" mm").max_decimals(4));
                    let enter = r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                    if ui.button("Apply").clicked() || enter {
                        *action = Some(MenuAction::SetZ(fi, *set_z));
                        ui.close_menu();
                    }
                });
            })
        })
        .response
        .on_disabled_hover_text("Only for surfaces normal to Z - lay the model flat first");
        if ui.button("Lay flat on this surface").on_hover_text("Rotate the model so this surface faces down (rests on the table); top ends at Z0").clicked() {
            *action = Some(MenuAction::LayFlat(fi));
            ui.close_menu();
        }
    };
    let reset = |ui: &mut egui::Ui, action: &mut Option<MenuAction>| {
        if placed && ui.button("Reset placement").on_hover_text("Back to the coordinates in the STEP file").clicked() {
            *action = Some(MenuAction::ResetPlacement);
            ui.close_menu();
        }
    };
    match pick {
        Some(Pick::Face(fi)) => {
            let f = &model.faces[*fi];
            if f.is_up_horizontal() {
                ui.label(format!("Flat surface at Z{}", gcode::fmt(f.z())));
                ui.separator();
                if ui.button("Face").on_hover_text("Mill the whole part down to this surface").clicked() {
                    ops.push(StepOp { enabled: true, kind: OpKind::Face(face_op(model, *fi, stock_top, settings)) });
                    ui.close_menu();
                }
                if ui.button("Pocket").on_hover_text("Clear the material inside this surface's outer boundary down to it").clicked() {
                    if let Some(p) = face_pocket(f, *fi, stock_top) {
                        ops.push(StepOp { enabled: true, kind: OpKind::Pocket(p) });
                    }
                    ui.close_menu();
                }
                if ui
                    .button("Engrave text")
                    .on_hover_text("Engrave text into this surface at the clicked point, reading left to right in the current view (to the nearest 90°)")
                    .clicked()
                {
                    ops.push(StepOp { enabled: true, kind: OpKind::Engrave(new_engrave(*fi, f, click, reading_angle)) });
                    ui.close_menu();
                }
            } else if f.planar && f.normal[2] > 1e-6 {
                let tilt = f.normal[2].clamp(-1.0, 1.0).acos().to_degrees();
                let (lo, hi) = f.loops.iter().flat_map(|l| l.pts.iter()).fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| (lo.min(p[2]), hi.max(p[2])));
                ui.label(format!("Sloped surface, {}° from flat, Z{} to Z{}", gcode::fmt((tilt * 10.0).round() / 10.0), gcode::fmt(lo), gcode::fmt(hi)));
                ui.separator();
                if ui
                    .button("Pocket")
                    .on_hover_text("Clear down to this surface in steps: at each depth level the area where the surface is below that level is cleared and its walls cut to size")
                    .clicked()
                {
                    if let Some(p) = face_pocket(f, *fi, stock_top) {
                        ops.push(StepOp { enabled: true, kind: OpKind::Pocket(p) });
                    }
                    ui.close_menu();
                }
            } else if let Some(c) = f.cyl.filter(|c| !f.planar && level_axis(c).is_some()) {
                ui.label(format!("Level cylinder Ø{}{}", gcode::fmt(c.r * 2.0), if c.hole { " (hole)" } else { "" }));
                ui.separator();
                if ui
                    .add_enabled(!c.hole, egui::Button::new("Add mill tab"))
                    .on_hover_text("Rectangular tab on the cylinder's centre line height, sticking out from its outside at the clicked point, along the cylinder; the cutter lifts over it")
                    .on_disabled_hover_text("Mill tabs go on the outside of a cylinder, not in a hole")
                    .clicked()
                {
                    if let Some(t) = cylinder_tab(&c, click.unwrap_or(c.origin), settings) {
                        ops.push(StepOp { enabled: true, kind: OpKind::Tab(t) });
                    }
                    ui.close_menu();
                }
            } else if let Some(c) = f.cyl.filter(|_| !f.planar) {
                ui.label(format!("Cylinder Ø{}{}", gcode::fmt(c.r * 2.0), if c.hole { " (hole)" } else { " (boss)" }));
                ui.separator();
                // the right-clicked hole plus any Ctrl-selected ones
                let HolePick { holes, why, skipped } = pick_holes(model, *fi, sel_faces);
                if ui
                    .add_enabled(why.is_none() && !holes.is_empty(), egui::Button::new(format!("Add to thread milling ({} hole{})", holes.len(), if holes.len() == 1 { "" } else { "s" })))
                    .on_hover_text("Bore and thread mill these holes. Ctrl+click holes to select several; holes of different size, top or depth go into separate items")
                    .on_disabled_hover_text(why.clone().unwrap_or_default())
                    .clicked()
                {
                    for op in thread_ops(&holes, settings) {
                        ops.push(StepOp { enabled: true, kind: OpKind::Thread(op) });
                    }
                    ui.close_menu();
                }
                // every hole like this one in the model
                let (alike, done) = if why.is_none() { alike_holes(model, *fi, ops) } else { (vec![], 0) };
                let label = format!("Thread mill all alike holes ({} hole{})", alike.len(), if alike.len() == 1 { "" } else { "s" });
                if ui
                    .add_enabled(!alike.is_empty(), egui::Button::new(label))
                    .on_hover_text(format!(
                        "Bore and thread mill every hole in the model with this one's Ø{} and depth{}",
                        gcode::fmt(c.r * 2.0),
                        if done > 0 { format!(" ({done} already have a thread milling item)") } else { String::new() }
                    ))
                    .on_disabled_hover_text(why.clone().unwrap_or_else(|| "All alike holes already have a thread milling item".into()))
                    .clicked()
                {
                    for op in thread_ops(&alike, settings) {
                        ops.push(StepOp { enabled: true, kind: OpKind::Thread(op) });
                    }
                    ui.close_menu();
                }
                if let Some(w) = &why {
                    ui.weak(w);
                } else if skipped > 0 {
                    ui.weak(format!("{skipped} selected face(s) skipped: not a full vertical hole of a thread size"));
                }
            } else if f.planar && f.normal[2].abs() <= 1e-6 {
                ui.weak("Vertical surface - no milling operations");
            } else if f.planar {
                ui.weak("Surface faces down - cannot be reached from above");
            } else {
                ui.weak("Curved surface - no operations");
            }
            omit_items(ui, model, *fi, ops);
            // program zero from this face: walls across X / Y, flat faces for Z, hole centres
            let mut opts: Vec<(String, MenuAction)> = vec![];
            if f.planar {
                let n = f.normal;
                if n[0].abs() > 1.0 - 1e-6 {
                    opts.push((format!("Set origin X = {}", gcode::fmt(f.origin[0])), MenuAction::SetOrigin(Some(f.origin[0]), None, None)));
                }
                if n[1].abs() > 1.0 - 1e-6 {
                    opts.push((format!("Set origin Y = {}", gcode::fmt(f.origin[1])), MenuAction::SetOrigin(None, Some(f.origin[1]), None)));
                }
                if n[2].abs() > 1.0 - 1e-6 {
                    opts.push((format!("Set origin Z = {}", gcode::fmt(f.z())), MenuAction::SetOrigin(None, None, Some(f.z()))));
                }
            } else if let Some(c) = f.cyl.filter(|c| c.vertical()) {
                let (x, y) = (c.origin[0], c.origin[1]);
                opts.push((format!("Set origin X Y = centre (X{} Y{})", gcode::fmt(x), gcode::fmt(y)), MenuAction::SetOrigin(Some(x), Some(y), None)));
            }
            origin_items(ui, opts, &mut action);
            if f.planar {
                placement_items(ui, *fi, &mut action, set_z);
            }
            reset(ui, &mut action);
        }
        Some(Pick::Edge { edge, point, angle }) => {
            let (chain, closed) = model.edge_chain(*edge);
            ui.label(if closed { format!("Closed loop of {} edge(s)", chain.len()) } else { format!("Open chain of {} edge(s)", chain.len()) });
            ui.separator();
            let outline = chain_outline(model, &chain);
            let level = outline.is_some();
            let pocket_ok = level && closed;
            if ui
                .add_enabled(pocket_ok, egui::Button::new("Pocket"))
                .on_hover_text("Clear the material inside this loop of edges")
                .on_disabled_hover_text(if !closed { "Needs a closed loop of edges" } else { "Edges must be level (constant Z)" })
                .clicked()
            {
                if let Ok(p) = edge_pocket(model, *edge, stock_top) {
                    ops.push(StepOp { enabled: true, kind: OpKind::Pocket(p) });
                }
                ui.close_menu();
            }
            if ui
                .add_enabled(level, egui::Button::new("Profile"))
                .on_hover_text("Cut along these edges: on the centre line, inside or outside the loop")
                .on_disabled_hover_text("Edges must be level (constant Z)")
                .clicked()
            {
                if let Ok(p) = edge_profile(model, *edge, stock_top, settings) {
                    ops.push(StepOp { enabled: true, kind: OpKind::Profile(p) });
                }
                ui.close_menu();
            }
            if ui.button("Add mill tab").on_hover_text("Rectangular tab extruded up from the edge at the clicked point; the cutter lifts over it").clicked() {
                ops.push(StepOp { enabled: true, kind: OpKind::Tab(mill_tab(model, *edge, *point, *angle, settings)) });
                ui.close_menu();
            }
            // program zero from a straight edge along an axis
            let p = model.edges[*edge].pts[0];
            let opts = match edge_axis(&model.edges[*edge]) {
                Some(0) => vec![(format!("Set origin Y = {}", gcode::fmt(p[1])), MenuAction::SetOrigin(None, Some(p[1]), None))],
                Some(1) => vec![(format!("Set origin X = {}", gcode::fmt(p[0])), MenuAction::SetOrigin(Some(p[0]), None, None))],
                Some(_) => vec![(format!("Set origin X Y = this corner (X{} Y{})", gcode::fmt(p[0]), gcode::fmt(p[1])), MenuAction::SetOrigin(Some(p[0]), Some(p[1]), None))],
                None => vec![],
            };
            origin_items(ui, opts, &mut action);
        }
        Some(Pick::Origin) => {
            let a = origin.at;
            ui.label(format!("G-code origin X{} Y{} Z{}", gcode::fmt(a[0]), gcode::fmt(a[1]), gcode::fmt(a[2])));
            ui.separator();
            ui.weak("X Y at");
            for m in OriginXY::ALL.into_iter().filter(|m| *m != OriginXY::Custom) {
                if ui.radio(origin.xy == m, m.name()).clicked() {
                    action = Some(MenuAction::OriginModes(Some(m), None));
                    ui.close_menu();
                }
            }
            ui.separator();
            ui.weak("Z at");
            for m in OriginZ::ALL.into_iter().filter(|m| *m != OriginZ::Custom) {
                if ui.radio(origin.z == m, m.name()).clicked() {
                    action = Some(MenuAction::OriginModes(None, Some(m)));
                    ui.close_menu();
                }
            }
            ui.separator();
            ui.weak("or right-click a face, edge or hole to put it there");
        }
        None => {
            ui.weak("Right-click a flat surface or an edge");
            reset(ui, &mut action);
        }
    }
    action
}

/// "Set origin ..." entries of the right-click menu.
fn origin_items(ui: &mut egui::Ui, opts: Vec<(String, MenuAction)>, action: &mut Option<MenuAction>) {
    if opts.is_empty() {
        return;
    }
    ui.separator();
    for (label, a) in opts {
        if ui.button(label).on_hover_text("Make this program zero for that axis: the step milling G-code is written relative to it").clicked() {
            *action = Some(a);
            ui.close_menu();
        }
    }
}

/// Axis (0 X, 1 Y, 2 Z) a straight edge runs along, if any.
fn edge_axis(e: &step::Edge) -> Option<usize> {
    let (a, b) = (e.pts.first()?, e.pts.last()?);
    let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    if len < 1e-6 {
        return None;
    }
    // straight: every point on the chord
    let straight = e.pts.iter().all(|p| {
        let v = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
        let t = (v[0] * d[0] + v[1] * d[1] + v[2] * d[2]) / (len * len);
        let off = [v[0] - d[0] * t, v[1] - d[1] * t, v[2] - d[2] * t];
        (off[0] * off[0] + off[1] * off[1] + off[2] * off[2]).sqrt() < 1e-4
    });
    if !straight {
        return None;
    }
    (0..3).find(|&k| d[k].abs() / len > 1.0 - 1e-6)
}

fn num(ui: &mut egui::Ui, label: &str, v: &mut f64, speed: f64, suffix: &str, hover: &str) {
    ui.label(label);
    let r = ui.add(egui::DragValue::new(v).speed(speed).max_decimals(3).suffix(suffix));
    if !hover.is_empty() {
        r.on_hover_text(hover);
    }
    ui.end_row();
}

/// An overcut (stored as a depth below the bottom, >= 0) shown and edited
/// as a Z offset: -0.5 = 0.5 mm below.
fn overcut_num(ui: &mut egui::Ui, label: &str, depth: &mut f64, hover: &str) {
    let mut v = -*depth;
    ui.label(label);
    ui.add(egui::DragValue::new(&mut v).speed(0.05).range(f64::NEG_INFINITY..=0.0).max_decimals(3).suffix(" mm")).on_hover_text(hover);
    ui.end_row();
    *depth = -v;
}

fn cutter_combo(ui: &mut egui::Ui, i: usize, c: &mut Cutter, cutters: &[Cutter]) {
    cutter_combo_with(ui, i, c, cutters, &[]);
}

/// Tool picker with end mills and, when given, ball noses below them.
fn cutter_combo_with(ui: &mut egui::Ui, i: usize, c: &mut Cutter, cutters: &[Cutter], balls: &[model::BallMill]) {
    ui.label("Tool");
    egui::ComboBox::from_id_salt(("step_cutter", i)).selected_text(format!("T{} {}", c.tool, c.name())).show_ui(ui, |ui| {
        for &k in cutters {
            ui.selectable_value(c, k, format!("T{} {}", k.tool, k.name()));
        }
        if !balls.is_empty() {
            ui.separator();
            for b in balls {
                let k = b.cutter();
                ui.selectable_value(c, k, format!("T{} {}", k.tool, k.name()))
                    .on_hover_text("Ball nose: each layer allows for its round end, so it gets in close on curved and sloped surfaces; leaves a fillet of its radius at the foot of vertical walls");
            }
        }
    });
    ui.end_row();
}

fn strategy_name(s: Strategy) -> &'static str {
    match s {
        Strategy::Standard => "Standard",
        Strategy::Adaptive => "Adaptive clearing",
        Strategy::Mixed => "Mixed",
    }
}

/// Climb / conventional picker (a grid row).
fn dir_combo(ui: &mut egui::Ui, id: impl std::hash::Hash, label: &str, d: &mut stepmill::CutDir, hover: &str) {
    ui.label(label).on_hover_text(hover);
    egui::ComboBox::from_id_salt(id).selected_text(d.name()).show_ui(ui, |ui| {
        for k in [stepmill::CutDir::Climb, stepmill::CutDir::Conventional] {
            ui.selectable_value(d, k, k.name());
        }
    });
    ui.end_row();
}

/// Facing pattern picker (a grid row).
fn facing_combo(ui: &mut egui::Ui, id: impl std::hash::Hash, label: &str, p: &mut stepmill::FacingPattern) {
    ui.label(label).on_hover_text(if label == "Facing" { "Pattern of the facing pass over stock taller than the part" } else { "How the facing pass covers the area" });
    egui::ComboBox::from_id_salt(id).selected_text(p.name()).show_ui(ui, |ui| {
        for k in stepmill::FacingPattern::ALL {
            ui.selectable_value(p, k, k.name()).on_hover_text(k.hover());
        }
    });
    ui.end_row();
}

/// Parameter editor for one operation.
fn op_params(ui: &mut egui::Ui, i: usize, kind: &mut OpKind, cutters: &[Cutter], engravers: &[model::Engraver], balls: &[model::BallMill]) {
    egui::Grid::new(("op_params", i)).num_columns(2).spacing([10.0, 3.0]).show(ui, |ui| match kind {
        OpKind::Face(f) => {
            cutter_combo(ui, i, &mut f.cutter, cutters);
            facing_combo(ui, ("face_pattern", i), "Pattern", &mut f.pattern);
            num(ui, "Stepover", &mut f.stepover_pct, 0.5, " %", "% of cutter diameter");
            num(ui, "Depth per pass", &mut f.depth_per_pass, 0.05, " mm", "");
            num(ui, "Extra past outline", &mut f.overlap, 0.1, " mm", "Facing clears everything above the surface inside the part's outside profile offset outwards by half the tool diameter; this goes further out still (default 0)");
            num(ui, "Feed", &mut f.feed, 1.0, " mm/min", "");
            num(ui, "Speed", &mut f.speed, 10.0, " rpm", "");
            num(ui, "Start Z", &mut f.start_z, 0.1, " mm", "Top of the stock");
            ui.label("Surface Z");
            ui.label(gcode::fmt(f.z));
            ui.end_row();
        }
        OpKind::Pocket(p) => {
            cutter_combo(ui, i, &mut p.cutter, cutters);
            ui.label("Strategy");
            let was = p.strategy;
            egui::ComboBox::from_id_salt(("strategy", i))
                .selected_text(match p.strategy {
                    // (mixed is a roughing strategy: a pocket cuts it as standard)
                    Strategy::Standard | Strategy::Mixed => "Standard",
                    Strategy::Adaptive => "Adaptive clearing",
                })
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut p.strategy, Strategy::Standard, "Standard").on_hover_text("Concentric offset passes");
                    ui.selectable_value(&mut p.strategy, Strategy::Adaptive, "Adaptive clearing").on_hover_text("Trochoidal loops along offset paths (default stepover 20 %)");
                });
            p.stepover_pct = stepmill::stepover_for(was, p.strategy, p.stepover_pct);
            ui.end_row();
            ui.label("Entry");
            egui::ComboBox::from_id_salt(("entry", i))
                .selected_text(match p.entry {
                    Entry::Helix => "Helix",
                    Entry::Zigzag => "Zigzag",
                    Entry::Plunge => "Plunge",
                })
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut p.entry, Entry::Helix, "Helix");
                    ui.selectable_value(&mut p.entry, Entry::Zigzag, "Zigzag");
                    ui.selectable_value(&mut p.entry, Entry::Plunge, "Plunge");
                });
            ui.end_row();
            let so_hover = if p.strategy == Strategy::Adaptive { "Adaptive: advance per trochoid loop, % of cutter diameter" } else { "% of cutter diameter between passes" };
            num(ui, "Stepover", &mut p.stepover_pct, 0.5, " %", so_hover);
            num(ui, "Feed", &mut p.feed, 1.0, " mm/min", "");
            num(ui, "Speed", &mut p.speed, 10.0, " rpm", "");
            num(ui, "Ramp angle", &mut p.ramp_angle, 0.1, "°", "Helix / zigzag entry angle");
            num(ui, "Start Z", &mut p.start_z, 0.1, " mm", "Top of the material");
            num(ui, "Depth per pass", &mut p.depth_per_pass, 0.05, " mm", "");
            num(ui, "Finish pass", &mut p.finish, 0.01, " mm", "Material left on the walls by roughing, removed by the climb-milled finish pass");
            if !p.islands.is_empty() {
                ui.label("Islands");
                ui.checkbox(&mut p.keep_islands, format!("keep {} inner loop(s)", p.islands.len()))
                    .on_hover_text("Off (default): inner loops of the surface are ignored and the whole outer boundary is cleared");
                ui.end_row();
            }
            if !p.floor.is_empty() {
                ui.label("Sloped floor");
                ui.label(format!("Z{} to Z{}, {} levels", gcode::fmt(p.z), gcode::fmt(stepmill::floor_top(&p.floor)), stepmill::sloped_levels(p).len()))
                    .on_hover_text("Each level clears where the surface is below it; the slope is left in steps of the depth per pass");
                ui.end_row();
            } else if p.edges.is_empty() {
                ui.label("Pocket floor Z");
                ui.label(gcode::fmt(p.z));
                ui.end_row();
            } else {
                num(ui, "Pocket floor Z", &mut p.z, 0.1, " mm", "Final depth (pocket made from edges)");
            }
        }
        OpKind::Profile(p) => {
            cutter_combo(ui, i, &mut p.cutter, cutters);
            ui.label("Tool position");
            egui::ComboBox::from_id_salt(("side", i)).selected_text(p.side.name()).show_ui(ui, |ui| {
                ui.selectable_value(&mut p.side, ProfileSide::Center, "on centre line").on_hover_text("Tool centre follows the edges");
                for (side, hover) in [(ProfileSide::Inside, "Tool inside the loop, edge of cut on the edges"), (ProfileSide::Outside, "Tool outside the loop, edge of cut on the edges")] {
                    ui.add_enabled_ui(p.closed, |ui| {
                        ui.selectable_value(&mut p.side, side, side.name()).on_hover_text(hover).on_disabled_hover_text("Only for closed loops of edges");
                    });
                }
            });
            ui.end_row();
            if p.closed && p.side != ProfileSide::Center {
                dir_combo(ui, ("profile_dir", i), "Direction", &mut p.direction, "One lap per layer, always this way round: climb = CW outside the loop, CCW inside it (M3)");
            }
            num(ui, "Feed", &mut p.feed, 1.0, " mm/min", "");
            num(ui, "Speed", &mut p.speed, 10.0, " rpm", "");
            num(ui, "Ramp angle", &mut p.ramp_angle, 0.1, "°", "Ramp down along the path at this angle");
            num(ui, "Start Z", &mut p.start_z, 0.1, " mm", "Top of the material");
            num(ui, "Depth per pass", &mut p.depth_per_pass, 0.05, " mm", "");
            num(ui, "Bottom Z", &mut p.z, 0.1, " mm", "Final depth");
            overcut_num(ui, "Overcut Z", &mut p.overcut_z, "Z offset of the last pass from Bottom Z: -0.5 cuts 0.5 mm below it (e.g. to cut through the part)");
            ui.label("Edges");
            ui.label(format!("{} {} at Z{}", p.edges.len(), if p.closed { "(closed loop)" } else { "(open chain)" }, gcode::fmt(p.edge_z)));
            ui.end_row();
        }
        OpKind::Finish(r) => {
            cutter_combo_with(ui, i, &mut r.cutter, cutters, balls);
            num(ui, "Z step", &mut r.layer_height, 0.01, " mm", "Height between laps (extra laps at every flat floor and at the top and foot of every slope)");
            num(ui, "Stock to leave", &mut r.allowance, 0.01, " mm", "Left on the walls (0 = cut to size)");
            num(ui, "Feed", &mut r.feed, 1.0, " mm/min", "");
            num(ui, "Speed", &mut r.speed, 10.0, " rpm", "");
            num(ui, "Start Z", &mut r.start_z, 0.1, " mm", "First lap just below this (default: the part top)");
            num(ui, "Bottom Z", &mut r.bottom_z, 0.1, " mm", "Last lap (default: the part bottom)");
            ui.label("Layers");
            ui.label(format!("{}", stepmill::rough_levels(r).len()));
            ui.end_row();
        }
        OpKind::Rough(r) => {
            cutter_combo_with(ui, i, &mut r.cutter, cutters, balls);
            ui.label("Strategy");
            let was = r.strategy;
            egui::ComboBox::from_id_salt(("rough_strategy", i))
                .selected_text(match r.strategy {
                    Strategy::Standard => "Standard",
                    Strategy::Adaptive => "Adaptive clearing",
                    Strategy::Mixed => "Mixed",
                })
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut r.strategy, Strategy::Standard, "Standard");
                    ui.selectable_value(&mut r.strategy, Strategy::Adaptive, "Adaptive clearing")
                        .on_hover_text("Trochoidal loops (default stepover 20 %): one pass down narrow bands such as the one round the outside profile");
                    ui.selectable_value(&mut r.strategy, Strategy::Mixed, "Mixed").on_hover_text(
                        "Adaptive clearing only on the outermost loop, round the band's edge against the stock \
                         (trochoids at half the stepover); standard offset passes everywhere else",
                    );
                });
            r.stepover_pct = stepmill::stepover_for(was, r.strategy, r.stepover_pct);
            ui.end_row();
            ui.label("Entry");
            egui::ComboBox::from_id_salt(("rough_entry", i))
                .selected_text(match r.entry {
                    Entry::Helix => "Helix",
                    Entry::Zigzag => "Zigzag",
                    Entry::Plunge => "Plunge",
                })
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut r.entry, Entry::Helix, "Helix");
                    ui.selectable_value(&mut r.entry, Entry::Zigzag, "Zigzag");
                    ui.selectable_value(&mut r.entry, Entry::Plunge, "Plunge");
                });
            ui.end_row();
            ui.label("Clear voids");
            ui.checkbox(&mut r.clear_voids, "")
                .on_hover_text("Pockets and steps (anything with a face below) are always cleared.\nTicked: holes that go right through the part are cleared too.\nUnticked: through holes are only profiled.");
            ui.end_row();
            facing_combo(ui, ("rough_facing", i), "Facing", &mut r.facing);
            if r.strategy == Strategy::Standard && !r.inside_only {
                dir_combo(ui, ("rough_outside_dir", i), "Outside", &mut r.outside_dir, "The pass round the part's outside walls: one per layer, always this way round (climb = CW, M3)");
            }
            ui.label("Inside only");
            ui.checkbox(&mut r.inside_only, "").on_hover_text(
                "No cutting round the part's outside profile: the clearing stays within the part's outline seen from above. \
                 The top, pockets and the fillets / chamfers on the outside edges are still cleared (the cutter runs up to \
                 its radius past the outline there).",
            );
            ui.end_row();
            ui.label("Finish each layer");
            ui.checkbox(&mut r.finish_layers, "").on_hover_text(
                "After clearing each layer, a climb-milled contour pass round the part's walls at tool radius + stock to leave \
                 (cleans up the scallops adaptive clearing leaves). Unticked: clearing only.",
            );
            ui.end_row();
            num(ui, "Layer height", &mut r.layer_height, 0.05, " mm", "Depth of each roughing layer (extra layers are added at every flat floor)");
            num(ui, "Stepover", &mut r.stepover_pct, 0.5, " %", "% of cutter diameter");
            num(ui, "Stock to leave", &mut r.allowance, 0.01, " mm", "Left on all walls and floors for finishing ops");
            num(ui, "Feed", &mut r.feed, 1.0, " mm/min", "");
            num(ui, "Speed", &mut r.speed, 10.0, " rpm", "");
            num(ui, "Ramp angle", &mut r.ramp_angle, 0.1, "°", "Helix / zigzag entry angle");
            num(ui, "Start Z", &mut r.start_z, 0.1, " mm", "Top of the stock");
            num(ui, "Bottom Z", &mut r.bottom_z, 0.1, " mm", "Where roughing stops (default: part bottom)");
            overcut_num(ui, "Overcut Z", &mut r.overcut_z, "Z offset of the last layer from Bottom Z: -0.5 cuts 0.5 mm below it (e.g. to cut through the part)");
            ui.label("Layers");
            ui.label(format!("{}", stepmill::rough_levels(r).len()));
            ui.end_row();
            ui.label("Stock facing");
            match r.facing_z() {
                Some(z) => ui.label(format!("from Z{} to Z{} first", gcode::fmt(r.start_z), gcode::fmt(z))),
                None => ui.weak("none - stock is not above the part top + stock to leave"),
            }
            .on_hover_text("When the stock is taller than the part, roughing first faces it down to the part top + stock to leave, in layer-height steps, inside the part's outside profile offset outwards by half the tool diameter");
            ui.end_row();
        }
        OpKind::Engrave(g) => {
            ui.label("Text");
            ui.add(egui::TextEdit::multiline(&mut g.text).desired_rows(2).desired_width(f32::INFINITY)).on_hover_text("One line of text per line");
            ui.end_row();
            ui.label("Font");
            ui.horizontal(|ui| {
                egui::ComboBox::from_id_salt(("font", i)).selected_text(engrave::font_name(&g.font)).show_ui(ui, |ui| {
                    ui.selectable_value(&mut g.font, engrave::FONT_SANS.to_string(), engrave::font_name(engrave::FONT_SANS));
                    ui.selectable_value(&mut g.font, engrave::FONT_MONO.to_string(), engrave::font_name(engrave::FONT_MONO));
                    if g.font != engrave::FONT_SANS && g.font != engrave::FONT_MONO {
                        let name = engrave::font_name(&g.font);
                        let _ = ui.selectable_label(true, name);
                    }
                });
                if ui.button("Browse…").on_hover_text("Use a .ttf / .otf font file").clicked() {
                    let mut dlg = rfd::FileDialog::new().set_title("Engraving font").add_filter("Fonts", &["ttf", "otf", "TTF", "OTF"]);
                    if std::path::Path::new("/usr/share/fonts").is_dir() {
                        dlg = dlg.set_directory("/usr/share/fonts");
                    }
                    if let Some(p) = dlg.pick_file() {
                        g.font = p.to_string_lossy().to_string();
                    }
                }
            })
            .response
            .on_hover_text(&g.font);
            ui.end_row();
            ui.label("Tool");
            egui::ComboBox::from_id_salt(("engrave_tool", i)).selected_text(g.tool.name()).show_ui(ui, |ui| {
                for &b in engravers {
                    ui.selectable_value(&mut g.tool, EngraveTool::Bit(b), EngraveTool::Bit(b).name());
                }
                if !engravers.is_empty() && !cutters.is_empty() {
                    ui.separator();
                }
                for &c in cutters {
                    ui.selectable_value(&mut g.tool, EngraveTool::EndMill(c), EngraveTool::EndMill(c).name());
                }
            });
            ui.end_row();
            num(ui, "Height", &mut g.height, 0.1, " mm", "Height of capital letters");
            num(ui, "Depth", &mut g.depth, 0.01, " mm", "Engraving depth below the surface");
            num(ui, "Depth per pass", &mut g.depth_per_pass, 0.01, " mm", "");
            ui.label("Line width");
            ui.label(format!("{} mm at full depth", gcode::fmt(g.tool.width_at(g.depth))))
                .on_hover_text("Width of the engraved groove at the surface; a tapered bit cuts wider the deeper it goes");
            ui.end_row();
            ui.label("Horizontal align");
            ui.horizontal(|ui| {
                ui.radio_value(&mut g.h_align, HAlign::Left, "Left");
                ui.radio_value(&mut g.h_align, HAlign::Center, "Center");
                ui.radio_value(&mut g.h_align, HAlign::Right, "Right");
            });
            ui.end_row();
            ui.label("Vertical align");
            ui.horizontal(|ui| {
                ui.radio_value(&mut g.v_align, VAlign::Top, "Top").on_hover_text("Top of the capitals on the anchor point");
                ui.radio_value(&mut g.v_align, VAlign::Center, "Center");
                ui.radio_value(&mut g.v_align, VAlign::Bottom, "Bottom").on_hover_text("Baseline of the last line on the anchor point");
            });
            ui.end_row();
            num(ui, "X", &mut g.x, 0.1, " mm", "Anchor point, from the centre of the surface (default: where you right-clicked)");
            num(ui, "Y", &mut g.y, 0.1, " mm", "Anchor point, from the centre of the surface (default: where you right-clicked)");
            num(ui, "Angle", &mut g.angle, 1.0, "°", "Text direction, counter-clockwise from +X, turned about the anchor point (default: reading left to right in the view, to the nearest 90°)");
            num(ui, "Feed", &mut g.feed, 1.0, " mm/min", "Plunges at half this feed");
            num(ui, "Speed", &mut g.speed, 10.0, " rpm", "");
            ui.label("Surface");
            ui.label(format!("Z{}, centre X{} Y{}", gcode::fmt(g.z), gcode::fmt(g.origin[0]), gcode::fmt(g.origin[1])));
            ui.end_row();
        }
        OpKind::Thread(t) => {
            let g = &mut t.group;
            ui.label("Thread");
            let before = g.thread;
            egui::ComboBox::from_id_salt(("step_thread", i)).selected_text(g.thread.name()).show_ui(ui, |ui| {
                for th in ThreadSize::ALL {
                    ui.selectable_value(&mut g.thread, th, th.name());
                }
            });
            if g.thread != before && !g.cutter.fits(g.thread) {
                g.cutter = Cutter::default_for(cutters, g.thread);
            }
            ui.end_row();
            num(ui, "Hole start Z", &mut g.start_z, 0.1, " mm", "All hole geometry is below this Z (default: top of the hole)");
            num(ui, "Thread length", &mut g.length, 0.1, " mm", "Hole depth = thread length + 1 pitch");
            num(ui, "Descent angle", &mut g.ramp_angle, 0.1, "°", "Helical descent angle for hole milling");
            ui.label("Milling cutter");
            egui::ComboBox::from_id_salt(("step_thread_cutter", i)).selected_text(format!("T{} {}", g.cutter.tool, g.cutter.name())).show_ui(ui, |ui| {
                for &c in cutters {
                    ui.add_enabled_ui(c.fits(g.thread), |ui| {
                        ui.selectable_value(&mut g.cutter, c, format!("T{} {}", c.tool, c.name())).on_disabled_hover_text("cutter must be smaller than the hole diameter");
                    });
                }
            });
            ui.end_row();
            ui.label("Locations (x, y)");
            ui.add(egui::TextEdit::multiline(&mut g.locations).desired_rows(3).desired_width(150.0).code_editor().hint_text("x, y"))
                .on_hover_text("Taken from the selected holes; re-taken when the model is moved");
            ui.end_row();
            ui.label("Hole");
            ui.label(format!(
                "Ø{} × {} deep, bottom Z{}, pitch {}",
                gcode::fmt(g.thread.hole_dia()),
                gcode::fmt(g.hole_depth()),
                gcode::fmt(g.start_z - g.hole_depth()),
                gcode::fmt(g.thread.pitch())
            ));
            ui.end_row();
        }
        OpKind::Omit(m) => {
            let mut gone = None;
            for (k, f) in m.fills.iter().enumerate() {
                ui.label(format!("Area {}", k + 1));
                ui.horizontal(|ui| {
                    let c = f.outer.iter().flatten().fold([0.0, 0.0, 0.0], |a, p| [a[0] + p[0], a[1] + p[1], a[2] + 1.0]);
                    ui.label(format!("at X{} Y{}, filled Z{} to Z{}", gcode::fmt(c[0] / c[2].max(1.0)), gcode::fmt(c[1] / c[2].max(1.0)), gcode::fmt(f.bottom), gcode::fmt(f.top)));
                    if ui.small_button("🗑").on_hover_text("Stop omitting this area").clicked() {
                        gone = Some(k);
                    }
                });
                ui.end_row();
            }
            if let Some(k) = gone {
                m.fills.remove(k);
            }
            if m.fills.is_empty() {
                ui.weak("No areas: right-click a pocket, hole or step and choose Omit area");
                ui.end_row();
            }
        }
        OpKind::Tab(t) => {
            ui.label("Position");
            egui::ComboBox::from_id_salt(("tab_z", i)).selected_text(t.z_at.label()).show_ui(ui, |ui| {
                for z in t.z_choices() {
                    let hover = match z {
                        stepmill::TabZ::Bottom(_) => "Up from the edge it was put on",
                        stepmill::TabZ::Line(_) => "Centred on the centre line of the cylinder it was put on",
                        stepmill::TabZ::PartCentre => "Centred half way up the part",
                        stepmill::TabZ::PartBase => "Up from the bottom of the part",
                    };
                    ui.selectable_value(&mut t.z_at, z, z.label()).on_hover_text(hover);
                }
            })
            .response
            .on_hover_text("The tab's height: the cutter lifts over everything in the tab's outline below its top");
            ui.end_row();
            num(ui, "Z height", &mut t.z_height, 0.05, " mm", "The tab's height (centred on a centre line, up from an edge or the base)");
            num(ui, "Width", &mut t.width, 0.1, " mm", "Along the edge");
            num(ui, "Depth", &mut t.depth, 0.1, " mm", "Across the edge");
            ui.label("Tab");
            ui.label(format!("X{} Y{}, Z{} to Z{}", gcode::fmt(t.center[0]), gcode::fmt(t.center[1]), gcode::fmt(t.center[2]), gcode::fmt(t.top())));
            ui.end_row();
            let mut deg = t.angle.to_degrees();
            num(ui, "Direction", &mut deg, 0.5, "°", "Tangent of the edge at the clicked point");
            t.angle = deg.to_radians();
        }
        OpKind::Register(r) => {
            use stepmill::RegisterStyle;
            ui.label("Type");
            let mut style = r.style;
            egui::ComboBox::from_id_salt(("register_style", i)).selected_text(r.style.name()).show_ui(ui, |ui| {
                for k in RegisterStyle::ALL {
                    ui.selectable_value(&mut style, k, k.name()).on_hover_text(k.hover());
                }
            });
            if style != r.style {
                r.set_style(style);
            }
            ui.end_row();
            cutter_combo(ui, i, &mut r.cutter, cutters);
            let holes = r.style == RegisterStyle::Holes;
            if holes {
                num(ui, "Hole Ø", &mut r.dia, 0.05, " mm", "Bored with a helix, then a flat revolution at the bottom");
                num(ui, "Spacing X", &mut r.width, 1.0, " mm", "Centre to centre in X");
                num(ui, "Spacing Y", &mut r.length, 1.0, " mm", "Centre to centre in Y");
            } else {
                num(ui, "Size X", &mut r.width, 1.0, " mm", "The rectangle the stock is cut to: the tool runs outside it (default: the part's size rounded up to the next 10 mm). The stock grows to take it");
                num(ui, "Size Y", &mut r.length, 1.0, " mm", "The rectangle the stock is cut to: the tool runs outside it (default: the part's size rounded up to the next 10 mm). The stock grows to take it");
            }
            ui.label("Centre");
            ui.horizontal(|ui| {
                ui.add(egui::DragValue::new(&mut r.centre[0]).speed(0.5).max_decimals(3).prefix("X "));
                ui.add(egui::DragValue::new(&mut r.centre[1]).speed(0.5).max_decimals(3).prefix("Y "));
            })
            .response
            .on_hover_text("Middle of the rectangle (model coordinates; default: the stock centre)");
            ui.end_row();
            num(ui, "Start Z", &mut r.start_z, 0.1, " mm", "Top of the cut (default: the stock top)");
            num(ui, "Bottom Z", &mut r.z, 0.1, " mm", "Bottom of the cut (default: through the stock by the overcut)");
            num(ui, "Ramp angle", &mut r.ramp_angle, 0.1, "°", if holes { "Helix descent angle" } else { "Angle the tool ramps down at along the cut" });
            if holes {
                ui.label("Holes");
                ui.label(r.holes().iter().map(|h| format!("({}, {})", gcode::fmt(h[0]), gcode::fmt(h[1]))).collect::<Vec<_>>().join(" "));
                ui.end_row();
            } else {
                num(ui, "Depth per pass", &mut r.depth_per_pass, 0.05, " mm", "");
                num(ui, "Feed", &mut r.feed, 1.0, " mm/min", "");
            }
            if r.style == RegisterStyle::TabbedRectangle {
                num(ui, "Tab width", &mut r.tab_width, 0.1, " mm", "Along the cut (default 1)");
                num(ui, "Tab height", &mut r.tab_height, 0.1, " mm", "Up from the tab bottom (default 1)");
                num(ui, "Tab depth", &mut r.tab_depth, 0.1, " mm", "Across the cut; at least the cutter Ø (default 10)");
                num(ui, "Tab bottom Z", &mut r.tab_z, 0.1, " mm", "Where the tabs stand (default: the stock bottom)");
                ui.label("Tabs");
                ui.label(format!("4, middle of each side, Z{} to Z{}", gcode::fmt(r.tab_z), gcode::fmt(r.tab_z + r.tab_height)));
                ui.end_row();
            }
        }
        OpKind::Manual(m) => {
            let flat = m.flat();
            let tools: std::collections::BTreeSet<u32> = manual::analyze(&flat.lines, &Settings::default(), None, [0.0; 3]).tool.into_iter().flatten().collect();
            ui.label("Code");
            ui.label(format!(
                "{} lines{}",
                flat.lines.len(),
                if tools.is_empty() { String::new() } else { format!(", tools {}", tools.iter().map(|t| format!("T{t}")).collect::<Vec<_>>().join(" ")) }
            ));
            ui.end_row();
        }
    });
}

#[cfg(test)]
mod tests {
    #[test]
    fn app_icon_loads() {
        let i = app_icon();
        assert_eq!((i.width, i.height, i.rgba.len()), (256, 256, 256 * 256 * 4));
    }

    #[test]
    fn output_files_are_named_after_the_step_file() {
        let mut app = StepCamApp::default();
        assert_eq!(app.output_stem(), "step");
        app.step_gcode_path = "out/step.nc".into();
        app.job.step.step_path = "/parts/bracket.step".into();
        app.name_outputs(true);
        assert_eq!(app.step_gcode_path, std::path::Path::new("out").join("bracket.nc").to_string_lossy());
        assert_eq!(app.job_path, "bracket.stepcam.json");
        // loading a job keeps its own file name
        app.job_path = "jobs/mine.stepcam.json".into();
        app.job.step.step_path = "cyl.STEP".into();
        app.name_outputs(false);
        assert_eq!((app.step_gcode_path.as_str(), app.job_path.as_str()), (std::path::Path::new("out").join("cyl.nc").to_str().unwrap(), "jobs/mine.stepcam.json"));
        // nested: the grid, or the count of copies placed by hand
        let mut n = nest::Nest { cols: 3, rows: 2, ..Default::default() };
        n.copies = vec![Default::default(); 6];
        assert_eq!(nest_file_name("bracket", &n), "bracket-nested3x2.nc");
        n.copies.pop();
        assert_eq!(nest_file_name("bracket", &n), "bracket-nested5.nc");
    }

    #[test]
    fn simulator_stock_takes_in_registration_holes() {
        use std::time::Duration;
        let stock = ([0.0, 0.0, -3.0], [10.0, 10.0, 0.0]);
        let r = stepmill::RegisterOp { cutter: Cutter::C3x17, centre: [5.0, 5.0], start_z: 0.0, z: -3.5, ..Default::default() };
        let job = stepmill::StepJob { ops: vec![StepOp { enabled: true, kind: OpKind::Register(r.clone()) }], ..Default::default() };
        let ext = stepmill::register_extent(&job, &[stepmill::Placed::default()], SHEET_MARGIN).unwrap();
        assert_eq!(ext, ([-52.0, -52.0], [62.0, 62.0]));
        let (grown, fill) = sim_sheet(Some(stock), Some(ext));
        let (lo, hi) = grown.unwrap();
        assert_eq!((lo, hi), ([-52.0, -52.0, -3.0], [62.0, 62.0, 0.0]));
        assert_eq!(fill.len(), 8);
        // inside the stock: unchanged
        assert_eq!(sim_sheet(Some(stock), Some(([1.0, 1.0], [9.0, 9.0]))), (Some(stock), vec![]));
        let s = Settings { safe_z: 10.0, ..Default::default() };
        let code = stepmill::generate(&job, &s).unwrap();
        // box stock and a stock model (just its top) filled out by the ring
        let model_top = vec![[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 10.0, 0.0]], [[0.0, 0.0, 0.0], [10.0, 10.0, 0.0], [0.0, 10.0, 0.0]]];
        for tris in [None, Some([model_top.clone(), fill.clone()].concat())] {
            let mut sim = sim::Sim::new(sim::Program::parse(&code, &s), lo, hi, 600);
            if let Some(t) = &tris {
                sim = sim.with_stock(t);
            }
            while !sim.seek(f64::INFINITY, Duration::from_secs(10)) {}
            let m = &sim.map;
            let z = |x: f64, y: f64| m.z[((y - m.y0) / m.cell) as usize * m.nx + ((x - m.x0) / m.cell) as usize];
            for h in r.holes() {
                assert!(z(h[0], h[1]) <= -3.0 + 1e-3, "hole at {h:?} not cut: {}", z(h[0], h[1]));
                // material round it
                assert_eq!(z(h[0] + 4.0, h[1]), 0.0);
            }
        }
    }

    #[test]
    fn mill_tabs_on_level_cylinders() {
        // testdata/cylinder.py: Ø5 along Y, 20 long, centre line at Z0
        let m = step::load("testdata/cylinder.step").unwrap();
        let fi = m.faces.iter().position(|f| f.cyl.is_some() && !f.planar).unwrap();
        let c = m.faces[fi].cyl.unwrap();
        assert!(level_axis(&c).is_some() && !c.hole);
        let s = Settings::default();
        let mut t = cylinder_tab(&c, [-3.0, -7.0, 1.0], &s).unwrap();
        // on the clicked side, at the clicked place along it, on the centre line
        assert!((t.center[0] + 2.5).abs() < 1e-6 && (t.center[1] + 7.0).abs() < 1e-6, "{:?}", t.center);
        assert!((t.angle.sin().abs() - 1.0).abs() < 1e-9, "along the cylinder (Y)");
        assert!((t.center[2] + s.tab_height / 2.0).abs() < 1e-9 && (t.top() - s.tab_height / 2.0).abs() < 1e-9);
        // moved to the part's base and centre, and back
        t.z_at = stepmill::TabZ::PartBase;
        t.place_z(Some((m.min[2], m.max[2])));
        assert!((t.center[2] + 2.5).abs() < 1e-6);
        t.z_at = stepmill::TabZ::PartCentre;
        t.z_height = 2.0;
        t.place_z(Some((m.min[2], m.max[2])));
        assert!((t.center[2] + 1.0).abs() < 1e-6 && (t.top() - 1.0).abs() < 1e-6);
        t.z_at = t.own_z;
        t.place_z(Some((m.min[2], m.max[2])));
        assert!((t.center[2] + 1.0).abs() < 1e-6, "centred on the cylinder's centre line");
        // vertical cylinders get none
        let mut up = c;
        up.axis = [0.0, 0.0, 1.0];
        assert!(cylinder_tab(&up, [0.0; 3], &s).is_none());
    }

    #[test]
    fn edge_tabs_keep_their_height_when_moved_back() {
        let mut t = MillTab { center: [1.0, 2.0, -4.0], ..Default::default() };
        // older jobs: the tab's Z as it is
        t.place_z(Some((-10.0, 0.0)));
        assert_eq!(t.own_z, stepmill::TabZ::Bottom(-4.0));
        t.z_at = stepmill::TabZ::PartBase;
        t.place_z(Some((-10.0, 0.0)));
        assert_eq!(t.center[2], -10.0);
        t.z_at = t.own_z;
        t.place_z(Some((-10.0, 0.0)));
        assert_eq!(t.center[2], -4.0);
    }

    #[test]
    fn command_line_model_switch() {
        let a = |v: &[&str]| parse_args(&v.iter().map(|s| s.to_string()).collect::<Vec<_>>());
        let step = "testdata/b.step";
        let full = std::fs::canonicalize(step).unwrap().to_string_lossy().into_owned();
        assert_eq!(a(&["-model", step]), Ok((None, Some(full.clone()))));
        assert_eq!(a(&["j.json", "--model", step]), Ok((Some("j.json".into()), Some(full.clone()))));
        assert_eq!(a(&[&format!("-model={step}")]), Ok((None, Some(full.clone()))));
        assert_eq!(a(&[step]), Ok((None, Some(full))));
        assert_eq!(a(&["j.json"]), Ok((Some("j.json".into()), None)));
        assert!(a(&["-model"]).unwrap_err().contains("needs"));
        assert!(a(&["-model", "nope.step"]).unwrap_err().contains("no STEP file"));
        assert!(a(&["-x"]).is_err());
    }

    use super::*;
    use std::f64::consts::FRAC_PI_2;

    #[test]
    fn new_ops_take_the_settings_defaults() {
        let m = step::parse_model(include_str!("../testdata/pocket_block.step")).unwrap();
        let stock = stepmill::Stock { x: 4.0, y: 4.0, z: 1.0, ..Default::default() }.bounds(m.min, m.max);
        let top = m.faces.iter().position(|f| f.is_up_horizontal() && f.z().abs() < 1e-6).unwrap();
        let s = Settings::default();
        let (r, f) = (rough_op(&m, stock, &s), face_op(&m, top, 1.0, &s));
        assert_eq!((r.strategy, r.stepover_pct, r.facing, f.pattern), (Strategy::Standard, 40.0, stepmill::FacingPattern::Zigzag, stepmill::FacingPattern::Zigzag));
        let t = mill_tab(&m, 0, [0.0; 3], 0.0, &s);
        assert_eq!((t.z_height, t.width), (1.0, 1.5));
        assert_eq!((s.origin_xy, s.origin_z), (OriginXY::BottomLeft, OriginZ::StockTop));
        // overcut 0.5 below the bottom on new Rough and Profile ops, not Finish
        assert_eq!((r.overcut_z, r.final_z()), (0.5, m.min[2] - 0.5));
        assert_eq!(finish_op(&m, stock, &s).overcut_z, 0.0);
        let e = (0..m.edges.len()).find_map(|e| edge_profile(&m, e, stock.1[2], &s).ok()).unwrap();
        assert_eq!((e.overcut_z, e.final_z()), (0.5, e.z - 0.5));
        let s = Settings { rough_strategy: Strategy::Adaptive, face_pattern: stepmill::FacingPattern::Spiral, ..Default::default() };
        let (r, f) = (rough_op(&m, stock, &s), face_op(&m, top, 1.0, &s));
        assert_eq!((r.strategy, r.stepover_pct, r.facing, f.pattern), (Strategy::Adaptive, 20.0, stepmill::FacingPattern::Spiral, stepmill::FacingPattern::Spiral));
        // older settings files without them
        let old: Settings = serde_json::from_str("{}").unwrap();
        assert_eq!((old.rough_strategy, old.face_pattern, old.tab_width), (Strategy::Standard, stepmill::FacingPattern::Zigzag, 1.5));
    }

    fn block() -> step::Model {
        step::parse_model(include_str!("../testdata/pocket_block.step")).unwrap()
    }

    #[test]
    fn set_z_moves_ops_with_model() {
        let raw = block();
        let floor = raw.faces.iter().position(|f| f.is_up_horizontal() && (f.z() + 4.0).abs() < 1e-9).unwrap();
        let mut ops = vec![
            StepOp { enabled: true, kind: OpKind::Pocket(PocketOp { face_id: floor, z: -4.0, start_z: 0.0, ..Default::default() }) },
            StepOp { enabled: true, kind: OpKind::Tab(MillTab { center: [0.0, 20.0, -10.0], angle: FRAC_PI_2, ..Default::default() }) },
        ];
        let old = step::Placement::default();
        let new = old.translated([0.0, 0.0, 10.0]); // bottom of the block to Z0
        let model = raw.transformed(&new);
        assert!(refresh_ops(&mut ops, &model, &old, &new).is_empty());
        let OpKind::Pocket(p) = &ops[0].kind else { panic!() };
        assert!((p.z - 6.0).abs() < 1e-9 && (p.start_z - 10.0).abs() < 1e-9 && p.outer.len() >= 4);
        let OpKind::Tab(t) = &ops[1].kind else { panic!() };
        assert!(t.center[2].abs() < 1e-9 && (t.angle - FRAC_PI_2).abs() < 1e-9);
        assert!((model.min[2]).abs() < 1e-9 && (model.max[2] - 10.0).abs() < 1e-9);
    }

    #[test]
    fn lay_flat_on_side_disables_top_ops() {
        let raw = block();
        let side = raw.faces.iter().position(|f| f.planar && (f.normal[1] + 1.0).abs() < 1e-9).unwrap();
        let top = raw.faces.iter().position(|f| f.is_up_horizontal() && f.z().abs() < 1e-9).unwrap();
        let old = step::Placement::default();
        let new = old.rotated(&step::rotation_to_down(raw.faces[side].normal));
        let model = raw.transformed(&new);
        assert!((model.faces[side].normal[2] + 1.0).abs() < 1e-9);
        // block is now 40 tall, 10 deep
        assert!(((model.max[2] - model.min[2]) - 40.0).abs() < 1e-9);
        let mut ops = vec![StepOp { enabled: true, kind: OpKind::Face(FaceOp { face_id: top, ..Default::default() }) }];
        assert_eq!(refresh_ops(&mut ops, &model, &old, &new).len(), 1);
        assert!(!ops[0].enabled);
    }

    #[test]
    fn edge_ops_get_depth_from_walls() {
        let m = block();
        // pocket rim edge at Z0 (x=15 side) -> pocket floor -4
        let rim = m.edges.iter().position(|e| !e.faces.is_empty() && e.pts.iter().all(|p| (p[0] - 15.0).abs() < 1e-9 && p[2].abs() < 1e-9)).unwrap();
        let (chain, closed) = m.edge_chain(rim);
        assert!(closed);
        let (outline, z) = chain_outline(&m, &chain).unwrap();
        assert_eq!(edge_depths(&m, &chain, z), (-4.0, 0.0));
        assert!(outline.len() >= 4);
        // part outline at Z0 -> bottom of the block
        let out = m.edges.iter().position(|e| !e.faces.is_empty() && e.pts.iter().all(|p| p[1].abs() < 1e-9 && p[2].abs() < 1e-9)).unwrap();
        let (chain, _) = m.edge_chain(out);
        assert_eq!(edge_depths(&m, &chain, 0.0), (-10.0, 0.0));
        // free wire -> 1 mm deep
        let free = m.edges.iter().position(|e| e.faces.is_empty()).unwrap();
        let (chain, closed) = m.edge_chain(free);
        assert!(!closed);
        assert_eq!(edge_depths(&m, &chain, 0.0), (-1.0, 0.0));
    }
}

#[cfg(test)]
mod rapid_tests {
    use super::*;

    #[test]
    fn step_rapid_plane_above_stock_or_part() {
        let mut app = StepCamApp::default();
        app.step_raw = Some(step::parse_model(include_str!("../testdata/pocket_block.step")).unwrap());
        app.step_model = app.step_raw.clone();
        assert_eq!(app.job.step.rapid_above, 10.0);
        // part top Z0, stock = part
        assert!((app.step_settings().safe_z - 10.0).abs() < 1e-9);
        app.job.step.stock = stepmill::Stock { x: 0.0, y: 0.0, z: 3.0, offset: true, ..Default::default() };
        assert!((app.step_settings().safe_z - 13.0).abs() < 1e-9);
        // absolute stock thinner than the part: the part top counts
        app.job.step.stock = stepmill::Stock { x: 60.0, y: 40.0, z: 5.0, offset: false, ..Default::default() };
        app.job.step.rapid_above = 4.0;
        assert!((app.step_settings().safe_z - 4.0).abs() < 1e-9);
        // thread milling rapid plane is untouched
        assert!((app.job.settings.safe_z - 10.0).abs() < 1e-9);
    }
}

#[cfg(test)]
mod thread_tests {
    use super::*;

    /// The sample block with its Ø8 hole made Ø5 (M6 tap drill).
    fn block() -> step::Model {
        let src = include_str!("../testdata/pocket_block.step")
            .replace("CIRCLE('',#4,4.000000)", "CIRCLE('',#4,2.500000)")
            .replace("CIRCLE('',#10,4.000000)", "CIRCLE('',#10,2.500000)")
            .replace("CIRCLE('',#9,4.000000)", "CIRCLE('',#9,2.500000)")
            .replace("CYLINDRICAL_SURFACE('',#318,4.000000)", "CYLINDRICAL_SURFACE('',#318,2.500000)")
            .replace("(56.000000,32.000000,", "(54.500000,32.000000,");
        step::parse_model(&src).unwrap()
    }

    #[test]
    fn finds_the_blind_hole_and_makes_a_thread_item() {
        let m = block();
        let cyl = m.faces.iter().position(|f| f.cyl.is_some()).unwrap();
        let c = m.faces[cyl].cyl.unwrap();
        assert!(c.hole && c.vertical() && (c.r - 2.5).abs() < 1e-9);
        assert!(!m.faces[cyl].tris.is_empty(), "hole wall should be meshed");
        let holes = holes_of(&m, &coaxial_faces(&m, cyl));
        assert_eq!(holes.len(), 1);
        let h = &holes[0];
        assert!((h.x - 52.0).abs() < 1e-6 && (h.y - 32.0).abs() < 1e-6 && (h.top - 0.0).abs() < 1e-6 && (h.bottom + 3.0).abs() < 1e-6, "{h:?}");
        assert!(h.blind);
        let s = Settings::default();
        let ops = thread_ops(&holes, &s);
        assert_eq!(ops.len(), 1);
        let g = &ops[0].group;
        // Ø5 is the M6 tap drill; blind: thread + 1 pitch = modelled depth
        assert_eq!(g.thread, ThreadSize::M6);
        assert!((g.length - (3.0 - ThreadSize::M6.pitch())).abs() < 1e-9 && g.start_z.abs() < 1e-9);
        assert_eq!(g.parse_locations().unwrap(), vec![(52.0, 32.0)]);
        assert!(g.cutter.fits(ThreadSize::M6));
    }

    #[test]
    fn thread_item_bores_and_threads_in_step_program() {
        let m = block();
        let cyl = m.faces.iter().position(|f| f.cyl.is_some()).unwrap();
        let s = Settings { safe_z: 10.0, ..Default::default() };
        let op = thread_ops(&holes_of(&m, &[cyl]), &s).remove(0);
        let mill = s.thread_mill(op.group.thread).tool;
        let cutter = op.group.cutter.tool;
        let job = StepJob { ops: vec![StepOp { enabled: true, kind: OpKind::Thread(op) }], ..Default::default() };
        let code = stepmill::generate(&job, &s).unwrap();
        let bore = code.find(&format!("T{cutter} M6")).expect("no end mill change");
        let thread = code.find(&format!("T{mill} M6")).expect("no thread mill change");
        assert!(bore < thread);
        assert!(code.contains("(bore M6 hole X52 Y32") && code.contains("(thread M6x1 X52 Y32"), "{code}");
        assert!(code.contains("G3 "));
        // deepest point is the modelled hole floor
        let tp = toolpath::parse(&code);
        let lo = tp.paths.iter().flat_map(|p| p.pts.iter()).map(|p| p[2]).fold(f32::INFINITY, f32::min);
        assert!((lo + 3.0).abs() < 1e-4, "{lo}");
    }

    #[test]
    fn thread_item_follows_model_moves() {
        let raw = block();
        let cyl = raw.faces.iter().position(|f| f.cyl.is_some()).unwrap();
        let s = Settings::default();
        let mut ops = vec![StepOp { enabled: true, kind: OpKind::Thread(thread_ops(&holes_of(&raw, &[cyl]), &s).remove(0)) }];
        let old = step::Placement::default();
        let new = old.translated([5.0, -2.0, 10.0]);
        assert!(refresh_ops(&mut ops, &raw.transformed(&new), &old, &new).is_empty());
        let OpKind::Thread(t) = &ops[0].kind else { panic!() };
        assert_eq!(t.group.parse_locations().unwrap(), vec![(57.0, 30.0)]);
        assert!((t.group.start_z - 10.0).abs() < 1e-9);
        // lay it on its side: the hole is horizontal, the item is disabled
        let side = raw.faces.iter().position(|f| f.planar && (f.normal[1] + 1.0).abs() < 1e-9).unwrap();
        let rot = old.rotated(&step::rotation_to_down(raw.faces[side].normal));
        assert_eq!(refresh_ops(&mut ops, &raw.transformed(&rot), &old, &rot).len(), 1);
        assert!(!ops[0].enabled);
    }
}

#[cfg(test)]
mod hole_filter_tests {
    use super::*;

    fn hole(dia: f64, sectors: u64) -> Hole {
        Hole { x: 0.0, y: 0.0, dia, top: 0.0, bottom: -6.0, blind: true, faces: vec![0], sectors }
    }

    #[test]
    fn only_full_holes_of_a_thread_size() {
        let full = (1u64 << 36) - 1;
        assert!(hole_problem(&hole(5.0, full)).is_none()); // M6 tap drill
        assert!(hole_problem(&hole(3.0, full)).is_none()); // M3 major
        assert_eq!(thread_for(4.2), Some(ThreadSize::M5));
        assert!(hole_problem(&hole(29.0, full)).is_some()); // big bore
        assert!(hole_problem(&hole(5.0, (1u64 << 9) - 1)).is_some()); // 90 degree fillet
        let s = Settings::default();
        assert!(thread_ops(&[hole(29.0, full), hole(5.0, 0b1111)], &s).is_empty());
        assert_eq!(thread_ops(&[hole(5.0, full), hole(2.5, full)], &s).len(), 2); // M6 and M3 items
    }
}

#[cfg(test)]
mod alike_tests {
    use super::*;

    /// Two Ø5 x 6 blind holes, one Ø5 x 4 and one Ø3 x 6 hole, as faces of a
    /// minimal model (wall cylinders plus a floor under each).
    fn model() -> step::Model {
        let mut m = step::Model::default();
        let mut add = |x: f64, y: f64, r: f64, depth: f64| {
            let circle = |z: f64| (0..72).map(|i| {
                let a = std::f64::consts::TAU * i as f64 / 72.0;
                [x + r * a.cos(), y + r * a.sin(), z]
            }).collect::<Vec<_>>();
            let (e_top, e_bot) = (m.edges.len(), m.edges.len() + 1);
            let wall = m.faces.len();
            m.edges.push(step::Edge { pts: circle(0.0), faces: vec![wall] });
            m.edges.push(step::Edge { pts: circle(-depth), faces: vec![wall, wall + 1] });
            let lp = |e: usize, pts: Vec<[f64; 3]>| step::Loop { outer: true, edges: vec![e], pts };
            m.faces.push(step::Face {
                planar: false,
                normal: [0.0; 3],
                origin: [x, y, 0.0],
                loops: vec![lp(e_top, circle(0.0)), lp(e_bot, circle(-depth))],
                tris: vec![],
                cyl: Some(step::Cyl { origin: [x, y, 0.0], axis: [0.0, 0.0, 1.0], r, hole: true }),
            });
            // floor facing up: blind
            m.faces.push(step::Face { planar: true, normal: [0.0, 0.0, 1.0], origin: [x, y, -depth], loops: vec![lp(e_bot, circle(-depth))], tris: vec![], cyl: None });
            wall
        };
        add(10.0, 10.0, 2.5, 6.0);
        add(30.0, 10.0, 2.5, 6.0);
        add(50.0, 10.0, 2.5, 4.0);
        add(70.0, 10.0, 1.5, 6.0);
        m
    }

    #[test]
    fn finds_alike_holes_and_skips_threaded_ones() {
        let m = model();
        let (holes, done) = alike_holes(&m, 0, &[]);
        assert_eq!(done, 0);
        let mut at: Vec<(f64, f64)> = holes.iter().map(|h| (h.x, h.y)).collect();
        at.sort_by(|a, b| a.0.total_cmp(&b.0));
        assert_eq!(at, vec![(10.0, 10.0), (30.0, 10.0)]);
        let ops = thread_ops(&holes, &Settings::default());
        assert_eq!(ops.len(), 1);
        assert_eq!(ops[0].group.parse_locations().unwrap().len(), 2);
        // once threaded, right-clicking either hole finds nothing new
        let list = vec![StepOp { enabled: true, kind: OpKind::Thread(ops[0].clone()) }];
        let (again, done) = alike_holes(&m, 2, &list);
        assert!(again.is_empty() && done == 2);
        // the Ø3 hole is alike only to itself
        let (small, _) = alike_holes(&m, 6, &[]);
        assert_eq!(small.len(), 1);
        assert_eq!(thread_ops(&small, &Settings::default())[0].group.thread, ThreadSize::M3);
    }
}

#[cfg(test)]
mod engrave_place_tests {
    use super::*;

    #[test]
    fn engraving_starts_at_the_click_and_view_angle() {
        let m = step::parse_model(include_str!("../testdata/pocket_block.step")).unwrap();
        let top = m.faces.iter().position(|f| f.is_up_horizontal() && f.z().abs() < 1e-9).unwrap();
        let f = &m.faces[top];
        let c = face_center(f);
        let g = new_engrave(top, f, Some([c[0] + 7.25, c[1] - 3.5, 0.0]), 270.0);
        assert!((g.x - 7.25).abs() < 1e-9 && (g.y + 3.5).abs() < 1e-9 && g.angle == 270.0);
        // the text's anchor is the clicked point
        // (an H: its left stem starts right at the baseline start)
        let p = engrave::text_paths(&EngraveOp { text: "H".into(), h_align: engrave::HAlign::Left, v_align: engrave::VAlign::Bottom, ..g.clone() }).unwrap();
        let near = p.iter().flatten().map(|q| (q[0] - (c[0] + 7.25)).hypot(q[1] - (c[1] - 3.5))).fold(f64::INFINITY, f64::min);
        assert!(near < 1.0, "text starts {near} mm from the click"); // the font side bearing
        // no click point: the surface centre
        let g = new_engrave(top, f, None, 0.0);
        assert!(g.x == 0.0 && g.y == 0.0);
    }
}

#[cfg(test)]
mod origin_pick_tests {
    use super::*;

    #[test]
    fn straight_edges_report_their_axis() {
        let m = step::parse_model(include_str!("../testdata/pocket_block.step")).unwrap();
        let axes: Vec<Option<usize>> = m.edges.iter().map(edge_axis).collect();
        for k in 0..3 {
            assert!(axes.contains(&Some(k)), "no edge along axis {k}");
        }
        // the round hole's edges are not straight
        assert!(axes.contains(&None));
        let e = step::Edge { pts: vec![[0.0, 0.0, 0.0], [1.0, 1.0, 0.0]], faces: vec![] };
        assert_eq!(edge_axis(&e), None, "diagonal");
        let bent = step::Edge { pts: vec![[0.0, 0.0, 0.0], [1.0, 0.1, 0.0], [2.0, 0.0, 0.0]], faces: vec![] };
        assert_eq!(edge_axis(&bent), None, "not straight");
    }

    #[test]
    fn origin_follows_the_stock_and_shifts_the_step_toolpath_back() {
        let mut app = StepCamApp::default();
        let m = step::parse_model(include_str!("../testdata/pocket_block.step")).unwrap();
        app.step_model = Some(m.clone());
        app.step_raw = Some(m);
        app.add_rough_op();
        app.regenerate_step_if_changed();
        let plain = (app.step_toolpath.min, app.step_toolpath.max);
        app.job.step.origin.xy = OriginXY::TopRight;
        app.job.step.origin.z = OriginZ::StockBase;
        app.regenerate_step_if_changed();
        let (lo, hi) = app.stock_box().unwrap();
        assert_eq!(app.job.step.origin.at, [hi[0], hi[1], lo[2]]);
        // the G-code changed, the view did not
        // the rapid plane is written relative to Z0 = stock base
        assert!(app.step_gcode.contains(&format!("G0 Z{}", gcode::fmt(app.step_settings().safe_z - lo[2]))));
        for k in 0..3 {
            assert!((app.step_toolpath.min[k] - plain.0[k]).abs() < 1e-3 && (app.step_toolpath.max[k] - plain.1[k]).abs() < 1e-3);
        }
        app.menu_action(MenuAction::SetOrigin(Some(1.5), None, None));
        assert_eq!(app.job.step.origin.xy, OriginXY::Custom);
        assert_eq!(app.job.step.origin.at[0], 1.5);
        app.menu_action(MenuAction::OriginModes(Some(OriginXY::Center), None));
        assert_eq!(app.job.step.origin.at[0], (lo[0] + hi[0]) / 2.0);
    }
}

#[cfg(test)]
mod migrate_tests {
    use super::*;

    #[test]
    fn old_thread_groups_become_thread_items_that_generate() {
        let old = r#"{"groups": [{"thread": "M4", "start_z": 0.0, "ramp_angle": 3.0, "length": 6.0,
            "cutter": {"id": 3, "tool": 3, "dia": 2.0, "flute": 12.0}, "locations": "10, 10\n20, 10\n"}]}"#;
        let mut job: Job = serde_json::from_str(old).unwrap();
        job.normalize();
        assert_eq!(migrate_thread_groups(&mut job), 1);
        assert!(job.groups.is_empty());
        let OpKind::Thread(t) = &job.step.ops[0].kind else { panic!() };
        assert_eq!(t.group.parse_locations().unwrap(), vec![(10.0, 10.0), (20.0, 10.0)]);
        let s = Settings { safe_z: 10.0, ..job.settings.clone() };
        let code = stepmill::generate(&job.step, &s).unwrap();
        assert!(code.contains("T3 M6") && code.contains("T14 M6"), "{code}");
        // a model move leaves typed locations alone
        let m = step::parse_model(include_str!("../testdata/pocket_block.step")).unwrap();
        let p = step::Placement::default().translated([0.0, 0.0, 5.0]);
        let warn = refresh_ops(&mut job.step.ops, &m.transformed(&p), &step::Placement::default(), &p);
        assert!(warn.is_empty() && job.step.ops[0].enabled, "{warn:?}");
    }
}

#[cfg(test)]
mod regen_tests {
    use super::*;

    #[test]
    fn regenerating_reports_changes_so_the_frame_redraws() {
        let mut app = StepCamApp::default();
        let m = step::parse_model(include_str!("../testdata/pocket_block.step")).unwrap();
        app.step_model = Some(m.clone());
        app.step_raw = Some(m);
        app.add_rough_op();
        assert!(app.regenerate_step_if_changed());
        assert!(!app.regenerate_step_if_changed(), "nothing changed");
        let before = app.step_gcode.clone();
        // what typing a digit into the Stepover box does mid-frame
        if let OpKind::Rough(r) = &mut app.job.step.ops[0].kind {
            r.stepover_pct = 25.0;
        }
        assert!(app.regenerate_step_if_changed());
        assert_ne!(app.step_gcode, before);
    }
}

#[cfg(test)]
mod stock_model_tests {
    use super::*;

    #[test]
    fn the_stock_model_loads_follows_the_placement_and_drives_the_stock() {
        let mut app = StepCamApp::default();
        let m = step::parse_model(include_str!("../testdata/pocket_block.step")).unwrap();
        app.step_model = Some(m.clone());
        app.step_raw = Some(m);
        app.add_rough_op();
        app.regenerate_step_if_changed();
        // the part's own file as the stock, 2 mm up
        app.job.step.stock_model = stock::StockModel { path: "testdata/pocket_block.step".into(), shift: [0.0, 0.0, 2.0], ..Default::default() };
        app.regenerate_step_if_changed();
        let s = app.job.step.stock_shape.clone().expect("loaded");
        assert_eq!(app.stock_box(), Some((s.min, s.max)));
        assert!((s.max[2] - 2.0).abs() < 1e-9);
        // ops starting at the stock top follow it; the rough starts there
        let OpKind::Rough(r) = &app.job.step.ops[0].kind else { unreachable!() };
        assert!((r.start_z - 2.0).abs() < 1e-9, "{}", r.start_z);
        assert!(app.step_errors.is_empty(), "{:?}", app.step_errors);
        // moving the part moves the stock with it
        let pl = app.job.step.placement.translated([0.0, 0.0, -5.0]);
        app.apply_placement(pl, "moved");
        app.regenerate_step_if_changed();
        assert!((app.stock_box().unwrap().1[2] + 3.0).abs() < 1e-9);
        // a missing file: an error, the box again
        app.job.step.stock_model.path = "testdata/no-such.step".into();
        app.regenerate_step_if_changed();
        assert!(app.status_is_error && app.job.step.stock_shape.is_none());
        app.job.step.stock_model = Default::default();
        app.regenerate_step_if_changed();
        assert_eq!(app.stock_box(), Some(app.job.step.stock.bounds(app.step_model.as_ref().unwrap().min, app.step_model.as_ref().unwrap().max)));
    }
}

#[cfg(test)]
mod turn_and_warning_tests {
    use super::*;

    fn app() -> StepCamApp {
        let mut app = StepCamApp::default();
        let m = step::parse_model(include_str!("../testdata/pocket_block.step")).unwrap();
        app.step_model = Some(m.clone());
        app.step_raw = Some(m);
        app.apply_app_defaults_from(Settings::default());
        app
    }

    #[test]
    fn new_jobs_take_the_origin_defaults() {
        let mut app = app();
        app.add_rough_op();
        app.regenerate_step_if_changed();
        let (lo, hi) = app.stock_box().unwrap();
        assert_eq!((app.job.step.origin.xy, app.job.step.origin.z), (OriginXY::BottomLeft, OriginZ::StockTop));
        assert_eq!(app.job.step.origin.at, [lo[0], lo[1], hi[2]]);
    }

    #[test]
    fn turning_the_part_about_the_origin() {
        let mut app = app();
        app.job.step.origin.set(Some(10.0), Some(5.0), None);
        let before = app.step_model.as_ref().unwrap().clone();
        app.turn_part(90.0);
        let after = app.step_model.as_ref().unwrap();
        // 60 x 40 turned to 40 x 60, the origin point where it was
        let w = |m: &step::Model, k: usize| m.max[k] - m.min[k];
        assert!((w(after, 0) - w(&before, 1)).abs() < 1e-6 && (w(after, 1) - w(&before, 0)).abs() < 1e-6);
        let pl = app.job.step.placement;
        let p = pl.point([10.0, 5.0, 0.0]);
        assert!((p[0] - 10.0).abs() < 1e-9 && (p[1] - 5.0).abs() < 1e-9, "{p:?}");
        // (0, 0) goes to (10 + 5, 5 - 10): anticlockwise about (10, 5)
        let q = pl.point([0.0, 0.0, 0.0]);
        assert!((q[0] - 15.0).abs() < 1e-9 && (q[1] + 5.0).abs() < 1e-9, "{q:?}");
        app.turn_part(-90.0);
        assert!(app.job.step.placement.point([0.0, 0.0, 0.0]).iter().all(|v| v.abs() < 1e-9));
    }

    #[test]
    fn turning_the_stock() {
        let mut app = app();
        // offset box: the same block turned
        app.job.step.stock = stepmill::Stock { x: 4.0, y: 2.0, z: 1.0, offset: true, ..Default::default() };
        let (a, b) = app.stock_box().unwrap();
        app.turn_stock(-90.0);
        let (c, d) = app.stock_box().unwrap();
        assert!(((d[0] - c[0]) - (b[1] - a[1])).abs() < 1e-9 && ((d[1] - c[1]) - (b[0] - a[0])).abs() < 1e-9);
        app.turn_stock(45.0);
        assert!(app.status_is_error, "a box only turns in 90° steps");
        app.job.step.stock_model.path = "testdata/pocket_block.step".into();
        app.turn_stock(90.0);
        app.turn_stock(135.0);
        assert_eq!(app.job.step.stock_model.angle, -135.0);
        app.regenerate_step_if_changed();
        assert!(app.job.step.stock_shape.is_some());
    }

    #[test]
    fn tilting_the_part_and_stock_about_x_and_resetting() {
        let mut app = app();
        let before = app.step_model.as_ref().unwrap().clone();
        let w = |m: &step::Model, k: usize| m.max[k] - m.min[k];
        app.tilt_part(90.0);
        let after = app.step_model.as_ref().unwrap().clone();
        // Y and Z swap; X, the XY centre and the top stay
        assert!((w(&after, 0) - w(&before, 0)).abs() < 1e-6);
        assert!((w(&after, 1) - w(&before, 2)).abs() < 1e-6 && (w(&after, 2) - w(&before, 1)).abs() < 1e-6, "{:?} {:?}", after.min, after.max);
        for k in 0..2 {
            assert!(((after.min[k] + after.max[k]) - (before.min[k] + before.max[k])).abs() < 1e-6);
        }
        assert!((after.max[2] - before.max[2]).abs() < 1e-6);
        // the turn buttons' reset: back as in the file
        app.menu_action(MenuAction::ResetPlacement);
        assert_eq!(app.job.step.placement, step::Placement::default());
        // a box stock tilts in 90° steps: the same block, Y and Z sizes swapped
        app.job.step.stock = stepmill::Stock { x: 4.0, y: 2.0, z: 1.0, offset: true, ..Default::default() };
        let (a, b) = app.stock_box().unwrap();
        app.tilt_stock(90.0);
        let (c, d) = app.stock_box().unwrap();
        assert!(((d[1] - c[1]) - (b[2] - a[2])).abs() < 1e-9 && ((d[2] - c[2]) - (b[1] - a[1])).abs() < 1e-9);
        app.tilt_stock(30.0);
        assert!(app.status_is_error, "a box only tilts in 90° steps");
        // a stock model tilts by any angle: tilted 90°, its Y and Z sizes swap
        app.job.step.stock_model = stock::StockModel { path: "testdata/pocket_block.step".into(), ..Default::default() };
        app.regenerate_step_if_changed();
        let flat = app.job.step.stock_shape.clone().unwrap();
        app.tilt_stock(-90.0);
        assert_eq!(app.job.step.stock_model.tilt, -90.0);
        app.regenerate_step_if_changed();
        let up = app.job.step.stock_shape.clone().unwrap();
        let sz = |s: &stock::StockShape, k: usize| s.max[k] - s.min[k];
        assert!((sz(&up, 1) - sz(&flat, 2)).abs() < 1e-6 && (sz(&up, 2) - sz(&flat, 1)).abs() < 1e-6);
    }

    #[test]
    fn roughing_without_tabs_or_inside_only_warns() {
        let mut app = app();
        app.add_rough_op();
        let warn = |app: &StepCamApp| stepmill::op_warnings(&app.job.step.ops, &app.job.settings).iter().any(|(_, w)| w.contains("no mill tabs"));
        assert!(warn(&app));
        if let OpKind::Rough(r) = &mut app.job.step.ops[0].kind {
            r.inside_only = true;
        }
        assert!(!warn(&app));
        if let OpKind::Rough(r) = &mut app.job.step.ops[0].kind {
            r.inside_only = false;
        }
        let m = app.step_model.clone().unwrap();
        let e = m.edges.iter().position(|e| !e.faces.is_empty()).unwrap();
        app.job.step.ops.push(StepOp { enabled: true, kind: OpKind::Tab(mill_tab(&m, e, m.edges[e].pts[0], 0.0, &app.job.settings)) });
        assert!(!warn(&app));
    }
}
