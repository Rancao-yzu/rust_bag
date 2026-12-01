//! egui 图形界面：读取 topic、勾选字段、后台转换、进度和日志。

use std::collections::HashSet;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{channel, Receiver, Sender};
use std::sync::Arc;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use eframe::egui;

use crate::dump::{self, DumpOptions, DumpProgress, DumpSummary, TopicInfo};
use crate::msgdef;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Job {
    Idle,
    Scanning,
    Dumping,
}

enum Msg {
    ScanProgress(u64),
    ScanDone(Result<dump::ScanResult, String>),
    DumpProgress(DumpProgress),
    DumpDone(Result<DumpSummary, String>),
}

struct FieldRow {
    name: String,
    decl: String,
    depth: usize,
    is_leaf: bool,
    leaves: Vec<String>,
}

pub fn run(initial_bag: Option<String>, initial_out: Option<String>) -> Result<(), String> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([900.0, 780.0])
            .with_min_inner_size([720.0, 560.0]),
        ..Default::default()
    };
    eframe::run_native(
        "ROS bag 转换工具",
        options,
        Box::new(move |cc| {
            let mut app = App::new(cc);
            if let Some(out) = initial_out {
                app.out = out;
                app.out_auto = false;
            }
            if let Some(bag) = initial_bag {
                if Path::new(&bag).is_file() {
                    app.bag = bag;
                    app.start_scan();
                }
            }
            Ok(Box::new(app))
        }),
    )
    .map_err(|err| err.to_string())
}

struct App {
    bag: String,
    out: String,
    out_auto: bool,
    topics: Vec<TopicInfo>,
    selected: Option<usize>,
    rows: Vec<FieldRow>,
    selected_paths: HashSet<String>,
    max_msgs: u64,
    drop_blank: bool,
    job: Job,
    status: String,
    log: Vec<String>,
    summary: Option<DumpSummary>,
    tx: Sender<Msg>,
    rx: Receiver<Msg>,
    stop: Arc<AtomicBool>,
}

impl App {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
        install_fonts(&cc.egui_ctx);
        cc.egui_ctx.set_visuals(egui::Visuals::light());
        cc.egui_ctx.style_mut(|style| {
            style.spacing.item_spacing = egui::vec2(8.0, 6.0);
            style.spacing.button_padding = egui::vec2(10.0, 4.0);
        });
        let (tx, rx) = channel();
        App {
            bag: String::new(),
            out: String::new(),
            out_auto: true,
            topics: Vec::new(),
            selected: None,
            rows: Vec::new(),
            selected_paths: HashSet::new(),
            max_msgs: 0,
            drop_blank: true,
            job: Job::Idle,
            status: "就绪".to_string(),
            log: vec!["选择 bag 后点「读取 Topic」，再点「开始转换」。".to_string()],
            summary: None,
            tx,
            rx,
            stop: Arc::new(AtomicBool::new(false)),
        }
    }

    // ------------------------------------------------------------ 任务

    fn start_scan(&mut self) {
        let bag = self.bag.trim().to_string();
        if !Path::new(&bag).is_file() {
            self.log("请先选择有效的 bag 文件");
            return;
        }
        self.job = Job::Scanning;
        self.status = "读取 topic ...".to_string();
        self.summary = None;
        self.topics.clear();
        self.selected = None;
        self.rows.clear();
        self.selected_paths.clear();
        self.stop = Arc::new(AtomicBool::new(false));

        let tx = self.tx.clone();
        let stop = self.stop.clone();
        let path = PathBuf::from(bag);
        std::thread::spawn(move || {
            let mut last = 0;
            let result = dump::scan(&path, &stop, &mut |n| {
                if n - last >= 2000 {
                    last = n;
                    let _ = tx.send(Msg::ScanProgress(n));
                }
            });
            let _ = tx.send(Msg::ScanDone(result));
        });
    }

    fn start_dump(&mut self) {
        let Some(index) = self.selected else {
            self.log("请先选择一个 topic");
            return;
        };
        let bag = self.bag.trim().to_string();
        let out = self.out.trim().to_string();
        if !Path::new(&bag).is_file() {
            self.log("请先选择有效的 bag 文件");
            return;
        }
        if out.is_empty() {
            self.log("请填写输出文件路径");
            return;
        }
        if self.selected_paths.is_empty() {
            self.log("请至少勾选一个输出字段");
            return;
        }

        let all: HashSet<String> = self
            .rows
            .iter()
            .flat_map(|row| row.leaves.iter().cloned())
            .collect();
        let selected = if self.selected_paths.len() == all.len()
            && all.iter().all(|path| self.selected_paths.contains(path))
        {
            None
        } else {
            Some(self.selected_paths.clone())
        };

        let topic = self.topics[index].topic.clone();
        self.stop = Arc::new(AtomicBool::new(false));
        let opts = DumpOptions {
            bag: PathBuf::from(bag),
            topic,
            out: PathBuf::from(out),
            max_msgs: (self.max_msgs > 0).then_some(self.max_msgs),
            drop_blank: self.drop_blank,
            selected,
            start: None,
            end: None,
            stop: self.stop.clone(),
        };
        self.job = Job::Dumping;
        self.status = "转换中 ...".to_string();
        self.summary = None;
        self.log("开始转换");

        let tx = self.tx.clone();
        std::thread::spawn(move || {
            let result = dump::dump(&opts, &mut |p| {
                let _ = tx.send(Msg::DumpProgress(p.clone()));
            });
            let _ = tx.send(Msg::DumpDone(result));
        });
    }

    fn select_topic(&mut self, index: usize) {
        let Some(info) = self.topics.get(index).cloned() else {
            return;
        };
        self.selected = Some(index);
        self.rows.clear();
        self.selected_paths.clear();
        match msgdef::Defs::parse(&info.msg_type, &info.definition) {
            Ok(defs) => match msgdef::build_tree(&defs, &info.msg_type) {
                Ok(nodes) => {
                    push_rows(&nodes, 0, &mut self.rows);
                    for row in &self.rows {
                        for path in &row.leaves {
                            self.selected_paths.insert(path.clone());
                        }
                    }
                    self.log(format!(
                        "选中 {}（{}），{} 个字段",
                        info.topic,
                        info.msg_type,
                        self.rows.iter().filter(|row| row.is_leaf).count()
                    ));
                }
                Err(err) => self.log(format!("结构解析失败: {err}")),
            },
            Err(err) => self.log(format!("结构解析失败: {err}")),
        }
        if self.out_auto {
            self.out = default_csv(Path::new(&self.bag), &info.topic)
                .to_string_lossy()
                .into_owned();
        }
    }

    fn set_all_fields(&mut self, on: bool) {
        let leaves: HashSet<String> = self
            .rows
            .iter()
            .flat_map(|row| row.leaves.iter().cloned())
            .collect();
        for path in leaves {
            if on {
                self.selected_paths.insert(path);
            } else {
                self.selected_paths.remove(&path);
            }
        }
    }

    fn poll(&mut self) {
        while let Ok(msg) = self.rx.try_recv() {
            match msg {
                Msg::ScanProgress(n) => self.status = format!("读取 topic ... 已扫描 {n} 条"),
                Msg::ScanDone(Ok(result)) => {
                    self.job = Job::Idle;
                    self.topics = result.topics;
                    self.status = format!("共 {} 个 topic", self.topics.len());
                    self.log(format!(
                        "读到 {} 个 topic，{} 条消息",
                        self.topics.len(),
                        result.total_messages
                    ));
                    if !self.topics.is_empty() {
                        self.select_topic(0);
                    }
                }
                Msg::ScanDone(Err(err)) => {
                    self.job = Job::Idle;
                    self.status = "读取失败".to_string();
                    self.log(format!("读取 topic 失败: {err}"));
                }
                Msg::DumpProgress(p) => {
                    self.status = if p.phase == 1 {
                        format!("解析中 {} 条 ...", p.matched)
                    } else {
                        format!("写入 {}/{} 条 ...", p.matched, p.total_matched)
                    };
                }
                Msg::DumpDone(Ok(summary)) => {
                    self.job = Job::Idle;
                    self.status = if summary.cancelled {
                        "已取消".to_string()
                    } else {
                        format!("完成: {} 条", summary.messages)
                    };
                    self.log(format!(
                        "完成 {}，{} 条，{} 列（过滤 {} 列），对齐 {}",
                        summary.out_path.display(),
                        summary.messages,
                        summary.columns,
                        summary.dropped,
                        if summary.misaligned == 0 {
                            "OK".to_string()
                        } else {
                            format!("{} 条不匹配", summary.misaligned)
                        }
                    ));
                    self.summary = Some(summary);
                }
                Msg::DumpDone(Err(err)) => {
                    self.job = Job::Idle;
                    self.status = "失败".to_string();
                    self.log(format!("转换失败: {err}"));
                }
            }
        }
    }

    fn log(&mut self, text: impl Into<String>) {
        self.log.push(format!("{}  {}", now_hms(), text.into()));
        if self.log.len() > 500 {
            self.log.drain(..100);
        }
    }

    // ------------------------------------------------------------ 界面

    fn top_ui(&mut self, ui: &mut egui::Ui) {
        ui.add_space(4.0);
        ui.horizontal(|ui| {
            ui.heading("ROS bag 转换工具");
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .add_enabled(self.job == Job::Idle, egui::Button::new("读取 Topic"))
                    .clicked()
                {
                    self.start_scan();
                }
                if ui.button("浏览...").clicked() {
                    if let Some(path) = pick_open(&self.bag) {
                        self.bag = path;
                        self.start_scan();
                    }
                }
            });
        });
        ui.horizontal(|ui| {
            ui.label("bag 路径:");
            let width = (ui.available_width() - 4.0).max(160.0);
            ui.add(
                egui::TextEdit::singleline(&mut self.bag)
                    .hint_text("选择或粘贴 .bag 路径")
                    .desired_width(width),
            );
        });
        ui.add_space(4.0);
    }

    fn topics_ui(&mut self, ui: &mut egui::Ui) {
        ui.heading("Topic");
        ui.separator();
        let mut clicked = None;
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                for (index, topic) in self.topics.iter().enumerate() {
                    if ui
                        .selectable_label(
                            self.selected == Some(index),
                            format!("{}  ({})", topic.topic, topic.msg_type),
                        )
                        .clicked()
                    {
                        clicked = Some(index);
                    }
                    ui.label(
                        egui::RichText::new(format!("{} 条", topic.count))
                            .small()
                            .weak(),
                    );
                }
            });
        if let Some(index) = clicked {
            self.select_topic(index);
        }
    }

    fn fields_ui(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.heading("输出字段");
            if ui.button("全选").clicked() {
                self.set_all_fields(true);
            }
            if ui.button("全不选").clicked() {
                self.set_all_fields(false);
            }
            if self.selected.is_some() {
                ui.label(
                    egui::RichText::new(format!(
                        "{} / {} 列",
                        self.selected_paths.len(),
                        self.rows.iter().filter(|row| row.is_leaf).count()
                    ))
                    .weak(),
                );
            }
        });
        ui.separator();
        let rows = &self.rows;
        let selected = &mut self.selected_paths;
        egui::ScrollArea::vertical()
            .id_salt("fields")
            .max_height(300.0)
            .auto_shrink([false, false])
            .show(ui, |ui| rows_ui(ui, rows, selected));
    }

    fn output_ui(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.label("输出文件:");
            let width = (ui.available_width() - 100.0).max(160.0);
            let response = ui.add(
                egui::TextEdit::singleline(&mut self.out)
                    .hint_text("选择保存路径")
                    .desired_width(width),
            );
            if response.changed() {
                self.out_auto = false;
            }
            if ui.button("另存为...").clicked() {
                if let Some(path) = pick_save(&self.out) {
                    self.out = path;
                    self.out_auto = false;
                }
            }
        });
        ui.horizontal(|ui| {
            ui.label("最多条数:");
            ui.add(egui::DragValue::new(&mut self.max_msgs).range(0..=1_000_000));
            ui.label("(0 = 全部)");
            ui.checkbox(&mut self.drop_blank, "不输出全为 0 / 空的属性");
        });
    }

    fn convert_ui(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            let ready =
                self.job == Job::Idle && self.selected.is_some() && !self.selected_paths.is_empty();
            if ui
                .add_enabled(ready, egui::Button::new("开始转换"))
                .clicked()
            {
                self.start_dump();
            }
            if self.job == Job::Dumping && ui.button("取消").clicked() {
                self.stop.store(true, Ordering::Relaxed);
                self.log("已请求取消 ...");
            }
            if self.job != Job::Idle {
                ui.spinner();
            }
            ui.label(&self.status);
        });

        if let Some(summary) = &self.summary {
            ui.separator();
            ui.label(
                egui::RichText::new(format!(
                    "{} 条 · {} 列（过滤 {}）· 对齐{}",
                    summary.messages,
                    summary.columns,
                    summary.dropped,
                    if summary.misaligned == 0 {
                        "OK".to_string()
                    } else {
                        format!("{} 条不匹配", summary.misaligned)
                    }
                ))
                .strong(),
            );
            ui.label(format!("文件: {}", summary.out_path.display()));
            if ui.button("打开输出目录").clicked() {
                if let Some(dir) = summary.out_path.parent() {
                    let _ = std::process::Command::new("xdg-open").arg(dir).spawn();
                }
            }
        }
    }

    fn log_ui(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.label("日志");
            if ui.button("清空").clicked() {
                self.log.clear();
            }
        });
        egui::ScrollArea::vertical()
            .stick_to_bottom(true)
            .auto_shrink([false, false])
            .show(ui, |ui| {
                for line in &self.log {
                    ui.label(egui::RichText::new(line).monospace());
                }
            });
    }
}

impl eframe::App for App {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.poll();
        if self.job != Job::Idle {
            ctx.request_repaint_after(Duration::from_millis(100));
        }

        egui::TopBottomPanel::top("top").show(ctx, |ui| self.top_ui(ui));
        egui::TopBottomPanel::bottom("log")
            .resizable(true)
            .default_height(170.0)
            .show(ctx, |ui| self.log_ui(ui));
        egui::SidePanel::left("topics")
            .resizable(true)
            .default_width(320.0)
            .show(ctx, |ui| self.topics_ui(ui));
        egui::CentralPanel::default().show(ctx, |ui| {
            self.fields_ui(ui);
            ui.add_space(6.0);
            self.output_ui(ui);
            ui.add_space(6.0);
            ui.separator();
            self.convert_ui(ui);
        });
    }
}

// ---------------------------------------------------------------- 辅助

fn push_rows(nodes: &[msgdef::Node], depth: usize, rows: &mut Vec<FieldRow>) {
    for node in nodes {
        let mut leaves = Vec::new();
        node.leaf_paths(&mut leaves);
        rows.push(FieldRow {
            name: node.name.clone(),
            decl: node.decl.clone(),
            depth,
            is_leaf: node.children.is_none(),
            leaves,
        });
        if let Some(children) = &node.children {
            push_rows(children, depth + 1, rows);
        }
    }
}

fn rows_ui(ui: &mut egui::Ui, rows: &[FieldRow], selected: &mut HashSet<String>) {
    for row in rows {
        ui.horizontal(|ui| {
            ui.add_space(row.depth as f32 * 14.0);
            let total = row.leaves.len();
            let chosen = row
                .leaves
                .iter()
                .filter(|path| selected.contains(*path))
                .count();
            let mut checked = total > 0 && chosen == total;
            if ui.checkbox(&mut checked, "").changed() {
                for path in &row.leaves {
                    if checked {
                        selected.insert(path.clone());
                    } else {
                        selected.remove(path);
                    }
                }
            }
            if !row.is_leaf && chosen > 0 && chosen < total {
                ui.label(egui::RichText::new("部分").small().weak());
            }
            ui.label(&row.name);
            ui.label(egui::RichText::new(&row.decl).weak());
        });
    }
}

fn default_csv(bag: &Path, topic: &str) -> PathBuf {
    let stem = bag
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "bag".to_string());
    let tail = topic
        .trim_end_matches('/')
        .rsplit('/')
        .next()
        .unwrap_or("topic");
    bag.parent()
        .unwrap_or_else(|| Path::new("."))
        .join(format!("{stem}_{tail}.csv"))
}

fn now_hms() -> String {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    unsafe {
        let t = secs as libc::time_t;
        let mut tm: libc::tm = std::mem::zeroed();
        libc::localtime_r(&t, &mut tm);
        format!("{:02}:{:02}:{:02}", tm.tm_hour, tm.tm_min, tm.tm_sec)
    }
}

fn pick_open(current: &str) -> Option<String> {
    let mut cmd = std::process::Command::new("zenity");
    cmd.arg("--file-selection")
        .arg("--title=选择 bag 文件")
        .arg("--file-filter=ROS bag (*.bag) | *.bag")
        .arg("--file-filter=所有文件 | *");
    if !current.is_empty() {
        cmd.arg(format!("--filename={current}"));
    }
    let output = cmd.output().ok()?;
    if !output.status.success() {
        return None;
    }
    let text = String::from_utf8_lossy(&output.stdout).trim().to_string();
    (!text.is_empty()).then_some(text)
}

fn pick_save(current: &str) -> Option<String> {
    let mut cmd = std::process::Command::new("zenity");
    cmd.arg("--file-selection")
        .arg("--save")
        .arg("--confirm-overwrite")
        .arg("--title=保存为")
        .arg("--file-filter=CSV 文件 | *.csv");
    if !current.is_empty() {
        cmd.arg(format!("--filename={current}"));
    }
    let output = cmd.output().ok()?;
    if !output.status.success() {
        return None;
    }
    let text = String::from_utf8_lossy(&output.stdout).trim().to_string();
    (!text.is_empty()).then_some(text)
}

fn install_fonts(ctx: &egui::Context) {
    const CANDIDATES: &[&str] = &[
        "/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
    ];
    let Some(bytes) = CANDIDATES.iter().find_map(|path| std::fs::read(path).ok()) else {
        return;
    };
    let mut fonts = egui::FontDefinitions::default();
    fonts.font_data.insert(
        "cjk".to_string(),
        Arc::new(egui::FontData::from_owned(bytes)),
    );
    for family in [egui::FontFamily::Proportional, egui::FontFamily::Monospace] {
        fonts
            .families
            .entry(family)
            .or_default()
            .push("cjk".to_string());
    }
    ctx.set_fonts(fonts);
}
