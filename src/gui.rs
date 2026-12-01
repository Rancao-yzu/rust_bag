//! egui 图形界面：选择 bag、勾选 topic / 输出列、后台导出、进度和日志。

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{channel, Receiver, Sender};
use std::sync::Arc;
use std::time::Duration;

use eframe::egui;

use crate::export::{self, ColumnSpec, Kind, Options, Progress, ScanSummary, Summary};

#[derive(Clone, Copy, PartialEq, Eq)]
enum Job {
    Idle,
    Scanning,
    Exporting,
}

enum Msg {
    ScanProgress(u64),
    ScanDone(Result<ScanSummary, String>),
    ExportProgress(Progress),
    ExportDone(Result<Summary, String>),
}

struct TopicRow {
    topic: String,
    msg_type: String,
    count: u64,
    radar: u8,
    kind: Kind,
    checked: bool,
}

pub fn run(initial_bag: Option<String>, initial_out: Option<String>) -> Result<(), String> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1100.0, 800.0])
            .with_min_inner_size([860.0, 620.0]),
        ..Default::default()
    };
    eframe::run_native(
        "ROS bag 导出工具",
        options,
        Box::new(move |cc| {
            let mut app = App::new(cc);
            if let Some(out) = initial_out {
                app.out_dir = out;
                app.out_auto = false;
            }
            if let Some(bag) = initial_bag {
                if Path::new(&bag).is_file() {
                    app.bag_path = bag;
                    app.start_scan();
                }
            }
            Ok(Box::new(app))
        }),
    )
    .map_err(|err| err.to_string())
}

struct App {
    bag_path: String,
    out_dir: String,
    out_auto: bool,
    topics: Vec<TopicRow>,
    lgu_cols: Vec<bool>,
    sgu_cols: Vec<bool>,
    point_cols: Vec<bool>,
    points: bool,
    radar_text: String,
    start_text: String,
    end_text: String,
    max_frames_text: String,
    job: Job,
    status: String,
    progress: f32,
    counters: Progress,
    scan_total: u64,
    scan_duration: f64,
    log: Vec<String>,
    summary: Option<Summary>,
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
            bag_path: String::new(),
            out_dir: String::new(),
            out_auto: true,
            topics: Vec::new(),
            lgu_cols: export::all_columns(export::LGU_COLUMNS),
            sgu_cols: export::all_columns(export::SGU_COLUMNS),
            point_cols: export::all_columns(export::POINT_COLUMNS),
            points: false,
            radar_text: String::new(),
            start_text: String::new(),
            end_text: String::new(),
            max_frames_text: String::new(),
            job: Job::Idle,
            status: "就绪".to_string(),
            progress: 0.0,
            counters: Progress::default(),
            scan_total: 0,
            scan_duration: 0.0,
            log: vec!["选择 bag 后点「扫描」，再点「开始导出」。".to_string()],
            summary: None,
            tx,
            rx,
            stop: Arc::new(AtomicBool::new(false)),
        }
    }

    // ------------------------------------------------------------ 任务

    fn start_scan(&mut self) {
        let path = self.bag_path.trim().to_string();
        if path.is_empty() {
            self.log("请先选择 bag 文件");
            return;
        }
        if !Path::new(&path).is_file() {
            self.log(format!("bag 不存在: {path}"));
            return;
        }

        self.job = Job::Scanning;
        self.status = "扫描 topic ...".to_string();
        self.progress = 0.0;
        self.summary = None;
        self.stop = Arc::new(AtomicBool::new(false));

        let bag = PathBuf::from(path);
        let tx = self.tx.clone();
        let stop = self.stop.clone();
        std::thread::spawn(move || {
            let mut last = 0u64;
            let result = export::scan(&bag, &stop, &mut |n| {
                if n - last >= 2000 {
                    last = n;
                    let _ = tx.send(Msg::ScanProgress(n));
                }
            });
            let _ = tx.send(Msg::ScanDone(result));
        });
    }

    fn start_export(&mut self) {
        let opts = match self.build_options() {
            Ok(opts) => opts,
            Err(err) => {
                self.log(err);
                return;
            }
        };
        self.job = Job::Exporting;
        self.progress = 0.0;
        self.counters = Progress::default();
        self.summary = None;
        self.status = "导出中 ...".to_string();
        self.log("开始导出");

        let tx = self.tx.clone();
        std::thread::spawn(move || {
            let mut last = 0u64;
            let result = export::run(&opts, &mut |p| {
                if p.messages.saturating_sub(last) >= 200 {
                    last = p.messages;
                    let _ = tx.send(Msg::ExportProgress(p.clone()));
                }
            });
            let _ = tx.send(Msg::ExportDone(result));
        });
    }

    fn build_options(&mut self) -> Result<Options, String> {
        let bag = PathBuf::from(self.bag_path.trim());
        if !bag.is_file() {
            return Err("请先选择有效的 bag 文件".to_string());
        }
        let chosen: Vec<&TopicRow> = self.topics.iter().filter(|t| t.checked).collect();
        if chosen.is_empty() {
            return Err("请至少勾选一个 topic".to_string());
        }
        let want_lgu = chosen.iter().any(|t| t.kind == Kind::Lgu);
        let want_sgu = chosen.iter().any(|t| t.kind == Kind::Sgu);
        let all_checked = chosen.len() == self.topics.len();
        let topics = if all_checked {
            None
        } else {
            Some(chosen.iter().map(|t| t.topic.clone()).collect())
        };

        let radars = parse_radars(&self.radar_text)?;
        let start = parse_time(&self.start_text, "开始时间")?;
        let end = parse_time(&self.end_text, "结束时间")?;
        let max_frames = parse_max_frames(&self.max_frames_text)?;
        if let (Some(start), Some(end)) = (start, end) {
            if end <= start {
                return Err("结束时间必须大于开始时间".to_string());
            }
        }

        let out = if self.out_dir.trim().is_empty() {
            default_out_dir(&bag)
        } else {
            PathBuf::from(self.out_dir.trim())
        };

        self.stop = Arc::new(AtomicBool::new(false));
        let mut opts = Options::new(bag, out);
        opts.radars = radars;
        opts.topics = topics;
        opts.start = start;
        opts.end = end;
        opts.want_lgu = want_lgu;
        opts.want_sgu = want_sgu;
        opts.max_frames = max_frames;
        opts.points = self.points && want_lgu;
        opts.lgu_cols = self.lgu_cols.clone();
        opts.sgu_cols = self.sgu_cols.clone();
        opts.point_cols = self.point_cols.clone();
        opts.stop = self.stop.clone();
        Ok(opts)
    }

    fn poll(&mut self) {
        while let Ok(msg) = self.rx.try_recv() {
            match msg {
                Msg::ScanProgress(n) => {
                    self.status = format!("正在扫描：{n} 条消息 ...");
                }
                Msg::ScanDone(Ok(scan)) => {
                    self.apply_scan(scan);
                    self.job = Job::Idle;
                }
                Msg::ScanDone(Err(err)) => {
                    self.job = Job::Idle;
                    self.status = "扫描失败".to_string();
                    self.log(format!("扫描失败: {err}"));
                }
                Msg::ExportProgress(p) => {
                    self.counters = p;
                    if self.scan_total > 0 {
                        self.progress = (self.counters.messages as f32 / self.scan_total as f32)
                            .clamp(0.0, 1.0);
                    }
                    self.status = format!(
                        "已处理 {} / {} 条 · LGU {} 帧 · SGU {} 帧 / {} 目标",
                        self.counters.messages,
                        self.scan_total,
                        self.counters.lgu_frames,
                        self.counters.sgu_frames,
                        self.counters.objects
                    );
                }
                Msg::ExportDone(Ok(summary)) => {
                    self.job = Job::Idle;
                    self.progress = 1.0;
                    self.status = if summary.cancelled {
                        "已取消".to_string()
                    } else {
                        "完成".to_string()
                    };
                    self.log(format!(
                        "完成：LGU {} 帧，SGU {} 帧 / {} 目标，点 {} 行，错误 {}",
                        summary.lgu_frames,
                        summary.sgu_frames,
                        summary.sgu_objects,
                        summary.point_rows,
                        summary.decode_errors
                    ));
                    for path in &summary.outputs {
                        self.log(format!("输出: {}", path.display()));
                    }
                    if let Some(err) = &summary.first_error {
                        self.log(format!("首个解码错误: {err}"));
                    }
                    self.summary = Some(summary);
                }
                Msg::ExportDone(Err(err)) => {
                    self.job = Job::Idle;
                    self.status = "失败".to_string();
                    self.log(format!("导出失败: {err}"));
                }
            }
        }
    }

    fn apply_scan(&mut self, scan: ScanSummary) {
        self.topics = scan
            .topics
            .iter()
            .map(|t| TopicRow {
                topic: t.topic.clone(),
                msg_type: t.msg_type.clone(),
                count: t.count,
                radar: t.radar,
                kind: t.kind,
                checked: true,
            })
            .collect();
        self.scan_total = scan.total_messages;
        self.scan_duration = scan.duration;
        if self.out_auto || self.out_dir.trim().is_empty() {
            self.out_dir = default_out_dir(Path::new(self.bag_path.trim()))
                .to_string_lossy()
                .into_owned();
        }
        self.end_text = format!("{:.1}", scan.duration);
        self.status = format!(
            "{} 个 LGU topic，{} 个 SGU topic，{} 条消息，时长 {:.1}s",
            scan.lgu_topics, scan.sgu_topics, scan.total_messages, scan.duration
        );
        self.log(format!(
            "扫描完成：{} 个 LGU，{} 个 SGU，{} 条消息",
            scan.lgu_topics, scan.sgu_topics, scan.total_messages
        ));
    }

    fn log(&mut self, text: impl Into<String>) {
        self.log.push(text.into());
        if self.log.len() > 500 {
            self.log.drain(..100);
        }
    }

    // ------------------------------------------------------------ 界面

    fn top_ui(&mut self, ui: &mut egui::Ui) {
        ui.add_space(4.0);
        ui.horizontal(|ui| {
            ui.heading("ROS bag 导出工具");
            ui.label(egui::RichText::new("LGU / SGU → CSV").weak());
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .add_enabled(self.job == Job::Idle, egui::Button::new("扫描"))
                    .clicked()
                {
                    self.start_scan();
                }
                if ui.button("浏览...").clicked() {
                    if let Some(path) = pick_bag(&self.bag_path) {
                        self.bag_path = path;
                        self.start_scan();
                    }
                }
            });
        });
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("1. bag 文件").strong());
            let width = (ui.available_width() - 8.0).max(120.0);
            ui.add(
                egui::TextEdit::singleline(&mut self.bag_path)
                    .hint_text("选择或粘贴 .bag 路径")
                    .desired_width(width),
            );
        });
        ui.add_space(4.0);
    }

    fn topics_ui(&mut self, ui: &mut egui::Ui) {
        ui.heading("2. Topic");
        ui.horizontal(|ui| {
            if ui.button("全选").clicked() {
                for topic in &mut self.topics {
                    topic.checked = true;
                }
            }
            if ui.button("全不选").clicked() {
                for topic in &mut self.topics {
                    topic.checked = false;
                }
            }
            ui.label(format!("{} 个", self.topics.len()));
        });
        ui.separator();
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                for topic in &mut self.topics {
                    ui.horizontal(|ui| {
                        ui.checkbox(&mut topic.checked, "");
                        ui.vertical(|ui| {
                            ui.label(&topic.topic);
                            ui.label(
                                egui::RichText::new(format!(
                                    "{} · R{} · {} 帧",
                                    topic.msg_type, topic.radar, topic.count
                                ))
                                .small()
                                .weak(),
                            );
                        });
                    });
                    ui.separator();
                }
            });
    }

    fn columns_ui(&mut self, ui: &mut egui::Ui) {
        ui.heading("3. 输出列");
        ui.separator();
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                column_section(ui, "LGU 帧", export::LGU_COLUMNS, &mut self.lgu_cols);
                column_section(ui, "SGU 目标", export::SGU_COLUMNS, &mut self.sgu_cols);
                column_section(ui, "LGU 点云", export::POINT_COLUMNS, &mut self.point_cols);
            });
    }

    fn center_ui(&mut self, ui: &mut egui::Ui) {
        ui.heading("4. 导出");
        ui.separator();

        egui::Grid::new("options")
            .num_columns(2)
            .spacing([12.0, 8.0])
            .show(ui, |ui| {
                ui.label("雷达");
                ui.add(
                    egui::TextEdit::singleline(&mut self.radar_text)
                        .hint_text("空 = 全部，例如 1,2"),
                );
                ui.end_row();

                ui.label("时间 (s)");
                ui.horizontal(|ui| {
                    ui.add(
                        egui::TextEdit::singleline(&mut self.start_text)
                            .desired_width(80.0)
                            .hint_text("开始"),
                    );
                    ui.label("~");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.end_text)
                            .desired_width(80.0)
                            .hint_text("结束"),
                    );
                    if self.scan_duration > 0.0 {
                        ui.label(
                            egui::RichText::new(format!("总时长 {:.1}s", self.scan_duration))
                                .weak(),
                        );
                    }
                });
                ui.end_row();

                ui.label("最多帧数");
                ui.add(
                    egui::TextEdit::singleline(&mut self.max_frames_text)
                        .desired_width(120.0)
                        .hint_text("空 / 0 = 全部"),
                );
                ui.end_row();

                ui.label("输出目录");
                ui.horizontal(|ui| {
                    let response =
                        ui.add(egui::TextEdit::singleline(&mut self.out_dir).desired_width(360.0));
                    if response.changed() {
                        self.out_auto = false;
                    }
                    if ui.button("选择...").clicked() {
                        if let Some(path) = pick_dir(&self.out_dir) {
                            self.out_dir = path;
                            self.out_auto = false;
                        }
                    }
                });
                ui.end_row();

                ui.label("点云");
                ui.checkbox(&mut self.points, "额外导出 lgu_points.csv（雷达局部坐标）");
                ui.end_row();
            });

        ui.add_space(8.0);
        ui.horizontal(|ui| {
            let has_topic = self.topics.iter().any(|t| t.checked);
            if ui
                .add_enabled(
                    self.job == Job::Idle && has_topic,
                    egui::Button::new("开始导出"),
                )
                .clicked()
            {
                self.start_export();
            }
            if self.job == Job::Exporting && ui.button("取消").clicked() {
                self.stop.store(true, Ordering::Relaxed);
                self.log("已请求取消，等待当前 chunk 处理完 ...");
            }
            if self.job != Job::Idle {
                ui.spinner();
            }
        });
        ui.add(
            egui::ProgressBar::new(self.progress)
                .show_percentage()
                .desired_width(ui.available_width().max(120.0)),
        );
        ui.label(&self.status);

        if let Some(summary) = &self.summary {
            ui.separator();
            ui.label(
                egui::RichText::new(format!(
                    "LGU {} 帧 / SGU {} 帧 / 目标 {} / 点 {} / 错误 {}",
                    summary.lgu_frames,
                    summary.sgu_frames,
                    summary.sgu_objects,
                    summary.point_rows,
                    summary.decode_errors
                ))
                .strong(),
            );
            for path in &summary.outputs {
                ui.label(format!("文件: {}", path.display()));
            }
            if ui.button("打开输出目录").clicked() {
                if let Some(dir) = summary.outputs.first().and_then(|p| p.parent()) {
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
            ui.label(
                egui::RichText::new(format!(
                    "LGU {} · SGU {} · 目标 {} · 点 {}",
                    self.counters.lgu_frames,
                    self.counters.sgu_frames,
                    self.counters.objects,
                    self.counters.points
                ))
                .weak(),
            );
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
            .default_height(200.0)
            .show(ctx, |ui| self.log_ui(ui));
        egui::SidePanel::left("topics")
            .resizable(true)
            .default_width(340.0)
            .show(ctx, |ui| self.topics_ui(ui));
        egui::SidePanel::right("columns")
            .resizable(true)
            .default_width(320.0)
            .show(ctx, |ui| self.columns_ui(ui));
        egui::CentralPanel::default().show(ctx, |ui| self.center_ui(ui));
    }
}

// ---------------------------------------------------------------- 辅助

fn column_section(ui: &mut egui::Ui, title: &str, cols: &[ColumnSpec], selected: &mut [bool]) {
    egui::CollapsingHeader::new(format!("{title}（{} 列）", cols.len()))
        .default_open(false)
        .show(ui, |ui| {
            let mut all = selected.iter().all(|value| *value);
            if ui.checkbox(&mut all, "全选").changed() {
                for value in selected.iter_mut() {
                    *value = all;
                }
            }
            let mut group = "";
            for (index, col) in cols.iter().enumerate() {
                if col.group != group {
                    group = col.group;
                    ui.add_space(4.0);
                    ui.label(egui::RichText::new(group).strong());
                }
                if let Some(value) = selected.get_mut(index) {
                    ui.checkbox(value, col.name);
                }
            }
        });
}

fn parse_radars(text: &str) -> Result<Option<std::collections::HashSet<u8>>, String> {
    let text = text.trim();
    if text.is_empty() || text == "全部" || text.eq_ignore_ascii_case("all") {
        return Ok(None);
    }
    let mut set = std::collections::HashSet::new();
    for part in text.split(|ch: char| ch == ',' || ch == '，' || ch.is_whitespace()) {
        let part = part.trim();
        if part.is_empty() {
            continue;
        }
        let rid: u8 = part
            .parse()
            .map_err(|_| format!("无效的雷达编号: {part}"))?;
        set.insert(rid);
    }
    Ok(if set.is_empty() { None } else { Some(set) })
}

fn parse_max_frames(text: &str) -> Result<Option<u64>, String> {
    let text = text.trim();
    if text.is_empty() {
        return Ok(None);
    }
    let value: u64 = text
        .parse()
        .map_err(|_| format!("最多帧数不是有效整数: {text}"))?;
    Ok(if value == 0 { None } else { Some(value) })
}

fn parse_time(text: &str, label: &str) -> Result<Option<f64>, String> {
    let text = text.trim();
    if text.is_empty() {
        return Ok(None);
    }
    text.parse::<f64>()
        .map(Some)
        .map_err(|_| format!("{label}不是有效数字: {text}"))
}

fn default_out_dir(bag: &Path) -> PathBuf {
    let stem = bag
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "bag".to_string());
    let parent = bag.parent().unwrap_or_else(|| Path::new("."));
    parent.join(format!("out_{stem}"))
}

fn pick_bag(current: &str) -> Option<String> {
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
    if text.is_empty() {
        None
    } else {
        Some(text)
    }
}

fn pick_dir(current: &str) -> Option<String> {
    let mut cmd = std::process::Command::new("zenity");
    cmd.arg("--file-selection")
        .arg("--directory")
        .arg("--title=选择输出目录");
    if !current.is_empty() {
        cmd.arg(format!("--filename={current}"));
    }
    let output = cmd.output().ok()?;
    if !output.status.success() {
        return None;
    }
    let text = String::from_utf8_lossy(&output.stdout).trim().to_string();
    if text.is_empty() {
        None
    } else {
        Some(text)
    }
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
