//! 导出与扫描：CLI 和 GUI 共用。

use std::collections::{HashMap, HashSet};
use std::fs::{self, File};
use std::io::BufWriter;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

use crate::bag;
use crate::csvout::CsvWriter;
use crate::lgu;
use crate::rosmsg;
use crate::sgu;

// ---------------------------------------------------------------- 输出列

#[derive(Clone, Copy)]
pub struct ColumnSpec {
    pub name: &'static str,
    pub group: &'static str,
}

macro_rules! col {
    ($name:literal, $group:literal) => {
        ColumnSpec {
            name: $name,
            group: $group,
        }
    };
}

pub const LGU_COLUMNS: &[ColumnSpec] = &[
    col!("topic", "基本"),
    col!("radar", "基本"),
    col!("time", "基本"),
    col!("frame_id", "基本"),
    col!("protocol", "基本"),
    col!("dot_total", "基本"),
    col!("dot_count", "基本"),
    col!("sgu_num", "基本"),
    col!("head", "基本"),
    col!("is_car_spd_oor", "基本"),
    col!("speed", "自车"),
    col!("yaw_rate", "自车"),
    col!("lat_accel", "自车"),
    col!("long_accel", "自车"),
    col!("gear", "自车"),
    col!("steer_angle", "自车"),
    col!("yaw_rate_sign", "自车"),
    col!("turn_left", "自车"),
    col!("turn_right", "自车"),
    col!("wheel_fl", "自车"),
    col!("wheel_fr", "自车"),
    col!("wheel_rl", "自车"),
    col!("wheel_rr", "自车"),
    col!("raw_len", "标定 / BLD"),
    col!("calib_coef", "标定 / BLD"),
    col!("calib_azi", "标定 / BLD"),
    col!("calib_ele", "标定 / BLD"),
    col!("bld_delete_num", "标定 / BLD"),
    col!("bld_flag", "标定 / BLD"),
    col!("bld_percent", "标定 / BLD"),
    col!("bld_score", "标定 / BLD"),
    col!("adas_bsd", "ADAS 使能"),
    col!("adas_lca", "ADAS 使能"),
    col!("adas_dow", "ADAS 使能"),
    col!("adas_rcw", "ADAS 使能"),
    col!("adas_rcta", "ADAS 使能"),
    col!("adas_rctb", "ADAS 使能"),
    col!("adas_fcta", "ADAS 使能"),
    col!("adas_fctb", "ADAS 使能"),
    col!("adas_tgu", "ADAS 使能"),
    col!("adas_elk", "ADAS 使能"),
    col!("adas_ess", "ADAS 使能"),
    col!("adas_user_define", "ADAS 使能"),
];

pub const SGU_COLUMNS: &[ColumnSpec] = &[
    col!("topic", "标识"),
    col!("radar", "标识"),
    col!("time", "标识"),
    col!("frame_id", "标识"),
    col!("obj_index", "标识"),
    col!("obj_unq_id", "标识"),
    col!("obj_id", "标识"),
    col!("obj_type", "标识"),
    col!("dyn", "标识"),
    col!("refer_pt", "标识"),
    col!("life_cycle", "标识"),
    col!("dist_x", "位置 / 尺寸"),
    col!("dist_y", "位置 / 尺寸"),
    col!("dist_z", "位置 / 尺寸"),
    col!("length", "位置 / 尺寸"),
    col!("width", "位置 / 尺寸"),
    col!("height", "位置 / 尺寸"),
    col!("yaw_deg", "位置 / 尺寸"),
    col!("vel_x", "速度 / 概率"),
    col!("vel_y", "速度 / 概率"),
    col!("vel_abs_x", "速度 / 概率"),
    col!("vel_abs_y", "速度 / 概率"),
    col!("exist_prob", "速度 / 概率"),
    col!("ttc", "TTC / 历史"),
    col!("ddci", "TTC / 历史"),
    col!("history_mov_dist", "TTC / 历史"),
    col!("bsd", "报警位"),
    col!("lca", "报警位"),
    col!("dow", "报警位"),
    col!("rcw", "报警位"),
    col!("rcta", "报警位"),
    col!("rctb", "报警位"),
    col!("fcta", "报警位"),
    col!("fctb", "报警位"),
];

pub const POINT_COLUMNS: &[ColumnSpec] = &[
    col!("topic", "标识"),
    col!("radar", "标识"),
    col!("time", "标识"),
    col!("frame_id", "标识"),
    col!("point_index", "标识"),
    col!("dist", "点属性"),
    col!("vel", "点属性"),
    col!("ang_azi", "点属性"),
    col!("ang_ele", "点属性"),
    col!("power", "点属性"),
    col!("snr", "点属性"),
    col!("rcs", "点属性"),
    col!("idx_loc_peer", "点属性"),
    col!("theta_qly", "点属性"),
    col!("phi_qly", "点属性"),
    col!("dv_qly", "点属性"),
    col!("is_azi_amb", "点属性"),
    col!("x", "局部坐标"),
    col!("y", "局部坐标"),
    col!("z", "局部坐标"),
];

pub fn all_columns(cols: &[ColumnSpec]) -> Vec<bool> {
    vec![true; cols.len()]
}

// ---------------------------------------------------------------- 选项

pub struct Options {
    pub bag: PathBuf,
    pub out: PathBuf,
    pub radars: Option<HashSet<u8>>,
    pub topics: Option<HashSet<String>>,
    pub start: Option<f64>,
    pub end: Option<f64>,
    pub want_lgu: bool,
    pub want_sgu: bool,
    pub points: bool,
    pub max_frames: Option<u64>,
    pub invert_azimuth: bool,
    /// 空表示全部列；否则与对应 COLUMNS 等长。
    pub lgu_cols: Vec<bool>,
    pub sgu_cols: Vec<bool>,
    pub point_cols: Vec<bool>,
    pub stop: Arc<AtomicBool>,
}

impl Options {
    pub fn new(bag: PathBuf, out: PathBuf) -> Self {
        Options {
            bag,
            out,
            radars: None,
            topics: None,
            start: None,
            end: None,
            want_lgu: true,
            want_sgu: true,
            points: false,
            max_frames: None,
            invert_azimuth: true,
            lgu_cols: all_columns(LGU_COLUMNS),
            sgu_cols: all_columns(SGU_COLUMNS),
            point_cols: all_columns(POINT_COLUMNS),
            stop: Arc::new(AtomicBool::new(false)),
        }
    }
}

#[derive(Clone, Default)]
pub struct Progress {
    pub messages: u64,
    pub lgu_frames: u64,
    pub sgu_frames: u64,
    pub objects: u64,
    pub points: u64,
}

#[derive(Default)]
pub struct Summary {
    pub messages: u64,
    pub chunks: u64,
    pub compressed_chunks: u64,
    pub lgu_frames: u64,
    pub sgu_frames: u64,
    pub sgu_objects: u64,
    pub old_objects: u64,
    pub point_rows: u64,
    pub decode_errors: u64,
    pub first_error: Option<String>,
    pub cancelled: bool,
    pub outputs: Vec<PathBuf>,
    pub per_radar: Vec<((Kind, u8), u64)>,
}

#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub enum Kind {
    Lgu,
    Sgu,
}

// ---------------------------------------------------------------- 扫描

#[derive(Clone)]
pub struct TopicStat {
    pub topic: String,
    pub msg_type: String,
    pub count: u64,
    pub radar: u8,
    pub kind: Kind,
}

#[derive(Default)]
pub struct ScanSummary {
    pub topics: Vec<TopicStat>,
    pub total_messages: u64,
    pub duration: f64,
    pub lgu_topics: usize,
    pub sgu_topics: usize,
}

pub fn scan(
    bag_path: &Path,
    stop: &AtomicBool,
    on_progress: &mut dyn FnMut(u64),
) -> Result<ScanSummary, String> {
    let mut counts: HashMap<(String, String), u64> = HashMap::new();
    let mut total = 0u64;
    let mut first: Option<f64> = None;
    let mut last = 0.0f64;

    let stats = bag::for_each_message(bag_path, |msg| {
        if stop.load(Ordering::Relaxed) {
            return Ok(false);
        }
        total += 1;
        let t0 = *first.get_or_insert(msg.time);
        last = last.max(msg.time);
        let _ = t0;
        let entry = counts
            .entry((msg.topic.to_string(), msg.msg_type.to_string()))
            .or_insert(0);
        *entry += 1;
        if total.is_multiple_of(2000) {
            on_progress(total);
        }
        Ok(true)
    })?;

    let mut topics: Vec<TopicStat> = counts
        .into_iter()
        .filter_map(|((topic, msg_type), count)| {
            let is_lgu = msg_type.contains("wfAutosarData") || topic.contains("lgu_data");
            let is_sgu = msg_type.contains("wfSguRawData") || topic.contains("sgu_data");
            if !is_lgu && !is_sgu {
                return None;
            }
            Some(TopicStat {
                radar: topic_radar(&topic),
                kind: if is_lgu { Kind::Lgu } else { Kind::Sgu },
                topic,
                msg_type,
                count,
            })
        })
        .collect();
    topics.sort_by_key(|t| (kind_key(t.kind), t.radar, t.topic.clone()));

    let lgu_topics = topics.iter().filter(|t| t.kind == Kind::Lgu).count();
    let sgu_topics = topics.iter().filter(|t| t.kind == Kind::Sgu).count();
    let duration = if total > 0 {
        last - first.unwrap_or(last)
    } else {
        0.0
    };
    on_progress(total);
    let _ = stats;
    Ok(ScanSummary {
        topics,
        total_messages: total,
        duration,
        lgu_topics,
        sgu_topics,
    })
}

// ---------------------------------------------------------------- 导出

pub fn run(opts: &Options, on_progress: &mut dyn FnMut(&Progress)) -> Result<Summary, String> {
    if !opts.want_lgu && !opts.want_sgu {
        return Err("没有勾选任何 LGU / SGU topic".to_string());
    }
    fs::create_dir_all(&opts.out).map_err(|err| format!("创建输出目录失败: {err}"))?;

    let mut summary = Summary::default();
    let mut lgu_writer = None;
    let mut sgu_writer = None;
    let mut points_writer = None;

    if opts.want_lgu {
        let path = opts.out.join("lgu_frames.csv");
        let mut writer = open_csv(&path)?;
        write_header(&mut writer, LGU_COLUMNS, &opts.lgu_cols)?;
        lgu_writer = Some(writer);
        summary.outputs.push(path);
    }
    if opts.want_sgu {
        let path = opts.out.join("sgu_objects.csv");
        let mut writer = open_csv(&path)?;
        write_header(&mut writer, SGU_COLUMNS, &opts.sgu_cols)?;
        sgu_writer = Some(writer);
        summary.outputs.push(path);
    }
    if opts.want_lgu && opts.points {
        let path = opts.out.join("lgu_points.csv");
        let mut writer = open_csv(&path)?;
        write_header(&mut writer, POINT_COLUMNS, &opts.point_cols)?;
        points_writer = Some(writer);
        summary.outputs.push(path);
    }

    let mut progress = Progress::default();
    let mut first_time: Option<f64> = None;
    let mut counts: HashMap<(Kind, u8), u64> = HashMap::new();
    let mut cancelled = false;

    let stats = bag::for_each_message(&opts.bag, |msg| {
        if opts.stop.load(Ordering::Relaxed) {
            cancelled = true;
            return Ok(false);
        }
        summary.messages += 1;

        let base_time = *first_time.get_or_insert(msg.time);
        progress.messages = summary.messages;
        let rel_time = msg.time - base_time;

        if let Some(start) = opts.start {
            if rel_time < start {
                return Ok(true);
            }
        }
        if let Some(end) = opts.end {
            if rel_time > end {
                return Ok(true);
            }
        }
        if let Some(topics) = &opts.topics {
            if !topics.contains(msg.topic) {
                return Ok(true);
            }
        }

        let is_lgu = msg.msg_type.contains("wfAutosarData") || msg.topic.contains("lgu_data");
        let is_sgu = msg.msg_type.contains("wfSguRawData") || msg.topic.contains("sgu_data");
        let kind = if is_lgu && opts.want_lgu {
            Kind::Lgu
        } else if is_sgu && opts.want_sgu {
            Kind::Sgu
        } else {
            return Ok(true);
        };

        let radar = topic_radar(msg.topic);
        if let Some(allowed) = &opts.radars {
            if !allowed.contains(&radar) {
                return Ok(true);
            }
        }

        let counter = counts.entry((kind, radar)).or_insert(0);
        if let Some(limit) = opts.max_frames {
            if *counter >= limit {
                return Ok(true);
            }
        }
        *counter += 1;

        match kind {
            Kind::Lgu => {
                let autosar = match rosmsg::parse_autosar(msg.data) {
                    Ok(parsed) => parsed,
                    Err(err) => {
                        record_decode_error(&mut summary, msg.topic, &err);
                        return Ok(true);
                    }
                };
                let frame = match lgu::decode(&autosar.output) {
                    Ok(frame) => frame,
                    Err(err) => {
                        record_decode_error(&mut summary, msg.topic, &err);
                        return Ok(true);
                    }
                };
                summary.lgu_frames += 1;
                progress.lgu_frames = summary.lgu_frames;

                if let Some(writer) = lgu_writer.as_mut() {
                    let row = lgu_row(msg.topic, radar, rel_time, &frame);
                    write_row(writer, &row, &opts.lgu_cols)?;
                }

                if !frame.is_new_protocol {
                    summary.old_objects += frame.objects.len() as u64;
                    if let Some(writer) = sgu_writer.as_mut() {
                        for (index, obj) in frame.objects.iter().enumerate() {
                            let row =
                                old_object_row(msg.topic, radar, rel_time, &frame, index, obj);
                            write_row(writer, &row, &opts.sgu_cols)?;
                        }
                    }
                }

                if let Some(writer) = points_writer.as_mut() {
                    for (index, dot) in frame.dots.iter().enumerate() {
                        let row = point_row(
                            msg.topic,
                            radar,
                            rel_time,
                            &frame,
                            index,
                            dot,
                            opts.invert_azimuth,
                        );
                        write_row(writer, &row, &opts.point_cols)?;
                        summary.point_rows += 1;
                    }
                    progress.points = summary.point_rows;
                }
            }
            Kind::Sgu => {
                let frame = match rosmsg::parse_sgu_raw(msg.data) {
                    Ok(frame) => frame,
                    Err(err) => {
                        record_decode_error(&mut summary, msg.topic, &err);
                        return Ok(true);
                    }
                };
                let objects = sgu::decode(&frame.payload, frame.obj_count);
                summary.sgu_frames += 1;
                summary.sgu_objects += objects.len() as u64;
                progress.sgu_frames = summary.sgu_frames;
                progress.objects = summary.sgu_objects;
                if let Some(writer) = sgu_writer.as_mut() {
                    for (index, obj) in objects.iter().enumerate() {
                        let row = sgu_row(msg.topic, radar, rel_time, &frame, index, obj);
                        write_row(writer, &row, &opts.sgu_cols)?;
                    }
                }
            }
        }

        if summary.messages.is_multiple_of(500) {
            on_progress(&progress);
        }
        Ok(true)
    })?;

    for writer in [
        lgu_writer.as_mut(),
        sgu_writer.as_mut(),
        points_writer.as_mut(),
    ]
    .into_iter()
    .flatten()
    {
        writer
            .flush()
            .map_err(|err| format!("刷新 CSV 失败: {err}"))?;
    }

    summary.messages = stats.messages.max(summary.messages);
    summary.chunks = stats.chunks;
    summary.compressed_chunks = stats.compressed_chunks;
    summary.cancelled = cancelled;
    summary.per_radar = counts.into_iter().collect();
    summary
        .per_radar
        .sort_by_key(|((kind, radar), _)| (kind_key(*kind), *radar));
    on_progress(&progress);
    Ok(summary)
}

fn record_decode_error(summary: &mut Summary, topic: &str, err: &str) {
    summary.decode_errors += 1;
    if summary.first_error.is_none() {
        summary.first_error = Some(format!("{topic}: {err}"));
    }
}

// ---------------------------------------------------------------- 行构造

fn lgu_row(topic: &str, radar: u8, time: f64, frame: &lgu::LguFrame) -> Vec<String> {
    let mut row: Vec<String> = Vec::with_capacity(LGU_COLUMNS.len());
    row.push(topic.to_string());
    row.push(radar.to_string());
    row.push(format!("{time:.6}"));
    row.push(frame.frame_id.to_string());
    row.push(if frame.is_new_protocol { "new" } else { "old" }.to_string());
    row.push(frame.dot_total.to_string());
    row.push(frame.dot_count.to_string());
    row.push(frame.sgu_num.to_string());
    row.push(format!("0x{:04X}", frame.head));
    row.push(frame.is_car_spd_oor.to_string());
    row.push(format!("{:.3}", frame.ego.actual_spd));
    row.push(format!("{:.4}", frame.ego.yaw_rate));
    row.push(format!("{:.4}", frame.ego.lat_accel));
    row.push(format!("{:.4}", frame.ego.long_accel));
    row.push(frame.ego.actual_gear.to_string());
    row.push(format!("{:.3}", frame.ego.steer_angle));
    row.push(frame.ego.yaw_rate_sign.to_string());
    row.push(frame.ego.turn_light_left.to_string());
    row.push(frame.ego.turn_light_right.to_string());
    for wheel in frame.ego.wheel_speed {
        row.push(format!("{wheel:.3}"));
    }
    row.push(frame.raw_len.to_string());
    row.push(format!("{:.5}", frame.calib.ego_car_spd_coef));
    row.push(format!("{:.4}", frame.calib.final_azi_result));
    row.push(format!("{:.4}", frame.calib.final_ele_result));
    row.push(frame.bld.delete_num.to_string());
    row.push(frame.bld.warning_flag.to_string());
    row.push(frame.bld.percent.to_string());
    row.push(frame.bld.score.to_string());
    for flag in frame.adas {
        row.push(if flag { "1" } else { "0" }.to_string());
    }
    debug_assert_eq!(row.len(), LGU_COLUMNS.len());
    row
}

fn old_object_row(
    topic: &str,
    radar: u8,
    time: f64,
    frame: &lgu::LguFrame,
    index: usize,
    obj: &lgu::OldObject,
) -> Vec<String> {
    let mut row: Vec<String> = Vec::with_capacity(SGU_COLUMNS.len());
    row.push(topic.to_string());
    row.push(radar.to_string());
    row.push(format!("{time:.6}"));
    row.push(frame.frame_id.to_string());
    row.push(index.to_string());
    row.push("0".to_string());
    row.push(obj.obj_id.to_string());
    row.push(obj.obj_type.to_string());
    row.push(obj.dyn_flg.to_string());
    row.push(obj.refer_pt.to_string());
    row.push(obj.life_cycle.to_string());
    row.push(format!("{:.4}", obj.dist_x));
    row.push(format!("{:.4}", obj.dist_y));
    row.push("0.0000".to_string());
    row.push(format!("{:.3}", obj.length));
    row.push(format!("{:.3}", obj.width));
    row.push("0.000".to_string());
    row.push(format!("{:.4}", obj.yaw_deg));
    row.push(format!("{:.4}", obj.vel_x));
    row.push(format!("{:.4}", obj.vel_y));
    row.push(format!("{:.4}", obj.vel_abs_x));
    row.push(format!("{:.4}", obj.vel_abs_y));
    row.push("0.0000".to_string());
    row.push(format!("{:.2}", obj.ttc));
    row.push(format!("{:.2}", obj.ddci));
    row.push(format!("{:.2}", obj.history_mov_dist));
    row.push(obj.bsd.to_string());
    row.push(obj.lca.to_string());
    row.push(obj.dow.to_string());
    row.push(obj.rcw.to_string());
    row.push(obj.rcta.to_string());
    row.push(obj.rctb.to_string());
    row.push(obj.fcta.to_string());
    row.push(obj.fctb.to_string());
    debug_assert_eq!(row.len(), SGU_COLUMNS.len());
    row
}

fn sgu_row(
    topic: &str,
    radar: u8,
    time: f64,
    frame: &rosmsg::SguRawMsg,
    index: usize,
    obj: &sgu::SguObject,
) -> Vec<String> {
    let mut row: Vec<String> = Vec::with_capacity(SGU_COLUMNS.len());
    row.push(topic.to_string());
    row.push(radar.to_string());
    row.push(format!("{time:.6}"));
    row.push(frame.frame_id.to_string());
    row.push(index.to_string());
    row.push(obj.obj_unq_id.to_string());
    row.push(obj.obj_id.to_string());
    row.push(obj.obj_type.to_string());
    row.push(obj.dyn_flg.to_string());
    row.push(obj.refer_pt.to_string());
    row.push(obj.life_cycle.to_string());
    row.push(format!("{:.4}", obj.dist_x));
    row.push(format!("{:.4}", obj.dist_y));
    row.push(format!("{:.4}", obj.dist_z));
    row.push(format!("{:.3}", obj.length));
    row.push(format!("{:.3}", obj.width));
    row.push(format!("{:.3}", obj.height));
    row.push(format!("{:.4}", obj.yaw_deg));
    row.push(format!("{:.4}", obj.vel_x));
    row.push(format!("{:.4}", obj.vel_y));
    row.push(format!("{:.4}", obj.vel_abs_x));
    row.push(format!("{:.4}", obj.vel_abs_y));
    row.push(format!("{:.4}", obj.exist_prob));
    row.push("0.00".to_string());
    row.push("0.00".to_string());
    row.push("0.00".to_string());
    row.push(obj.bsd.to_string());
    row.push(obj.lca.to_string());
    row.push(obj.dow.to_string());
    row.push(obj.rcw.to_string());
    row.push(obj.rcta.to_string());
    row.push(obj.rctb.to_string());
    row.push(obj.fcta.to_string());
    row.push(obj.fctb.to_string());
    debug_assert_eq!(row.len(), SGU_COLUMNS.len());
    row
}

fn point_row(
    topic: &str,
    radar: u8,
    time: f64,
    frame: &lgu::LguFrame,
    index: usize,
    dot: &lgu::Dot,
    invert: bool,
) -> Vec<String> {
    let (x, y, z) = dot.local_xyz(invert);
    let mut row: Vec<String> = Vec::with_capacity(POINT_COLUMNS.len());
    row.push(topic.to_string());
    row.push(radar.to_string());
    row.push(format!("{time:.6}"));
    row.push(frame.frame_id.to_string());
    row.push(index.to_string());
    row.push(format!("{:.2}", dot.dist()));
    row.push(format!("{:.2}", dot.vel()));
    row.push(format!("{:.2}", dot.ang_azi()));
    row.push(format!("{:.2}", dot.ang_ele()));
    row.push(dot.power.to_string());
    row.push(dot.snr.to_string());
    row.push(dot.rcs.to_string());
    row.push(dot.idx_loc_peer.to_string());
    row.push(dot.theta_qly.to_string());
    row.push(dot.phi_qly.to_string());
    row.push(dot.dv_qly.to_string());
    row.push(dot.is_azi_amb.to_string());
    row.push(format!("{x:.4}"));
    row.push(format!("{y:.4}"));
    row.push(format!("{z:.4}"));
    debug_assert_eq!(row.len(), POINT_COLUMNS.len());
    row
}

// ---------------------------------------------------------------- 写 CSV

fn open_csv(path: &Path) -> Result<CsvWriter<BufWriter<File>>, String> {
    let file = File::create(path).map_err(|err| format!("创建 {} 失败: {err}", path.display()))?;
    Ok(CsvWriter::new(BufWriter::with_capacity(1 << 20, file)))
}

fn write_header<W: std::io::Write>(
    writer: &mut CsvWriter<W>,
    cols: &[ColumnSpec],
    mask: &[bool],
) -> Result<(), String> {
    let row: Vec<&str> = cols
        .iter()
        .enumerate()
        .filter(|(i, _)| mask_get(mask, *i))
        .map(|(_, col)| col.name)
        .collect();
    writer
        .write_row(row)
        .map_err(|err| format!("写 CSV 表头失败: {err}"))
}

fn write_row<W: std::io::Write>(
    writer: &mut CsvWriter<W>,
    row: &[String],
    mask: &[bool],
) -> Result<(), String> {
    let fields = row
        .iter()
        .enumerate()
        .filter(|(i, _)| mask_get(mask, *i))
        .map(|(_, value)| value.as_str());
    writer
        .write_row(fields)
        .map_err(|err| format!("写 CSV 失败: {err}"))
}

fn mask_get(mask: &[bool], index: usize) -> bool {
    if mask.is_empty() {
        return true;
    }
    mask.get(index).copied().unwrap_or(false)
}

// ---------------------------------------------------------------- 工具

pub fn topic_radar(topic: &str) -> u8 {
    let bytes = topic.as_bytes();
    let mut i = bytes.len();
    while i > 0 && bytes[i - 1].is_ascii_digit() {
        i -= 1;
    }
    if i == bytes.len() {
        return 0;
    }
    topic[i..].parse().unwrap_or(0)
}

fn kind_key(kind: Kind) -> u8 {
    match kind {
        Kind::Lgu => 0,
        Kind::Sgu => 1,
    }
}
